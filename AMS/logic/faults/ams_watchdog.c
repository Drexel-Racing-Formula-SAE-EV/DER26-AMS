/**
 * @file ams_watchdog.c
 * @brief The independent watchdog: start, feed, runtime enable, task check-in and block reasons.
 */

#include "logic/faults/ams_safety_internal.h"

#include "app/app.h"
#if !AMS_HOST_TEST
#endif

bool g_watchdog_hw_started;
bool g_watchdog_runtime_enabled;
bool g_watchdog_stop_feed_test;

#if AMS_ENABLE_IWDG && !AMS_HOST_TEST
static enum
{
    IWDG_START_IDLE,
    IWDG_START_WAIT_CLOCK,
    IWDG_START_WAIT_UPDATE,
} g_iwdg_start_phase;
#endif

#if AMS_HOST_TEST
bool g_host_watchdog_start_fail;
#endif

const char *ams_safety_watchdog_block_reason_str(uint32_t reason)
{
    switch((ams_watchdog_block_reason_t)reason)
    {
    case AMS_WATCHDOG_BLOCK_NONE: return "none";
    case AMS_WATCHDOG_BLOCK_NOT_ENABLED: return "not_enabled";
    case AMS_WATCHDOG_BLOCK_PANIC: return "panic";
    case AMS_WATCHDOG_BLOCK_STARTUP_GRACE: return "startup_grace";
    case AMS_WATCHDOG_BLOCK_HEARTBEAT: return "heartbeat";
    case AMS_WATCHDOG_BLOCK_ADBMS_STALE: return "adbms_stale";
    case AMS_WATCHDOG_BLOCK_CURRENT_STALE: return "current_stale";
    case AMS_WATCHDOG_BLOCK_TEMP_STALE: return "temp_stale";
    case AMS_WATCHDOG_BLOCK_HARD_FAULT: return "hard_fault";
    case AMS_WATCHDOG_BLOCK_STOP_FEED_TEST: return "stop_feed_test";
    case AMS_WATCHDOG_BLOCK_START_FAILED: return "start_failed";
    case AMS_WATCHDOG_BLOCK_RTOS_INTEGRITY: return "rtos_integrity";
    default: return "unknown";
    }
}

static bool watchdog_start_hw(void)
{
#if !AMS_ENABLE_IWDG
    return false;
#else
    if(g_watchdog_hw_started)
    {
        return true;
    }
#if AMS_HOST_TEST
    if(g_host_watchdog_start_fail)
    {
        return false;
    }
    g_watchdog_hw_started = true;
    return true;
#else
    const uint32_t prescaler_code = 4u; /* /64 */
    uint32_t reload = ((AMS_IWDG_TIMEOUT_MS * 32u) / 64u);
    if(reload == 0u)
    {
        reload = 1u;
    }
    if(reload > 4095u)
    {
        reload = 4095u;
    }
    reload -= 1u;

    /* The update crosses into the LSI clock domain. Leave it pending
     * between calls so a retry cannot restart or rewrite the handshake. */
    const uint32_t update_mask = IWDG_SR_PVU | IWDG_SR_RVU | IWDG_SR_WVU;
    const ams_irq_state_t irq = ams_safety_irq_save();
    if(g_iwdg_start_phase == IWDG_START_IDLE)
    {
        IWDG->KR = 0xCCCCu;
        g_iwdg_start_phase = IWDG_START_WAIT_CLOCK;
    }

    if(g_iwdg_start_phase == IWDG_START_WAIT_CLOCK &&
       (RCC->CSR & RCC_CSR_LSIRDY) != 0u && (IWDG->SR & update_mask) == 0u)
    {
        IWDG->KR = 0x5555u;
        IWDG->PR = prescaler_code;
        IWDG->RLR = reload;
        g_iwdg_start_phase = IWDG_START_WAIT_UPDATE;
        ams_safety_irq_restore(irq);
        return false;
    }

    if(!g_watchdog_hw_started && g_iwdg_start_phase == IWDG_START_WAIT_UPDATE &&
       (IWDG->SR & update_mask) == 0u &&
       IWDG->PR == prescaler_code && IWDG->RLR == reload)
    {
        IWDG->KR = 0xAAAAu;
        g_watchdog_hw_started = true;
        late_timer_start(AMS_IWDG_TIMEOUT_MS);
    }
    ams_safety_irq_restore(irq);
    return g_watchdog_hw_started;
#endif
#endif
}

static void watchdog_feed_hw(void)
{
#if AMS_ENABLE_IWDG
#if AMS_HOST_TEST
    /* Host tests only count feeds through app_data_t. */
#else
    if(g_watchdog_hw_started)
    {
        IWDG->KR = 0xAAAAu;
        late_timer_fed();
    }
#endif
#endif
}

void ams_safety_watchdog_enable_runtime(app_data_t *data, bool enable)
{
#if AMS_ENABLE_IWDG
    /* Enabling the watchdog is intentionally irreversible until reset.  Once
     * hardware has started, a request to disable the software gate would only
     * guarantee an unexpected reset, so retain the enabled state. */
    if(enable)
    {
        g_watchdog_runtime_enabled = true;
        (void)watchdog_start_hw();
    }
    else if(!g_watchdog_hw_started
#if !AMS_HOST_TEST
            && g_iwdg_start_phase == IWDG_START_IDLE
#endif
    )
    {
        g_watchdog_runtime_enabled = false;
    }
#else
    (void)enable;
    g_watchdog_runtime_enabled = false;
#endif

    if(data != NULL)
    {
        data->watchdog_runtime_enabled = g_watchdog_runtime_enabled;
        data->watchdog_hw_started = g_watchdog_hw_started;
    }
}

void ams_safety_watchdog_boot_arm(app_data_t *data)
{
#if AMS_ENABLE_IWDG
    ams_safety_watchdog_enable_runtime(data, true);
#else
    (void)data;
#endif
}

bool ams_safety_watchdog_hw_started(void)
{
    return g_watchdog_hw_started;
}

bool ams_safety_watchdog_ok(const app_data_t *data)
{
    uint32_t now;
    bool startup_grace;

    if(data == NULL)
    {
        return false;
    }

    now = ams_safety_now_tick();
    startup_grace = (now - data->heartbeat.boot_tick) < AMS_HEARTBEAT_STARTUP_GRACE_MS;

    if(!g_watchdog_runtime_enabled)
    {
        return false;
    }
    if(!g_watchdog_hw_started)
    {
        return false;
    }
    if(g_panic_active)
    {
        return false;
    }
#if AMS_FAULT_INJECTION_CLI
    if(g_watchdog_stop_feed_test)
    {
        return false;
    }
#endif
    if(startup_grace)
    {
        return false;
    }
    /* IWDG is a software-liveness watchdog. Battery, sensor, charger, CAN,
     * ADBMS and other external/process faults independently force BMS_OK low,
     * but a healthy supervisor must remain alive to preserve diagnostics and
     * avoid reset loops that cannot repair the physical fault. */
    if(data->task_heartbeat_fault || (data->heartbeat.safety_stale_mask != 0u))
    {
        return false;
    }
    if(data->rtos_fault || data->rtos_stack_critical)
    {
        return false;
    }

    return true;
}

void ams_safety_watchdog_task_update(app_data_t *data)
{
    uint32_t now;
    ams_watchdog_block_reason_t reason = AMS_WATCHDOG_BLOCK_NONE;

    if(data == NULL)
    {
        return;
    }

    now = ams_safety_now_tick();
    data->watchdog_runtime_enabled = g_watchdog_runtime_enabled;
    data->watchdog_hw_started = g_watchdog_hw_started;

    if(!g_watchdog_runtime_enabled)
    {
        reason = AMS_WATCHDOG_BLOCK_NOT_ENABLED;
    }
    else if(g_panic_active)
    {
        reason = AMS_WATCHDOG_BLOCK_PANIC;
    }
#if AMS_FAULT_INJECTION_CLI
    else if(g_watchdog_stop_feed_test)
    {
        reason = AMS_WATCHDOG_BLOCK_STOP_FEED_TEST;
    }
#endif
    else if((now - data->heartbeat.boot_tick) < AMS_HEARTBEAT_STARTUP_GRACE_MS)
    {
        reason = AMS_WATCHDOG_BLOCK_STARTUP_GRACE;
    }
    else if(data->task_heartbeat_fault || (data->heartbeat.safety_stale_mask != 0u))
    {
        reason = AMS_WATCHDOG_BLOCK_HEARTBEAT;
    }
    else if(data->rtos_fault || data->rtos_stack_critical)
    {
        reason = AMS_WATCHDOG_BLOCK_RTOS_INTEGRITY;
    }

    if((reason == AMS_WATCHDOG_BLOCK_NONE) ||
       (reason == AMS_WATCHDOG_BLOCK_STARTUP_GRACE))
    {
        if(!g_watchdog_hw_started)
        {
            (void)watchdog_start_hw();
            data->watchdog_hw_started = g_watchdog_hw_started;
        }
        if(g_watchdog_hw_started)
        {
            watchdog_feed_hw();
            if(data->watchdog_feed_count != UINT32_MAX)
            {
                data->watchdog_feed_count++;
            }
            data->watchdog_last_feed_tick = now;
            data->watchdog_last_block_reason = (uint32_t)reason;
            return;
        }

        /* Never report a software feed when the hardware start handshake did
         * not complete.  This condition also keeps BMS_OK inhibited. */
        reason = AMS_WATCHDOG_BLOCK_START_FAILED;
    }

    data->watchdog_last_block_reason = (uint32_t)reason;

    /* Disabled/default and startup-grace states are status, not fault-log
     * events. Only count/log feed stoppage after the runtime watchdog gate
     * is enabled and the block reason represents an actual health problem. */
    if((reason != AMS_WATCHDOG_BLOCK_NOT_ENABLED) &&
       (reason != AMS_WATCHDOG_BLOCK_STARTUP_GRACE))
    {
        if(data->watchdog_block_count != UINT32_MAX)
        {
            data->watchdog_block_count++;
        }
        if(data->watchdog_last_logged_block_reason != (uint32_t)reason)
        {
            data->watchdog_last_logged_block_reason = (uint32_t)reason;
            ams_fault_log_event(AMS_FAULT_LOG_WATCHDOG_FEED_STOPPED,
                                (uint16_t)reason,
                                data->heartbeat.safety_stale_mask,
                                data->watchdog_block_count);
        }
    }
}

#if AMS_FAULT_INJECTION_CLI
void ams_safety_watchdog_stop_feed_for_test(bool stop)
{
    g_watchdog_stop_feed_test = stop;
}
#endif
