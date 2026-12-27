/**
 * @file ams_safety.c
 * @author Mahad Faisal* (2026)
 * @brief Panic handling, forcing BMS_OK low, CPU faults, reset cause and the panic record.
 */

#include "logic/faults/ams_safety.h"
#include "logic/faults/ams_safety_internal.h"

#include <stdio.h>
#include <string.h>

#include "app/app.h"
#include "FreeRTOS.h"
#include "task.h"
#include "logic/faults/safety_hw.h"

extern app_data_t app;

static ams_panic_record_t g_panic_record AMS_NOINIT __attribute__((aligned(32)));
static uint32_t g_reset_flags;
/* How the last run ended: the newest record, new or not. */
static crash_record_t g_crash;
static bool g_crash_new;
static crash_calls_t g_last_calls;
static crash_calls_t g_calls AMS_NOINIT;    /* its sequence is the number of the run */
static crash_times_t g_crash_times AMS_NOINIT __attribute__((aligned(32)));
/* Payload CRC of the image that runs, for a watchdog reset. */
static struct { uint32_t crc, check; } g_run_image AMS_NOINIT;
/* Where the program was when the watchdog refreshes stopped. */
static struct { uint32_t boot, pc, lr, check, waits_for; } g_late AMS_NOINIT;
bool g_panic_active;

ams_irq_state_t ams_safety_irq_save(void)
{
    return safety_hw_irq_off();
}

void ams_safety_irq_restore(ams_irq_state_t state)
{
    safety_hw_irq_restore(state);
}

void ams_safety_zero_bytes(void *ptr, size_t len)
{
    volatile uint8_t *p = (volatile uint8_t *)ptr;
    while(len-- > 0u)
    {
        *p++ = 0u;
    }
}

static void ams_panic_record_init_if_needed_raw(void)
{
    if(g_panic_record.magic != AMS_PANIC_RECORD_MAGIC)
    {
        ams_safety_zero_bytes(&g_panic_record, sizeof(g_panic_record));
        g_panic_record.magic = AMS_PANIC_RECORD_MAGIC;
    }
}

static void ams_panic_record_init_if_needed(void)
{
    if(g_panic_record.magic != AMS_PANIC_RECORD_MAGIC)
    {
        memset(&g_panic_record, 0, sizeof(g_panic_record));
        g_panic_record.magic = AMS_PANIC_RECORD_MAGIC;
    }
}

/* One clock for the supervisor: heartbeat kicks and boot_tick are RTOS
 * ticks, so the startup grace, heartbeat ages and fault-log stamps must be
 * too. HAL_GetTick() ran a few ms (pre-kernel duration) ahead of the RTOS
 * tick and only worked by accident. Pre-kernel (no RTOS tick yet) falls back
 * to HAL time, like ams_rtos_now_tick_safe(). ISR- and task-safe. */
uint32_t ams_safety_tick_now(void)
{
    if(xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)
    {
        return osKernelGetTickCount();
    }
    return HAL_GetTick();
}

uint32_t ams_safety_now_tick(void)
{
    return ams_safety_tick_now();
}

void ams_safety_force_bms_low(void)
{
    app.bms_state = false;
    ams_safety_force_gpio_output_low(BMS_OK_GPIO_Port, BMS_OK_Pin);
}

/* caller: used as PC when there is no exception frame. */
static void ams_safety_record_panic(ams_panic_reason_t reason, uintptr_t sp,
                                   uint32_t exception_return, const void *caller,
                                   uint32_t detail)
{
    ams_safety_force_bms_low();
    ams_panic_record_init_if_needed_raw();

    g_panic_active = true;
    g_panic_record.panic_reason = (uint32_t)reason;
    g_panic_record.boot_sequence = g_fault_log.boot_sequence;
    g_panic_record.exception_sp = (uint32_t)sp;
    g_panic_record.exception_return = exception_return;
    g_panic_record.stacked_lr = 0u;
    g_panic_record.stacked_pc = (uint32_t)(uintptr_t)caller;
    g_panic_record.uptime_ms = HAL_GetTick();
    g_panic_record.firmware_crc = crash_image_crc();
    g_panic_record.detail = detail;
    g_panic_record.stacked_xpsr = 0u;
    g_panic_record.frame_valid = 0u;
    safety_hw_cpu_fault(&g_panic_record, sp, exception_return);
    g_panic_record.reset_count++;

    /* Panic context may be HardFault/NMI. Do not depend on HAL, FreeRTOS,
     * mutexes, UART, or scheduler state after the BMS_OK-low write. */
    ams_fault_log_event_raw_tick(0u,
                                 AMS_FAULT_LOG_PANIC,
                                 (uint16_t)reason,
                                 g_panic_record.cfsr,
                                 g_panic_record.hfsr);
}

/* Which functions led here. The record is saved already. frame: of the exception, 0:
 * none, then from the caller. */
static void save_calls(ams_panic_reason_t reason, uintptr_t frame, uint32_t exception_return)
{
    safety_hw_calls(&g_calls, reason, frame, exception_return, g_fault_log.boot_sequence);
}

/* The record is saved and BMS_OK is low. Returns when the watchdog has to do it. */
static void panic_reset(void)
{
    if(AMS_VEHICLE_60S) safety_hw_reset(crash_may_reset(&g_crash_times, HAL_GetTick()));
}

void ams_safety_panic_at(ams_panic_reason_t reason, const void *caller, uint32_t detail)
{
    ams_safety_record_panic(reason, 0u, 0u, caller, detail);
    save_calls(reason, 0u, 0u);
    panic_reset();
}

void ams_safety_panic(ams_panic_reason_t reason)
{
    ams_safety_panic_at(reason, __builtin_return_address(0), 0u);
}

void ams_safety_exception_panic(ams_panic_reason_t reason, uintptr_t sp,
                               uint32_t exception_return)
{
    ams_safety_record_panic(reason, sp, exception_return, NULL, 0u);
    safety_hw_save(&g_panic_record, sizeof(g_panic_record));
    save_calls(reason, sp, exception_return);
    panic_reset();
    for(;;) {}
}

bool ams_safety_panic_active(void)
{
    return g_panic_active;
}

void ams_safety_unexpected_irq_panic_loop(void)
{
    (void)safety_hw_irq_off();
    ams_safety_panic(AMS_PANIC_DEFAULT_HANDLER);
    for(;;) __NOP();
}

void ams_safety_enable_cpu_faults(void)
{
    safety_hw_cpu_faults_on();
}

/* Interrupt of late_timer.c. The error task refreshes the watchdog. */
TaskHandle_t late_timer_suspect(void)
{
    const uint16_t stuck = app.heartbeat.safety_stale_mask;
    if((stuck & (AMS_HEARTBEAT_BIT(AMS_HEARTBEAT_ADBMS) | AMS_HEARTBEAT_BIT(AMS_HEARTBEAT_TEMP))) != 0u)
    {
        return app.adbms_task;
    }
    if((stuck & AMS_HEARTBEAT_BIT(AMS_HEARTBEAT_CURRENT)) != 0u) return app.current_task;
    if((stuck & AMS_HEARTBEAT_BIT(AMS_HEARTBEAT_CAN)) != 0u) return app.canbus_task;
    if((stuck & AMS_HEARTBEAT_BIT(AMS_HEARTBEAT_IMD)) != 0u) return app.imd_task;
    if((stuck & AMS_HEARTBEAT_BIT(AMS_HEARTBEAT_FAN)) != 0u) return app.fan_task;
    if((stuck & AMS_HEARTBEAT_BIT(AMS_HEARTBEAT_ESTIMATOR)) != 0u) return app.estimator_task;
    return app.error_task;
}

void late_timer_save(const late_place_t *place, TaskHandle_t task)
{
    if(place == NULL)
    {
        g_late.check = 0u;
        g_calls.crc = ~g_calls.crc;
        return;
    }
    g_late.boot = g_fault_log.boot_sequence;
    g_late.pc = place->pc;
    g_late.lr = place->lr;
    g_late.waits_for = late_timer_waits_for(task);
    g_late.check = ~(g_late.boot ^ g_late.pc ^ g_late.lr);
    g_calls.count = call_stack_read(task, place->sp, g_calls.address, CRASH_CALLS_MAX);
    crash_calls_seal(&g_calls, CRASH_BOARD_AMS, g_fault_log.boot_sequence);
    (void)timeline_freeze(TIMELINE_WATCHDOG, 0u);
    __DSB();
}

/* A panic or a watchdog reset in the last run makes a new crash record. */
static void collect_last_crash(void)
{
    const uint32_t last_boot = g_fault_log.boot_sequence - 1u;
    const bool cold = (g_reset_flags & (RCC_CSR_PORRSTF | RCC_CSR_BORRSTF)) != 0u;
    memset(&g_crash, 0, sizeof(g_crash));
    g_crash.board = CRASH_BOARD_AMS;
    g_crash.reset_flags = (uint8_t)(g_reset_flags >> 24u);
    g_crash.boot = last_boot;
    if((g_panic_record.panic_reason != (uint32_t)AMS_PANIC_NONE) &&
       (g_panic_record.boot_sequence == last_boot))
    {
        g_crash.kind = CRASH_PANIC;
        g_crash.reason = (uint8_t)g_panic_record.panic_reason;
        g_crash.uptime_ms = g_panic_record.uptime_ms;
        g_crash.pc = g_panic_record.stacked_pc;
        g_crash.lr = g_panic_record.stacked_lr;
        g_crash.cfsr = g_panic_record.cfsr;
        g_crash.hfsr = g_panic_record.hfsr;
        g_crash.firmware_crc = g_panic_record.firmware_crc;
        g_crash.detail = (g_panic_record.cfsr & SCB_CFSR_BFARVALID_Msk) ? g_panic_record.bfar :
                         (g_panic_record.cfsr & SCB_CFSR_MMARVALID_Msk) ? g_panic_record.mmfar :
                         g_panic_record.detail;
    }
    else if(!cold && ((g_reset_flags & RCC_CSR_IWDGRSTF) != 0u))
    {
        g_crash.kind = CRASH_WATCHDOG;
        ams_fault_log_last_feed_stop(last_boot, &g_crash);
        g_crash.firmware_crc = (g_run_image.check == ~g_run_image.crc) ? g_run_image.crc : 0u;
        if((g_late.boot == last_boot) && (g_late.check == ~(g_late.boot ^ g_late.pc ^ g_late.lr)))
        {
            g_crash.pc = g_late.pc;
            g_crash.lr = g_late.lr;
            g_crash.detail = g_late.waits_for;
        }
    }
    g_late.check = 0u;
    g_crash_new = g_crash.kind != CRASH_NONE;
    memset(&g_last_calls, 0, sizeof(g_last_calls));
    if(g_crash_new && crash_calls_valid(&g_calls) && (g_calls.sequence == last_boot))
    {
        g_last_calls = g_calls;
    }
    g_calls.crc = ~g_calls.crc;
    g_run_image.crc = crash_image_crc();
    g_run_image.check = ~g_run_image.crc;
}

/* Before the scheduler, BMS_OK low: copy a new record to flash. Without one, the
 * newest record there is the last crash. */
void ams_safety_store_last_crash(const crash_flash_t *flash)
{
    const bool cold = (g_reset_flags & (RCC_CSR_PORRSTF | RCC_CSR_BORRSTF)) != 0u;
    timeline_init(CRASH_BOARD_AMS, crash_image_crc(), !cold && ((g_reset_flags & RCC_CSR_IWDGRSTF) != 0u));
    if(!g_crash_new)
    {
        if(crash_log_read(flash, 0u, &g_crash)) (void)crash_calls_read(flash, g_crash.sequence, &g_last_calls);
        return;
    }
    (void)crash_log_append(flash, &g_crash);
    if(g_last_calls.count != 0u)
    {
        crash_calls_seal(&g_last_calls, CRASH_BOARD_AMS, g_crash.sequence);
        (void)crash_calls_append(flash, &g_last_calls);
    }
    g_crash_new = false;
}

void ams_safety_record_reset_cause(void)
{
    ams_panic_record_init_if_needed();
    ams_fault_log_begin_boot();

    g_reset_flags = safety_hw_reset_flags();

    collect_last_crash();

    ams_fault_log_event(AMS_FAULT_LOG_RESET_CAUSE, 0u, g_reset_flags, g_panic_record.panic_reason);
}

void ams_safety_sync_app(app_data_t *data)
{
    if(data == NULL)
    {
        return;
    }

    ams_panic_record_init_if_needed();
    ams_fault_log_init_if_needed();

    data->reset_flags = g_reset_flags;
    data->last_panic_reason = g_panic_record.panic_reason;
    data->safety_panic_count = g_panic_record.reset_count;
    data->watchdog_runtime_enabled = g_watchdog_runtime_enabled;
    data->watchdog_hw_started = g_watchdog_hw_started;
    data->watchdog_last_block_reason = AMS_WATCHDOG_BLOCK_NONE;
}

const crash_record_t *ams_safety_last_crash(void)
{
    return (g_crash.kind != CRASH_NONE) ? &g_crash : NULL;
}

const crash_calls_t *ams_safety_last_calls(void)
{
    return (g_last_calls.count != 0u) ? &g_last_calls : NULL;
}

uint32_t ams_safety_reset_flags(void)
{
    return g_reset_flags;
}

const ams_panic_record_t *ams_safety_panic_record(void)
{
    ams_panic_record_init_if_needed();
    return &g_panic_record;
}

const char *ams_safety_panic_reason_str(uint32_t reason)
{
    switch((ams_panic_reason_t)reason)
    {
    case AMS_PANIC_NONE: return "none";
    case AMS_PANIC_NMI: return "nmi";
    case AMS_PANIC_HARDFAULT: return "hardfault";
    case AMS_PANIC_MEMMANAGE: return "memmanage";
    case AMS_PANIC_BUSFAULT: return "busfault";
    case AMS_PANIC_USAGEFAULT: return "usagefault";
    case AMS_PANIC_ERROR_HANDLER: return "error_handler";
    case AMS_PANIC_ASSERT_FAILED: return "assert_failed";
    case AMS_PANIC_DEFAULT_HANDLER: return "default_handler";
    case AMS_PANIC_SCHEDULER_RETURNED: return "scheduler_returned";
    case AMS_PANIC_TASK_CREATE_FAILED: return "task_create_failed";
    case AMS_PANIC_LIBC_EXIT: return "libc_exit";
    case AMS_PANIC_RTOS_STACK_OVERFLOW: return "rtos_stack_overflow";
    case AMS_PANIC_RTOS_MALLOC_FAILED: return "rtos_malloc_failed";
    case AMS_PANIC_RTOS_ASSERT_FAILED: return "rtos_assert_failed";
    case AMS_PANIC_FAULT_INJECTION_HARDFAULT: return "inject_hardfault";
    case AMS_PANIC_FAULT_INJECTION_BUSFAULT: return "inject_busfault";
    case AMS_PANIC_MUTEX_CREATE_FAILED: return "mutex_create_failed";
    case AMS_PANIC_MUTEX_ACQUIRE_FAILED: return "mutex_acquire_failed";
    case AMS_PANIC_MUTEX_RELEASE_FAILED: return "mutex_release_failed";
    case AMS_PANIC_CLOCK: return "clock";
    default: return "unknown";
    }
}

void ams_safety_format_reset_flags(uint32_t flags, char *buf, size_t len)
{
    if((buf == NULL) || (len == 0u))
    {
        return;
    }

    (void)snprintf(buf,
                   len,
                   "IWDG=%u WWDG=%u SW=%u PIN=%u BOR=%u POR=%u LPWR=%u raw=0x%08lX",
                   (unsigned)((flags & RCC_CSR_IWDGRSTF) != 0u),
                   (unsigned)((flags & RCC_CSR_WWDGRSTF) != 0u),
                   (unsigned)((flags & RCC_CSR_SFTRSTF) != 0u),
                   (unsigned)((flags & RCC_CSR_PINRSTF) != 0u),
                   (unsigned)((flags & RCC_CSR_BORRSTF) != 0u),
                   (unsigned)((flags & RCC_CSR_PORRSTF) != 0u),
                   (unsigned)((flags & RCC_CSR_LPWRRSTF) != 0u),
                   (unsigned long)flags);
}

void ams_safety_fault_inject_hardfault(void)
{
    ams_safety_panic(AMS_PANIC_FAULT_INJECTION_HARDFAULT);
}

void ams_safety_fault_inject_busfault(void)
{
    ams_safety_panic(AMS_PANIC_FAULT_INJECTION_BUSFAULT);
}
