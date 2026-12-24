#include "config/ams_task_schedule.h"
#include "config/ams_diag_budget.h"
/*
 * adbms_task.h
 *
 *  Created on: June 3, 2025
 *      Author: Mahad Faisal* (current implementation, 2026)
 *      First version by: Cole Bardin
 */

#include "app/tasks/adbms_task.h"
#include <math.h>
#include <string.h>

/* Under-voltage load context: IR-drop sag only excuses a brief dip below the
 * data-sheet minimum while real discharge current flows. Charging, regen and
 * invalid, faulted or stale current count as no load, which selects the fast confirmation. */
static bool adbms_task_uv_load_present(const app_data_t *data)
{
    bool present;
    taskENTER_CRITICAL();
    present = data->current_valid &&
              !data->current_sensor_fault &&
              ((uint32_t)(osKernelGetTickCount() - data->current_sample_tick) <=
               AMS_CURRENT_WINDOW_MAX_SAMPLE_AGE_MS) &&
              isfinite(data->current) &&
              (data->current > CELL_UV_LOAD_CURRENT_A) /* + = discharge */;
    taskEXIT_CRITICAL();
    return present;
}

#define ADBMS_STATUS_DIAG_PERIOD_MS            1000u
#define ADBMS_CONFIG_DIAG_PERIOD_MS            6000u
#define ADBMS_OPEN_WIRE_DIAG_PERIOD_MS        30000u
/* Authority ages are deliberately wider than the nominal diagnostic period,
 * but finite: a surviving old register snapshot must not remain authoritative
 * forever if the periodic diagnostic path stops updating. */
#define ADBMS_STATUS_AUTH_MAX_AGE_MS            2500u
#define ADBMS_CONFIG_AUTH_MAX_AGE_MS           13000u
#define ADBMS_IDENTITY_AUTH_MAX_AGE_MS           2500u
#define ADBMS_DIAG_CYCLES(period_ms) \
    ((((period_ms) * ADBMS_FREQ) + 999u) / 1000u)
#define ADBMS_STATUS_DIAG_PERIOD_CYCLES \
    ADBMS_DIAG_CYCLES(ADBMS_STATUS_DIAG_PERIOD_MS)
#define ADBMS_CONFIG_DIAG_PERIOD_CYCLES \
    ADBMS_DIAG_CYCLES(ADBMS_CONFIG_DIAG_PERIOD_MS)
#define ADBMS_OPEN_WIRE_DIAG_PERIOD_CYCLES \
    ADBMS_DIAG_CYCLES(ADBMS_OPEN_WIRE_DIAG_PERIOD_MS)

#define ADBMS_LIFECYCLE_COMMON_BLOCKERS ( \
    AMS_ADBMS_FAULT_COMMUNICATION | \
    AMS_ADBMS_FAULT_PEC | \
    AMS_ADBMS_FAULT_COMMAND_COUNTER | \
    AMS_ADBMS_FAULT_CONFIG_READBACK | \
    AMS_ADBMS_FAULT_REFERENCE | \
    AMS_ADBMS_FAULT_CELL_DATA_STALE | \
    AMS_ADBMS_FAULT_OPEN_WIRE | \
    AMS_ADBMS_FAULT_BALANCE_WRITE | \
    AMS_ADBMS_FAULT_STATUS | \
    AMS_ADBMS_FAULT_IDENTITY | \
    AMS_ADBMS_FAULT_C_DATA_INVALID | \
    AMS_ADBMS_FAULT_TOPOLOGY | \
    AMS_ADBMS_FAULT_DEVICE_RESET)

#if AMS_VOLTAGE_MODE == AMS_VOLTAGE_MODE_REDUNDANT_CS
#define ADBMS_LIFECYCLE_BLOCKERS \
    (ADBMS_LIFECYCLE_COMMON_BLOCKERS | AMS_ADBMS_FAULT_S_REDUNDANCY)
#else
#define ADBMS_LIFECYCLE_BLOCKERS ADBMS_LIFECYCLE_COMMON_BLOCKERS
#endif

void adbms_task_fn(void *argument);

static StaticTask_t adbms_task_tcb;
static StackType_t adbms_task_stack[AMS_STACK_ADBMS_WORDS];
static TaskHandle_t adbms_task_handle = NULL;


/* ADBMS transport profiling uses the Cortex-M7 cycle counter on target.  Host
 * builds fall back to the RTOS tick because they validate state-machine logic,
 * not physical isoSPI timing. */
static bool adbms_task_dwt_ready = false;
#if !(defined(AMS_HOST_TEST) && AMS_HOST_TEST)
static uint32_t adbms_task_dwt_last_cycles = 0u;
static uint64_t adbms_task_dwt_epoch_cycles = 0u;
#endif
static uint64_t adbms_task_cooperative_yield_total_us = 0u;

static bool adbms_tick_due(uint32_t now, uint32_t due)
{
    /* Portable half-range modular ordering for the 32-bit RTOS tick. */
    return ((uint32_t)(now - due) < 0x80000000u);
}

static uint32_t adbms_next_future_due(uint32_t now, uint32_t due,
                                      uint32_t period_ms)
{
    /* Service one due diagnostic, then skip any additional elapsed slots.
     * This preserves the long-term absolute cadence without replaying a
     * backlog after startup delay, transport loss, debugger stops, or other
     * long scheduling gaps. period_ms is compile-time gated nonzero. */
    uint32_t next_due = due + period_ms;
    if(adbms_tick_due(now, next_due))
    {
        const uint32_t overdue_ms = (uint32_t)(now - next_due);
        const uint32_t skipped_periods = (overdue_ms / period_ms) + 1u;
        next_due += skipped_periods * period_ms;
    }
    return next_due;
}

static void adbms_task_timing_init(void)
{
#if defined(AMS_HOST_TEST) && AMS_HOST_TEST
    adbms_task_dwt_ready = false;
#else
#if defined(CoreDebug_DEMCR_TRCENA_Msk) && defined(DWT_CTRL_CYCCNTENA_Msk)
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    /* The passive task profiler may already own the monotonic cycle clock.
     * Never reset its epoch when this task starts or restarts. */
    if((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk)==0u) DWT->CYCCNT = 0u;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    adbms_task_dwt_ready = ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0u);
    adbms_task_dwt_last_cycles = DWT->CYCCNT;
    adbms_task_dwt_epoch_cycles = 0u;
#else
    adbms_task_dwt_ready = false;
#endif
#endif
}

static uint32_t adbms_task_time_us(void *ctx)
{
    (void)ctx;
#if !(defined(AMS_HOST_TEST) && AMS_HOST_TEST)
    if(adbms_task_dwt_ready && (SystemCoreClock >= 1000000u))
    {
        uint32_t cycles_per_us = SystemCoreClock / 1000000u;
        if(cycles_per_us != 0u)
        {
            uint32_t now_cycles = DWT->CYCCNT;
            /* CYCCNT wraps in about 20 s at 216 MHz. Extend it before
             * converting to microseconds; dividing the raw 32-bit counter
             * first would create a false multi-billion-us session gap at each
             * cycle-counter wrap. The ADBMS task calls this at least every
             * scan, so at most one CYCCNT wrap can occur between samples. */
            if(now_cycles < adbms_task_dwt_last_cycles)
            {
                adbms_task_dwt_epoch_cycles += (UINT64_C(1) << 32u);
            }
            adbms_task_dwt_last_cycles = now_cycles;
            return (uint32_t)((adbms_task_dwt_epoch_cycles + now_cycles) /
                              cycles_per_us);
        }
    }
#endif
    return osKernelGetTickCount() * 1000u;
}

/* Long conversion/settling intervals must not busy-spin at ADBMS task priority.
 * Yield in one-tick chunks so a fail-low safety decision can interrupt the
 * wait within about one RTOS tick.  Sub-millisecond residue remains a bounded
 * timer-backed wait and is intentionally not a scheduler suspension. An
 * executing fail-low inhibit finishes its own checked readback even if another
 * inhibit request arrives; that request remains queued for the owner. */
static void adbms_phase_end(app_data_t *data, unsigned phase, uint32_t *start_us,
                            uint32_t elapsed_us[8])
{
    uint32_t now = adbms_task_time_us(data);
    uint32_t elapsed = now - *start_us;
    elapsed_us[phase] = elapsed;
    *start_us = now;
}

static HAL_StatusTypeDef adbms_task_cooperative_wait(void *ctx, uint32_t wait_us)
{
    app_data_t *data = (app_data_t *)ctx;
    uint32_t start_us = adbms_task_time_us(ctx);
    uint32_t remaining = wait_us;

    if(data == NULL)
    {
        return HAL_ERROR;
    }

    while(remaining >= 1000u)
    {
#if !AMS_SPI_LINK_DIAGNOSTIC_ONLY
        if(data->adbms_urgent_mute_edge &&
           !data->acc.smb.balance_inhibit_in_progress)
        {
            return HAL_BUSY;
        }
#endif
        uint32_t yield_start = adbms_task_time_us(ctx);
        osDelay(1u);
        uint32_t now_us = adbms_task_time_us(ctx);
        adbms_task_cooperative_yield_total_us += (uint32_t)(now_us - yield_start);
        uint32_t elapsed = now_us - start_us;
        remaining = (elapsed >= wait_us) ? 0u : wait_us - elapsed;
    }

#if !AMS_SPI_LINK_DIAGNOSTIC_ONLY
    if(data->adbms_urgent_mute_edge &&
           !data->acc.smb.balance_inhibit_in_progress)
    {
        return HAL_BUSY;
    }
#endif
    if(remaining != 0u)
    {
        return adbms6830_us_delay(&data->acc.smb, (uint16_t)remaining);
    }
    return HAL_OK;
}


static bool adbms_task_service_urgent_mute_at(app_data_t *data,
                                           accumulator_balance_inhibit_reason_t reason,
                                           bool scan_boundary)
{
    bool requested;
    int result;
    uint32_t generation;
    uint32_t now = osKernelGetTickCount();

    if(data == NULL)
    {
        return false;
    }

    taskENTER_CRITICAL();
    if(scan_boundary && data->adbms_balance_write_fault)
    {
        data->adbms_urgent_mute_requested = true;
    }
    requested = data->adbms_urgent_mute_requested;
    if(requested && !data->adbms_urgent_mute_edge &&
       (!scan_boundary ||
        ((data->adbms_urgent_mute_fail_streak >= AMS_ADBMS_MUTE_FAST_RETRIES) &&
         !adbms_tick_due(now, data->adbms_urgent_mute_retry_tick))))
    {
        if(data->adbms_urgent_mute_deferred_count != UINT32_MAX)
        {
            data->adbms_urgent_mute_deferred_count++;
        }
        taskEXIT_CRITICAL();
        return false;
    }
    generation = data->adbms_urgent_mute_generation;
    if(requested)
    {
        /* Consume this generation before the physical attempt.  A new fail-low
         * request arriving during the transaction will set it again. */
        data->adbms_urgent_mute_requested = false;
        data->adbms_urgent_mute_edge = false;
    }
    taskEXIT_CRITICAL();

    if(!requested)
    {
        return true;
    }

    /* CLI also writes the accumulator. Keep ownership through publication so
     * it cannot change the proof between physical readback and task state. */
    adbms_spi_lock();
    result = accumulator_emergency_balance_inhibit(&data->acc, reason);
    now = osKernelGetTickCount();

    taskENTER_CRITICAL();
    if(data->adbms_urgent_mute_service_count != UINT32_MAX)
    {
        data->adbms_urgent_mute_service_count++;
    }
    data->adbms_mute_asserted = data->acc.last_balance_mute_ok;
    data->adbms_balance_durable_zero_verified =
        data->acc.last_balance_durable_zero_verified;
    data->adbms_balance_inhibit_reason = reason;
    if(data->adbms_balance_active && (result == 0))
    {
        data->adbms_last_balance_on_ms = now - data->adbms_balance_apply_tick;
    }
    data->adbms_balance_active = false;
    if(result == 0)
    {
        data->adbms_urgent_mute_fail_streak = 0u;
        data->adbms_urgent_mute_retry_tick = now;
        data->adbms_balance_write_fault = false;
        /* Retain a genuinely new edge, discard only superseded maintenance. */
        if(data->adbms_urgent_mute_generation == generation)
        {
            data->adbms_urgent_mute_requested = false;
            data->adbms_urgent_mute_edge = false;
        }
    }
    else
    {
        if(data->adbms_urgent_mute_fail_count != UINT32_MAX)
        {
            data->adbms_urgent_mute_fail_count++;
        }
        data->adbms_balance_write_fault = true;
        data->adbms_urgent_mute_requested = true;
        if(data->adbms_urgent_mute_fail_streak != UINT32_MAX)
        {
            data->adbms_urgent_mute_fail_streak++;
        }
        data->adbms_urgent_mute_retry_tick = now + AMS_ADBMS_MUTE_BACKOFF_MS;
    }
    taskEXIT_CRITICAL();
    (void)adbms_record_balance_write_result(data, result);
    adbms_spi_unlock();

    return (result == 0);
}

static bool adbms_task_service_urgent_mute(app_data_t *data,
                                           accumulator_balance_inhibit_reason_t reason)
{
    return adbms_task_service_urgent_mute_at(data, reason, false);
}

static void adbms_task_publish_voltage_state(app_data_t *data,
                                             const voltage_fault_state_t *fault,
                                             const accumulator_t *acc);

static uint16_t adbms_task_expected_ic_mask(const adbms6830_driver_t *smb)
{
    if((smb == NULL) || (smb->num_ics <= 0) ||
       (smb->num_ics > (int)ADBMS6830_MAX_TRACKED_ICS))
    {
        return 0u;
    }

    return (uint16_t)((1u << (uint8_t)smb->num_ics) - 1u);
}

static uint16_t adbms_task_monitored_cell_mask(const adbms6830_driver_t *smb)
{
    if((smb == NULL) || (smb->monitored_cell_count == 0u) ||
       (smb->monitored_cell_count > 16u))
    {
        return 0u;
    }

    return (smb->monitored_cell_count == 16u) ? UINT16_MAX :
           (uint16_t)((1u << smb->monitored_cell_count) - 1u);
}

static bool adbms_task_all_s_samples_valid(const adbms6830_driver_t *smb)
{
    uint16_t cell_mask = adbms_task_monitored_cell_mask(smb);

    if((smb == NULL) || (cell_mask == 0u) ||
       (smb->num_ics <= 0) ||
       (smb->num_ics > (int)ADBMS6830_MAX_TRACKED_ICS))
    {
        return false;
    }

    for(uint8_t ic = 0u; ic < (uint8_t)smb->num_ics; ic++)
    {
        if(((smb->last_scell_updated_mask[ic] & cell_mask) != cell_mask) ||
           ((smb->last_scell_pec_mask[ic] & cell_mask) != 0u))
        {
            return false;
        }
    }

    return true;
}

static uint16_t adbms_task_compute_c_authority(const app_data_t *data)
{
    const adbms6830_driver_t *smb;
    const adbms6830_diag_health_t *health;
    uint16_t mask = 0u;
    uint16_t expected_ic_mask;
    uint16_t expected_cell_count;
    uint32_t now;

    if(data == NULL)
    {
        return 0u;
    }

    smb = &data->acc.smb;
    health = adbms6830_diag_health_get(smb);
    now = osKernelGetTickCount();
    expected_ic_mask = adbms_task_expected_ic_mask(smb);
    expected_cell_count = accumulator_required_cell_count();

#if AMS_HIL_REPLACE_ADBMS
    /* The HIL image has no physical ADBMS PEC, command counter, configuration,
     * reference or SID registers. A fresh, accepted CAN image satisfies those
     * not-applicable transport-contract checks; the same C-code/range/slew/
     * freshness and topology gates remain real. */
    if(data->adbms_last_voltage_scan_ok &&
       !data->can_busoff_fault && !data->can_recover_pending)
    {
        mask |= AMS_ADBMS_C_AUTH_TRANSPORT |
                AMS_ADBMS_C_AUTH_PEC |
                AMS_ADBMS_C_AUTH_COUNTER |
                AMS_ADBMS_C_AUTH_CONFIG |
                AMS_ADBMS_C_AUTH_REFERENCE |
                AMS_ADBMS_C_AUTH_IDENTITY;
    }
    if(data->acc.voltage_full_updated &&
       (data->voltage_updated_cell_count == expected_cell_count))
    {
        mask |= AMS_ADBMS_C_AUTH_CODES;
    }
    if((data->voltage_usable_cell_count == expected_cell_count) &&
       !data->voltage_read_fault)
    {
        mask |= AMS_ADBMS_C_AUTH_RANGE;
    }
    if(data->voltage_jump_cell_count == 0u)
    {
        mask |= AMS_ADBMS_C_AUTH_SLEW;
    }
    if((data->voltage_stale_cell_count == 0u) &&
       data->acc.voltage_full_usable)
    {
        mask |= AMS_ADBMS_C_AUTH_FRESH;
    }
    if(accumulator_final_ring_topology_valid(&data->acc))
    {
        mask |= AMS_ADBMS_C_AUTH_TOPOLOGY;
    }
    return mask;
#endif

    if(data->adbms_voltage_scan_attempted && data->adbms_last_voltage_scan_ok)
    {
        mask |= AMS_ADBMS_C_AUTH_TRANSPORT;
    }
    if(data->adbms_last_voltage_scan_ok &&
       (data->voltage_pec_fail_cell_count == 0u))
    {
        mask |= AMS_ADBMS_C_AUTH_PEC;
    }
    if(data->adbms_last_voltage_scan_ok &&
       (health != NULL) &&
       (health->last_cmd_counter_mismatch_mask == 0u))
    {
        mask |= AMS_ADBMS_C_AUTH_COUNTER;
    }
    if(data->acc.voltage_full_updated &&
       (data->voltage_updated_cell_count == expected_cell_count))
    {
        mask |= AMS_ADBMS_C_AUTH_CODES;
    }
    if((data->voltage_usable_cell_count == expected_cell_count) &&
       !data->voltage_read_fault)
    {
        mask |= AMS_ADBMS_C_AUTH_RANGE;
    }
    if(data->voltage_jump_cell_count == 0u)
    {
        mask |= AMS_ADBMS_C_AUTH_SLEW;
    }
    if((data->voltage_stale_cell_count == 0u) &&
       data->acc.voltage_full_usable)
    {
        mask |= AMS_ADBMS_C_AUTH_FRESH;
    }
    if(!data->adbms_config_fault &&
       (data->adbms_config_last_valid_tick != 0u) &&
       ((now - data->adbms_config_last_valid_tick) <=
        ADBMS_CONFIG_AUTH_MAX_AGE_MS) &&
       (data->adbms_config_expected_fingerprint != 0u) &&
       (data->adbms_config_expected_fingerprint ==
        data->adbms_config_readback_fingerprint))
    {
        mask |= AMS_ADBMS_C_AUTH_CONFIG;
    }
    if((health != NULL) &&
       (data->adbms_status_last_valid_tick != 0u) &&
       ((now - data->adbms_status_last_valid_tick) <=
        ADBMS_STATUS_AUTH_MAX_AGE_MS) &&
       ((health->reference_invalid_ic_mask |
         health->reference_fault_ic_mask) == 0u))
    {
        mask |= AMS_ADBMS_C_AUTH_REFERENCE;
    }
    if((health != NULL) && (expected_ic_mask != 0u) &&
       (data->adbms_identity_last_valid_tick != 0u) &&
       ((now - data->adbms_identity_last_valid_tick) <=
        ADBMS_IDENTITY_AUTH_MAX_AGE_MS) &&
       ((health->sid_valid_ic_mask & expected_ic_mask) == expected_ic_mask) &&
       ((health->sid_identity_mismatch_ic_mask & expected_ic_mask) == 0u))
    {
        mask |= AMS_ADBMS_C_AUTH_IDENTITY;
    }
    if(accumulator_final_ring_topology_valid(&data->acc))
    {
        mask |= AMS_ADBMS_C_AUTH_TOPOLOGY;
    }

    return mask;
}

static uint32_t adbms_task_device_reset_total(const adbms6830_driver_t *smb,
                                              uint16_t *mask_out)
{
    uint32_t total = 0u;
    uint16_t mask = 0u;
    const adbms6830_diag_health_t *health = adbms6830_diag_health_get(smb);

    if(health != NULL)
    {
        mask = health->sticky_unexpected_counter_reset_mask;
        for(uint8_t ic = 0u; ic < ADBMS6830_MAX_TRACKED_ICS; ic++)
        {
            uint32_t count = health->unexpected_counter_reset_count[ic];
            if(UINT32_MAX - total < count)
            {
                total = UINT32_MAX;
                break;
            }
            total += count;
        }
    }

    if(mask_out != NULL)
    {
        *mask_out = mask;
    }
    return total;
}

static bool adbms_task_s_redundancy_blocks(const app_data_t *data)
{
#if AMS_VOLTAGE_MODE == AMS_VOLTAGE_MODE_REDUNDANT_CS
    const adbms6830_diag_health_t *health;

    if(data == NULL)
    {
        return true;
    }

    health = adbms6830_diag_health_get(&data->acc.smb);
    return (health == NULL) || (health->cs_fault_ic_mask != 0u);
#else
    (void)data;
    return false;
#endif
}

static bool adbms_task_diag_fault_from_components(const app_data_t *data)
{
    if(data == NULL)
    {
        return true;
    }

#if AMS_HIL_REPLACE_ADBMS
    return data->can_busoff_fault || data->can_recover_pending;
#else
    return data->adbms_chain_restart_needed ||
           data->adbms_config_fault ||
           data->adbms_status_fault ||
           data->adbms_open_wire_fault ||
           data->adbms_open_wire_restore_fault ||
           data->adbms_balance_write_fault ||
           adbms_task_s_redundancy_blocks(data);
#endif
}

/* One failed check is repeated soon; only repeated failures are a fault. Until
 * the first good check there is no allowance. */
static bool adbms_diag_confirm(uint8_t *streak, bool failed, uint32_t last_valid_tick)
{
    if(!failed)
    {
        *streak = 0u;
        return false;
    }
    if(*streak < UINT8_MAX)
    {
        (*streak)++;
    }
    return (last_valid_tick == 0u) || (*streak >= AMS_ADBMS_DIAG_CONFIRM_FAILS);
}

static bool adbms_open_wire_auto_allowed(const app_data_t *data)
{
#if AMS_ENABLE_AUTO_C_OPEN_WIRE && \
    !(AMS_ENABLE_PERIODIC_S_DIAGNOSTIC && AMS_S_PATH_ECO_VALIDATED)
    float abs_current;

    if(data == NULL)
    {
        return false;
    }
    abs_current = (data->current < 0.0f) ? -data->current : data->current;
    return ((data->state == STATE_START) ||
            (data->state == STATE_CHARGE)) &&
           data->voltage_valid &&
           !data->voltage_read_fault &&
           data->current_valid &&
           (abs_current <= 2.0f) &&
           !data->adbms_balance_active &&
           !accumulator_balance_shadow_active(&data->acc) &&
           !data->hard_fault &&
           !data->voltage_fault &&
           !data->current_fault;
#else
    (void)data;
    return false;
#endif
}

#if ((AMS_BUILD_PROFILE == AMS_PROFILE_TESTDAY) || \
     (AMS_BUILD_PROFILE == AMS_PROFILE_CHARGE_REVIEW) || AMS_WHEELS_UP_60S) && \
    !AMS_PROFILE_BALANCE_RUNTIME_AUTHORITY_ALLOWED && !AMS_ENABLE_ADBMS_DISCHARGE_TIMER
static HAL_StatusTypeDef adbms_task_refresh_disabled_discharge_timer(accumulator_t *acc)
{
    const uint32_t refresh_period_ms = 30000u;
    adbms6830_driver_t *smb = &acc->smb;

    if(!acc->smb_ready || !acc->last_balance_durable_zero_verified ||
       accumulator_balance_shadow_active(acc) || (smb->cfgb_write_history_count == 0u))
    {
        return HAL_OK;
    }

    const uint8_t last_index = (uint8_t)((smb->cfgb_write_history_index +
        ADBMS6830_CFGB_WRITE_HISTORY_DEPTH - 1u) % ADBMS6830_CFGB_WRITE_HISTORY_DEPTH);
    const adbms6830_cfgb_write_event_t *last = &smb->cfgb_write_history[last_index];
    if((last->status == HAL_OK) &&
       ((uint32_t)(HAL_GetTick() - last->tick_ms) < refresh_period_ms))
    {
        return HAL_OK;
    }

    /* The SMBs read back a counting DCTO about a minute after a
     * verified zero write. Refresh before that point, under the scan's SPI
     * lock. A failed initial config check never reaches this function. */
    HAL_StatusTypeDef status = adbms6830_verify_balance_readback(smb);
    if(status == HAL_OK)
    {
        status = adbms6830_wrcfgb_checked_reason(smb, ADBMS6830_CFGB_WRITE_BENCH_TIMER_REFRESH);
    }
    if(status == HAL_OK)
    {
        status = adbms6830_verify_config_readback(smb);
    }
    return status;
}
#endif

static void adbms_task_run_periodic_diagnostics(app_data_t *data, bool after_acquisition)
{
    static bool status_pending = false;
    static uint32_t status_start_tick;
    static HAL_StatusTypeDef status_start_result;
    static uint8_t status_fail_streak;
    static uint8_t config_fail_streak;
    accumulator_t *acc;
    adbms6830_driver_t *smb;
    HAL_StatusTypeDef status;

    if(data == NULL)
    {
        return;
    }

    acc = &data->acc;
    smb = &acc->smb;

    uint32_t schedule_now = osKernelGetTickCount();
    if(!data->adbms_diag_schedule_initialized)
    {
        status_pending = false;
        data->adbms_status_next_due_tick = schedule_now + ADBMS_STATUS_DIAG_PERIOD_MS;
        data->adbms_config_next_due_tick = schedule_now + ADBMS_CONFIG_DIAG_PERIOD_MS;
        data->adbms_open_wire_next_due_tick = schedule_now + ADBMS_OPEN_WIRE_DIAG_PERIOD_MS;
        data->adbms_diag_schedule_initialized = true;
    }
    /* Launch AUX_ALL only after primary AUX acquisition. Consume its result
     * at the next scan entry, before primary AUX can overwrite it. */
    if(after_acquisition && !status_pending &&
       adbms_tick_due(schedule_now, data->adbms_status_next_due_tick))
    {
        status_start_result = adbms6830_start_status_conversion(smb);
        status_start_tick = osKernelGetTickCount();
        status_pending = true;
        if(!acc->delay_timer_ready || !acc->smb_transport_ready ||
           (status_start_result != HAL_OK))
        {
            /* Judged with the result at the next scan. */
            data->adbms_status_fault = data->adbms_status_fault ||
                !acc->delay_timer_ready || !acc->smb_transport_ready ||
                (data->adbms_status_last_valid_tick == 0u);
        }
        goto publish_diagnostic_fault;
    }
    if(!after_acquisition && status_pending)
    {
        bool status_fault;
        bool transport_ok;
        bool non_cs_ok;
        const adbms6830_diag_health_t *health;
        uint16_t expected_mask;
        uint32_t now;

        status_pending = false;
        status = ((status_start_result == HAL_OK) &&
                  ((uint32_t)(schedule_now - status_start_tick) >= 20u)) ?
                 adbms6830_complete_status_conversion(smb) : HAL_ERROR;
        health = adbms6830_diag_health_get(smb);
        expected_mask = adbms_task_expected_ic_mask(smb);
        now = osKernelGetTickCount();
        data->adbms_status_next_due_tick = adbms_next_future_due(
            now, data->adbms_status_next_due_tick, ADBMS_STATUS_DIAG_PERIOD_MS);
        transport_ok = (status_start_result == HAL_OK) &&
                       (status != HAL_BUSY) && (status != HAL_TIMEOUT) &&
                       ((uint32_t)(schedule_now - status_start_tick) >= 20u) &&
                       adbms6830_diagnostic_transport_ok(smb);
        non_cs_ok = adbms6830_non_cs_diagnostics_ok(smb);
        if(transport_ok && (smb->health.silicon_health_sweep_count != UINT32_MAX))
        {
            smb->health.silicon_health_sweep_count++;
        }
        /* A successful one-off Status transaction cannot re-authorize a chain
         * whose startup/transport baseline was never established.  Preserve
         * the separate safety_ready semantics for C-only degraded operation,
         * but make loss of read-only transport readiness an explicit status
         * fault. */
        status_fault = !acc->delay_timer_ready ||
                       !acc->smb_transport_ready ||
                       !transport_ok ||
                       !non_cs_ok;
        taskENTER_CRITICAL();
        /* adbms6830_refresh_diagnostics() intentionally returns HAL_ERROR for
         * a policy fault such as CSxFLT.  The application status-transport
         * result must not conflate that with a failed Status A-E transaction. */
        data->adbms_last_diag_status = transport_ok ? HAL_OK : status;
		if(data->adbms_status_diag_count != UINT32_MAX)
		{
			data->adbms_status_diag_count++;
		}
		data->adbms_status_fault = adbms_diag_confirm(&status_fail_streak, status_fault,
		    data->adbms_status_last_valid_tick) ||
		    !acc->delay_timer_ready || !acc->smb_transport_ready;
        if(status_fault)
        {
            data->adbms_status_next_due_tick = now + AMS_ADBMS_DIAG_RETRY_MS;
        }
        if(transport_ok)
        {
            data->adbms_status_last_valid_tick = now;
        }
        if(transport_ok && (health != NULL) &&
           (expected_mask != 0u) &&
           ((health->sid_valid_ic_mask & expected_mask) == expected_mask) &&
           ((health->sid_identity_mismatch_ic_mask & expected_mask) == 0u))
        {
            data->adbms_identity_last_valid_tick = now;
        }
        taskEXIT_CRITICAL();
    }

    if(!after_acquisition) goto publish_diagnostic_fault;
    /* A pending pair must expire even when an inflated cost estimate or
     * sustained overload prevents admitting its next phase. Cancellation is
     * metadata-only: every completed phase already restored normal CFGA. */
    if(smb->therm_phase.pending &&
       (uint32_t)(HAL_GetTick()-smb->therm_phase.started_ms)>1000u) {
        smb->therm_phase.pending=false;
        smb->therm_ow_health.valid_mask=0;
        if(smb->therm_ow_health.fail_count!=UINT32_MAX) smb->therm_ow_health.fail_count++;
        if(data->adbms_therm_ow_diag_count!=UINT32_MAX) data->adbms_therm_ow_diag_count++;
        if(data->adbms_therm_ow_diag_fail_count!=UINT32_MAX) data->adbms_therm_ow_diag_fail_count++;
        data->adbms_therm_attempt_tick[data->adbms_therm_ow_next_sensor]=osKernelGetTickCount();
        data->adbms_therm_ow_last_tick=osKernelGetTickCount();
        ams_diag_advance(false,&data->adbms_diag_retry[1],&data->adbms_therm_ow_next_sensor);
    }


    if(!data->adbms_diag_coverage_started) {
        data->adbms_diag_coverage_start = osKernelGetTickCount();
        data->adbms_diag_coverage_started = true;
    }
    schedule_now = osKernelGetTickCount();
    if(adbms_tick_due(schedule_now, data->adbms_config_next_due_tick))
    {
        const adbms6830_diag_health_t *health;
        uint32_t expected_fingerprint;
        uint32_t readback_fingerprint;
        uint32_t now;

        status = adbms6830_verify_config_readback(smb);
#if ((AMS_BUILD_PROFILE == AMS_PROFILE_TESTDAY) || \
     (AMS_BUILD_PROFILE == AMS_PROFILE_CHARGE_REVIEW) || AMS_WHEELS_UP_60S) && \
    !AMS_PROFILE_BALANCE_RUNTIME_AUTHORITY_ALLOWED && !AMS_ENABLE_ADBMS_DISCHARGE_TIMER
        if(status == HAL_OK)
        {
            status = adbms_task_refresh_disabled_discharge_timer(acc);
        }
#endif
        health = adbms6830_diag_health_get(smb);
        expected_fingerprint = adbms6830_config_expected_fingerprint(smb);
        readback_fingerprint = adbms6830_config_readback_fingerprint(smb);
        now = osKernelGetTickCount();
        data->adbms_config_next_due_tick = adbms_next_future_due(
            now, data->adbms_config_next_due_tick, ADBMS_CONFIG_DIAG_PERIOD_MS);
        taskENTER_CRITICAL();
        data->adbms_last_diag_status = status;
        if(data->adbms_config_diag_count != UINT32_MAX)
        {
            data->adbms_config_diag_count++;
        }
        bool config_rewrite = false;
        const bool config_failed = ((status != HAL_OK) ||
                                    ((health != NULL) &&
                                     (health->config_mismatch_mask != 0u)));
        data->adbms_config_fault = adbms_diag_confirm(&config_fail_streak, config_failed,
            data->adbms_config_last_valid_tick);
        if(config_failed)
        {
            data->adbms_config_next_due_tick = now + AMS_ADBMS_DIAG_RETRY_MS;
            config_rewrite = true;
        }
        data->adbms_config_expected_fingerprint = expected_fingerprint;
        data->adbms_config_readback_fingerprint = readback_fingerprint;
        if(!config_failed && (expected_fingerprint != 0u) &&
           (expected_fingerprint == readback_fingerprint))
        {
            data->adbms_config_last_valid_tick = now;
        }
        taskEXIT_CRITICAL();
        if(config_rewrite)
        {
            /* A test setting can stay behind when the link drops during the
             * thermistor test: thermistors then read wrong. Write the normal
             * image again; the repeated check decides whether it took. */
            (void)adbms6830_wrcfga_checked(smb);
        }
        /* Never stack a second diagnostic onto configuration readback. */
        goto publish_diagnostic_fault;
    }

    schedule_now = osKernelGetTickCount();
    if(adbms_tick_due(schedule_now, data->adbms_open_wire_next_due_tick) &&
       adbms_open_wire_auto_allowed(data))
    {
        adbms6830_open_wire_result_t ow = {0};
        voltage_fault_state_t post_ow_voltage_fault;
        uint32_t restore_tick;
        int ow_result;

        /* While the Rev5 S2N-S15N routing defect exists, use the C path. The
         * accumulator wrapper treats baseline/even/odd as one diagnostic and
         * always performs a normal checked conversion afterward. No open-wire
         * image is ever published as a cell-voltage image. */
        ow_result = accumulator_run_c_open_wire_diagnostic(acc, &ow);
        status = (ow_result == 0) ? HAL_OK : HAL_ERROR;
        restore_tick = osKernelGetTickCount();
        data->adbms_open_wire_next_due_tick = adbms_next_future_due(
            restore_tick, data->adbms_open_wire_next_due_tick,
            ADBMS_OPEN_WIRE_DIAG_PERIOD_MS);
        post_ow_voltage_fault = data->voltage_fault_state;
        voltage_fault_update_at(&post_ow_voltage_fault, acc, restore_tick,
                                adbms_task_uv_load_present(data));
        adbms_task_publish_voltage_state(data,
                                         &post_ow_voltage_fault,
                                         acc);
        taskENTER_CRITICAL();
        data->adbms_last_diag_status = status;
        data->adbms_open_wire_last_path = ow.path;
        data->adbms_open_wire_restore_fault = !ow.restored_normal_c_image;
        data->adbms_last_voltage_scan_ok = ow.restored_normal_c_image;
        if(ow.restored_normal_c_image && acc->voltage_full_updated)
        {
            data->adbms_c_last_valid_tick = restore_tick;
        }
        if(data->adbms_open_wire_diag_count != UINT32_MAX)
        {
            data->adbms_open_wire_diag_count++;
        }
        for(uint8_t ic = 0u; ic < (uint8_t)smb->num_ics; ic++)
        {
            data->adbms_sense_path_open_mask[ic] = ow.cell_fault_mask[ic];
            data->adbms_sense_path_open_sticky_mask[ic] |=
                ow.cell_fault_mask[ic];
        }
        if(status != HAL_OK)
        {
            /* This means electrical sense-path open/incomplete/restore failure.
             * Possible physical causes include the 1 A fuse, harness, cell tab,
             * connector, PCB trace, filter resistor or solder joint. */
            data->adbms_open_wire_fault = true;
        }
        taskEXIT_CRITICAL();
        goto publish_diagnostic_fault;
    }


#if AMS_ENABLE_ADBMS_AUX2_REDUNDANCY
    if(acc->smb_transport_ready && accumulator_final_ring_topology_valid(acc))
    {
        const uint32_t aux2_period_ms =
            1000u / AMS_ADBMS_AUX2_POSITIONS_PER_SECOND;
        const uint32_t now = osKernelGetTickCount();

        if(!data->adbms_aux2_schedule_initialized)
        {
            /* Do not treat boot/recovery time as missed diagnostic work. The
             * first AUX2 position becomes due one normal period after the
             * ring is actually ready. */
            data->adbms_aux2_next_due_tick = now + aux2_period_ms;
            data->adbms_aux2_schedule_initialized = true;
        }
        else if(adbms_tick_due(now, data->adbms_aux2_next_due_tick))
        {
            const uint8_t sensor = data->adbms_aux2_next_sensor;
#if AMS_ENABLE_ADBMS_THERM_OPEN_WIRE_DIAG
            /* A heavily delayed thermistor test wins over AUX2 once; otherwise
             * the faster AUX2 schedule could starve it under sustained load. */
            uint32_t therm_base = data->adbms_therm_ow_last_tick == 0u ?
                data->adbms_diag_coverage_start : data->adbms_therm_ow_last_tick;
            if(smb->therm_phase.pending || (uint32_t)(now - therm_base) >=
                AMS_ADBMS_THERM_OPEN_WIRE_PERIOD_MS + 2000u) goto try_therm_diag;
#endif
            bool forced;
            uint32_t cost = data->adbms_diag_cost_ms[0];
            if(cost < 30u) cost = 30u;
            if(!ams_diag_admit(now, data->adbms_diag_scan_start,
                AMS_ADBMS_TASK_PERIOD_MS, cost, data->adbms_aux2_next_due_tick,
                500u, &forced)) {
                if(data->adbms_diag_deferred[0] != UINT32_MAX) data->adbms_diag_deferred[0]++;
                goto try_therm_diag;
            }
            if(forced && data->adbms_diag_forced[0] != UINT32_MAX) data->adbms_diag_forced[0]++;
            uint32_t started = osKernelGetTickCount();
            HAL_StatusTypeDef aux2_status =
                adbms6830_run_aux2_redundancy(smb, sensor);

            data->adbms_aux2_attempt_tick[sensor] = osKernelGetTickCount();
            uint32_t duration = osKernelGetTickCount() - started;
            if(duration > data->adbms_diag_cost_ms[0]) data->adbms_diag_cost_ms[0] = duration;
            bool completed = smb->aux2_health.valid_mask == adbms_task_expected_ic_mask(smb);
            if(completed) {
                data->adbms_aux2_success_tick[sensor] = osKernelGetTickCount();
                data->adbms_aux2_completed_mask |= 1UL << sensor;
            }
            /* Keep an absolute deadline while skipping elapsed slots. At the
             * 10 Hz vehicle scan and 250 ms target this still gives the desired
             * 300/200 ms cadence in steady state, but a long pause causes only
             * one diagnostic instead of a catch-up burst. */
            data->adbms_aux2_next_due_tick = adbms_next_future_due(
                now, data->adbms_aux2_next_due_tick, aux2_period_ms);
            /* One delayed retry for incomplete transport, then rotate fairly.
             * A completed test reporting disagreement is not retried as a bus error. */
            ams_diag_advance(completed, &data->adbms_diag_retry[0], &data->adbms_aux2_next_sensor);
            if(data->adbms_aux2_diag_count != UINT32_MAX)
            {
                data->adbms_aux2_diag_count++;
            }
            if((aux2_status != HAL_OK) &&
               (data->adbms_aux2_diag_fail_count != UINT32_MAX))
            {
                /* Diagnostic-only until the AUX/AUX2 mismatch threshold is
                 * characterized on the complete mux/NTC network. Primary AUX
                 * temperature safety authority is not silently replaced. */
                data->adbms_aux2_diag_fail_count++;
            }
            /* One intrusive diagnostic per post-acquisition pass. */
            goto publish_diagnostic_fault;
        }
    }
    else
    {
        /* Re-arm from the next genuinely ready epoch. Without this reset, a
         * transport outage accumulates historical deadlines and can produce a
         * prolonged diagnostic burst while the ring is recovering. */
        data->adbms_aux2_schedule_initialized = false;
    }
#endif

#if AMS_ENABLE_ADBMS_AUX2_REDUNDANCY
try_therm_diag:
#endif
    ;
#if AMS_ENABLE_ADBMS_THERM_OPEN_WIRE_DIAG
    if(acc->smb_transport_ready && accumulator_final_ring_topology_valid(acc))
    {
        uint32_t now = osKernelGetTickCount();
        if(smb->therm_phase.pending || (data->adbms_therm_ow_last_tick == 0u) ||
           ((uint32_t)(now - data->adbms_therm_ow_last_tick) >=
            AMS_ADBMS_THERM_OPEN_WIRE_PERIOD_MS))
        {
            uint8_t sensor = data->adbms_therm_ow_next_sensor;
            bool forced;
            uint32_t cost = data->adbms_diag_cost_ms[1];
            if(cost < 35u) cost = 35u; /* one restored stimulus phase, not the full pair */
            uint32_t due = data->adbms_therm_ow_last_tick == 0u ?
                data->adbms_diag_coverage_start :
                data->adbms_therm_ow_last_tick + AMS_ADBMS_THERM_OPEN_WIRE_PERIOD_MS;
            uint32_t compact_cost=data->adbms_therm_compact_cost_ms;
            if(compact_cost<60u) compact_cost=60u;
            bool compact=!smb->therm_phase.pending && ams_diag_admit(now,
                data->adbms_diag_scan_start,AMS_ADBMS_TASK_PERIOD_MS,compact_cost,due,2000u,&forced);
            if(compact) cost=compact_cost;
            if(!ams_diag_admit(now, data->adbms_diag_scan_start,
                AMS_ADBMS_TASK_PERIOD_MS, cost, due, 2000u, &forced)) {
                if(data->adbms_diag_deferred[1] != UINT32_MAX) data->adbms_diag_deferred[1]++;
                goto publish_diagnostic_fault;
            }
            if(forced && data->adbms_diag_forced[1] != UINT32_MAX) data->adbms_diag_forced[1]++;
            uint32_t started = osKernelGetTickCount();
            bool therm_complete;
            uint32_t restore_fail_before=smb->therm_ow_health.config_restore_fail_count;
            HAL_StatusTypeDef therm_ow_status;
            if(compact) {
                therm_complete=true;
                therm_ow_status=adbms6830_run_thermistor_open_wire(smb,sensor);
            } else therm_ow_status=adbms6830_thermistor_open_wire_step(smb, sensor, &therm_complete);
            if(smb->therm_ow_health.config_restore_fail_count!=restore_fail_before) {
                /* Often one garbled reply: the configuration check decides. */
                data->adbms_config_next_due_tick = osKernelGetTickCount();
                data->adbms_last_diag_status=HAL_ERROR;
            }
            data->adbms_therm_attempt_tick[sensor] = osKernelGetTickCount();
            uint32_t duration = osKernelGetTickCount() - started;
            if(compact) {
                if(duration>data->adbms_therm_compact_cost_ms) data->adbms_therm_compact_cost_ms=duration;
            } else if(duration > data->adbms_diag_cost_ms[1]) data->adbms_diag_cost_ms[1] = duration;
            if(!therm_complete) goto publish_diagnostic_fault;
            bool completed = smb->therm_ow_health.valid_mask == adbms_task_expected_ic_mask(smb);
            if(completed) {
                data->adbms_therm_success_tick[sensor] = osKernelGetTickCount();
                data->adbms_therm_completed_mask |= 1UL << sensor;
            }
            data->adbms_therm_ow_last_tick = now;
            ams_diag_advance(completed, &data->adbms_diag_retry[1], &data->adbms_therm_ow_next_sensor);
            if(data->adbms_therm_ow_diag_count != UINT32_MAX)
            {
                data->adbms_therm_ow_diag_count++;
            }
            if((therm_ow_status != HAL_OK) &&
               (data->adbms_therm_ow_diag_fail_count != UINT32_MAX))
            {
                /* Also observational until the stimulated mux/NTC response is
                 * hardware characterized. Never promote the OW-stimulated AUX
                 * sample into the normal temperature image. */
                data->adbms_therm_ow_diag_fail_count++;
            }
            goto publish_diagnostic_fault;
        }
    }
#endif

#if AMS_ENABLE_PERIODIC_S_DIAGNOSTIC && AMS_S_PATH_ECO_VALIDATED
    if(acc->smb_transport_ready && accumulator_final_ring_topology_valid(acc))
    {
        uint32_t now = osKernelGetTickCount();
        if((data->adbms_s_diag_last_tick == 0u) ||
           ((uint32_t)(now - data->adbms_s_diag_last_tick) >=
            AMS_ADBMS_S_DIAGNOSTIC_PERIOD_MS))
        {
            HAL_StatusTypeDef s_status = adbms6830_run_s_periodic_diagnostic(smb);
            data->adbms_s_diag_last_tick = now;
            if(s_status != HAL_OK)
            {
                /* Once the S hardware ECO is explicitly validated and this
                 * feature is enabled, failed redundancy/open-wire coverage is
                 * a real measurement-path diagnostic fault. */
                data->adbms_open_wire_fault = true;
                data->adbms_last_diag_status = s_status;
            }
        }
    }
#endif

publish_diagnostic_fault:
    taskENTER_CRITICAL();
    data->adbms_diag_fault = adbms_task_diag_fault_from_components(data);
    taskEXIT_CRITICAL();
}

static uint32_t adbms_task_pack_cell_extremes(const app_data_t *data)
{
    if(data == NULL)
    {
        return 0u;
    }

    return (((uint32_t)data->max_voltage_seg & 0xFFu) << 24) |
           (((uint32_t)data->max_voltage_cell & 0xFFu) << 16) |
           (((uint32_t)data->min_voltage_seg & 0xFFu) << 8) |
           ((uint32_t)data->min_voltage_cell & 0xFFu);
}

static uint32_t adbms_task_pack_temp_extremes(const app_data_t *data)
{
    if(data == NULL)
    {
        return 0u;
    }

    return (((uint32_t)data->max_temp_seg & 0xFFu) << 24) |
           (((uint32_t)data->max_temp_sensor & 0xFFu) << 16) |
           (((uint32_t)data->min_temp_seg & 0xFFu) << 8) |
           ((uint32_t)data->min_temp_sensor & 0xFFu);
}

static uint16_t adbms_task_diag_reason_bits(const app_data_t *data)
{
    uint16_t reason = 0u;

    if(data == NULL)
    {
        return reason;
    }

    if(data->adbms_config_fault)
    {
        reason |= 0x0001u;
    }
    if(data->adbms_status_fault)
    {
        reason |= 0x0002u;
    }
    if(data->adbms_open_wire_fault)
    {
        reason |= 0x0004u;
    }
    if(data->adbms_balance_write_fault)
    {
        reason |= 0x0008u;
    }

    return reason;
}

static uint16_t adbms_task_fault_active_mask(const app_data_t *data)
{
    uint16_t mask = 0u;
    const adbms6830_diag_health_t *health;
    const adbms6830_driver_t *smb;
    uint16_t expected_ic_mask = 0u;
    uint16_t expected_cell_count;
    uint32_t now;

    if(data == NULL)
    {
        return AMS_ADBMS_FAULT_TOPOLOGY;
    }

    smb = &data->acc.smb;
    health = adbms6830_diag_health_get(smb);
    now = osKernelGetTickCount();
    if((smb->num_ics > 0) &&
       (smb->num_ics <= (int)ADBMS6830_MAX_TRACKED_ICS))
    {
        expected_ic_mask = (uint16_t)((1u << (uint8_t)smb->num_ics) - 1u);
    }
    expected_cell_count = accumulator_required_cell_count();

#if AMS_HIL_REPLACE_ADBMS
    /* In CAN-fed HIL there is no physical ADBMS chain to classify.  Preserve
     * the same mask vocabulary, but derive it only from injected-image
     * freshness and the CAN transport. */
    if(data->can_busoff_fault || data->can_recover_pending ||
       !data->adbms_last_voltage_scan_ok)
    {
        mask |= AMS_ADBMS_FAULT_COMMUNICATION;
    }
    if(!data->acc.voltage_full_updated ||
       (data->voltage_updated_cell_count == 0u))
    {
        mask |= AMS_ADBMS_FAULT_C_DATA_INVALID;
    }
    if(data->voltage_stale_cell_count != 0u)
    {
        mask |= AMS_ADBMS_FAULT_CELL_DATA_STALE;
    }
    if(!data->temp_valid || data->temp_read_fault)
    {
        mask |= AMS_ADBMS_FAULT_TEMP_UNAVAILABLE;
    }
    return mask;
#endif

    if(!accumulator_final_ring_topology_valid(&data->acc) ||
       (expected_ic_mask == 0u))
    {
        mask |= AMS_ADBMS_FAULT_TOPOLOGY;
    }
    if(data->adbms_voltage_scan_attempted &&
       !data->adbms_last_voltage_scan_ok)
    {
        mask |= AMS_ADBMS_FAULT_COMMUNICATION;
    }
    if(data->adbms_config_fault ||
       ((data->adbms_config_last_valid_tick != 0u) &&
        ((now - data->adbms_config_last_valid_tick) >
         ADBMS_CONFIG_AUTH_MAX_AGE_MS)))
    {
        mask |= AMS_ADBMS_FAULT_CONFIG_READBACK;
    }
    if((data->adbms_status_last_valid_tick != 0u) &&
       ((now - data->adbms_status_last_valid_tick) >
        ADBMS_STATUS_AUTH_MAX_AGE_MS))
    {
        mask |= AMS_ADBMS_FAULT_STATUS;
    }
    if((data->adbms_identity_last_valid_tick != 0u) &&
       ((now - data->adbms_identity_last_valid_tick) >
        ADBMS_IDENTITY_AUTH_MAX_AGE_MS))
    {
        mask |= AMS_ADBMS_FAULT_IDENTITY;
    }
    if(data->adbms_open_wire_fault)
    {
        mask |= AMS_ADBMS_FAULT_OPEN_WIRE;
    }
    if(data->adbms_balance_write_fault)
    {
        mask |= AMS_ADBMS_FAULT_BALANCE_WRITE;
    }
    if(!data->temp_valid || data->temp_read_fault)
    {
        mask |= AMS_ADBMS_FAULT_TEMP_UNAVAILABLE;
    }
    if(data->voltage_stale_cell_count != 0u)
    {
        mask |= AMS_ADBMS_FAULT_CELL_DATA_STALE;
    }
    if(!data->acc.voltage_full_updated ||
       (data->voltage_updated_cell_count < expected_cell_count))
    {
        mask |= AMS_ADBMS_FAULT_C_DATA_INVALID;
    }

    if(health != NULL)
    {
        if(health->last_pec_fail_mask != 0u)
        {
            mask |= AMS_ADBMS_FAULT_PEC;
        }
        if(health->last_cmd_counter_mismatch_mask != 0u)
        {
            mask |= AMS_ADBMS_FAULT_COMMAND_COUNTER;
        }
        if(health->unexpected_counter_reset_mask != 0u)
        {
            mask |= AMS_ADBMS_FAULT_DEVICE_RESET;
        }
        if((health->config_mismatch_mask |
            health->config_write_guard_fault_mask) != 0u)
        {
            mask |= AMS_ADBMS_FAULT_CONFIG_READBACK;
        }
        if((health->reference_invalid_ic_mask |
            health->reference_fault_ic_mask) != 0u)
        {
            mask |= AMS_ADBMS_FAULT_REFERENCE;
        }
        if(health->cs_fault_ic_mask != 0u)
        {
            mask |= AMS_ADBMS_FAULT_S_REDUNDANCY;
        }
        if((health->status_invalid_ic_mask |
            health->supply_flag_fault_ic_mask |
            health->memory_fault_ic_mask |
            health->digital_fault_ic_mask |
            health->oscillator_counter_fault_ic_mask) != 0u)
        {
            mask |= AMS_ADBMS_FAULT_STATUS;
        }
        if(((health->sid_valid_ic_mask & expected_ic_mask) != expected_ic_mask) ||
           ((health->sid_identity_mismatch_ic_mask & expected_ic_mask) != 0u))
        {
            mask |= AMS_ADBMS_FAULT_IDENTITY;
        }
    }

#if AMS_VOLTAGE_MODE == AMS_VOLTAGE_MODE_C_ONLY_MVP
    mask |= AMS_ADBMS_FAULT_VOLTAGE_DEGRADED;
#endif
#if AMS_ENABLE_ADBMS_FAULT_INJECTION
    mask |= data->adbms_fault_injection_mask;
#endif
    return mask;
}

static void adbms_task_update_fault_classification(app_data_t *data)
{
    uint16_t active;
    uint16_t previous_active;
    uint16_t new_bits;
    uint16_t cleared_bits;
    uint16_t latched_after;
    uint16_t c_authority;
    uint16_t reset_mask = 0u;
    uint32_t driver_reset_total;
    uint32_t driver_reset_seen;
    uint32_t reset_delta;
    uint32_t previous_reset_total;
    uint32_t updated_reset_total;
    uint32_t now;
    bool log_fault_change = false;
    bool log_recovery = false;
    bool log_device_reset = false;
    ams_adbms_state_t next_state;
    ams_adbms_state_reason_t state_reason;

    if(data == NULL)
    {
        return;
    }

    now = osKernelGetTickCount();
    taskENTER_CRITICAL();
    previous_reset_total = data->adbms_device_reset_count;
    driver_reset_seen = data->adbms_device_reset_driver_count_seen;
    taskEXIT_CRITICAL();

    active = adbms_task_fault_active_mask(data);
    c_authority = adbms_task_compute_c_authority(data);
    driver_reset_total = adbms_task_device_reset_total(&data->acc.smb,
                                                       &reset_mask);
    /* The service-level diagnostic counter can be cleared independently of
     * the application.  Accumulate deltas so the application-level count is
     * monotonic across a diagnostic clear and still recognizes the first new
     * reset after that clear. */
    reset_delta = (driver_reset_total >= driver_reset_seen) ?
                  (driver_reset_total - driver_reset_seen) :
                  driver_reset_total;
    updated_reset_total = previous_reset_total;
    if(UINT32_MAX - updated_reset_total < reset_delta)
    {
        updated_reset_total = UINT32_MAX;
    }
    else
    {
        updated_reset_total += reset_delta;
    }
    if(reset_delta != 0u)
    {
        /* A later checked read can legitimately clear the driver's current
         * per-transaction reset mask before classification runs. Preserve the
         * newly observed reset for this scan using the accumulated counter. */
        active |= AMS_ADBMS_FAULT_DEVICE_RESET;
    }

    taskENTER_CRITICAL();
    previous_active = data->adbms_fault_active_mask;
    new_bits = (uint16_t)(active & (uint16_t)~previous_active);
    cleared_bits = (uint16_t)(previous_active & (uint16_t)~active);

    data->adbms_fault_active_mask = active;
#if AMS_BUILD_PROFILE == AMS_PROFILE_CHARGE_REVIEW
    if((active & ADBMS_LIFECYCLE_BLOCKERS) != 0u || reset_delta != 0u)
        data->charge_open_wire_passed = false;
#endif
    data->adbms_fault_latched_mask |= active;
    latched_after = data->adbms_fault_latched_mask;
    data->adbms_c_authority_mask = c_authority;
    data->adbms_c_authority_valid =
        ((c_authority & AMS_ADBMS_C_AUTH_REQUIRED_MASK) ==
         AMS_ADBMS_C_AUTH_REQUIRED_MASK);

    if((new_bits | cleared_bits) != 0u)
    {
        if(data->adbms_fault_transition_count != UINT32_MAX)
        {
            data->adbms_fault_transition_count++;
        }
        log_fault_change = true;
    }

    if((new_bits & (uint16_t)~AMS_ADBMS_FAULT_VOLTAGE_DEGRADED) != 0u)
    {
        uint16_t first_candidates =
            (uint16_t)(new_bits & (uint16_t)~AMS_ADBMS_FAULT_VOLTAGE_DEGRADED);
        if(data->adbms_first_fault_mask == 0u)
        {
            data->adbms_first_fault_mask = first_candidates;
            data->adbms_first_fault_tick = now;
        }
        data->adbms_last_fault_tick = now;
    }

    if(((previous_active & ADBMS_LIFECYCLE_BLOCKERS) != 0u) &&
       ((active & ADBMS_LIFECYCLE_BLOCKERS) == 0u))
    {
        data->adbms_last_recovery_tick = now;
        log_recovery = true;
    }

    data->adbms_device_reset_count = updated_reset_total;
    data->adbms_device_reset_driver_count_seen = driver_reset_total;
    if(reset_delta != 0u)
    {
        data->adbms_last_device_reset_mask = reset_mask;
    }
    log_device_reset = (reset_delta != 0u);
    if(log_device_reset)
    {
#if !(AMS_ENABLE_APM_2950 || AMS_HIL_REPLACE_ADBMS)
        /* That chip lost its configuration. */
        data->adbms_chain_restart_needed = true;
#endif
        data->adbms_diag_fault = true;
        data->adbms_last_diag_status = HAL_ERROR;
    }

#if AMS_VOLTAGE_MODE == AMS_VOLTAGE_MODE_C_ONLY_MVP
    data->adbms_voltage_redundancy_degraded = true;
#else
    data->adbms_voltage_redundancy_degraded = false;
#endif

#if AMS_ENABLE_ADBMS_FAULT_INJECTION
    if(data->adbms_fault_injection_mask != 0u)
    {
        data->adbms_diag_fault = true;
        data->adbms_last_diag_status = HAL_ERROR;
    }
#endif

    if((active & ADBMS_LIFECYCLE_BLOCKERS) != 0u)
    {
        next_state = AMS_ADBMS_STATE_FAULTED;
        state_reason = AMS_ADBMS_STATE_REASON_FAULT_ACTIVE;
    }
    else if(!data->acc.smb_ready)
    {
        next_state = AMS_ADBMS_STATE_WAKING;
        state_reason = AMS_ADBMS_STATE_REASON_SCAN_BEGIN;
    }
    else if(data->adbms_c_authority_valid)
    {
#if AMS_VOLTAGE_MODE == AMS_VOLTAGE_MODE_C_ONLY_MVP
        next_state = AMS_ADBMS_STATE_READY_C_ONLY_DEGRADED;
#else
        next_state = (data->voltage_valid && !data->voltage_read_fault) ?
                     AMS_ADBMS_STATE_READY_REDUNDANT :
                     AMS_ADBMS_STATE_MEASURING;
#endif
        state_reason = AMS_ADBMS_STATE_REASON_MEASUREMENT_OK;
    }
    else
    {
        next_state = AMS_ADBMS_STATE_MEASURING;
        state_reason = AMS_ADBMS_STATE_REASON_SCAN_BEGIN;
    }
    taskEXIT_CRITICAL();

    if(log_fault_change)
    {
        ams_fault_log_event(AMS_FAULT_LOG_ADBMS_FAULT_CHANGE,
                            new_bits,
                            active,
                            (((uint32_t)cleared_bits) << 16u) | latched_after);
    }
    if(log_recovery)
    {
        ams_fault_log_event(AMS_FAULT_LOG_ADBMS_FAULT_CHANGE,
                            0u,
                            active,
                            cleared_bits);
    }
    if(log_device_reset)
    {
        ams_fault_log_event(AMS_FAULT_LOG_ADBMS_DEVICE_RESET,
                            reset_mask,
                            updated_reset_total,
                            previous_reset_total);
    }

    ams_adbms_transition_state(data, next_state, state_reason, now);
}

bool adbms_record_balance_write_result(app_data_t *data, int result)
{
    bool was_faulted;
    uint16_t reason_bits = 0u;
    uint32_t fail_count = 0u;

    if(data == NULL)
    {
        return false;
    }

    taskENTER_CRITICAL();
    was_faulted = data->adbms_balance_write_fault;
    if(result == 0)
    {
        data->adbms_balance_write_fault = false;
        data->adbms_diag_fault = adbms_task_diag_fault_from_components(data);
        taskEXIT_CRITICAL();
        return true;
    }

    data->adbms_balance_write_fault = true;
    if(data->adbms_balance_write_fail_count != UINT32_MAX)
    {
        data->adbms_balance_write_fail_count++;
    }
    data->adbms_last_diag_status = HAL_ERROR;
    data->adbms_diag_fault = true;
    reason_bits = adbms_task_diag_reason_bits(data);
    fail_count = data->adbms_balance_write_fail_count;
    taskEXIT_CRITICAL();
    if(!was_faulted)
    {
        ams_fault_log_event(AMS_FAULT_LOG_ADBMS_DIAG_FAIL,
                            reason_bits,
                            (uint32_t)HAL_ERROR,
                            fail_count);
    }
    set_bms(false);
    return false;
}

static void adbms_task_publish_voltage_state(app_data_t *data,
                                             const voltage_fault_state_t *fault,
                                             const accumulator_t *acc)
{
    if((data == NULL) || (fault == NULL) || (acc == NULL))
    {
        return;
    }

    taskENTER_CRITICAL();
    data->voltage_fault_state = *fault;
    data->max_voltage = acc->max_volt;
    data->min_voltage = acc->min_volt;
    data->total_voltage = ((AMS_PHYSICAL_SERIES_CELLS == accumulator_required_cell_count()) &&
                           acc->voltage_full_usable) ? acc->total_volt : 0.0f;
    data->observed_sum_voltage = acc->voltage_full_usable ? acc->observed_sum_volt : 0.0f;
    data->voltage_valid = fault->voltage_valid;
    data->voltage_read_fault = fault->read_fault;
    data->voltage_read_fault_pending = fault->read_fault_pending;
    data->voltage_read_fault_streak = fault->read_fault_streak;
    data->voltage_warning = fault->warning;
    if(data->state == STATE_CHARGE && acc->voltage_full_updated &&
       fault->voltage_valid && fault->max_cell_mv >= CELL_CHARGE_STOP_MV)
        data->charge_complete_latched = true;
    data->charge_voltage_stop = fault->charge_stop || data->charge_complete_latched;
    data->overvoltage_fault = fault->overvoltage_fault;
    data->undervoltage_fault = fault->undervoltage_fault;
    data->voltage_fault_latched = fault->latched;
    data->voltage_fault_reason = fault->reason;
    data->voltage_fault_latched_reason = fault->latched_reason;
    data->voltage_usable_cell_count = fault->usable_cell_count;
    data->voltage_updated_cell_count = fault->updated_cell_count;
    data->voltage_stale_cell_count = fault->stale_cell_count;
    data->voltage_pec_fail_cell_count = fault->pec_fail_cell_count;
    data->voltage_jump_cell_count = acc->voltage_jump_cell_count;
    data->voltage_stuck_cell_count = acc->voltage_stuck_cell_count;
    data->voltage_max_delta_mv = acc->voltage_max_delta_mv;
    data->voltage_max_delta_seg = acc->voltage_max_delta_seg;
    data->voltage_max_delta_cell = acc->voltage_max_delta_cell;
    data->max_voltage_seg = fault->max_cell_segment;
    data->max_voltage_cell = fault->max_cell_index;
    data->min_voltage_seg = fault->min_cell_segment;
    data->min_voltage_cell = fault->min_cell_index;

    /* A missing or interrupted cell-voltage measurement opens the shutdown
     * circuit on the fourth failed scan in a row, 0.4 s after the last good
     * one. The first three only cut torque: voltage validity on CAN and the
     * power limits follow read_fault. Charging has no such allowance. */
    const bool read_lost = fault->read_fault &&
        (!fault->read_fault_pending || (data->state == STATE_CHARGE));
    data->voltage_fault = (read_lost ||
                           fault->overvoltage_fault ||
                           fault->undervoltage_fault ||
                           fault->latched);
    taskEXIT_CRITICAL();

    /* Detection is shutdown-authoritative at the acquisition boundary; do
     * not wait for the periodic supervisor to observe the published state. */
    if(read_lost || fault->overvoltage_fault ||
       fault->undervoltage_fault || fault->latched ||
       (data->state == STATE_CHARGE && data->charge_voltage_stop))
    {
        set_bms(false);
    }
}

static void adbms_task_publish_temperature_state(app_data_t *data,
                                                 const temperature_fault_state_t *fault,
                                                 const accumulator_t *acc)
{
    if((data == NULL) || (fault == NULL) || (acc == NULL))
    {
        return;
    }

    taskENTER_CRITICAL();
    data->temp_fault_state = *fault;
    data->max_temp = acc->max_temp;
    data->avg_temp = acc->avg_temp;
    data->temp_valid = fault->temp_valid;
    data->temp_authority_oldest_tick = acc->temp_stats_tick -
                                       acc->temp_oldest_required_age_ms;
    data->temp_authority_valid = fault->temp_valid && !fault->read_fault &&
        acc->temp_full_usable && acc->usable_temp_count == (NSMBS * NTEMPS) &&
        ams_temperature_age_fresh(acc->temp_oldest_required_age_ms, 0u);
    data->temp_read_fault = fault->read_fault;
    data->temp_warning = fault->warning;
    data->temp_fan_max = fault->fan_max;
    data->temp_charge_stop = fault->charge_stop;
    data->temp_overtemp_pending = fault->pending;
    data->overtemp_fault = fault->overtemp_fault;
    data->severe_overtemp_fault = fault->severe_overtemp_fault;
    data->temp_fault_latched = fault->latched;
    data->temp_fault_reason = fault->reason;
    data->temp_fault_pending_reason = fault->pending_reason;
    data->temp_fault_latched_reason = fault->latched_reason;
    data->temp_fault_pending_ms = fault->pending_ms;
    data->temp_usable_sensor_count = fault->usable_sensor_count;
    data->temp_updated_sensor_count = fault->updated_sensor_count;
    data->temp_stale_sensor_count = fault->stale_sensor_count;
    data->temp_invalid_sensor_count = fault->invalid_sensor_count;
    data->temp_open_sensor_count = fault->open_sensor_count;
    data->temp_short_sensor_count = fault->short_sensor_count;
    data->temp_jump_sensor_count = fault->jump_sensor_count;
    data->temp_rate_rise_sensor_count = fault->rate_rise_sensor_count;
    data->temp_filtered_max = (float)fault->filtered_max_temp_deci_c / 10.0f;
    data->temp_filtered_avg = (float)fault->filtered_avg_temp_deci_c / 10.0f;
    data->temp_max_rate_c_per_s = (float)fault->max_rate_deci_c_per_s / 10.0f;
    data->temp_max_rate_seg = fault->max_rate_segment;
    data->temp_max_rate_sensor = fault->max_rate_sensor;
    data->max_temp_seg = fault->max_temp_segment;
    data->max_temp_sensor = fault->max_temp_sensor;
    data->min_temp_seg = fault->min_temp_segment;
    data->min_temp_sensor = fault->min_temp_sensor;

    data->temp_fault = (fault->read_fault ||
                        fault->overtemp_fault ||
                        fault->latched);
    taskEXIT_CRITICAL();

    /* Temperature availability and >=60 C trips are shutdown-authoritative
     * immediately when the completed scan is evaluated. */
    if(fault->read_fault || fault->overtemp_fault || fault->latched)
    {
        set_bms(false);
    }
}

#if !AMS_HIL_REPLACE_ADBMS
/* A cell chip that restarted has lost its configuration, and one garbled reply
 * during the start-up self-test leaves the chain unusable. Neither heals by
 * itself, so start the chain again. BMS_OK is already low; the supervisor
 * raises it only after good configuration, cell and temperature data. */
static bool after_tick(uint32_t tick, uint32_t reference)
{
    return (uint32_t)(tick - reference - 1u) < 0x7FFFFFFFu;
}

static void adbms_task_restart_chain(app_data_t *data)
{
    static bool down;
    static bool restarted;
    static uint32_t restart_tick;
    static uint32_t down_since;
    static uint32_t last_try;
    accumulator_t *const acc = &data->acc;
    const uint32_t now = osKernelGetTickCount();

    /* A started chain is trusted once every cell and thermistor and both
     * chip checks are newer than the start. */
    if(restarted && data->adbms_last_voltage_scan_ok &&
       after_tick(data->adbms_c_last_valid_tick, restart_tick) &&
       after_tick(acc->temp_stats_tick - acc->temp_oldest_required_age_ms, restart_tick) &&
       (acc->temp_oldest_required_age_ms < ACCUMULATOR_TEMP_STALE_TIMEOUT_MS) &&
       after_tick(data->adbms_config_last_valid_tick, restart_tick) &&
       after_tick(data->adbms_status_last_valid_tick, restart_tick))
    {
        restarted = false;
        data->adbms_chain_restart_needed = false;
    }

    if(data->bms_state || (data->state == STATE_CHARGE) || (data->state == STATE_BALANCE) ||
       (acc->smb_transport_ready && !data->adbms_chain_restart_needed && !data->adbms_config_fault &&
        !data->adbms_status_fault && !data->voltage_read_fault))
    {
        down = false;
        return;
    }
    if(!down)
    {
        down = true;
        down_since = now;
        last_try = now - AMS_ADBMS_RESTART_RETRY_MS;
    }
    if((!data->adbms_chain_restart_needed &&
        ((uint32_t)(now - down_since) < AMS_ADBMS_RESTART_AFTER_MS)) ||
       ((uint32_t)(now - last_try) < AMS_ADBMS_RESTART_RETRY_MS))
    {
        return;
    }

    /* No measurements while it starts: the last ones are not valid any more. */
    taskENTER_CRITICAL();
    data->adbms_chain_restart_needed = true;
    data->adbms_diag_fault = true;
    data->voltage_valid = false;
    data->voltage_read_fault = true;
    data->temp_authority_valid = false;
    if(data->adbms_chain_restart_count != UINT32_MAX)
    {
        data->adbms_chain_restart_count++;
    }
    taskEXIT_CRITICAL();

    restarted = accumulator_restart_smb(acc, adbms_task_cooperative_wait, adbms_task_time_us, data);
    last_try = osKernelGetTickCount();
    restart_tick = last_try;

    taskENTER_CRITICAL();
    data->adbms_mute_asserted = acc->last_balance_mute_ok;
    data->adbms_balance_durable_zero_verified = acc->last_balance_durable_zero_verified;
    data->adbms_balance_inhibit_reason =
        (accumulator_balance_inhibit_reason_t)acc->last_balance_inhibit_reason;
    data->adbms_post_fail_count = acc->smb.post.fail_count;
    if(acc->last_balance_mute_ok && acc->last_balance_durable_zero_verified)
    {
        data->adbms_balance_write_fault = false;
    }
    data->adbms_status_next_due_tick = last_try;
    data->adbms_config_next_due_tick = last_try;
    taskEXIT_CRITICAL();
}
#endif

TaskHandle_t adbms_task_start(app_data_t *data)
{
    if(data == NULL)
    {
        return NULL;
    }

    if(adbms_task_handle == NULL)
    {
        adbms_task_handle = xTaskCreateStatic(adbms_task_fn,
                                              "adbms task",
                                              AMS_STACK_ADBMS_WORDS,
                                              (void *)data,
                                              ADBMS_PRIO,
                                              adbms_task_stack,
                                              &adbms_task_tcb);
    }

    return adbms_task_handle;
}

void adbms_task_fn(void *argument)
{
	app_data_t *data = (app_data_t *) argument;
    if(data == NULL)
    {
        vTaskDelete(NULL);
        return;
    }

	accumulator_t *acc = &data->acc;
	uint32_t entry;

    adbms_task_timing_init();
    adbms6830_bind_runtime_hooks(&acc->smb,
                                 adbms_task_cooperative_wait,
                                 adbms_task_time_us,
                                 data);

#if AMS_SPI_LINK_DIAGNOSTIC_ONLY
    /* The CLI owns all post-startup SPI traffic in this diagnostic image.
     * Leave the measurement heartbeat stale and BMS_OK low intentionally.
     * This LV-only build has no balancing authority. Its CLI conversion
     * waits must finish even when fail-low supervision has queued a mute
     * request that the parked measurement task cannot consume. The request
     * remains visible; this build must never operate a powered pack. */
    for(;;)
    {
        set_bms(0);
        osDelay(1000u);
    }
#endif

	for(;;)
	{
	    entry = osKernelGetTickCount();
        data->adbms_diag_scan_start = entry;
        uint32_t scan_start_us = adbms_task_time_us(data);
        uint32_t phase_start_us = scan_start_us;
        uint32_t phase_elapsed_us[8] = {0u};
        uint64_t yield_start_us = adbms_task_cooperative_yield_total_us;
	    uint16_t balance_mask_at_acquisition[NSMBS] = {0u};
	    uint16_t balance_shadow_plan[NSMBS] = {0u};
	    bool balance_was_active = false;
	    bool balance_recovery_verified = true;
	    uint32_t balance_off_ms = 0u;
	    uint32_t balance_clear_tick = 0u;
	    bool balance_clear_timed = false;
	    ams_current_window_t current_window = {0};
	    uint32_t voltage_complete_tick;
	    uint32_t balance_apply_tick = 0u;
	    /* Own the complete accumulator-image epoch, including the initial
	     * balance-shadow capture. Individual physical accumulator/driver
	     * helpers lock recursively. In CAN-fed HIL builds, the same lock
	     * excludes injected cell/temperature writes until the immutable
	     * snapshot has been published. */
	    adbms_spi_lock();
        adbms6830_session_begin_scan(&acc->smb);
	    adbms_phase_end(data, 0u, &phase_start_us, phase_elapsed_us);
#if !AMS_HIL_REPLACE_ADBMS
	    adbms_task_restart_chain(data);
#endif
	    adbms_task_run_periodic_diagnostics(data, false);
        adbms_phase_end(data, 1u, &phase_start_us, phase_elapsed_us);
	    for(uint8_t seg = 0u; seg < NSMBS; seg++)
	    {
	        balance_mask_at_acquisition[seg] =
	            accumulator_balance_shadow_mask(acc, seg);
	        balance_was_active = balance_was_active ||
	                             (balance_mask_at_acquisition[seg] != 0u);
	    }
#if !AMS_HIL_REPLACE_ADBMS
	    bool balance_recovery_required = balance_was_active;
        if(balance_was_active)
        {
            taskENTER_CRITICAL();
            data->adbms_urgent_mute_requested = true;
            data->adbms_urgent_mute_edge = true;
            data->adbms_urgent_mute_generation++;
            taskEXIT_CRITICAL();
        }
#endif

#if !AMS_HIL_REPLACE_ADBMS
        /* A fail-low supervisor decision never blocks in the high-priority
         * task.  Service its queued ASIC-native balance kill here while the
         * ADBMS task owns the recursive transport lock. */
        (void)adbms_task_service_urgent_mute_at(
            data, ACCUMULATOR_BALANCE_INHIBIT_SHUTDOWN, true);
#endif
	    data->adbms_scan_active = true;
        /* Do not oscillate READY/FAULTED -> MEASURING -> READY/FAULTED on
         * every periodic scan. Lifecycle events describe meaningful external
         * state changes, not the normal 10 Hz sampling phase. */
        ams_adbms_state_t lifecycle_at_entry = data->adbms_lifecycle_state;
        if((lifecycle_at_entry == AMS_ADBMS_STATE_OFFLINE) ||
           (lifecycle_at_entry == AMS_ADBMS_STATE_WAKING) ||
           (lifecycle_at_entry == AMS_ADBMS_STATE_IDENTIFIED) ||
           (lifecycle_at_entry == AMS_ADBMS_STATE_CONFIGURING) ||
           (lifecycle_at_entry == AMS_ADBMS_STATE_RECOVERING))
        {
            ams_adbms_transition_state(
                data,
                acc->smb_ready ? AMS_ADBMS_STATE_MEASURING :
                                 AMS_ADBMS_STATE_WAKING,
                AMS_ADBMS_STATE_REASON_SCAN_BEGIN,
                entry);
        }
	    /* Telemetry only: periodic diagnostic deadlines use kernel time. */
	    data->adbms_scan_count++;

        bool voltage_was_latched = data->voltage_fault_latched;
        voltage_fault_reason_t voltage_prev_latched_reason = data->voltage_fault_latched_reason;
        bool temp_was_latched = data->temp_fault_latched;
        temperature_fault_reason_t temp_prev_latched_reason = data->temp_fault_latched_reason;
#if !AMS_HIL_REPLACE_ADBMS
        bool adbms_diag_was_faulted = data->adbms_diag_fault;
#endif

	    /* Turn off balancing before reading so cell voltages recover from load.
	     * Do not impose this delay on every non-balancing scan: at 10 Hz the
	     * old unconditional 100 ms wait consumed the complete task period before
	     * conversion, temperature, diagnostics, and SPI work even started. */
#if !AMS_HIL_REPLACE_ADBMS
	    if(balance_recovery_required)
	    {
	        /* The scan-boundary edge service already performed the physical
             * clear. Preserve its off/settle epoch without a duplicate write. */
	        balance_recovery_verified = acc->last_balance_mute_ok &&
                                        acc->last_balance_durable_zero_verified;
        /* accumulator_clear_balance() completed the MUTE -> durable zero
         * transaction. Copy that verified hardware state immediately. A
         * successful clear also clears adbms_balance_write_fault, so waiting
         * for the later balance scheduler branch can otherwise leave this
         * application-level qualification bit stale-low indefinitely. */
        data->adbms_mute_asserted = acc->last_balance_mute_ok;
        data->adbms_balance_durable_zero_verified =
            acc->last_balance_durable_zero_verified;
        data->adbms_balance_inhibit_reason =
            (accumulator_balance_inhibit_reason_t)acc->last_balance_inhibit_reason;
	        if(!balance_recovery_verified)
	        {
            adbms_diag_was_faulted = true;
	        }
	        else
	        {
	            balance_clear_tick = osKernelGetTickCount();
	            balance_clear_timed = true;
	            if(data->adbms_balance_active)
	            {
	                data->adbms_last_balance_on_ms =
	                    (uint32_t)(balance_clear_tick -
	                               data->adbms_balance_apply_tick);
	            }
	        }
	        if(data->adbms_balance_recovery_count != UINT32_MAX)
	        {
	            data->adbms_balance_recovery_count++;
	        }
            /* Only a successful physical clear establishes an off/recovery
             * epoch. A failed clear remains faulted; waiting here cannot
             * repair it and otherwise occupies the bus for the full period. */
            if(balance_recovery_verified)
            {
                osDelay(AMS_ADBMS_BALANCE_RECOVERY_MS);
            }
	    }
#endif

        adbms_phase_end(data, 2u, &phase_start_us, phase_elapsed_us);
#if AMS_HIL_REPLACE_ADBMS
        accumulator_hil_refresh_update_masks(acc,
                                             osKernelGetTickCount(),
                                             AMS_HIL_ADBMS_IMAGE_TIMEOUT_MS);
        data->adbms_voltage_scan_attempted = true;
        data->adbms_last_voltage_scan_ok = acc->voltage_full_updated;
#else
#if AMS_APM_STANDALONE_EVAL_BENCH
        /* This release is a dedicated one-device ADBMS2950B bench image.  Do
         * not create a synthetic SMB scan failure every cycle; periodically
         * sample the APM directly while keeping all cell-voltage authority
         * invalid and BMS_OK inhibited by the bench profile. */
        taskENTER_CRITICAL();
        data->adbms_voltage_scan_attempted = false;
        data->adbms_last_voltage_scan_ok = false;
        taskEXIT_CRITICAL();
        (void)accumulator_read_apm(acc, osKernelGetTickCount());
#else
        bool voltage_scan_attempted = acc->smb_transport_ready &&
                                      accumulator_final_ring_topology_valid(acc);
#if AMS_ENABLE_AUTO_TEMP_MUX_SCAN
        /* Select/ACK muxes before C conversion; its independent conversion
         * window covers the physical settling interval without extra wakes. */
        (void)accumulator_prepare_temp(acc);
#endif
        int voltage_scan_result = accumulator_read_volt(acc);
        taskENTER_CRITICAL();
        data->adbms_voltage_scan_attempted = voltage_scan_attempted;
        data->adbms_last_voltage_scan_ok =
            voltage_scan_attempted && (voltage_scan_result == 0);
        if(voltage_scan_attempted && (voltage_scan_result != 0) &&
           (data->adbms_comm_failure_count != UINT32_MAX))
        {
            data->adbms_comm_failure_count++;
        }
        taskEXIT_CRITICAL();
        if(data->adbms_urgent_mute_requested)
        {
            (void)adbms_task_service_urgent_mute(
                data, ACCUMULATOR_BALANCE_INHIBIT_SHUTDOWN);
        }
		if(voltage_scan_result == 0)
		{
			/* The compatible ADCV command also starts the ADBMS2950 conversion.
			 * Read the one-device String-B APM subset only after the successful
			 * SMB transaction has proven the complete ring was awake.  This makes
			 * the three shared SNAP/UNSNAP counter increments deterministic.
			 * Results remain diagnostic only and never enter BMS_OK. */
			(void)accumulator_read_apm(acc, osKernelGetTickCount());
		}
#endif
#endif
        accumulator_update_voltage_stats_at(acc, osKernelGetTickCount());
        adbms_phase_end(data, 3u, &phase_start_us, phase_elapsed_us);
	    /* Close the logical voltage/current epoch on the same serialized
	     * timeline as current sample completion. Never save a boundary before
	     * this lock: a higher-priority current update could overtake it. Cell
	     * acquisition timestamps/ages remain owned by the ADBMS driver. */
	    ams_current_window_lock();
	    voltage_complete_tick = osKernelGetTickCount();
	    if(balance_clear_timed)
	    {
	        balance_off_ms =
	            (uint32_t)(voltage_complete_tick - balance_clear_tick);
	    }
	    data->adbms_last_balance_off_ms = balance_off_ms;
	    (void)ams_current_window_rotate(&data->current_window,
	                                    voltage_complete_tick,
	                                    &current_window);
	    ams_current_window_unlock();

        voltage_fault_state_t next_voltage_fault = data->voltage_fault_state;
        voltage_fault_update_at(&next_voltage_fault, acc, voltage_complete_tick,
                                adbms_task_uv_load_present(data));
        adbms_task_publish_voltage_state(data, &next_voltage_fault, acc);

        taskENTER_CRITICAL();
        if(data->adbms_last_voltage_scan_ok && acc->voltage_full_updated)
        {
            data->adbms_c_last_valid_tick = voltage_complete_tick;
        }
        if(adbms_task_all_s_samples_valid(&acc->smb))
        {
            data->adbms_s_last_valid_tick = voltage_complete_tick;
        }
        taskEXIT_CRITICAL();

        if(data->voltage_fault_latched &&
           (!voltage_was_latched ||
            (voltage_prev_latched_reason != data->voltage_fault_latched_reason)))
        {
            ams_fault_log_event(AMS_FAULT_LOG_VOLTAGE_LATCH,
                                (uint16_t)data->voltage_fault_latched_reason,
                                (((uint32_t)data->acc.max_voltage_mv) << 16) |
                                    (uint32_t)data->acc.min_voltage_mv,
                                adbms_task_pack_cell_extremes(data));
        }

        if(data->voltage_fault)
        {
            set_bms(0);
        }
        ams_heartbeat_kick(data, AMS_HEARTBEAT_ADBMS, osKernelGetTickCount());

        /* Parallel-connection degradation is advisory only. It looks for a
         * repeated outlier in apparent group resistance across short current
         * steps; it cannot identify an individual fusible wire bond. */
        ams_parallel_connection_observer_step(
            &data->parallel_connection_observer,
            acc,
            data->current,
            data->current_valid,
            balance_was_active || data->adbms_balance_active,
            voltage_complete_tick);

        /* Main 80 A fuse/HV-path plausibility requires future AIR auxiliary
         * feedback and independent load-side voltage. Current hardware leaves
         * these inputs invalid, so this remains explicitly unavailable and
         * cannot assert fuse_fault. */
        {
            ams_air_monitor_t air_snapshot;
            ams_air_monitor_inputs_t air_inputs_snapshot;
            taskENTER_CRITICAL();
            air_snapshot = data->air_monitor;
            air_inputs_snapshot = data->air_monitor_inputs;
            taskEXIT_CRITICAL();
            ams_main_fuse_monitor_step(&data->main_fuse_monitor,
                                       &air_snapshot,
                                       &air_inputs_snapshot,
                                       data->current,
                                       data->current_valid,
                                       voltage_complete_tick);
#if AMS_MAIN_FUSE_PLAUSIBILITY_VALIDATED
            if(data->main_fuse_monitor.authority_valid &&
               data->main_fuse_monitor.confirmed_open)
            {
                data->fuse_fault = true;
            }
#endif
        }

#if !AMS_HIL_REPLACE_ADBMS
        if(data->adbms_urgent_mute_requested)
        {
            (void)adbms_task_service_urgent_mute(
                data, ACCUMULATOR_BALANCE_INHIBIT_VOLTAGE);
        }
#endif
        adbms_phase_end(data, 4u, &phase_start_us, phase_elapsed_us);
#if AMS_HIL_REPLACE_ADBMS
        accumulator_hil_refresh_update_masks(acc,
                                             osKernelGetTickCount(),
                                             AMS_HIL_ADBMS_IMAGE_TIMEOUT_MS);
#elif AMS_ENABLE_AUTO_TEMP_MUX_SCAN
        (void)accumulator_read_temp(acc);
#else
        /* Explicit-only profiles do not publish stale mux samples as fresh. */
        for(uint8_t ic = 0u; ic < ADBMS6830_MAX_TRACKED_ICS; ic++)
        {
            acc->smb.last_temp_updated_mask[ic] = 0u;
        }
#endif
        accumulator_update_temp_stats_at(acc, osKernelGetTickCount());
        ams_stuck_thermistor_step(&data->stuck_thermistor, acc);
        temperature_fault_state_t next_temp_fault = data->temp_fault_state;
        temperature_fault_update_with_period(&next_temp_fault,
                                             acc,
                                             AMS_ADBMS_TASK_PERIOD_MS);
        adbms_task_publish_temperature_state(data, &next_temp_fault, acc);

        if(acc->updated_temp_count != 0u)
        {
            taskENTER_CRITICAL();
            data->adbms_temp_last_valid_tick = osKernelGetTickCount();
            taskEXIT_CRITICAL();
        }

        if(data->temp_fault_latched &&
           (!temp_was_latched ||
            (temp_prev_latched_reason != data->temp_fault_latched_reason)))
        {
            ams_fault_log_event(AMS_FAULT_LOG_TEMP_LATCH,
                                (uint16_t)data->temp_fault_latched_reason,
                                (((uint32_t)(uint16_t)data->acc.max_temp_deci_c) << 16) |
                                    (uint32_t)(uint16_t)data->acc.min_temp_deci_c,
                                adbms_task_pack_temp_extremes(data));
        }

	    if(data->temp_fault)
	    {
	        set_bms(0);
	    }
	    ams_heartbeat_kick(data, AMS_HEARTBEAT_TEMP, osKernelGetTickCount());
        adbms_phase_end(data, 5u, &phase_start_us, phase_elapsed_us);

#if AMS_HIL_REPLACE_ADBMS
	    taskENTER_CRITICAL();
	    data->adbms_config_fault = false;
	    data->adbms_status_fault = false;
	    data->adbms_open_wire_fault = false;
	    data->adbms_open_wire_restore_fault = false;
	    memset(data->adbms_sense_path_open_mask, 0,
	           sizeof(data->adbms_sense_path_open_mask));
	    data->adbms_balance_write_fault = false;
        /* In ADBMS-image HIL mode, CAN is the measurement transport. Do not
         * clear a CAN bus-off/recovery-pending condition inside the ADBMS task
         * just because the last injected image has not aged out yet. */
	    data->adbms_diag_fault = (data->can_busoff_fault || data->can_recover_pending);
	    data->adbms_last_diag_status = data->adbms_diag_fault ? HAL_ERROR : HAL_OK;
	    taskEXIT_CRITICAL();
#else
	    adbms_task_run_periodic_diagnostics(data, true);
        if(data->adbms_diag_fault && !adbms_diag_was_faulted)
        {
            ams_fault_log_event(AMS_FAULT_LOG_ADBMS_DIAG_FAIL,
                                adbms_task_diag_reason_bits(data),
                                (uint32_t)data->adbms_last_diag_status,
                                data->adbms_scan_count);
        }
#endif

        adbms_phase_end(data, 6u, &phase_start_us, phase_elapsed_us);
        adbms_task_update_fault_classification(data);

	    (void)accumulator_plan_balance(acc, balance_shadow_plan);
	    taskENTER_CRITICAL();
	    memcpy(data->adbms_balance_shadow_plan,
	           balance_shadow_plan,
	           sizeof(data->adbms_balance_shadow_plan));
	    data->adbms_balance_shadow_plan_tick = osKernelGetTickCount();
	    taskEXIT_CRITICAL();

	    /* The active measurement transport does not change the fail-closed
	     * action.  In physical-SPI builds this covers ADBMS diagnostics; in
	     * CAN-fed HIL builds it covers a bus-off/recovery-pending condition.
	     * Keep this outside the compile-time split so neither profile can retain
	     * a previously asserted BMS_OK while its transport is unhealthy. */
	    if(data->adbms_diag_fault)
	    {
	        set_bms(0);
	    }

	    /* Do not assert BMS_OK from a measurement task.  The error/safety
	     * supervisor owns the complete readiness decision and is the only task
	     * permitted to drive the output high. */

#if !AMS_HIL_REPLACE_ADBMS
        if(data->adbms_urgent_mute_requested)
        {
            accumulator_balance_inhibit_reason_t reason =
                data->temp_fault ? ACCUMULATOR_BALANCE_INHIBIT_TEMP :
                (data->adbms_diag_fault ? ACCUMULATOR_BALANCE_INHIBIT_ADBMS_HEALTH :
                                          ACCUMULATOR_BALANCE_INHIBIT_SHUTDOWN);
            (void)adbms_task_service_urgent_mute(data, reason);
        }
#endif

        /* Voltage charge-stop can still balance; hard faults/temp stop cannot. */
#if !AMS_HIL_REPLACE_ADBMS
	        bool balance_applied_active = false;
	        if(AMS_PROFILE_BALANCE_RUNTIME_AUTHORITY_ALLOWED &&
               (data->state == STATE_CHARGE) &&
	           !data->balance_inhibit &&
	           data->voltage_valid &&
	           !data->voltage_read_fault &&
	           !data->voltage_fault &&
           data->temp_valid &&
           !data->temp_charge_stop &&
           !data->temp_fault &&
           !data->hard_fault &&
           !data->current_fault &&
           data->current_valid &&
           data->bms_state)
        {
            bool balance_write_ok = adbms_record_balance_write_result(
                data, accumulator_set_balance(acc));
            bool balance_shadow_active = accumulator_balance_shadow_active(acc);
            balance_applied_active = balance_write_ok &&
                                     acc->last_balance_unmute_ok &&
                                     balance_shadow_active;
            if(balance_applied_active)
            {
                data->adbms_mute_asserted = false;
                data->adbms_balance_durable_zero_verified = false;
                data->adbms_balance_inhibit_reason =
                    ACCUMULATOR_BALANCE_INHIBIT_NONE;
            }
            else
            {
                /* A valid zero-cell balance plan remains MUTE + durable zero.
                 * Synchronize the verified state instead of treating every
                 * successful accumulator_set_balance() call as an UNMUTE. */
                data->adbms_mute_asserted = acc->last_balance_mute_ok;
                data->adbms_balance_durable_zero_verified =
                    acc->last_balance_durable_zero_verified;
                data->adbms_balance_inhibit_reason =
                    (accumulator_balance_inhibit_reason_t)
                        acc->last_balance_inhibit_reason;
            }
        }
        else if(data->adbms_balance_active ||
                accumulator_balance_shadow_active(acc))
        {
	        (void)adbms_record_balance_write_result(data,
                                                   accumulator_clear_balance(acc));
            data->adbms_mute_asserted = acc->last_balance_mute_ok;
            data->adbms_balance_durable_zero_verified =
                acc->last_balance_durable_zero_verified;
            data->adbms_balance_inhibit_reason =
                (accumulator_balance_inhibit_reason_t)acc->last_balance_inhibit_reason;
	    }
	        data->adbms_balance_active = balance_applied_active;
	        if(balance_applied_active)
	        {
	            balance_apply_tick = osKernelGetTickCount();
	            data->adbms_balance_apply_tick = balance_apply_tick;
	        }
#else
	        const bool balance_applied_active = false;
	        data->adbms_balance_active = false;
#endif

	        uint32_t measurement_flags = 0u;
	        if(data->voltage_valid && !data->voltage_read_fault)
	        {
	            measurement_flags |= AMS_MEAS_VALID_VOLTAGE;
	        }
	        if(data->temp_valid && !data->temp_read_fault)
	        {
	            measurement_flags |= AMS_MEAS_VALID_TEMPERATURE;
	        }
	        if(current_window.valid)
	        {
	            measurement_flags |= AMS_MEAS_VALID_CURRENT;
	        }
	        if(balance_recovery_verified)
	        {
	            measurement_flags |= AMS_MEAS_BALANCE_RECOVERED;
	        }
	        if(balance_was_active)
	        {
	            measurement_flags |= AMS_MEAS_BALANCE_WAS_ACTIVE;
	        }

	        uint32_t publication_tick = osKernelGetTickCount();
	        ams_measurement_snapshot_t *measurement =
	            ams_measurement_store_begin_write(&data->measurement_store);
	        ams_measurement_snapshot_prepare(measurement,
	                                         acc,
	                                         &current_window,
	                                         entry,
	                                         voltage_complete_tick,
	                                         publication_tick,
	                                         balance_mask_at_acquisition,
	                                         balance_off_ms,
	                                         measurement_flags);
	        (void)ams_measurement_store_publish(&data->measurement_store,
	                                            measurement);
#if !(defined(AMS_HOST_TEST) && AMS_HOST_TEST)
	        /* Lower priority: it runs once this task blocks. */
	        if(data->estimator_task != NULL)
	        {
	            (void)xTaskNotifyGive(data->estimator_task);
	        }
#endif

	        data->adbms_scan_active = false;
        adbms6830_session_end_scan(&acc->smb);
	        adbms_spi_unlock();
            adbms_phase_end(data, 7u, &phase_start_us, phase_elapsed_us);
            /* Publish one completed scan's phase vector atomically. Do not
             * mix an in-progress scan with the preceding scan in CLI output. */
            taskENTER_CRITICAL();
            for(unsigned phase = 0u; phase < 8u; phase++)
            {
                data->adbms_phase_last_us[phase] = phase_elapsed_us[phase];
                if(phase_elapsed_us[phase] > data->adbms_phase_max_us[phase])
                    data->adbms_phase_max_us[phase] = phase_elapsed_us[phase];
            }
            taskEXIT_CRITICAL();
	        uint32_t scan_end = osKernelGetTickCount();
        uint32_t scan_end_us = adbms_task_time_us(data);
        uint64_t yielded_us64 =
            adbms_task_cooperative_yield_total_us - yield_start_us;
        uint32_t yielded_us = (yielded_us64 > UINT32_MAX) ?
                              UINT32_MAX : (uint32_t)yielded_us64;
        uint32_t wall_us = (uint32_t)(scan_end_us - scan_start_us);
        uint32_t cpu_us = (wall_us > yielded_us) ?
                          (wall_us - yielded_us) : 0u;
        data->adbms_last_scan_yield_us = yielded_us;
        data->adbms_last_scan_cpu_us = cpu_us;
        if(yielded_us > data->adbms_max_scan_yield_us)
        {
            data->adbms_max_scan_yield_us = yielded_us;
        }
        if(cpu_us > data->adbms_max_scan_cpu_us)
        {
            data->adbms_max_scan_cpu_us = cpu_us;
        }

	        uint32_t deadline = entry + AMS_ADBMS_TASK_PERIOD_MS;
	        if(balance_applied_active)
	        {
	            /* Base the minimum on-time on the verified write/readback time,
	             * not the scan entry. This prevents an overrun from setting PWM
	             * and immediately clearing it in the next iteration. */
	            uint32_t balance_deadline =
	                balance_apply_tick + AMS_ADBMS_BALANCE_MIN_ON_MS;
	            if((int32_t)(balance_deadline - deadline) > 0)
	            {
	                deadline = balance_deadline;
	            }
	        }

	        uint32_t duration_ms = (uint32_t)(scan_end - entry);
	        data->adbms_last_scan_duration_ms = duration_ms;
	        if(duration_ms > data->adbms_max_scan_duration_ms)
	        {
	            data->adbms_max_scan_duration_ms = duration_ms;
	        }
	        if((int32_t)(scan_end - deadline) > 0)
	        {
	            if(data->adbms_scan_deadline_miss_count != UINT32_MAX)
	            {
	                data->adbms_scan_deadline_miss_count++;
	            }
	        }
            /* A past absolute deadline does not block in CMSIS-RTOS. Without
             * a future wake tick, an overrunning ADBMS task reacquires SPI
             * before lower-priority CLI waiters can run. Skip the missed slot
             * and block after unlock, retaining the nominal schedule otherwise. */
            uint32_t schedule_now = osKernelGetTickCount();
            if((int32_t)(deadline - schedule_now) <= 0)
            {
                data->adbms_last_schedule_interval_ms =
                    (uint32_t)(schedule_now - entry) + 1u;
                /* A relative delay avoids racing the tick interrupt between
                 * reading now and submitting a one-tick absolute deadline. */
                osDelay(1u);
            }
            else
            {
                data->adbms_last_schedule_interval_ms = (uint32_t)(deadline - entry);
                ams_task_delay_until(deadline);
            }
	}
}
