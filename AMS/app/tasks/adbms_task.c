#include "config/ams_task_schedule.h"
#include "drivers/task_wait.h"
/*
 * adbms_task.h
 *
 *  Created on: June 3, 2025
 *      Author: Mahad Faisal* (current implementation, 2026)
 *      First version by: Cole Bardin
 */

#include "app/diagnostics/ams_reg_table.h"
#include "app/tasks/adbms_task.h"
#include "app/tasks/adbms_task_internal.h"
#include <math.h>
#include <string.h>

/* Under-voltage load context: IR-drop sag only excuses a brief dip below the
 * data-sheet minimum while real discharge current flows. Charging, regen and
 * invalid, faulted or stale current count as no load, which selects the fast confirmation. */
bool adbms_task_uv_load_present(const app_data_t *data)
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

bool adbms_tick_due(uint32_t now, uint32_t due)
{
    /* Portable half-range modular ordering for the 32-bit RTOS tick. */
    return ((uint32_t)(now - due) < 0x80000000u);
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

uint16_t adbms_task_expected_ic_mask(const adbms6830_driver_t *smb)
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

void adbms_task_publish_voltage_state(app_data_t *data,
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
        (!fault->read_fault_pending || (data->state == STATE_CHARGE)) &&
        !ams_reading_loss_tolerated(data, osKernelGetTickCount());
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

    const bool read_lost = fault->read_fault && !fault->read_fault_pending &&
        !ams_reading_loss_tolerated(data, osKernelGetTickCount());
    data->temp_fault = (read_lost ||
                        fault->overtemp_fault ||
                        fault->latched);
    taskEXIT_CRITICAL();

    /* Temperature availability and >=60 C trips are shutdown-authoritative
     * immediately when the completed scan is evaluated. */
    if(read_lost || fault->overtemp_fault || fault->latched)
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

    /* Require fresh measurements and both chip checks after restart. */
    if(restarted && data->adbms_last_voltage_scan_ok && data->temp_authority_valid &&
       after_tick(data->adbms_c_last_valid_tick, restart_tick) &&
       after_tick(acc->temp_stats_tick - acc->temp_oldest_required_age_ms, restart_tick) &&
       (acc->temp_oldest_required_age_ms < ACCUMULATOR_TEMP_STALE_TIMEOUT_MS) &&
       after_tick(data->adbms_config_last_valid_tick, restart_tick) &&
       after_tick(data->adbms_status_last_valid_tick, restart_tick))
    {
        restarted = false;
        data->adbms_chain_restart_needed = false;
        adbms_task_chain_restarted(data);
    }

    /* Also while BMS_OK is held through a chain that lost its settings. */
    if((data->bms_state && !(AMS_TEST_RELAXED && data->adbms_chain_restart_needed)) ||
       (data->state == STATE_CHARGE) || (data->state == STATE_BALANCE) ||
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

	TickType_t counted = xTaskGetTickCount();
	for(;;)
	{
	    task_wait_count(&counted, pdMS_TO_TICKS(AMS_ADBMS_TASK_PERIOD_MS));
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
#if !AMS_HIL_REPLACE_ADBMS
	    adbms_task_check_chip_reset(data);
	    (void)adbms_task_chip_recovery_step(data);
#endif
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
        adbms_task_check_chip_reset(data);
        if(adbms_task_chip_recovery_step(data))
        {
            /* Found by this very reading: read again with the settings back. */
#if AMS_ENABLE_AUTO_TEMP_MUX_SCAN
            (void)accumulator_prepare_temp(acc);
#endif
            voltage_scan_result = accumulator_read_volt(acc);
            adbms_task_check_chip_reset(data);
        }
        const bool chip_waits = data->chip_recovery.active && !data->chip_recovery.settings_ok;
        taskENTER_CRITICAL();
        data->adbms_voltage_scan_attempted = voltage_scan_attempted;
        data->adbms_last_voltage_scan_ok =
            voltage_scan_attempted && (voltage_scan_result == 0) && !chip_waits &&
            (acc->smb.health.suspect_reset_mask == 0u);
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

        static voltage_fault_state_t next_voltage_fault; /* large, this task only */
        next_voltage_fault = data->voltage_fault_state;
#if AMS_TEST_RELAXED
        next_voltage_fault.ov_log_only = (data->state == STATE_DISCARGE) &&
            current_window.valid && (current_window.average_A > -CELL_OV_CHARGE_CURRENT_A);
#endif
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
        adbms_task_check_chip_reset(data);
#else
        /* Explicit-only profiles do not publish stale mux samples as fresh. */
        for(uint8_t ic = 0u; ic < ADBMS6830_MAX_TRACKED_ICS; ic++)
        {
            acc->smb.last_temp_updated_mask[ic] = 0u;
        }
#endif
        accumulator_update_temp_stats_at(acc, osKernelGetTickCount());
        ams_stuck_thermistor_step(&data->stuck_thermistor, acc);
#if !AMS_HIL_REPLACE_ADBMS && AMS_ENABLE_AUTO_TEMP_MUX_SCAN
        /* One step reads 3 of a chip's 24 sensors. Take as many steps as this
         * scan has time for, so the next voltage reading stays on time. */
        while(adbms_task_chip_recovery_pending(data) && data->chip_recovery.settings_ok &&
              ((uint32_t)(osKernelGetTickCount() - entry) <
               (AMS_ADBMS_TASK_PERIOD_MS - AMS_CHIP_RECOVERY_TEMP_STEP_MS)))
        {
            (void)accumulator_prepare_temp(acc);
            (void)accumulator_read_temp(acc);
            adbms_task_check_chip_reset(data);
            accumulator_update_temp_stats_at(acc, osKernelGetTickCount());
            ams_stuck_thermistor_step(&data->stuck_thermistor, acc);
        }
#endif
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
	    if(!data->chip_recovery.active)
	    {
	        adbms_task_run_periodic_diagnostics(data, true);
	        adbms_task_check_chip_reset(data);
	    }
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
	    if(data->adbms_diag_fault && !ams_adbms_fault_tolerated(data, osKernelGetTickCount()))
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
#if AMS_VEHICLE_60S
            ams_reg_check_poll(data, osKernelGetTickCount());
#endif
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
