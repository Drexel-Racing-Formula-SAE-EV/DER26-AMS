#include "app/update/can_dfu_app.h"
#include "drivers/task_wait.h"
/**
 * @file error_task.c
 * @author Mahad Faisal* (current implementation, 2026)
 * @note First version by Ian Kennedy (ibk24@drexel.edu)
 * @brief
 * @version 0.1
 * @date 2026-06-08
 *
 * @copyright Copyright (c) 2026
 *
 */

#include "main.h"
#include "app/tasks/error_task.h"
#include "logic/faults/ams_safety.h"
#include "app/diagnostics/ams_rtos_diag.h"
#include "app/diagnostics/ams_flight_recorder.h"

#include <limits.h>
#include <math.h>
#include <string.h>

/**
 * @brief Actual ERROR task function
 *
 * @param arg App_data struct pointer converted to void pointer
 */
void error_task_fn(void *arg);

static StaticTask_t error_task_tcb;
static StackType_t error_task_stack[AMS_STACK_ERROR_WORDS];
static TaskHandle_t error_task_handle = NULL;
#if AMS_ENABLE_FLIGHT_RECORDER
/* Only the ERROR task invokes flight capture on target. The five-SMB
 * snapshot is larger than the old 256-word task stack by itself. Keep its
 * scratch storage static; the published measurement is still copied via
 * the measurement store's coherent snapshot API. */
static ams_measurement_snapshot_t error_task_flight_snapshot_scratch;
#endif

static bool error_task_air_publication_fresh(const app_data_t *data,
                                             uint32_t now)
{
#if AMS_ENABLE_AIR_AUX_FEEDBACK
    return (data != NULL) &&
           (AMS_AIR_MONITOR_PUBLICATION_TIMEOUT_MS > 0u) &&
           ((uint32_t)(now - data->air_monitor.last_update_tick) <=
            AMS_AIR_MONITOR_PUBLICATION_TIMEOUT_MS);
#else
    (void)data;
    (void)now;
    return true;
#endif
}

static bool error_task_air_feedback_ready(const app_data_t *data,
                                          uint32_t now)
{
#if AMS_ENABLE_AIR_AUX_FEEDBACK
    return error_task_air_publication_fresh(data, now) &&
           ams_air_monitor_ready(&data->air_monitor);
#else
    (void)data;
    (void)now;
    return true;
#endif
}

static bool error_task_air_feedback_fault(const app_data_t *data,
                                          uint32_t now)
{
#if AMS_ENABLE_AIR_AUX_FEEDBACK
    return !error_task_air_publication_fresh(data, now) ||
           data->air_monitor.fault ||
           data->air_monitor.fault_latched ||
           (data->air_monitor.active_fault_mask != 0u) ||
           (data->air_monitor.latched_fault_mask != 0u);
#else
    (void)data;
    (void)now;
    return false;
#endif
}

static void error_task_latch_can_policy(app_data_t *data,
                                        ams_can_policy_latch_reason_t reason)
{
    if(data == NULL)
    {
        return;
    }

    data->can_authority_ready = false;
    if(!data->can_busoff_hard_fault_latched)
    {
        data->can_busoff_hard_fault_latched = true;
        data->can_busoff_policy_latch_reason = reason;
    }
    set_bms(false);
}


#if !AMS_TEST_RELAXED
static bool error_task_can_recovered_before_discharge_deadline(
    const app_data_t *data)
{
    const canbus_device_t *canbus;
    const ams_can_tx_scheduler_t *sched;
    uint32_t generation;
    uint32_t completion_tick;
    uint32_t baseline;
    bool transport_settled;

    if(data == NULL)
    {
        return false;
    }

    canbus = &data->board.canbus;
    sched = &canbus->tx_scheduler;

    /* A mailbox completion is eligible only after task-context recovery has
     * fully settled the old controller epoch and moved the authority baseline
     * past every pre-bus-off completion. Without this gate, a delayed callback
     * from the old epoch could be mistaken for a pre-deadline post-recovery delivery
     * when the lower-priority CAN task itself is delayed beyond the deadline.
     *
     * Snapshot flags and scheduler markers under one interrupt mask so a new
     * CAN error callback cannot race this safety decision. The lower-priority
     * CAN task cannot preempt the error supervisor. */
    taskENTER_CRITICAL();
    transport_settled = canbus->started && canbus->notification_active &&
                        !data->canbus_fault &&
                        !data->can_busoff_fault &&
                        !data->can_recover_pending &&
                        (canbus->busoff_event_sequence ==
                         canbus->busoff_event_consumed_sequence) &&
                        canbus->tx_phase == CANBUS_TX_RUNNING &&
                        !canbus->tx_latched_inhibit &&
                        !data->can_busoff_hard_fault_latched;
    baseline = data->can_authority_complete_generation_baseline;
    generation = sched->protected_required_last_complete_generation;
    completion_tick = sched->protected_required_last_complete_tick;
    taskEXIT_CRITICAL();

    if(!transport_settled)
    {
        return false;
    }

    return (generation != 0u) &&
           (generation != baseline) &&
           ((uint32_t)(completion_tick -
                       data->can_busoff_recovery_start_tick) <
            AMS_CAN_DISCHARGE_BUSOFF_HARD_FAULT_MS);
}

#endif

static void error_task_update_can_policy(app_data_t *data, uint32_t now)
{
    if(data == NULL)
    {
        return;
    }

    /* A repeated-bus-off TX inhibit is always a hard, service-resettable
     * communication fault regardless of the current operating state. */
    if(data->board.canbus.tx_latched_inhibit)
    {
        error_task_latch_can_policy(data, AMS_CAN_POLICY_LATCH_TX_INHIBIT);
    }

    if(!data->can_busoff_recovery_active)
    {
        return;
    }

    switch((state_t)data->can_busoff_recovery_state)
    {
    case STATE_CHARGE:
        error_task_latch_can_policy(data, AMS_CAN_POLICY_LATCH_CHARGE_BUSOFF);
        break;
    case STATE_BALANCE:
        error_task_latch_can_policy(data, AMS_CAN_POLICY_LATCH_BALANCE_BUSOFF);
        break;
    case STATE_DISCARGE:
        /* Drive-state continuity gets one bounded recovery interval. The ECU
         * contract expires torque authority at 1000 ms; AMS fail-low follows
         * at 2000 ms if a fresh required protected generation has not completed
         * on the wire. Unsigned subtraction preserves tick-wrap behavior. */
#if !AMS_TEST_RELAXED /* Test car: the ECU alone cuts torque. */
        if((uint32_t)(now - data->can_busoff_recovery_start_tick) >=
           AMS_CAN_DISCHARGE_BUSOFF_HARD_FAULT_MS)
        {
            /* Decide from actual wire-completion time, not whether the lower
             * priority CAN task has already observed that completion. */
            if(!error_task_can_recovered_before_discharge_deadline(data))
            {
                error_task_latch_can_policy(
                    data, AMS_CAN_POLICY_LATCH_DISCHARGE_TIMEOUT);
            }
        }
#endif
        break;
    case STATE_START:
    case STATE_NULL:
    case STATE_ERROR:
    default:
        break;
    }
}

static bool error_task_can_startup_ready(const app_data_t *data)
{
    if(data == NULL)
    {
        return false;
    }

    return data->can_authority_ready &&
           data->board.canbus.tx_phase == CANBUS_TX_RUNNING &&
           (uint32_t)(osKernelGetTickCount() -
               data->board.canbus.tx_scheduler.protected_required_last_complete_tick)
               <= AMS_CAN_ECU_HEARTBEAT_TIMEOUT_MS &&
           !data->can_busoff_recovery_active &&
           !data->can_authority_refresh_pending &&
           !data->can_busoff_fault &&
           !data->can_recover_pending &&
           !data->board.canbus.tx_latched_inhibit &&
           !data->can_busoff_hard_fault_latched;
}

static uint32_t error_task_operating_blockers(const app_data_t *data,
                                             uint32_t now)
{
    uint32_t mask = 0u;
    const bool chip_recovers = ams_chip_recovery_holds(data, now);
    if(!data->voltage_valid || data->voltage_fault ||
       (data->voltage_usable_cell_count != AMS_PACK_SERIES_CELLS &&
        !(chip_recovers && data->voltage_usable_cell_count == AMS_PACK_SERIES_CELLS - NCELLS)))
        mask |= AMS_BMS_BLOCK_VOLTAGE;
#if AMS_BUILD_PROFILE == AMS_PROFILE_CHARGE_REVIEW
    if(data->state == STATE_CHARGE)
    {
        if(!ams_charge_voltage_fresh(data, now)) mask |= AMS_BMS_BLOCK_VOLTAGE_FRESH;
        if(!ams_charge_current_fresh(data, now)) mask |= AMS_BMS_BLOCK_CURRENT_FRESH;
    }
#endif
    if((!ams_temperature_authority_fresh(data, now) && !chip_recovers) || data->temp_fault) mask |= AMS_BMS_BLOCK_TEMP;
    if(!data->current_valid || data->current_fault) mask |= AMS_BMS_BLOCK_CURRENT;
#if AMS_VEHICLE_60S
    /* Hold START (and BMS_OK) until the DHAB record is applied at zero
     * current; otherwise SoP would publish zero authority indefinitely. */
    if(!data->board.current_sensor.calibration_loaded_from_record)
        mask |= AMS_BMS_BLOCK_CURRENT;
#endif
    if(data->adbms_diag_fault) mask |= AMS_BMS_BLOCK_ADBMS;
    /* MUTE is transient. When balancing is inactive, require durable DCC/PWM zero. */
    if(!data->adbms_balance_active && !data->adbms_balance_durable_zero_verified)
        mask |= AMS_BMS_BLOCK_BALANCE;
    if(data->task_heartbeat_fault) mask |= AMS_BMS_BLOCK_HEARTBEAT;
    if(data->fuse_fault) mask |= AMS_BMS_BLOCK_FUSE;
    if(data->charger_fault) mask |= AMS_BMS_BLOCK_CHARGER;
    if(!error_task_air_feedback_ready(data, now)) mask |= AMS_BMS_BLOCK_AIR_FEEDBACK;
#if !AMS_IMD_PWM_IGNORED
    if(!data->imd_valid || !data->imd_ok || data->imd_fault) mask |= AMS_BMS_BLOCK_IMD;
#endif
    if(data->hard_fault) mask |= AMS_BMS_BLOCK_HARD_FAULT;
    return mask;
}

static bool error_task_operating_inputs_ready(const app_data_t *data,
                                              uint32_t now)
{
    return data != NULL && error_task_operating_blockers(data, now) == 0u;
}

static bool error_task_current_policy_matches_state(const app_data_t *data)
{
    if(data == NULL)
    {
        return false;
    }

    switch(data->state)
    {
    case STATE_CHARGE:
        return data->current_fault_mode == CURRENT_FAULT_MODE_CHARGE;
    case STATE_DISCARGE:
        return data->current_fault_mode == CURRENT_FAULT_MODE_DRIVE;
    case STATE_BALANCE:
        return data->current_fault_mode == CURRENT_FAULT_MODE_IDLE;
    case STATE_NULL:
    case STATE_START:
    case STATE_ERROR:
    default:
        return false;
    }
}

#if AMS_TEST_RELAXED
/* Leave out what this car only logs. The full mask, as without the switch, stays
 * for the log. */
static uint32_t error_task_relax_blockers(app_data_t *data, uint32_t mask, uint32_t now)
{
    ams_reading_loss_t *const loss = &data->reading_loss;
    const bool strict_voltage = data->voltage_fault_state.ov_logged &&
        ((mask & AMS_BMS_BLOCK_VOLTAGE) == 0u);
    if(strict_voltage) mask |= AMS_BMS_BLOCK_VOLTAGE;
    if(data->current_sensor_fault) mask |= AMS_BMS_BLOCK_CURRENT;
    if(ams_missing_thermistors_would_block(&data->acc)) mask |= AMS_BMS_BLOCK_TEMP;
    data->bms_blockers_seen |= mask;
    if(strict_voltage) mask &= ~(uint32_t)AMS_BMS_BLOCK_VOLTAGE;

    /* Enough thermistors for this car. */
    if(!data->temp_fault && ams_temperature_authority_fresh(data, now))
        mask &= ~(uint32_t)AMS_BMS_BLOCK_TEMP;

    uint32_t lost = 0u;
    uint32_t since = now;
    if(((mask & AMS_BMS_BLOCK_VOLTAGE) != 0u) && !data->overvoltage_fault &&
       !data->undervoltage_fault && !data->voltage_fault_latched)
    {
        lost |= AMS_BMS_BLOCK_VOLTAGE;
        since = data->adbms_c_last_valid_tick;
    }
    if(((mask & AMS_BMS_BLOCK_CURRENT) != 0u) && !data->current_overcurrent_fault &&
       !data->current_fault_latched && data->board.current_sensor.calibration_loaded_from_record)
    {
        lost |= AMS_BMS_BLOCK_CURRENT;
        if((uint32_t)(now - data->current_last_valid_tick) > (uint32_t)(now - since))
            since = data->current_last_valid_tick;
    }
    if(!data->overtemp_fault && !data->temp_fault_latched)
        lost |= mask & AMS_BMS_BLOCK_TEMP;
    if(!data->adbms_open_wire_fault && !data->adbms_open_wire_restore_fault &&
       !data->adbms_balance_write_fault)
        lost |= mask & (AMS_BMS_BLOCK_ADBMS | AMS_BMS_BLOCK_BALANCE);

    if(!data->bms_state || (lost == 0u))
    {
        loss->active = false;
    }
    else if(!loss->active)
    {
        loss->active = true;
        loss->since = since;
    }
    /* The ECU cuts torque by itself when it hears nothing. */
    if(data->bms_state && (data->state == STATE_DISCARGE))
        mask &= ~(uint32_t)AMS_BMS_BLOCK_CAN_RECOVERY;
    return ams_reading_loss_tolerated(data, now) ? (mask & ~lost) : mask;
}
#endif

static bool error_task_bms_ready(app_data_t *data, uint32_t now)
{
    if(data == NULL)
    {
        return false;
    }

    uint32_t mask = error_task_operating_blockers(data, now);
#if AMS_ENABLE_IWDG
    /* A compile-enabled hardware watchdog is part of the safety architecture,
     * not an optional diagnostic.  If its irreversible start handshake did
     * not complete, keep BMS_OK low. */
    if(!ams_safety_watchdog_hw_started()) mask |= AMS_BMS_BLOCK_WATCHDOG;
#endif

    /* Caller holds the short safety critical section. */
    if(!ams_state_allows_bms_ok(data->state)) mask |= AMS_BMS_BLOCK_MODE;
    if(data->state_transition_in_progress) mask |= AMS_BMS_BLOCK_TRANSITION;
    if(data->can_authority_refresh_pending) mask |= AMS_BMS_BLOCK_CAN_RECOVERY;
#if !AMS_CHARGER_ONLY_BUILD
    /* Also cover expiry between two CAN task iterations. */
    if(data->state == STATE_DISCARGE &&
       data->board.canbus.tx_scheduler.protected_required_last_complete_generation != 0u &&
       (uint32_t)(osKernelGetTickCount() - data->board.canbus.tx_scheduler.protected_required_last_complete_tick)
           > AMS_CAN_ECU_HEARTBEAT_TIMEOUT_MS)
        mask |= AMS_BMS_BLOCK_CAN_RECOVERY;
#endif
    if(!error_task_current_policy_matches_state(data)) mask |= AMS_BMS_BLOCK_CURRENT_POLICY;
#if AMS_VEHICLE_60S
    if(data->state == STATE_DISCARGE &&
       (data->current_sample_sequence == 0u ||
        (uint32_t)(now - data->current_sample_tick) > AMS_CURRENT_WINDOW_MAX_SAMPLE_AGE_MS))
        mask |= AMS_BMS_BLOCK_CURRENT_FRESH;
#endif
    if(data->state == STATE_CHARGE)
    {
        if(data->temp_charge_stop) mask |= AMS_BMS_BLOCK_TEMP_STOP;
        if(data->charge_voltage_stop) mask |= AMS_BMS_BLOCK_VOLTAGE_STOP;
#if AMS_BUILD_PROFILE == AMS_PROFILE_CHARGE_REVIEW
        if(!AMS_CHARGE_OWC_OK(data)) mask |= AMS_BMS_BLOCK_CHARGE_DIAG;
        if(charger_charge_air_inhibit(&data->board.charger, now)) mask |= AMS_BMS_BLOCK_CHARGER;
#endif
    }
#if AMS_TEST_RELAXED
    mask = error_task_relax_blockers(data, mask, now);
#endif
    data->bms_supervisor_tick = now;
    data->bms_supervisor_blockers = mask;
    data->bms_blockers_seen |= mask;
    data->bms_supervisor_sampled = true;
    return mask == 0u;
}

#if AMS_ENABLE_FLIGHT_RECORDER
static int32_t error_task_flight_sat_i32(float value)
{
    if(!isfinite(value))
    {
        return 0;
    }
    if(value >= (float)INT32_MAX)
    {
        return INT32_MAX;
    }
    if(value <= (float)INT32_MIN)
    {
        return INT32_MIN;
    }
    return (int32_t)lroundf(value);
}

static uint16_t error_task_flight_sat_u16(float value)
{
    if(!isfinite(value) || (value <= 0.0f))
    {
        return 0u;
    }
    if(value >= (float)UINT16_MAX)
    {
        return UINT16_MAX;
    }
    return (uint16_t)lroundf(value);
}

static uint32_t error_task_flight_fault_mask(const app_data_t *data)
{
    uint32_t mask = 0u;

    if(data == NULL)
    {
        return 0u;
    }

    if(data->hard_fault) mask |= AMS_FLIGHT_FAULT_HARD;
    if(data->voltage_fault || data->voltage_fault_latched)
        mask |= AMS_FLIGHT_FAULT_VOLTAGE;
    if(data->temp_fault || data->temp_fault_latched)
        mask |= AMS_FLIGHT_FAULT_TEMPERATURE;
    if(data->current_fault || data->current_fault_latched ||
       data->current_overcurrent_fault)
        mask |= AMS_FLIGHT_FAULT_CURRENT;
    if(data->fuse_fault) mask |= AMS_FLIGHT_FAULT_FUSE;
#if !AMS_IMD_PWM_IGNORED
    if(data->imd_fault) mask |= AMS_FLIGHT_FAULT_IMD;
#endif
    if(data->charger_fault) mask |= AMS_FLIGHT_FAULT_CHARGER;
    if(data->adbms_diag_fault) mask |= AMS_FLIGHT_FAULT_ADBMS;
    if(data->can_busoff_hard_fault_latched) mask |= AMS_FLIGHT_FAULT_CAN_HARD;
    if(data->task_heartbeat_fault) mask |= AMS_FLIGHT_FAULT_HEARTBEAT;
    if(data->rtos_fault || data->rtos_stack_critical)
        mask |= AMS_FLIGHT_FAULT_RTOS;
    if(data->estimator_fault) mask |= AMS_FLIGHT_FAULT_ESTIMATOR;
    if(data->power_limit_fault) mask |= AMS_FLIGHT_FAULT_POWER_LIMIT;
    return mask;
}

static uint32_t error_task_flight_can_flags(const app_data_t *data)
{
    uint32_t flags = 0u;

    if(data == NULL)
    {
        return 0u;
    }

    if(data->can_busoff_fault) flags |= AMS_FLIGHT_CAN_BUSOFF_ACTIVE;
    if(data->can_recover_pending) flags |= AMS_FLIGHT_CAN_RECOVER_PENDING;
    if(data->can_authority_ready) flags |= AMS_FLIGHT_CAN_AUTHORITY_READY;
    if(data->can_busoff_hard_fault_latched) flags |= AMS_FLIGHT_CAN_HARD_LATCH;
    if(data->board.canbus.tx_latched_inhibit) flags |= AMS_FLIGHT_CAN_TX_LATCHED;
    if(data->can_authority_refresh_pending) flags |= AMS_FLIGHT_CAN_AUTH_REFRESH;
    if(data->canbus_fault) flags |= AMS_FLIGHT_CAN_GENERIC_FAULT;
    return flags;
}

static void error_task_flight_summarize_measurement(
    const ams_measurement_snapshot_t *snapshot,
    ams_flight_record_v1_t *record)
{
    bool have_cell = false;
    bool have_temp = false;
    uint32_t pack_mv = 0u;

    if((snapshot == NULL) || (record == NULL))
    {
        return;
    }

    record->measurement_sequence = snapshot->sequence;
    record->measurement_validity_flags = snapshot->validity_flags;
    record->current_uncertainty_mA = snapshot->current.uncertainty_mA;

    for(uint16_t seg = 0u; seg < NSMBS; seg++)
    {
        uint16_t cell_mask = snapshot->cell_usable_mask[seg];
        for(uint16_t cell = 0u; cell < NCELLS; cell++)
        {
            if((cell_mask & (uint16_t)(1u << cell)) == 0u)
            {
                continue;
            }

            uint16_t mv = snapshot->cell_mv[seg][cell];
            uint16_t index = (uint16_t)((seg * NCELLS) + cell);
            pack_mv += mv;
            if(!have_cell || (mv < record->min_cell_mV))
            {
                record->min_cell_mV = mv;
                record->min_cell_index = index;
            }
            if(!have_cell || (mv > record->max_cell_mV))
            {
                record->max_cell_mV = mv;
                record->max_cell_index = index;
            }
            have_cell = true;
        }

        uint32_t temp_mask = snapshot->temp_usable_mask[seg];
        for(uint16_t sensor = 0u; sensor < NTEMPS; sensor++)
        {
            if((temp_mask & (1u << sensor)) == 0u)
            {
                continue;
            }

            int16_t temp = snapshot->temp_deci_c[seg][sensor];
            uint16_t index = (uint16_t)((seg * NTEMPS) + sensor);
            if(!have_temp || (temp > record->max_temp_deci_C))
            {
                record->max_temp_deci_C = temp;
                record->max_temp_index = index;
            }
            have_temp = true;
        }
    }

    record->pack_voltage_mV = pack_mv;
}

static void error_task_flight_capture(app_data_t *data, uint32_t now)
{
    ams_flight_record_v1_t record;
    bool have_measurement;
    uint32_t fault_mask;

    if(data == NULL)
    {
        return;
    }

    memset(&record, 0, sizeof(record));
    record.tick_ms = now;
    record.pack_current_mA = error_task_flight_sat_i32(data->current * 1000.0f);
    record.discharge_power_limit_W =
        error_task_flight_sat_i32(data->power_can_snapshot.discharge_power_w_1s);
    record.charge_power_limit_W =
        error_task_flight_sat_i32(data->power_can_snapshot.charge_power_w_1s);
    record.soc_permille =
        error_task_flight_sat_u16(data->estimator.pack_soc * 1000.0f);
    record.safety_fault_mask = error_task_flight_fault_mask(data);
    record.adbms_fault_mask =
        (uint32_t)data->adbms_fault_active_mask |
        ((uint32_t)data->adbms_fault_latched_mask << 16u);
    record.can_status_flags = error_task_flight_can_flags(data);
    record.heartbeat_stale_mask = data->heartbeat_stale_mask;
    record.current_range = (uint8_t)data->current_selected_range;
    record.ams_state = (uint8_t)data->state;
    record.bms_ok = data->bms_state ? 1u : 0u;
    record.can_authority = data->can_authority_ready ? 1u : 0u;
    record.can_busoff_active = data->can_busoff_recovery_active ? 1u : 0u;
    record.balancing_active = data->adbms_balance_active ? 1u : 0u;
    record.estimator_valid = (!data->estimator_fault && data->estimator.enabled) ? 1u : 0u;

    have_measurement = ams_measurement_store_copy_latest(
        &data->measurement_store, &error_task_flight_snapshot_scratch);
    if(have_measurement)
    {
        error_task_flight_summarize_measurement(
            &error_task_flight_snapshot_scratch, &record);
    }

    fault_mask = record.safety_fault_mask;
    if((fault_mask & AMS_FLIGHT_FAULT_HARD) != 0u)
    {
        (void)ams_flight_recorder_trigger(
            ams_app_recorder(data),
            (uint16_t)AMS_FLIGHT_EVENT_HARD_FAULT,
            (uint16_t)(fault_mask & UINT16_MAX),
            now);
    }

    (void)ams_flight_recorder_push(ams_app_recorder(data), &record);
}
#endif

TaskHandle_t error_task_start(app_data_t *data)
{
    if(data == NULL)
    {
        return NULL;
    }

    if(error_task_handle == NULL)
    {
        error_task_handle = xTaskCreateStatic(error_task_fn,
                                              "ERROR task",
                                              AMS_STACK_ERROR_WORDS,
                                              (void *)data,
                                              ERR_PRIO,
                                              error_task_stack,
                                              &error_task_tcb);
    }

    return error_task_handle;
}

void error_task_update(app_data_t *data, uint32_t now)
{
    bool startup_transitioned = false;
    bool log_state_transition = false;
    bool log_stop = false;
    uint32_t stop_count = 0u;
    state_t transition_from = STATE_NULL;
    state_t transition_to = STATE_NULL;
    ams_state_transition_reason_t transition_reason = AMS_STATE_TRANSITION_BOOT;
    uint32_t transition_count = 0u;

    if(data == NULL)
    {
        return;
    }

	/* AIR_CONTROL_MCU reports voltage on the existing common contactor-control
	 * net.  It is retained for telemetry only and must not be interpreted as an
	 * auxiliary/mirror-contact result. The future board adapter must construct
	 * one local ams_air_monitor_inputs_t and call ams_air_monitor_step(); it must
	 * not publish individual AIR monitor fields piecemeal. */
	data->air_state = (HAL_GPIO_ReadPin(AIR_CTRL_GPIO_Port, AIR_CTRL_Pin) ==
	                   GPIO_PIN_SET);
    (void)ams_heartbeat_update(data, now);
    ams_rtos_diag_update(data);

    /* Aggregate faults, evaluate readiness, and update BMS_OK as one atomic
     * supervisor decision.  Keeping interrupts masked through set_bms() closes
     * the race where an ISR could force BMS_OK low after the snapshot and the
     * supervisor could then reassert it from stale readiness. */
    taskENTER_CRITICAL();

    /* An out-of-range state is memory corruption, not an operating mode.
     * Normalize it to the explicit fail-safe state before evaluating the
     * output gate.  STATE_NULL and STATE_ERROR remain intact but can never
     * authorize BMS_OK. */
#if AMS_ENABLE_CLI
    if(data->board.cli.stop_requested)
    {
        data->board.cli.stop_requested=false;
        data->board.cli.stop_ack_pending=true;
        data->board.cli.stop_count++;
        log_stop = true;
        stop_count = data->board.cli.stop_count;
        data->board.cli.stop_applied_tick=now;
        data->charger_service_power_requested=false;
        data->charger_service_power_expires_tick=0u;
        data->bms_output_inhibit=true;
        set_bms(false);
        (void)ams_state_transition_begin(data,STATE_START,
                                        AMS_STATE_TRANSITION_SERVICE_COMMAND,now);
        data->adbms_urgent_mute_requested=true;
        data->adbms_urgent_mute_edge=true;
        data->adbms_urgent_mute_generation++;
        ams_state_transition_finish(data);
    }
#endif
    if(!ams_state_is_valid(data->state))
    {
        set_bms(false);
        if(ams_state_transition_begin(data,
                                      STATE_ERROR,
                                      AMS_STATE_TRANSITION_CORRUPT_CURRENT_STATE,
                                      now) == AMS_STATE_TRANSITION_APPLIED)
        {
            transition_from = data->state_previous;
            transition_to = data->state;
            transition_reason = data->state_transition_reason;
            transition_count = data->state_transition_count;
            log_state_transition = true;
        }
        ams_state_transition_finish(data);
    }

    error_task_update_can_policy(data, now);

    data->hard_fault = (data->fuse_fault ||
                        data->can_busoff_hard_fault_latched ||
                        error_task_air_feedback_fault(data, now) ||
                        data->temp_fault ||
                        data->voltage_fault ||
                        (data->imd_fault && !AMS_IMD_PWM_IGNORED) ||
                        data->charger_fault ||
                        (data->adbms_diag_fault && !ams_adbms_fault_tolerated(data, now)) ||
                        data->task_heartbeat_fault ||
                        data->current_overcurrent_fault ||
                        data->current_fault_latched ||
                        data->rtos_fault ||
                        data->rtos_stack_critical);

#if AMS_BUILD_PROFILE == AMS_PROFILE_VEHICLE
    const bool cli_soft_fault = false; /* an unplugged USB cable is not a car fault */
#else
    const bool cli_soft_fault = data->cli_fault;
#endif
    data->soft_fault = (cli_soft_fault ||
                        data->canbus_fault ||
                        data->logger_heartbeat_fault ||
                        data->current_sensor_fault ||
                        data->current_overcurrent_warning ||
                        data->current_overcurrent_pending ||
                        data->temp_warning ||
                        data->estimator.segment_soc_spread_warning ||
                        data->stuck_thermistor.warning ||
                        data->temp_overtemp_pending ||
                        data->fan_fault ||
                        data->rtos_stack_warning ||
                        data->rtos_heap_warning);

    /* The present vehicle hardware owns precharge sequencing.  Firmware only
     * supplies the BMS_OK/shutdown-loop permit and has no AIR command or
     * precharge-complete input.  STATE_START therefore means software
     * initialization only.  Once every software safety input is valid, move
     * to the normal drive policy; BMS_OK remains low until the current task has
     * published a fresh DRIVE-policy result on a later iteration.  This avoids
     * both the old permanent 1.2 A startup limit and a mode-transition window
     * evaluated with stale current thresholds. */
    if((data->state == STATE_START) &&
       error_task_can_startup_ready(data) &&
       error_task_operating_inputs_ready(data, now))
    {
        set_bms(false);
        if(ams_state_transition_begin(data,
                                      STATE_DISCARGE,
                                      AMS_STATE_TRANSITION_STARTUP_READY,
                                      now) == AMS_STATE_TRANSITION_APPLIED)
        {
            startup_transitioned = true;
            transition_from = data->state_previous;
            transition_to = data->state;
            transition_reason = data->state_transition_reason;
            transition_count = data->state_transition_count;
            log_state_transition = true;
        }
        ams_state_transition_finish(data);
    }

    /* This task is the sole normal owner allowed to assert BMS_OK.
     * Measurement/communication tasks may still force the output low for
     * immediate response, but they cannot reassert it. */
    const bool was_high = data->bms_state;
    const bool inputs_ready = error_task_bms_ready(data, now);
    if(startup_transitioned) data->bms_supervisor_blockers |= AMS_BMS_BLOCK_TRANSITION;
    data->bms_supervisor_ready = !startup_transitioned && inputs_ready;
    set_bms(data->bms_supervisor_ready);

    const bool supervisor_drop = was_high && !data->bms_supervisor_ready;
    const uint32_t blockers = data->bms_supervisor_blockers;
    const bool can_drop = data->bms_can_drop_pending;
    const uint32_t can_drop_tick = data->bms_can_drop_tick;
    const uint16_t can_drop_reason = data->bms_can_drop_reason;
    data->bms_can_drop_pending = false;
    taskEXIT_CRITICAL();

    if(can_drop)
        ams_fault_log_event_at(can_drop_tick, AMS_FAULT_LOG_BMS_CAN_ISR_DROP, can_drop_reason, 0u, 0u);
    if(log_stop)
        ams_fault_log_event(AMS_FAULT_LOG_BMS_STOP, 0u, stop_count, 0u);
    if(supervisor_drop)
        ams_fault_log_event(AMS_FAULT_LOG_BMS_SUPERVISOR_DROP, 0u, blockers, 0u);

    if(log_state_transition)
    {
        ams_fault_log_event(AMS_FAULT_LOG_STATE_TRANSITION,
                            (uint16_t)transition_reason,
                            (((uint32_t)(uint16_t)transition_from) << 16u) |
                                (uint32_t)(uint16_t)transition_to,
                            transition_count);
    }

#if AMS_ENABLE_FLIGHT_RECORDER
    error_task_flight_capture(data, now);
#endif
    ams_safety_watchdog_task_update(data);
}

void error_task_fn(void *arg)
{
	app_data_t *data = (app_data_t *)arg;
    if(data == NULL)
    {
        vTaskDelete(NULL);
        return;
    }


#if AMS_VEHICLE_60S && !AMS_HOST_TEST && (configSUPPORT_DYNAMIC_ALLOCATION == 1)
    /* heap_4 initializes free/min counters on its first allocation.
     * Static tasks otherwise leave both at zero. Keep the malloc-failure
     * hook and the regular low-water threshold intact. */
    void *heap_probe = pvPortMalloc(1u);
    if(heap_probe != NULL)
    {
        vPortFree(heap_probe);
    }
#endif
    uint32_t entry;

    TickType_t last_cycle = xTaskGetTickCount();
    for(;;)
    {
        entry = osKernelGetTickCount();
        error_task_update(data, entry);
        can_dfu_app_poll(data);
        (void)task_wait_next(&last_cycle, pdMS_TO_TICKS(1000u / ERR_FREQ));
    }
}
