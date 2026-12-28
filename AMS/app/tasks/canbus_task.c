#include "app/update/can_dfu_app.h"
#include "shared/diag/task_wait.h"
/**
 * @file canbus_task.c
 * @author Mahad Faisal* (current implementation, 2026)
 * @note First version by Cole Bardin (cab572@drexel.edu)
 * @brief
 * @version 0.1
 * @date 2024-03-25
 *
 * @copyright Copyright (c) 2023
 *
 */

#include "app/tasks/canbus_task.h"
#include "drivers/can/canbus.h"
#include "drivers/charger.h"
#include "app/app.h"
#include "app/can/can_frames_internal.h"
#include "app/values_table.h"

void canbus_task_fn(void *arg);

static StaticTask_t canbus_task_tcb;
static StackType_t canbus_task_stack[AMS_STACK_CAN_WORDS];
static TaskHandle_t canbus_task_handle = NULL;
static ams_measurement_snapshot_t canbus_measurement_cache;
static const ams_measurement_snapshot_t canbus_invalid_measurement = {0};
#if AMS_ENABLE_TUNING_CAN
static ams_tuning_snapshot_t canbus_tuning_cache;
#endif

#define CAN_MEASUREMENT_TIMEOUT_MS 500u
#define CAN_ECU_FAST_FREQ AMS_CAN_ECU_FAST_FREQ_HZ
#define CAN_ECU_SLOW_DIV ((CAN_ECU_FAST_FREQ + CAN_FREQ - 1u) / CAN_FREQ)

static void canbus_record_task_tx_status(app_data_t *data, HAL_StatusTypeDef ret)
{
    if(data == NULL)
    {
        return;
    }

    uint32_t now = osKernelGetTickCount();

    if(ret != HAL_OK)
    {
        /* A V4 publication failure is a software/scheduler health event, not
         * a bxCAN mailbox timeout. Keep the HAL error code reserved for actual
         * controller/HAL errors; class-specific publish/load counters expose
         * the application-side failure without recreating the old misleading
         * "CAN timeout" diagnostic. */
        data->canbus_fault = true;
        canbus_saturating_increment(&data->can_error_count);
        data->can_last_error_tick = now;
    }
    else if(!data->can_busoff_fault &&
            !data->can_recover_pending &&
            data->canbus_fault &&
            (data->can_error_code == HAL_CAN_ERROR_NONE) &&
            ((now - data->can_last_error_tick) > AMS_CAN_ERROR_SOFT_HOLD_MS))
    {
        data->canbus_fault = false;
    }
}

static HAL_StatusTypeDef canbus_publish_protected_generation(
    canbus_device_t *canbus,
    app_data_t *data,
    const can_measurement_view_t *view,
    uint8_t wire_sequence,
    uint32_t publish_tick)
{
#if AMS_CHARGER_ONLY_BUILD
    /* No ECU authority/status traffic on the standalone charger bus. */
    return HAL_OK;
#else
    if((canbus == NULL) || (data == NULL))
    {
        return HAL_ERROR;
    }

    HAL_StatusTypeDef status = canbus_tx_build_begin(
        canbus, CANBUS_TX_BUILD_PROTECTED,
        canbus_tx_next_generation(canbus), publish_tick, CANBUS_TX_TAG_NONE);
    if(status != HAL_OK)
    {
        return status;
    }

    status = send_ecu_compact_telemetry(canbus, data, view, wire_sequence);
    status |= send_ecu_power_bundle(canbus, data, wire_sequence, publish_tick);
    if(status == HAL_OK)
    {
        /* Required V4 set is 0x680-0x687; 0x689/0x68A/0x68B are advisory and
         * are selected only after all required frames by the scheduler. */
        status = canbus_tx_build_commit(canbus, 8u);
    }
    else
    {
        canbus_tx_build_cancel(canbus);
    }
    return status;
#endif
}

static void canbus_wait_next_period(app_data_t *data, uint32_t entry_tick, TickType_t *last_cycle)
{
    if(data != NULL)
    {
        uint32_t duration_ms = osKernelGetTickCount() - entry_tick;
        data->can_task_last_duration_ms = duration_ms;
        if(duration_ms > data->can_task_max_duration_ms)
        {
            data->can_task_max_duration_ms = duration_ms;
        }
        canbus_saturating_increment(&data->can_task_cycle_count);
        if(duration_ms > CAN_ECU_FAST_PERIOD_MS)
        {
            canbus_saturating_increment(&data->can_task_deadline_miss_count);
        }
    }

    (void)task_wait_next(last_cycle, pdMS_TO_TICKS(CAN_ECU_FAST_PERIOD_MS));
}

static void canbus_update_authority_from_wire_completion(
    app_data_t *data, canbus_device_t *canbus)
{
    uint32_t completed_generation;
    uint32_t completed_tick;
    bool hardware_busoff;

    if((data == NULL) || (canbus == NULL))
    {
        return;
    }

    /* Authority is about observable bus delivery, not enqueue success. The
     * complete transport-health decision and authority state update are one
     * critical transaction with respect to CAN SCE/TX callbacks. If BOFF is
     * already present in hardware it is rejected even before SCE bookkeeping;
     * if BOFF arrives after the critical section, the ISR immediately revokes
     * the authority established here. */
    taskENTER_CRITICAL();
    hardware_busoff =
        (canbus->hcan != NULL) && (canbus->hcan->Instance != NULL) &&
        ((canbus->hcan->Instance->ESR & CAN_ESR_BOFF) != 0u);
    if((canbus->hcan == NULL) || !canbus->started ||
       !canbus->notification_active || hardware_busoff || data->canbus_fault ||
       data->can_busoff_fault || data->can_recover_pending ||
       canbus->tx_latched_inhibit || canbus->tx_phase != CANBUS_TX_RUNNING ||
       data->can_busoff_hard_fault_latched)
    {
        data->can_authority_ready = false;
        taskEXIT_CRITICAL();
        return;
    }

    if(AMS_CHARGER_ONLY_BUILD)
    {
        /* This image has no ECU authority publications and never grants BMS power.
         * Transport settlement is sufficient to clear the inapplicable ECU refresh
         * gate. Charger RX freshness remains separately reported by charger logic. */
        data->can_authority_ready = false;
        data->can_authority_refresh_pending = false;
        taskEXIT_CRITICAL();
        return;
    }

    completed_generation =
        canbus->tx_scheduler.protected_required_last_complete_generation;
    completed_tick =
        canbus->tx_scheduler.protected_required_last_complete_tick;
    if(completed_generation == 0u ||
       (uint32_t)(osKernelGetTickCount() - completed_tick) > AMS_CAN_ECU_HEARTBEAT_TIMEOUT_MS)
    {
        if(data->can_authority_ready)
        {
            canbus_saturating_increment(&canbus->tx_authority_expiry_count);
        }
        /* An expired completed generation requires a newer complete set.
         * Keep the independent bus-off hard deadline and startup policy. */
        if(completed_generation != 0u && data->state == STATE_DISCARGE)
            data->can_authority_refresh_pending = true;
        data->can_authority_ready = false;
        data->can_authority_complete_generation_baseline = completed_generation;
        taskEXIT_CRITICAL();
        return;
    }
    if((completed_generation != 0u) &&
       (completed_generation !=
        data->can_authority_complete_generation_baseline))
    {
        /* For a physical DISCHARGE bus-off, only an on-wire completion whose
         * event time is strictly before the bus-off deadline can close the
         * recovery epoch. This prevents 10/20 Hz task phasing from changing
         * the safety decision at the boundary. */
        if(data->can_busoff_recovery_active &&
           !AMS_TEST_RELAXED &&
           (data->can_busoff_recovery_state == (uint8_t)STATE_DISCARGE) &&
           ((uint32_t)(completed_tick - data->can_busoff_recovery_start_tick) >=
            AMS_CAN_DISCHARGE_BUSOFF_HARD_FAULT_MS))
        {
            data->can_authority_ready = false;
            taskEXIT_CRITICAL();
            return;
        }

        data->can_authority_complete_generation_baseline =
            completed_generation;
        data->can_authority_ready = true;
        data->can_busoff_recovery_active = false;
        data->can_busoff_recovery_state = (uint8_t)STATE_NULL;
        data->can_authority_refresh_pending = false;
    }
    taskEXIT_CRITICAL();
}

TaskHandle_t canbus_task_start(app_data_t *data)
{
    if(data == NULL)
    {
        return NULL;
    }

    if(canbus_task_handle == NULL)
    {
        canbus_task_handle = xTaskCreateStatic(canbus_task_fn,
                                               "CANBus Task",
                                               AMS_STACK_CAN_WORDS,
                                               (void *)data,
                                               CAN_PRIO,
                                               canbus_task_stack,
                                               &canbus_task_tcb);
    }

    return canbus_task_handle;
}

void canbus_task_fn(void *arg)
{
    app_data_t *data = (app_data_t *)arg;
    if(data == NULL)
    {
        vTaskDelete(NULL);
        return;
    }

    canbus_device_t *canbus = &data->board.canbus;
    /* RX can interrupt immediately on a live bus. Its FromISR timestamp
     * requires the priority checks initialized by xPortStartScheduler. */
    if(canbus_device_init(canbus, data->board.stm32f767z.hcan1) != HAL_OK)
    {
        data->canbus_fault = true;
        data->can_recover_pending = true;
        data->can_error_code = canbus->started ?
            HAL_CAN_ERROR_NOT_READY : HAL_CAN_ERROR_NOT_STARTED;
        data->can_error_count = 1u;
        data->can_last_error_tick = osKernelGetTickCount();
    }

    charger_t *ccs = &data->board.charger;
    uint8_t ecu_sequence = 0u;
    uint8_t logger_sequence = 0u;
    uint16_t charger_div = CAN_CHARGER_DIV;
    uint32_t last_detail_publish_tick = osKernelGetTickCount();
#if !AMS_CHARGER_ONLY_BUILD
    uint8_t cell_info_sequence = 0u;
    uint32_t last_cell_info_tick = osKernelGetTickCount();
    uint32_t last_chip_reset_tick = last_cell_info_tick;
    uint8_t sent_chip_reset_sequence = 0u;
#if AMS_VEHICLE_60S
    uint32_t last_noise_tick = last_cell_info_tick;
    const uint32_t can_task_start_tick = last_cell_info_tick;
#endif
#endif
#if AMS_ENABLE_TUNING_CAN
    uint32_t last_tuning_publish_tick = osKernelGetTickCount();
    uint32_t last_tuning_sop_publish_tick = osKernelGetTickCount();
    uint32_t last_tuning_acq_publish_tick = osKernelGetTickCount();
#endif

    const uint16_t voltage10x = CHARGE_MAX_VOLTAGE_DECIV;
    const uint16_t current10x = CHARGE_MAX_CURRENT_DECIA;

    TickType_t last_cycle = xTaskGetTickCount();
    for(;;)
    {
        uint32_t entry = osKernelGetTickCount();
        HAL_StatusTypeDef task_status = HAL_OK;
        bool have_measurement = ams_measurement_store_copy_latest(
            &data->measurement_store, &canbus_measurement_cache);
        have_measurement = have_measurement &&
            ((uint32_t)(entry - canbus_measurement_cache.publication_tick) <=
             CAN_MEASUREMENT_TIMEOUT_MS);
#if AMS_VEHICLE_60S
        /* Close a private CAN window on the TX cadence. Never re-date a
         * previous average. Preserve the acquisition validity gate and pair
         * the electrical frame with its own age, quality and sequence. */
        ams_current_window_lock();
        bool can_current_ok = ams_current_window_rotate(&data->can_current_window,
            osKernelGetTickCount(), &canbus_measurement_cache.current);
        ams_current_window_unlock();
        if(!can_current_ok)
        {
            canbus_measurement_cache.validity_flags &= ~AMS_MEAS_VALID_CURRENT;
        }
#endif
        can_measurement_view_t measurement_view;
        can_measurement_view_build(
            data,
            have_measurement ? &canbus_measurement_cache :
                               &canbus_invalid_measurement,
            &measurement_view);

        (void)canbus_process_rx_queue(canbus, data, CANBUS_RX_QUEUE_DEPTH);
        canbus_poll_errors(canbus, data);
#if AMS_ENABLE_TUNING_CAN
        canbus_tuning_health_guard(data, canbus);
#endif

        if(data->can_busoff_fault || data->can_recover_pending ||
           canbus->tx_latched_inhibit)
        {
            data->can_authority_ready = false;
            data->canbus_fault = true;
            ams_heartbeat_kick(data, AMS_HEARTBEAT_CAN, entry);
            canbus_wait_next_period(data, entry, &last_cycle);
            continue;
        }

        /* State-exit charger disable retains absolute software priority. */
        if(canbus->tx_phase == CANBUS_TX_REFRESH)
        {
            /* Force a fresh charger decision this cycle before resumed TX. */
            charger_div = CAN_CHARGER_DIV;
        }
        bool charger_shutdown_attempted = false;
        if(ccs->shutdown_pending)
        {
            uint32_t shutdown_request_id;
            taskENTER_CRITICAL();
            shutdown_request_id = ccs->shutdown_request_count;
            taskEXIT_CRITICAL();

            charger_shutdown_attempted = true;
            ccs->target_voltage = 0.0f;
            ccs->target_current = 0.0f;
            HAL_StatusTypeDef shutdown_status = canbus_publish_charger_command(
                canbus, shutdown_request_id, CANBUS_TX_TAG_CHARGER_SHUTDOWN,
                0u, 0u, true);
            canbus_record_tx_class(&data->can_tx_critical_attempt_count,
                                   &data->can_tx_critical_fail_count,
                                   shutdown_status);
            task_status |= shutdown_status;

            taskENTER_CRITICAL();
            ccs->last_shutdown_status = shutdown_status;
            ccs->last_tx_status = shutdown_status;
            if(shutdown_status != HAL_OK)
            {
                ccs->tx_fail = true;
                ccs->disable_reason_mask |=
                    CHARGER_DISABLE_REASON_STATE_EXIT |
                    CHARGER_DISABLE_REASON_TX_FAIL;
                canbus_saturating_increment(&ccs->tx_fail_count);
                canbus_saturating_increment(&ccs->shutdown_tx_fail_count);
                data->charger_fault = true;
            }
            else
            {
                ccs->disable_reason_mask |= CHARGER_DISABLE_REASON_STATE_EXIT;
            }
            taskEXIT_CRITICAL();
            if(shutdown_status != HAL_OK)
            {
                set_bms(false);
            }
        }

        if(data->state == STATE_CHARGE)
        {
            task_status |= canbus_run_periodic_charger_command(
                data, canbus, ccs, &charger_div, charger_shutdown_attempted,
                voltage10x, current10x);
        }
        else
        {
            ccs->target_voltage = 0.0f;
            ccs->target_current = 0.0f;
            /* Keep the last real charger measurement and status for bench
             * diagnostics; freshness is independent of the requested state. */
            ccs->communication_fail = !charger_rx_fresh(ccs, osKernelGetTickCount());
            data->charger_fault = ccs->shutdown_pending || ccs->tx_fail;
        }

        /* 10 Hz latest-generation protected authority/status publication. */
        HAL_StatusTypeDef protected_status = canbus_publish_protected_generation(
            canbus, data, &measurement_view, ecu_sequence++, entry);
        if(!AMS_CHARGER_ONLY_BUILD)
        {
            canbus_record_tx_class(&data->can_tx_compact_bundle_count,
                                   &data->can_tx_compact_bundle_fail_count,
                                   protected_status);
        }
        task_status |= protected_status;

        if(canbus->tx_phase == CANBUS_TX_REFRESH && (task_status == HAL_OK))
        {
            canbus_tx_resume_after_refresh(canbus);
        }

        /* 2 Hz coherent detail snapshot. ACTIVE runs to completion; only the
         * latest PENDING snapshot may supersede an older PENDING snapshot. */
        if((uint32_t)(entry - last_detail_publish_tick) >=
           AMS_CAN_DETAIL_FULL_PERIOD_MS)
        {
            last_detail_publish_tick = entry;
#if AMS_ENABLE_TUNING_CAN
            const ams_tuning_snapshot_t *slow_tuning = NULL;
            if(!data->can_tuning_suppressed &&
               canbus_copy_tuning_snapshot(data, &canbus_tuning_cache))
            {
                slow_tuning = &canbus_tuning_cache;
            }
#endif
            HAL_StatusTypeDef detail_status = canbus_publish_detail_snapshot(
                canbus, data, &measurement_view, logger_sequence++, entry
#if AMS_ENABLE_TUNING_CAN
                , slow_tuning
#endif
                );
            if(!AMS_CHARGER_ONLY_BUILD)
            {
                canbus_record_tx_class(&data->can_tx_detail_phase_count,
                                       &data->can_tx_detail_phase_fail_count,
                                       detail_status);
                if(detail_status == HAL_OK)
                {
                    ams_heartbeat_kick(data, AMS_HEARTBEAT_LOGGER, entry);
                }
            }
            else
            {
                (void)detail_status;
            }
        }

#if !AMS_CHARGER_ONLY_BUILD
        if((uint32_t)(entry - last_cell_info_tick) >= AMS_CELL_INFO_PERIOD_MS)
        {
            last_cell_info_tick = entry;
            canbus_send_cell_info(canbus, data, cell_info_sequence++);
        }
        /* An event goes out at once, and again every second. */
        if(((uint32_t)(entry - last_chip_reset_tick) >= AMS_CHIP_RESET_PERIOD_MS) ||
           (data->chip_recovery.event.sequence != sent_chip_reset_sequence))
        {
            if(canbus_send_chip_reset(canbus, data, &sent_chip_reset_sequence))
            {
                last_chip_reset_tick = entry;
            }
        }
#if AMS_VEHICLE_60S
        canbus_send_status_reason(canbus, data, entry);
        if((uint32_t)(entry - last_noise_tick) >= AMS_NOISE_PERIOD_MS)
        {
            last_noise_tick = entry;
            canbus_send_noise(canbus, data);
        }
        canbus_send_supply(canbus, data, entry);
        if(AMS_RACE_ENERGY) canbus_send_race_energy(canbus, data, entry);
        canbus_send_run_stats(canbus, data, entry);
        canbus_send_rtos(canbus, data, entry);
#if AMS_CURRENT_STREAM
        canbus_send_spectrum(canbus, data);
        canbus_send_snapshot(canbus, entry);
#endif
        canbus_send_crash(canbus, entry - can_task_start_tick, entry);
#endif
#endif

#if AMS_ENABLE_TUNING_CAN
        if(!data->can_tuning_suppressed &&
           ((uint32_t)(entry - last_tuning_publish_tick) >=
            AMS_TUNING_CAN_FAST_PERIOD_MS) &&
           canbus_copy_tuning_snapshot(data, &canbus_tuning_cache))
        {
            last_tuning_publish_tick = entry;
            bool include_sop =
                ((uint32_t)(entry - last_tuning_sop_publish_tick) >=
                 AMS_TUNING_CAN_SOP_PERIOD_MS);
            bool include_acquisition =
                ((uint32_t)(entry - last_tuning_acq_publish_tick) >=
                 AMS_TUNING_CAN_ACQ_PERIOD_MS);
            if(include_sop)
            {
                last_tuning_sop_publish_tick = entry;
            }
            if(include_acquisition)
            {
                last_tuning_acq_publish_tick = entry;
            }
            HAL_StatusTypeDef tuning_status = canbus_publish_tuning_fast(
                canbus, &canbus_tuning_cache, include_sop,
                include_acquisition, entry);
            canbus_record_tx_class(&data->can_tx_detail_phase_count,
                                   &data->can_tx_detail_phase_fail_count,
                                   tuning_status);
        }
#endif

        canbus_poll_errors(canbus, data);
        canbus_record_task_tx_status(data, task_status);
        data->canbus_fault = data->canbus_fault || data->can_busoff_fault ||
                             canbus->tx_latched_inhibit;

        /* CAN startup/recovery authority is restored only after the complete
         * required protected generation has completed on the wire. Electrical
         * ABOM recovery and software publication acceptance are insufficient. */
        canbus_update_authority_from_wire_completion(data, canbus);

        if(AMS_CAN_BOOT)
        {
            if(!AMS_CHARGER_ONLY_BUILD) can_link_publish(data);
            if(AMS_DFU_SERIAL) can_dfu_serial_poll(data);
        }
        if(!AMS_CHARGER_ONLY_BUILD) ams_values_answer(canbus, entry);
        ams_heartbeat_kick(data, AMS_HEARTBEAT_CAN, entry);
        canbus_wait_next_period(data, entry, &last_cycle);
    }
}
