/**
 * @file canbus_errors.c
 * @author Mahad Faisal* (current implementation, 2026)
 * @note First version by Cole Bardin (cab572@drexel.edu)
 * @brief CAN faults: what a lost bus means for BMS_OK, and when it counts as recovered
 */
#include "drivers/can/canbus_internal.h"

#if AMS_CAN_BUSOFF_REPEAT_LIMIT != 3u
#error "CAN bus-off recent-event storage assumes repeat limit 3"
#endif
#if CANBUS_BUSOFF_WINDOW_SLOTS != AMS_CAN_BUSOFF_REPEAT_LIMIT
#error "CAN bus-off sliding-window storage must match repeat policy limit"
#endif

/* Same clock as the supervisor/fault log (ams_safety_tick_now): RTOS tick
 * once the scheduler runs, HAL tick before. Safe from ISR and task context. */
static uint32_t canbus_supervisor_tick(void)
{
#if AMS_HOST_TEST
    return osKernelGetTickCount();
#else
    if(xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED)
    {
        return HAL_GetTick();
    }
    return (__get_IPSR() != 0u) ? (uint32_t)xTaskGetTickCountFromISR()
                                : (uint32_t)xTaskGetTickCount();
#endif
}

static void canbus_force_bms_low_from_isr(app_data_t *data)
{
    if(data == NULL)
    {
        return;
    }

    /* ISR-safe fail-low path: only primitive state/flag writes plus one GPIO
     * reset. Retained logging and normal balance-mute accounting remain task
     * context work. This same primitive is safe from controlled bench fault
     * injection running in task context. */
    const bool was_high = data->bms_state;
    data->bms_state = false;
    data->charger_output_enabled = false;
    data->adbms_urgent_mute_requested = true;
    HAL_GPIO_WritePin(BMS_OK_GPIO_Port, BMS_OK_Pin, GPIO_PIN_RESET);
    if(was_high)
    {
        data->bms_can_drop_tick = canbus_supervisor_tick();
        data->bms_can_drop_reason = (uint16_t)data->can_busoff_policy_latch_reason;
        data->bms_can_drop_pending = true;
    }
}

void canbus_record_busoff_event(canbus_device_t *dev, app_data_t *data,
                                uint32_t event_tick, uint8_t event_state)
{
    uint8_t count;

    if((dev == NULL) || (data == NULL))
    {
        return;
    }

    /* Every genuine physical-equivalent BOFF transition gets a sequence
     * number immediately. The 10 Hz CAN task later consumes the sequence
     * delta; it is not allowed to collapse clustered events. */
    const bool same_outage = (dev->busoff_event_sequence != 0u) &&
        ((uint32_t)(event_tick - dev->busoff_event_tick) < AMS_CAN_BUSOFF_SAME_OUTAGE_MS);
    dev->busoff_event_tick = event_tick;
    dev->busoff_event_state = event_state;
    dev->busoff_event_sequence++;
    dev->busoff_event_pending = true;

    /* Maintain the exact sliding window in ISR-owned state. Only the most
     * recent AMS_CAN_BUSOFF_REPEAT_LIMIT events are needed for the diagnostic count. Unsigned subtraction preserves
     * the 32-bit tick-wrap contract. */
    count = dev->busoff_window_count;
    while((count > 0u) &&
          ((uint32_t)(event_tick - dev->busoff_recent_ticks[0]) >
           AMS_CAN_BUSOFF_REPEAT_WINDOW_MS))
    {
        for(uint8_t i = 1u; i < count; i++)
        {
            dev->busoff_recent_ticks[i - 1u] = dev->busoff_recent_ticks[i];
        }
        count--;
    }
    if(same_outage && (count > 0u))
    {
        /* A shorted pair makes the controller drop off again at every retry.
         * That is one outage; its length is judged by the delivery timeouts. */
        dev->busoff_recent_ticks[count - 1u] = event_tick;
    }
    else if(count < AMS_CAN_BUSOFF_REPEAT_LIMIT)
    {
        dev->busoff_recent_ticks[count++] = event_tick;
    }
    else
    {
        for(uint8_t i = 1u; i < AMS_CAN_BUSOFF_REPEAT_LIMIT; i++)
        {
            dev->busoff_recent_ticks[i - 1u] = dev->busoff_recent_ticks[i];
        }
        dev->busoff_recent_ticks[AMS_CAN_BUSOFF_REPEAT_LIMIT - 1u] = event_tick;
    }
    dev->busoff_window_count = count;
    dev->busoff_window_start_tick =
        (count > 0u) ? dev->busoff_recent_ticks[0] : event_tick;

    /* Revoke authority immediately and expose the physical-equivalent fault
     * to the higher-priority supervisor before task-context accounting runs.
     * The first event owns the discharge epoch; later BOFFs do not
     * move that safety deadline. */
    data->can_authority_ready = false;
    data->can_busoff_fault = true;
    data->canbus_fault = true;
    if(!data->can_busoff_recovery_active)
    {
        data->can_busoff_recovery_start_tick = event_tick;
        data->can_busoff_recovery_state = event_state;
        data->can_busoff_recovery_active = true;
    }

    /* CHARGE/BALANCE and CAN-backed HIL have no continuity grace. */
    if(!data->can_busoff_hard_fault_latched)
    {
        ams_can_policy_latch_reason_t reason = AMS_CAN_POLICY_LATCH_NONE;
        if(event_state == (uint8_t)STATE_CHARGE)
        {
            reason = AMS_CAN_POLICY_LATCH_CHARGE_BUSOFF;
        }
        else if(event_state == (uint8_t)STATE_BALANCE)
        {
            reason = AMS_CAN_POLICY_LATCH_BALANCE_BUSOFF;
        }
#if AMS_HIL_REPLACE_ADBMS
        else
        {
            reason = AMS_CAN_POLICY_LATCH_HIL_MEASUREMENT_LOSS;
        }
#endif
        if(reason != AMS_CAN_POLICY_LATCH_NONE)
        {
            data->can_busoff_hard_fault_latched = true;
            data->can_busoff_policy_latch_reason = reason;
            canbus_force_bms_low_from_isr(data);
        }
    }

    /* Suspend/abort at each event boundary. A later event during pending
     * recovery is preserved by the sequence even though recovery state is
     * already active. */
    canbus_begin_settlement(dev);
    if(dev->hcan != NULL)
    {
        (void)canbus_abort_mailboxes(dev->hcan,
            CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
    }
}

HAL_StatusTypeDef canbus_recover(canbus_device_t *dev, app_data_t *data)
{
    HAL_StatusTypeDef reset_status;
    uint32_t service_sequence;
    bool recovery_settled = false;
    bool service_commit = false;

    if((dev == NULL) || (dev->hcan == NULL) || (data == NULL))
    {
        return HAL_ERROR;
    }

    taskENTER_CRITICAL();
    if(dev->tx_pump_busy)
    {
        taskEXIT_CRITICAL();
        return HAL_BUSY;
    }
    /* Explicit service recovery may clear events that existed when service was
     * requested, but a BOFF arriving after this snapshot belongs to a new fault
     * epoch and must survive the recovery attempt. */
    service_sequence = dev->busoff_event_sequence;
    dev->tx_phase = CANBUS_TX_SETTLING;
    dev->settlement_timed = false;
    taskEXIT_CRITICAL();

    /* Manual/service recovery is the only path that clears the repeated
     * bus-off application-TX latch. Settle hardware ownership and require
     * fresh task publications before resuming transmission. */
    canbus_tx_note_busoff(dev);
    /* Stopping an already-stopped controller can itself return an error. The
     * recovery result is therefore based on reset, restart, and notification
     * activation, while still making the best-effort stop first. */
    (void)HAL_CAN_Stop(dev->hcan);
    reset_status = HAL_CAN_ResetError(dev->hcan);
    dev->start_status = HAL_CAN_Start(dev->hcan);
    dev->started = (dev->start_status == HAL_OK);

    if(dev->started)
    {
        dev->notification_status = HAL_CAN_ActivateNotification(
            dev->hcan, CAN_IT_RX_FIFO0_MSG_PENDING |
            CAN_IT_RX_FIFO0_OVERRUN |
            CAN_IT_TX_MAILBOX_EMPTY |
            CAN_IT_BUSOFF | CAN_IT_ERROR);
    }
    else
    {
        dev->notification_status = HAL_ERROR;
    }
    dev->notification_active = (dev->notification_status == HAL_OK);

    if(reset_status != HAL_OK)
    {
        dev->init_status = reset_status;
    }
    else if(dev->start_status != HAL_OK)
    {
        dev->init_status = dev->start_status;
    }
    else
    {
        dev->init_status = dev->notification_status;
    }

    if(dev->init_status == HAL_OK)
    {
        recovery_settled =
            canbus_tx_note_recovered_for_sequence(dev, service_sequence);
        if(!recovery_settled)
        {
            dev->init_status = HAL_BUSY; /* Task polling finishes settlement. */
        }
        else
        {
            /* Do not split the new-event check from either transport OR
             * application safety-state clearing. A BOFF after controller
             * settlement must win over the administrative recovery command;
             * otherwise a CLI-side post-return cleanup could erase that event
             * before the 10 Hz CAN task observes it. */
            taskENTER_CRITICAL();
            if((dev->busoff_event_sequence == service_sequence) &&
               !canbus_hardware_busoff(dev))
            {
                dev->tx_latched_inhibit = false;
                dev->busoff_window_start_tick = 0u;
                dev->busoff_window_count = 0u;
                for(uint8_t i = 0u; i < CANBUS_BUSOFF_WINDOW_SLOTS; i++)
                {
                    dev->busoff_recent_ticks[i] = 0u;
                }

                data->can_busoff_fault = false;
                data->can_recover_pending = false;
                data->can_error_code = HAL_CAN_ERROR_NONE;
                data->canbus_fault = false;
                data->can_authority_ready = false;
                data->can_authority_complete_generation_baseline =
                    dev->tx_scheduler.
                        protected_required_last_complete_generation;
                data->can_busoff_recovery_active = false;
                data->can_busoff_recovery_start_tick = 0u;
                data->can_busoff_recovery_state = (uint8_t)STATE_NULL;
                data->can_authority_refresh_pending = true;
                data->can_busoff_hard_fault_latched = false;
                data->can_busoff_policy_latch_reason =
                    AMS_CAN_POLICY_LATCH_NONE;
                canbus_increment_u32_sat(&data->can_recover_count);
                service_commit = true;
            }
            taskEXIT_CRITICAL();

            if(!service_commit)
            {
                dev->init_status = HAL_BUSY;
                /* canbus_tx_note_recovered_for_sequence() already created a
                 * fresh controller epoch. Restore pending-recovery state for
                 * the newer event rather than leaving transport refreshable. */
                canbus_tx_note_busoff(dev);
            }
            else
            {
                ams_fault_log_event(AMS_FAULT_LOG_CAN_RECOVERED, 0u,
                                    data->can_recover_count, 0u);
            }
        }
    }

    return dev->init_status;
}

static void canbus_latch_policy_fault(app_data_t *data,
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

    /* Immediate physical fail-low. The high-priority supervisor subsequently
     * incorporates the sticky CAN policy latch into hard_fault. */
    set_bms(false);
}

void canbus_poll_errors(canbus_device_t *dev, app_data_t *data)
{
    uint32_t err;
    uint32_t now;
    uint32_t busoff_event_tick;
    uint8_t busoff_event_state;
    uint32_t busoff_event_sequence;
    uint32_t new_busoff_events = 0u;
    uint32_t tx_irq_mask_new = 0u;
    uint32_t tx_hal_load_new = 0u;
    uint32_t charger_normal_load_new = 0u;
    uint32_t charger_shutdown_load_new = 0u;
    bool have_busoff_event = false;
    bool had_new_critical_load_error = false;
    bool had_new_detail_load_error = false;
    bool had_new_isr_error = false;

    if((dev == NULL) || (dev->hcan == NULL) || (data == NULL))
    {
        return;
    }

    taskENTER_CRITICAL();
    now = osKernelGetTickCount();
    if(dev->tx_phase == CANBUS_TX_RUNNING)
    {
        for(unsigned i = 0u; i < 3u; ++i)
        {
            const canbus_tx_mailbox_meta_t *meta = &dev->tx_mailbox_meta[i];
            if(meta->state == CANBUS_TX_MB_FREE) continue;
            uint32_t age = now - meta->loaded_tick;
            if(age > dev->tx_max_residence_ms) dev->tx_max_residence_ms = age;
            if(age >= AMS_CAN_ECU_HEARTBEAT_TIMEOUT_MS)
            {
                canbus_increment_u32_sat(&dev->tx_stall_count);
                canbus_begin_settlement(dev);
                break;
            }
        }
    }
    err = HAL_CAN_GetError(dev->hcan);
    if(dev->error_isr_pending)
    {
        err |= dev->error_isr_code;
        dev->error_isr_pending = false;
        dev->error_isr_code = HAL_CAN_ERROR_NONE;
        had_new_isr_error = true;
    }
    busoff_event_tick = now;
    busoff_event_state = (uint8_t)data->state;
    busoff_event_sequence = dev->busoff_event_sequence;
    new_busoff_events =
        busoff_event_sequence - dev->busoff_event_consumed_sequence;
    if(new_busoff_events != 0u)
    {
        busoff_event_tick = dev->busoff_event_tick;
        busoff_event_state = dev->busoff_event_state;
        dev->busoff_event_consumed_sequence = busoff_event_sequence;
        dev->busoff_event_pending = false;
        have_busoff_event = true;
    }

    /* ISR-written TX diagnostics use snapshot-and-ack semantics. Update each
     * reported watermark to exactly the value used for this poll while the CAN
     * ISR is masked; increments after this snapshot remain visible next poll
     * instead of being accidentally acknowledged without processing. */
    tx_irq_mask_new =
        dev->tx_irq_mask_error_count - dev->tx_irq_mask_error_reported;
    dev->tx_irq_mask_error_reported = dev->tx_irq_mask_error_count;

    tx_hal_load_new =
        dev->tx_hal_load_error_count - dev->tx_hal_load_error_reported;
    dev->tx_hal_load_error_reported = dev->tx_hal_load_error_count;

    had_new_critical_load_error =
        (dev->tx_hal_load_error_critical_count !=
         dev->tx_hal_load_error_critical_reported) ||
        (dev->tx_hal_load_error_protected_count !=
         dev->tx_hal_load_error_protected_reported);
    dev->tx_hal_load_error_critical_reported =
        dev->tx_hal_load_error_critical_count;
    dev->tx_hal_load_error_protected_reported =
        dev->tx_hal_load_error_protected_count;

    had_new_detail_load_error =
        dev->tx_hal_load_error_detail_count !=
        dev->tx_hal_load_error_detail_reported;
    dev->tx_hal_load_error_detail_reported =
        dev->tx_hal_load_error_detail_count;

    charger_normal_load_new =
        dev->tx_charger_normal_load_error_count -
        dev->tx_charger_normal_load_error_reported;
    dev->tx_charger_normal_load_error_reported =
        dev->tx_charger_normal_load_error_count;
    charger_shutdown_load_new =
        dev->tx_charger_shutdown_load_error_count -
        dev->tx_charger_shutdown_load_error_reported;
    dev->tx_charger_shutdown_load_error_reported =
        dev->tx_charger_shutdown_load_error_count;
    taskEXIT_CRITICAL();
    if(canbus_hardware_busoff(dev)) err |= HAL_CAN_ERROR_BOF;

#if AMS_HOST_TEST
    /* Compatibility only for legacy host harnesses with no register-backed
     * CAN instance. On target, shared IRQ entry owns BOFF identity.
     * Never synthesize from a hardware/sticky BOF observation here: a real SCE
     * can arrive just after the task snapshot and would otherwise be counted a
     * second time by this fallback. */
    if((dev->hcan->Instance == NULL) && !have_busoff_event &&
       ((err & HAL_CAN_ERROR_BOF) != 0u) &&
       !data->can_recover_pending && dev->tx_phase != CANBUS_TX_SETTLING)
    {
        canbus_record_busoff_event(dev, data, now, (uint8_t)data->state);
        taskENTER_CRITICAL();
        busoff_event_sequence = dev->busoff_event_sequence;
        new_busoff_events =
            busoff_event_sequence - dev->busoff_event_consumed_sequence;
        busoff_event_tick = dev->busoff_event_tick;
        busoff_event_state = dev->busoff_event_state;
        dev->busoff_event_consumed_sequence = busoff_event_sequence;
        dev->busoff_event_pending = false;
        taskEXIT_CRITICAL();
        have_busoff_event = (new_busoff_events != 0u);
    }
#endif

    if(tx_irq_mask_new != 0u)
    {
        canbus_add_u32_sat(&data->can_error_count, tx_irq_mask_new);
        data->can_last_error_tick = now;
        data->canbus_fault = true;
    }

    if(tx_hal_load_new != 0u)
    {
        canbus_add_u32_sat(&data->can_error_count, tx_hal_load_new);
        data->can_last_error_tick = now;
    }

    if(had_new_critical_load_error)
    {
        /* Critical/protected HAL-load failures are transport-health relevant.
         * The source frame remains pending; a full mailbox alone never reaches
         * this path because the pump calls HAL only with a reported free slot. */
        data->canbus_fault = true;
    }

    if(had_new_detail_load_error)
    {
        /* Detail loss is observable but never grants/revokes authority by
         * itself. A genuine controller error is handled separately below. */
    }

    if((charger_normal_load_new != 0u) ||
       (charger_shutdown_load_new != 0u))
    {
        charger_t *ccs = &data->board.charger;

        ccs->tx_fail = true;
        ccs->last_tx_status = HAL_ERROR;
        ccs->disable_reason_mask |= CHARGER_DISABLE_REASON_TX_FAIL;
        canbus_add_u32_sat(&ccs->tx_fail_count,
                           charger_normal_load_new +
                           charger_shutdown_load_new);
        canbus_add_u32_sat(&ccs->shutdown_tx_fail_count,
                           charger_shutdown_load_new);
        if(charger_shutdown_load_new != 0u)
        {
            ccs->last_shutdown_status = HAL_ERROR;
        }
        data->charger_fault = true;
        data->canbus_fault = true;
        const bool was_high = data->bms_state;
        set_bms(false);
        if(was_high)
            ams_fault_log_event(AMS_FAULT_LOG_BMS_CHARGER_TX_DROP, HAL_ERROR,
                                charger_normal_load_new, charger_shutdown_load_new);
    }

    if(have_busoff_event)
    {
        /* Event multiplicity comes from the ISR sequence delta. This is the
         * critical distinction from the old single pending boolean: three BOFF
         * transitions before one 10 Hz poll are accounted as three events. */
        canbus_add_u32_sat(&data->can_busoff_count, new_busoff_events);
        canbus_add_u32_sat(&data->can_error_count, new_busoff_events);
        data->can_last_error_tick = busoff_event_tick;
        data->can_error_code = err | HAL_CAN_ERROR_BOF;
        data->can_busoff_fault = true;
        data->can_recover_pending = true;
        data->canbus_fault = true;
        data->can_authority_ready = false;
        data->can_authority_refresh_pending = false;
        taskENTER_CRITICAL();
        data->can_authority_complete_generation_baseline =
            dev->tx_scheduler.protected_required_last_complete_generation;
        taskEXIT_CRITICAL();
        canbus_tx_note_busoff(dev);
        ams_fault_log_event(AMS_FAULT_LOG_CAN_BUS_OFF,
                            (new_busoff_events > UINT16_MAX) ? UINT16_MAX :
                                (uint16_t)new_busoff_events,
                            data->can_error_code, data->can_busoff_count);

        /* The ISR already owns immediate policy latching. Repeat these task
         * state side-effects only where they carry non-GPIO diagnostic state. */
        if(busoff_event_state == (uint8_t)STATE_CHARGE)
        {
            data->charger_fault = true;
            data->board.charger.communication_fail = true;
        }
#if AMS_HIL_REPLACE_ADBMS
        data->adbms_diag_fault = true;
#endif
        /* A newly observed BOFF event and recovery settlement are distinct
         * task iterations. This preserves the event boundary and prevents a
         * host/fast-recovery path from clearing the fault in the same poll. */
        return;
    }

    if((dev->start_status != HAL_OK) && (dev->hcan->Instance != NULL))
    {
        /* The bus was not free when CAN was started. The controller joins by
         * itself once it is; the HAL is left in ERROR and has to be started
         * again. Waiting for INAK here keeps the HAL's 10 ms wait out of the
         * task. The recovery below then resumes sending. */
        data->canbus_fault = true;
        data->can_authority_ready = false;
        data->can_recover_pending = true;
        CLEAR_BIT(dev->hcan->Instance->MCR, CAN_MCR_INRQ);
        if((dev->hcan->Instance->MSR & CAN_MSR_INAK) != 0u) return;
        dev->hcan->State = HAL_CAN_STATE_READY;
        if(canbus_start(dev) != HAL_OK) return;
    }

    /* HAL LISTENING is only software state. Hardware BOFF, outstanding TXRQ,
     * completion flags and software ownership must all settle before reset. */
    if(dev->busoff_event_sequence != dev->busoff_event_consumed_sequence)
    {
        /* An IRQ after the poll snapshot belongs to the next transaction. */
        return;
    }
    if(data->can_recover_pending || dev->tx_phase == CANBUS_TX_SETTLING)
    {
        uint32_t recovery_sequence;

        data->can_recover_pending = true;
        data->can_authority_ready = false;
        if(!dev->settlement_timed)
        {
            dev->settlement_start_tick = now;
            dev->settlement_timed = true;
        }
        /* Commit only events consumed by this poll. */
        recovery_sequence = busoff_event_sequence;
        if((dev->hcan->Instance != NULL) &&
           ((dev->hcan->Instance->IER & CAN_IT_TX_MAILBOX_EMPTY) == 0u))
        {
            dev->notification_active = HAL_CAN_ActivateNotification(
                dev->hcan, CAN_IT_TX_MAILBOX_EMPTY) == HAL_OK;
        }
        if(!canbus_hardware_busoff(dev) &&
           (dev->hcan->Instance == NULL || (dev->hcan->Instance->IER & CAN_IT_TX_MAILBOX_EMPTY)) &&
           canbus_tx_mailboxes_settled(dev) &&
           (HAL_CAN_GetState(dev->hcan) == HAL_CAN_STATE_LISTENING))
        {
            HAL_StatusTypeDef reset_status;
            bool recovery_commit = false;

            reset_status = HAL_CAN_ResetError(dev->hcan);
            if((reset_status == HAL_OK) &&
               canbus_tx_note_recovered_for_sequence(dev, recovery_sequence))
            {
                /* Mailbox/controller settlement and the task-visible recovery
                 * commit are separate only for the HAL operation itself. The
                 * final sequence/hardware check and all fault clearing occur
                 * atomically so a newly arrived SCE event cannot be erased. */
                taskENTER_CRITICAL();
                if((dev->busoff_event_sequence == recovery_sequence) &&
                   !canbus_hardware_busoff(dev))
                {
                    data->can_authority_complete_generation_baseline =
                        dev->tx_scheduler.
                            protected_required_last_complete_generation;
                    data->can_error_code = HAL_CAN_ERROR_NONE;
                    data->can_recover_pending = false;
                    canbus_increment_u32_sat(&data->can_recover_count);
                    if(dev->tx_latched_inhibit)
                    {
                        data->can_busoff_fault = true;
                        data->canbus_fault = true;
                    }
                    else
                    {
                        data->can_busoff_fault = false;
                        data->canbus_fault = false;
                    }
                    recovery_commit = true;
                }
                taskEXIT_CRITICAL();

                if(recovery_commit)
                {
                    ams_fault_log_event(AMS_FAULT_LOG_CAN_RECOVERED, 0u,
                                        data->can_recover_count,
                                        dev->tx_latched_inhibit ? 1u : 0u);
                }
                else
                {
                    /* A newer event won the race after controller settlement.
                     * Preserve it as pending recovery and never clear its fault. */
                    data->can_last_error_tick = now;
                    data->can_busoff_fault = true;
                    data->can_recover_pending = true;
                    data->canbus_fault = true;
                    data->can_authority_ready = false;
                    canbus_tx_note_busoff(dev);
                }
            }
            else
            {
                data->can_last_error_tick = now;
                data->canbus_fault = true;
            }
        }
        else
        {
            data->canbus_fault = true;
            (void)canbus_abort_mailboxes(dev->hcan,
                CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
        }
        if(data->can_recover_pending && dev->settlement_timed &&
           (uint32_t)(now - dev->settlement_start_tick) >= AMS_CAN_DISCHARGE_BUSOFF_HARD_FAULT_MS)
        {
            /* BMS_OK stays off until a reset or service recovery. Keep trying
             * the bus, so that the status frames can say why it is off. */
            dev->settlement_start_tick = now;
            canbus_increment_u32_sat(&dev->tx_settlement_timeout_count);
            if(!AMS_TEST_RELAXED || (data->state != STATE_DISCARGE))
            {
                canbus_latch_policy_fault(data, AMS_CAN_POLICY_LATCH_DISCHARGE_TIMEOUT);
            }
        }
        return;
    }

    if(dev->tx_latched_inhibit)
    {
        data->can_busoff_fault = true;
        data->canbus_fault = true;
        canbus_latch_policy_fault(data, AMS_CAN_POLICY_LATCH_TX_INHIBIT);
        return;
    }

    if(err != HAL_CAN_ERROR_NONE)
    {
        bool new_error_code = (err != data->can_error_code);
        if(new_error_code || had_new_isr_error)
        {
            /* One ISR observation may coalesce multiple controller events, but
             * it is still a new occurrence for diagnostics even when the HAL
             * error bits match the previous occurrence. */
            canbus_increment_u32_sat(&data->can_error_count);
        }
        /* Refresh the hold timer whenever the controller still presents an
         * error. Repeated identical ACK/bit errors must age from the most
         * recent observation, not the first code transition. */
        data->can_last_error_tick = now;
        data->can_error_code = err;
        data->canbus_fault = true;
        (void)HAL_CAN_ResetError(dev->hcan);
    }
    else if(data->canbus_fault &&
            ((uint32_t)(now - data->can_last_error_tick) >
             AMS_CAN_ERROR_SOFT_HOLD_MS))
    {
        data->can_error_code = HAL_CAN_ERROR_NONE;
        data->canbus_fault = false;
    }
}
