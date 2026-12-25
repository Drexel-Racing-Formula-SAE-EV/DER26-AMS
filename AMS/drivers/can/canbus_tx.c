/**
 * @file canbus_tx.c
 * @author Mahad Faisal* (current implementation, 2026)
 * @note First version by Cole Bardin (cab572@drexel.edu)
 * @brief Sending: building messages, the three mailboxes and their interrupts
 */
#include "drivers/can/canbus_internal.h"

static void canbus_note_hal_load_error_locked(canbus_device_t *dev,
                                               const ams_can_tx_frame_t *frame)
{
    if((dev == NULL) || (frame == NULL))
    {
        return;
    }

    canbus_increment_u32_sat(&dev->tx_hal_load_error_count);
    switch(frame->tx_class)
    {
    case AMS_CAN_TX_CLASS_CRITICAL:
        canbus_increment_u32_sat(&dev->tx_hal_load_error_critical_count);
        break;
    case AMS_CAN_TX_CLASS_PROTECTED_REQUIRED:
    case AMS_CAN_TX_CLASS_PROTECTED_ADVISORY:
        canbus_increment_u32_sat(&dev->tx_hal_load_error_protected_count);
        break;
    case AMS_CAN_TX_CLASS_DETAIL:
    default:
        canbus_increment_u32_sat(&dev->tx_hal_load_error_detail_count);
        break;
    }

    if(frame->source_tag == CANBUS_TX_TAG_CHARGER_NORMAL)
    {
        canbus_increment_u32_sat(&dev->tx_charger_normal_load_error_count);
    }
    else if(frame->source_tag == CANBUS_TX_TAG_CHARGER_SHUTDOWN)
    {
        canbus_increment_u32_sat(&dev->tx_charger_shutdown_load_error_count);
    }

    dev->tx_last_hal_load_error_source_tag = frame->source_tag;
    dev->tx_last_hal_load_error_class = frame->tx_class;
    /* Preserve recovery intent even when another HAL error shares this poll. */
    canbus_begin_settlement(dev);
}



static void canbus_tx_note_charger_complete_from_isr(
    const canbus_tx_mailbox_meta_t *meta);
static void canbus_tx_abort_stale(canbus_device_t *dev);

static uint8_t canbus_mailbox_index_from_mask(uint32_t mailbox)
{
    if(mailbox == CAN_TX_MAILBOX0) return 0u;
    if(mailbox == CAN_TX_MAILBOX1) return 1u;
    if(mailbox == CAN_TX_MAILBOX2) return 2u;
    return 0xFFu;
}

static ams_can_tx_class_t canbus_classify_frame(uint32_t ide, uint32_t id)
{
    if(ide == CAN_ID_EXT)
    {
        return AMS_CAN_TX_CLASS_CRITICAL;
    }
    if((id >= AMS_ECU_CAN_ID_STATUS) &&
       (id <= AMS_ECU_CAN_ID_SOP_ENVELOPE))
    {
        return AMS_CAN_TX_CLASS_PROTECTED_REQUIRED;
    }
    if((id >= AMS_ECU_CAN_ID_STRATEGY_STATUS) &&
       (id <= AMS_ECU_CAN_ID_CURRENT_DIAG))
    {
        return AMS_CAN_TX_CLASS_PROTECTED_ADVISORY;
    }
    return AMS_CAN_TX_CLASS_DETAIL;
}

uint32_t canbus_tx_next_generation(canbus_device_t *dev)
{
    if(dev == NULL)
    {
        return 0u;
    }
    dev->tx_generation_counter++;
    if(dev->tx_generation_counter == 0u)
    {
        dev->tx_generation_counter = 1u;
    }
    return dev->tx_generation_counter;
}

HAL_StatusTypeDef canbus_tx_build_begin(canbus_device_t *dev,
                                        canbus_tx_build_kind_t kind,
                                        uint32_t generation,
                                        uint32_t publish_tick,
                                        uint16_t source_tag)
{
    if((dev == NULL) || (kind == CANBUS_TX_BUILD_NONE) ||
       dev->tx_builder.active)
    {
        return HAL_ERROR;
    }

    memset(&dev->tx_builder, 0, sizeof(dev->tx_builder));
    dev->tx_builder.controller_epoch = dev->tx_scheduler.controller_epoch;
    dev->tx_builder.active = true;
    dev->tx_builder.kind = kind;
    dev->tx_builder.generation = generation;
    dev->tx_builder.publish_tick = publish_tick;
    dev->tx_builder.source_tag = source_tag;
    return HAL_OK;
}

HAL_StatusTypeDef canbus_tx_build_append(canbus_device_t *dev,
                                         uint32_t ide,
                                         uint32_t id,
                                         const uint8_t payload[8])
{
    ams_can_tx_frame_t *frame;
    ams_can_tx_class_t tx_class;

    if((dev == NULL) || (payload == NULL) || !dev->tx_builder.active)
    {
        return HAL_ERROR;
    }

    uint16_t build_limit = CANBUS_TX_BUILD_MAX_FRAMES;
    if(dev->tx_builder.kind == CANBUS_TX_BUILD_CRITICAL)
    {
        build_limit = AMS_CAN_TX_CRITICAL_MAX_FRAMES;
    }
    else if(dev->tx_builder.kind == CANBUS_TX_BUILD_PROTECTED)
    {
        build_limit = AMS_CAN_TX_PROTECTED_MAX_FRAMES;
    }

    if(dev->tx_builder.frame_count >= build_limit)
    {
        canbus_increment_u32_sat(&dev->tx_build_overflow_count);
        if((dev->tx_builder.kind == CANBUS_TX_BUILD_DETAIL) ||
           (dev->tx_builder.kind == CANBUS_TX_BUILD_TUNING))
        {
            canbus_increment_u32_sat(&dev->tx_build_detail_overflow_count);
        }
        return HAL_ERROR;
    }

    tx_class = canbus_classify_frame(ide, id);
    if(((dev->tx_builder.kind == CANBUS_TX_BUILD_CRITICAL) &&
        (tx_class != AMS_CAN_TX_CLASS_CRITICAL)) ||
       ((dev->tx_builder.kind == CANBUS_TX_BUILD_PROTECTED) &&
        (tx_class != AMS_CAN_TX_CLASS_PROTECTED_REQUIRED) &&
        (tx_class != AMS_CAN_TX_CLASS_PROTECTED_ADVISORY)) ||
       (((dev->tx_builder.kind == CANBUS_TX_BUILD_DETAIL) ||
         (dev->tx_builder.kind == CANBUS_TX_BUILD_TUNING)) &&
        (tx_class != AMS_CAN_TX_CLASS_DETAIL)))
    {
        canbus_increment_u32_sat(&dev->tx_build_class_reject_count);
        return HAL_ERROR;
    }

    ams_can_tx_detail_generation_t *slot =
        &dev->tx_scheduler.detail[dev->tx_scheduler.staging_slot];
    slot->state[dev->tx_builder.frame_count] = AMS_CAN_TX_FRAME_PENDING;
    frame = &slot->frames[dev->tx_builder.frame_count++];
    memset(frame, 0, sizeof(*frame));
    frame->id = id;
    frame->ide = ide;
    frame->dlc = DATALEN;
    frame->tx_class = tx_class;
    frame->source_tag = dev->tx_builder.source_tag;
    frame->request_id = dev->tx_builder.request_id;
    memcpy(frame->data, payload, DATALEN);
    return HAL_OK;
}

void canbus_tx_build_cancel(canbus_device_t *dev)
{
    if(dev != NULL)
    {
        memset(&dev->tx_builder, 0, sizeof(dev->tx_builder));
    }
}

static bool canbus_tx_claim_task(canbus_device_t *dev)
{
    bool claimed = false;
    taskENTER_CRITICAL();
    canbus_increment_u32_sat(&dev->tx_pump_kick_count);
    if(dev->tx_pump_busy)
    {
        dev->tx_kick_pending = true;
        canbus_increment_u32_sat(&dev->tx_pump_deferred_kick_count);
    }
    else
    {
        dev->tx_pump_busy = true;
        claimed = true;
    }
    taskEXIT_CRITICAL();
    return claimed;
}

static bool canbus_tx_claim_isr(canbus_device_t *dev)
{
    bool claimed = false;
    UBaseType_t mask = CANBUS_ISR_ENTER_CRITICAL();
    canbus_increment_u32_sat(&dev->tx_pump_kick_count);
    if(dev->tx_pump_busy)
    {
        dev->tx_kick_pending = true;
        canbus_increment_u32_sat(&dev->tx_pump_deferred_kick_count);
    }
    else
    {
        dev->tx_pump_busy = true;
        claimed = true;
    }
    CANBUS_ISR_EXIT_CRITICAL(mask);
    return claimed;
}

static bool canbus_tx_release_or_reloop_task(canbus_device_t *dev)
{
    bool reloop;
    taskENTER_CRITICAL();
    reloop = dev->tx_kick_pending;
    if(reloop)
    {
        dev->tx_kick_pending = false;
    }
    else
    {
        dev->tx_pump_busy = false;
    }
    taskEXIT_CRITICAL();
    return reloop;
}

static bool canbus_tx_release_or_reloop_isr(canbus_device_t *dev)
{
    bool reloop;
    UBaseType_t mask = CANBUS_ISR_ENTER_CRITICAL();
    reloop = dev->tx_kick_pending;
    if(reloop)
    {
        dev->tx_kick_pending = false;
    }
    else
    {
        dev->tx_pump_busy = false;
    }
    CANBUS_ISR_EXIT_CRITICAL(mask);
    return reloop;
}

static void canbus_tx_fill_header(CAN_TxHeaderTypeDef *header,
                                  const ams_can_tx_frame_t *frame)
{
    memset(header, 0, sizeof(*header));
    header->IDE = frame->ide;
    header->RTR = CAN_RTR_DATA;
    header->DLC = frame->dlc;
    header->TransmitGlobalTime = DISABLE;
    if(frame->ide == CAN_ID_EXT)
    {
        header->ExtId = frame->id;
    }
    else
    {
        header->StdId = frame->id;
    }
}

static bool canbus_tx_tme_irq_disable(canbus_device_t *dev)
{
    if((dev == NULL) || (dev->hcan == NULL))
    {
        return false;
    }
    if(HAL_CAN_DeactivateNotification(dev->hcan, CAN_IT_TX_MAILBOX_EMPTY) != HAL_OK)
    {
        canbus_increment_u32_sat(&dev->tx_irq_mask_error_count);
        canbus_begin_settlement(dev);
        return false;
    }
    return true;
}

static bool canbus_tx_tme_irq_restore(canbus_device_t *dev)
{
    if((dev == NULL) || (dev->hcan == NULL))
    {
        return false;
    }
    if(HAL_CAN_ActivateNotification(dev->hcan, CAN_IT_TX_MAILBOX_EMPTY) != HAL_OK)
    {
        canbus_increment_u32_sat(&dev->tx_irq_mask_error_count);
        /* Losing mailbox-complete notification would strand scheduler state.
         * Stop application TX; task-context recovery/manual service can safely
         * re-arm the controller instead of continuing half-observed. */
        canbus_begin_settlement(dev);
        return false;
    }
    return true;
}

static void canbus_tx_load_failed_locked(canbus_device_t *dev,
                                         const ams_can_tx_token_t *token,
                                         const ams_can_tx_frame_t *frame)
{
    ams_can_tx_load_failed(&dev->tx_scheduler, token);
    canbus_note_hal_load_error_locked(dev, frame);
}

/* TSR completion bits are write-one-to-clear. Never read/modify/write TSR
 * when requesting an abort, even with TX interrupts masked. */
static uint32_t canbus_abort_command(uint32_t mask)
{
    uint32_t command = 0u;
    if(mask & CAN_TX_MAILBOX0) command |= CAN_TSR_ABRQ0;
    if(mask & CAN_TX_MAILBOX1) command |= CAN_TSR_ABRQ1;
    if(mask & CAN_TX_MAILBOX2) command |= CAN_TSR_ABRQ2;
    return command;
}

HAL_StatusTypeDef canbus_abort_mailboxes(CAN_HandleTypeDef *hcan, uint32_t mask)
{
    uint32_t command = canbus_abort_command(mask);
    if(command == 0u) return HAL_ERROR;
#if AMS_HOST_TEST
    return HAL_CAN_AbortTxRequest(hcan, mask);
#else
    if(hcan->Instance == NULL ||
       (hcan->State != HAL_CAN_STATE_LISTENING && hcan->State != HAL_CAN_STATE_READY))
        return HAL_ERROR;
    hcan->Instance->TSR = command;
    return HAL_OK;
#endif
}

bool canbus_hardware_busoff(const canbus_device_t *dev)
{
#if AMS_HOST_TEST
    /* The existing synchronous host harness has no register instance. */
    if(dev->hcan->Instance == NULL)
    {
        return false; /* Synchronous legacy harness has no hardware BOFF. */
    }
#endif
    return (dev->hcan->Instance->ESR & CAN_ESR_BOFF) != 0u;
}

/* HAL_CAN_AddTxMessage chooses from hardware-empty mailboxes alone. A mailbox
 * can become empty before its completion callback retires the old token, even
 * between a task-side check and HAL's TSR read. Select one fixed mailbox using
 * BOTH hardware flags and software ownership, then write that exact mailbox.
 * The register encoding is the same as the bundled STM32F7 HAL. */
static HAL_StatusTypeDef canbus_tx_add_owned(canbus_device_t *dev,
                                            const CAN_TxHeaderTypeDef *header,
                                            const uint8_t data[8],
                                            uint32_t *mailbox)
{
#if AMS_HOST_TEST
    if(dev->hcan->Instance == NULL)
    {
        return HAL_CAN_AddTxMessage(dev->hcan, header, data, mailbox);
    }
#endif
    if(HAL_CAN_GetState(dev->hcan) != HAL_CAN_STATE_LISTENING)
    {
        return HAL_ERROR;
    }
    if(dev->tx_phase != CANBUS_TX_RUNNING || canbus_hardware_busoff(dev))
    {
        return HAL_BUSY;
    }
    uint32_t tsr = dev->hcan->Instance->TSR;
    for(uint8_t i = 0u; i < 3u; i++)
    {
        if((dev->tx_mailbox_meta[i].state != CANBUS_TX_MB_FREE) ||
           ((tsr & (CAN_TSR_TME0 << i)) == 0u) ||
           ((tsr & (CAN_TSR_RQCP0 << (8u * i))) != 0u))
        {
            continue;
        }
        CAN_TxMailBox_TypeDef *mb = &dev->hcan->Instance->sTxMailBox[i];
        mb->TIR = (header->IDE == CAN_ID_STD) ?
            (header->StdId << CAN_TI0R_STID_Pos) :
            ((header->ExtId << CAN_TI0R_EXID_Pos) | CAN_ID_EXT);
        mb->TDTR = header->DLC;
        mb->TDLR = (uint32_t)data[0] | ((uint32_t)data[1] << 8u) |
                   ((uint32_t)data[2] << 16u) | ((uint32_t)data[3] << 24u);
        mb->TDHR = (uint32_t)data[4] | ((uint32_t)data[5] << 8u) |
                   ((uint32_t)data[6] << 16u) | ((uint32_t)data[7] << 24u);
        *mailbox = CAN_TX_MAILBOX0 << i;
        mb->TIR |= CAN_TI0R_TXRQ;
        return HAL_OK;
    }
    return HAL_BUSY; /* Pending completions are congestion, not a load fault. */
}

/* Load one already-reserved scheduler frame. Ordinary traffic masks only the
 * bxCAN TX-mailbox-empty notification across the fixed-mailbox write and
 * metadata commit, closing the "TX completes before mailbox metadata exists"
 * race while leaving unrelated interrupts serviceable. A task-context charger
 * frame adds one short FreeRTOS critical section around its final fail-safe
 * revalidation and TXRQ write so a higher-priority state transition cannot
 * make a just-built ENABLE command stale at the hardware-load boundary. */
static void canbus_charger_fail_safe_at_load(ams_can_tx_frame_t *frame)
{
    if((frame == NULL) ||
       (frame->source_tag != CANBUS_TX_TAG_CHARGER_NORMAL &&
        frame->source_tag != CANBUS_TX_TAG_CHARGER_SHUTDOWN))
    {
        return;
    }

    /* A charger enable decision is built in task context, but the higher-
     * priority safety supervisor can change state after the scheduler commit
     * and before the frame reaches bxCAN. Revalidate at the actual hardware
     * load boundary. State transitions and BMS fail-low updates are serialized
     * with this check by the task critical section below; ISR pump execution
     * cannot be preempted by a task.
     *
     * An already-loaded frame can still win the unavoidable hardware abort/
     * transmit race, which is why state exit also sends the repeated zero-
     * demand shutdown burst. This guard prevents software from loading a new
     * stale enable after the transition has become visible. */
    if(frame->source_tag == CANBUS_TX_TAG_CHARGER_SHUTDOWN ||
       frame->data[4] != CHARGER_CMD_ENABLE ||
       (((uint32_t)frame->data[0] << 8) | frame->data[1]) > CHARGE_MAX_VOLTAGE_DECIV ||
       (((uint32_t)frame->data[2] << 8) | frame->data[3]) > CHARGE_MAX_CURRENT_DECIA ||
       app.voltage_usable_cell_count != AMS_PACK_SERIES_CELLS ||
       AMS_VEHICLE_ONLY_BUILD || !AMS_PROFILE_BMS_RUNTIME_AUTHORITY_ALLOWED ||
       (app.state != STATE_CHARGE) || !app.bms_state ||
       app.hard_fault || app.state_transition_in_progress ||
       app.bms_output_inhibit || app.can_authority_refresh_pending ||
       app.task_heartbeat_fault || app.fuse_fault || app.adbms_diag_fault ||
       !app.imd_valid || !app.imd_ok || app.imd_fault ||
       !charger_rx_fresh(&app.board.charger, osKernelGetTickCount()) ||
       charger_status_inhibit(&app.board.charger) ||
       !AMS_CHARGE_OWC_OK(&app) ||
#if AMS_BUILD_PROFILE == AMS_PROFILE_CHARGE_REVIEW
       !app.charger_output_enabled || !app.board.charger.charge_ready_seen ||
       !ams_charge_voltage_fresh(&app, osKernelGetTickCount()) ||
       !ams_charge_current_fresh(&app, osKernelGetTickCount()) ||
#endif
       !app.voltage_valid || app.voltage_fault || app.charge_voltage_stop ||
       !ams_temperature_authority_fresh(&app, osKernelGetTickCount()) ||
       app.temp_charge_stop ||
       !app.current_valid || app.current_fault ||
       app.charger_fault ||
       app.board.charger.shutdown_pending || app.board.charger.tx_fail)
    {
        frame->data[0] = 0u;
        frame->data[1] = 0u;
        frame->data[2] = 0u;
        frame->data[3] = 0u;
        frame->data[4] = CHARGER_CMD_DISABLE;
    }
}

/* Mailbox ownership exclusion also protects this copy of the guarded frame. */
static void canbus_record_charger_mailbox(const canbus_device_t *dev,
                                         const ams_can_tx_frame_t *frame,
                                         uint32_t tick)
{
    if(dev != &app.board.canbus ||
       (frame->source_tag != CANBUS_TX_TAG_CHARGER_NORMAL &&
        frame->source_tag != CANBUS_TX_TAG_CHARGER_SHUTDOWN))
        return;

    app.board.charger.mailbox_sample = (charger_mailbox_sample_t){
        .tick = tick,
        .controller_epoch = dev->tx_scheduler.controller_epoch,
        .voltage_deciv = (uint16_t)(((uint16_t)frame->data[0] << 8) | frame->data[1]),
        .current_decia = (uint16_t)(((uint16_t)frame->data[2] << 8) | frame->data[3]),
        .command = frame->data[4],
        .valid = true,
    };
}

static bool canbus_tx_load_reserved(canbus_device_t *dev,
                                    bool from_isr,
                                    const ams_can_tx_token_t *token,
                                    const ams_can_tx_frame_t *frame)
{
    CAN_TxHeaderTypeDef header;
    ams_can_tx_frame_t load_frame;
    uint32_t mailbox = 0u;
    HAL_StatusTypeDef status;

    if((dev == NULL) || (token == NULL) || (frame == NULL))
    {
        return false;
    }

    if(!canbus_tx_tme_irq_disable(dev))
    {
        if(from_isr)
        {
            UBaseType_t mask = CANBUS_ISR_ENTER_CRITICAL();
            canbus_tx_load_failed_locked(dev, token, frame);
            CANBUS_ISR_EXIT_CRITICAL(mask);
        }
        else
        {
            taskENTER_CRITICAL();
            canbus_tx_load_failed_locked(dev, token, frame);
            taskEXIT_CRITICAL();
        }
        return false;
    }

    load_frame = *frame;
    if(from_isr)
    {
        /* Task-owned state is stable for the duration of this ISR. */
        canbus_charger_fail_safe_at_load(&load_frame);
        canbus_tx_fill_header(&header, &load_frame);
        status = canbus_tx_add_owned(dev, &header, load_frame.data, &mailbox);
    }
    else
    {
        /* Keep the final charger-authority check and bxCAN mailbox load in one
         * task critical section so the higher-priority safety supervisor cannot
         * transition out of CHARGE between those two operations. HAL CAN load
         * is bounded register work and TME callbacks are already masked here. */
        taskENTER_CRITICAL();
        canbus_charger_fail_safe_at_load(&load_frame);
        canbus_tx_fill_header(&header, &load_frame);
        status = canbus_tx_add_owned(dev, &header, load_frame.data, &mailbox);
        taskEXIT_CRITICAL();
    }
    if(status != HAL_OK)
    {
        (void)canbus_tx_tme_irq_restore(dev);
        if(from_isr)
        {
            UBaseType_t mask = CANBUS_ISR_ENTER_CRITICAL();
            ams_can_tx_load_failed(&dev->tx_scheduler, token);
            if(status != HAL_BUSY) canbus_note_hal_load_error_locked(dev, frame);
            CANBUS_ISR_EXIT_CRITICAL(mask);
        }
        else
        {
            taskENTER_CRITICAL();
            ams_can_tx_load_failed(&dev->tx_scheduler, token);
            if(status != HAL_BUSY) canbus_note_hal_load_error_locked(dev, frame);
            taskEXIT_CRITICAL();
        }
        return false;
    }

#if AMS_HOST_TEST
    if(dev->hcan->Instance == NULL)
    {
        /* Legacy synchronous host mode. Register-backed tests use the target
         * ownership and callback path below. */
        taskENTER_CRITICAL();
        ams_can_tx_mark_loaded(&dev->tx_scheduler, token);
        canbus_record_charger_mailbox(dev, &load_frame, osKernelGetTickCount());
        ams_can_tx_mark_complete(&dev->tx_scheduler, token, true, osKernelGetTickCount());
        taskEXIT_CRITICAL();
        canbus_tx_mailbox_meta_t host_meta = {0};
        host_meta.source_tag = frame->source_tag;
        host_meta.request_id = frame->request_id;
        host_meta.token = *token;
        canbus_tx_note_charger_complete_from_isr(&host_meta);
        canbus_increment_u32_sat(&dev->tx_complete_count);
        (void)canbus_tx_tme_irq_restore(dev);
        return true;
    }
#endif
    bool abort_after_load = false;
    bool epoch_valid = false;
    uint8_t index = canbus_mailbox_index_from_mask(mailbox);
    if(index >= 3u)
    {
        /* HAL accepted a frame but returned an impossible mailbox selector.
         * Do not retransmit the source frame blindly because it may already be
         * on the wire. Suspend application TX and let task-context recovery
         * reset the controller epoch. */
        canbus_increment_u32_sat(&dev->tx_hal_load_error_count);
        canbus_begin_settlement(dev);
        (void)canbus_tx_tme_irq_restore(dev);
        return false;
    }

    uint32_t loaded_tick = from_isr ? CANBUS_ISR_TICK() : osKernelGetTickCount();
    if(from_isr)
    {
        UBaseType_t mask = CANBUS_ISR_ENTER_CRITICAL();
        epoch_valid = (token->controller_epoch == dev->tx_scheduler.controller_epoch);
        if(epoch_valid)
        {
            /* RESERVED is a brief metadata transition while TME callbacks are
             * masked. No callback can observe partially-written ownership. */
            dev->tx_mailbox_meta[index].state = CANBUS_TX_MB_RESERVED;
            dev->tx_mailbox_meta[index].token = *token;
            dev->tx_mailbox_meta[index].can_id = frame->id;
            dev->tx_mailbox_meta[index].loaded_tick = loaded_tick;
            dev->tx_mailbox_meta[index].tx_class = frame->tx_class;
            dev->tx_mailbox_meta[index].source_tag = frame->source_tag;
            dev->tx_mailbox_meta[index].request_id = frame->request_id;
            dev->tx_mailbox_meta[index].controller_epoch =
                dev->tx_scheduler.controller_epoch;
            ams_can_tx_mark_loaded(&dev->tx_scheduler, token);
            canbus_record_charger_mailbox(dev, &load_frame, loaded_tick);
            dev->tx_mailbox_meta[index].state = CANBUS_TX_MB_LOADED;
            abort_after_load = dev->tx_phase != CANBUS_TX_RUNNING || ams_can_tx_token_requires_abort(
                &dev->tx_scheduler, token);
            if(abort_after_load)
            {
                dev->tx_mailbox_meta[index].state = CANBUS_TX_MB_ABORT_REQUESTED;
                ams_can_tx_mark_abort_requested(&dev->tx_scheduler, token);
                canbus_increment_u32_sat(&dev->tx_abort_request_count);
            }
        }
        CANBUS_ISR_EXIT_CRITICAL(mask);
    }
    else
    {
        taskENTER_CRITICAL();
        epoch_valid = (token->controller_epoch == dev->tx_scheduler.controller_epoch);
        if(epoch_valid)
        {
            dev->tx_mailbox_meta[index].state = CANBUS_TX_MB_RESERVED;
            dev->tx_mailbox_meta[index].token = *token;
            dev->tx_mailbox_meta[index].can_id = frame->id;
            dev->tx_mailbox_meta[index].loaded_tick = loaded_tick;
            dev->tx_mailbox_meta[index].tx_class = frame->tx_class;
            dev->tx_mailbox_meta[index].source_tag = frame->source_tag;
            dev->tx_mailbox_meta[index].request_id = frame->request_id;
            dev->tx_mailbox_meta[index].controller_epoch =
                dev->tx_scheduler.controller_epoch;
            ams_can_tx_mark_loaded(&dev->tx_scheduler, token);
            canbus_record_charger_mailbox(dev, &load_frame, loaded_tick);
            dev->tx_mailbox_meta[index].state = CANBUS_TX_MB_LOADED;
            abort_after_load = dev->tx_phase != CANBUS_TX_RUNNING || ams_can_tx_token_requires_abort(
                &dev->tx_scheduler, token);
            if(abort_after_load)
            {
                dev->tx_mailbox_meta[index].state = CANBUS_TX_MB_ABORT_REQUESTED;
                ams_can_tx_mark_abort_requested(&dev->tx_scheduler, token);
                canbus_increment_u32_sat(&dev->tx_abort_request_count);
            }
        }
        taskEXIT_CRITICAL();
    }

    if(!epoch_valid)
    {
        /* A changed epoch must not leave an unowned hardware request alive. */
        (void)canbus_abort_mailboxes(dev->hcan, mailbox);
        canbus_begin_settlement(dev);
        (void)canbus_tx_tme_irq_restore(dev);
        return false;
    }

    /* If this generation became stale or TX was suspended while the frame was
     * RESERVED, request abort before re-enabling TME
     * callbacks. This prevents a completion callback from freeing/reusing the
     * mailbox between our stale check and the abort request. */
    if(abort_after_load)
    {
        HAL_StatusTypeDef abort_status = canbus_abort_mailboxes(dev->hcan, mailbox);
        if(abort_status != HAL_OK)
        {
            if(from_isr)
            {
                UBaseType_t mask = CANBUS_ISR_ENTER_CRITICAL();
                if(dev->tx_mailbox_meta[index].state == CANBUS_TX_MB_ABORT_REQUESTED)
                {
                    dev->tx_mailbox_meta[index].state = CANBUS_TX_MB_LOADED;
                    ams_can_tx_mark_abort_failed(&dev->tx_scheduler, token);
                    canbus_increment_u32_sat(&dev->tx_abort_request_fail_count);
                }
                CANBUS_ISR_EXIT_CRITICAL(mask);
            }
            else
            {
                taskENTER_CRITICAL();
                if(dev->tx_mailbox_meta[index].state == CANBUS_TX_MB_ABORT_REQUESTED)
                {
                    dev->tx_mailbox_meta[index].state = CANBUS_TX_MB_LOADED;
                    ams_can_tx_mark_abort_failed(&dev->tx_scheduler, token);
                    canbus_increment_u32_sat(&dev->tx_abort_request_fail_count);
                }
                taskEXIT_CRITICAL();
            }
        }
    }

    (void)canbus_tx_tme_irq_restore(dev);
    return true;
}

static void canbus_tx_pump_owned(canbus_device_t *dev, bool from_isr)
{
    for(;;)
    {
        while(dev->tx_phase == CANBUS_TX_RUNNING && !dev->tx_latched_inhibit &&
              !canbus_hardware_busoff(dev) &&
              (HAL_CAN_GetTxMailboxesFreeLevel(dev->hcan) > 0u))
        {
            ams_can_tx_token_t token;
            ams_can_tx_frame_t frame;
            bool have_frame;

            if(from_isr)
            {
                UBaseType_t mask = CANBUS_ISR_ENTER_CRITICAL();
                have_frame = ams_can_tx_reserve_next(&dev->tx_scheduler,
                                                     &token, &frame);
                CANBUS_ISR_EXIT_CRITICAL(mask);
            }
            else
            {
                taskENTER_CRITICAL();
                have_frame = ams_can_tx_reserve_next(&dev->tx_scheduler,
                                                     &token, &frame);
                taskEXIT_CRITICAL();
            }
            if(!have_frame)
            {
                break;
            }

            if(!canbus_tx_load_reserved(dev, from_isr, &token, &frame))
            {
                /* Source remains PENDING on ordinary HAL load failure. Avoid
                 * spinning inside one task/ISR invocation; a later kick or
                 * controller recovery will retry the newest state. */
                break;
            }
        }

        if(from_isr)
        {
            if(!canbus_tx_release_or_reloop_isr(dev))
            {
                break;
            }
        }
        else if(!canbus_tx_release_or_reloop_task(dev))
        {
            break;
        }
    }
}

void canbus_tx_kick(canbus_device_t *dev)
{
    if((dev == NULL) || (dev->hcan == NULL))
    {
        return;
    }
    /* The transmitter has one owner at a time and its interrupt is masked while
     * a mailbox is loaded. A task preempted in here would stop every AMS frame
     * until it ran again, so load the (at most three) mailboxes in one go. */
    taskENTER_CRITICAL();
    if(canbus_tx_claim_task(dev))
    {
        canbus_tx_pump_owned(dev, false);
    }
    taskEXIT_CRITICAL();
}

/* Newest-value-wins send for one periodic frame. Ignored until the CAN task has
 * started the controller, so a higher-priority task may call it at any time. */
bool canbus_tx_fast(canbus_device_t *dev, uint32_t id, const uint8_t data[8])
{
    if((dev == NULL) || !dev->started)
    {
        return false;
    }
    taskENTER_CRITICAL();
    const bool queued = ams_can_tx_push_fast(&dev->tx_scheduler, id, data);
    taskEXIT_CRITICAL();
    if(queued)
    {
        canbus_tx_kick(dev);
    }
    return queued;
}

bool canbus_tx_aux(canbus_device_t *dev, uint32_t id, const uint8_t data[8])
{
    if(dev == NULL)
    {
        return false;
    }
    taskENTER_CRITICAL();
    const bool queued = ams_can_tx_push_aux(&dev->tx_scheduler, id, data);
    taskEXIT_CRITICAL();
    /* For the log. A frame that leaves in between makes it one too small. */
    const uint16_t waits = (uint16_t)((dev->tx_scheduler.aux_head + AMS_CAN_TX_AUX_DEPTH -
                                       dev->tx_scheduler.aux_tail) % AMS_CAN_TX_AUX_DEPTH);
    if(waits > dev->tx_aux_most) dev->tx_aux_most = waits;
    if(!queued) dev->tx_aux_full_count++;
    if(queued)
    {
        canbus_tx_kick(dev);
    }
    return queued;
}

static void canbus_tx_kick_from_isr(canbus_device_t *dev)
{
    if((dev == NULL) || (dev->hcan == NULL))
    {
        return;
    }
    if(canbus_tx_claim_isr(dev))
    {
        canbus_tx_pump_owned(dev, true);
    }
}

HAL_StatusTypeDef canbus_tx_build_commit(canbus_device_t *dev,
                                         uint16_t required_count)
{
    bool ok = false;
    uint32_t stale_generation = 0u;

    if((dev == NULL) || !dev->tx_builder.active ||
       (dev->tx_builder.frame_count == 0u))
    {
        return HAL_ERROR;
    }

    taskENTER_CRITICAL();
    if(dev->tx_builder.controller_epoch != dev->tx_scheduler.controller_epoch)
    {
        taskEXIT_CRITICAL();
        canbus_tx_build_cancel(dev);
        return HAL_ERROR;
    }
    switch(dev->tx_builder.kind)
    {
    case CANBUS_TX_BUILD_CRITICAL:
        ok = ams_can_tx_publish_critical(&dev->tx_scheduler,
                                         dev->tx_builder.generation,
                                         dev->tx_builder.publish_tick,
                                         ams_can_tx_staging(&dev->tx_scheduler),
                                         dev->tx_builder.frame_count);
        break;
    case CANBUS_TX_BUILD_PROTECTED:
        ok = ams_can_tx_publish_protected(&dev->tx_scheduler,
                                          dev->tx_builder.generation,
                                          dev->tx_builder.publish_tick,
                                          ams_can_tx_staging(&dev->tx_scheduler),
                                          dev->tx_builder.frame_count,
                                          required_count,
                                          &stale_generation);
        break;
    case CANBUS_TX_BUILD_DETAIL:
        ok = ams_can_tx_publish_detail(&dev->tx_scheduler,
                                       dev->tx_builder.generation,
                                       dev->tx_builder.publish_tick,
                                       ams_can_tx_staging(&dev->tx_scheduler),
                                       dev->tx_builder.frame_count);
        break;
    case CANBUS_TX_BUILD_TUNING:
        ok = ams_can_tx_publish_tuning(&dev->tx_scheduler,
                                       dev->tx_builder.generation,
                                       dev->tx_builder.publish_tick,
                                       ams_can_tx_staging(&dev->tx_scheduler),
                                       dev->tx_builder.frame_count);
        break;
    default:
        break;
    }
    taskEXIT_CRITICAL();

    memset(&dev->tx_builder, 0, sizeof(dev->tx_builder));
    if(!ok)
    {
        canbus_increment_u32_sat(&dev->tx_build_commit_reject_count);
        return HAL_ERROR;
    }

    canbus_tx_abort_stale(dev);
    canbus_tx_kick(dev);
    return HAL_OK;
}

static void canbus_tx_abort_stale(canbus_device_t *dev)
{
    uint32_t abort_mask = 0u;

    if((dev == NULL) || (dev->hcan == NULL))
    {
        return;
    }

    /* Keep TX-complete/abort callbacks from freeing and reusing a mailbox
     * between the metadata transition and canbus_abort_mailboxes(). RX/error
     * interrupts remain enabled; this is not a global critical section. */
    if(!canbus_tx_tme_irq_disable(dev))
    {
        return;
    }

    taskENTER_CRITICAL();
    for(uint8_t i = 0u; i < 3u; i++)
    {
        canbus_tx_mailbox_meta_t *meta = &dev->tx_mailbox_meta[i];
        if((meta->state == CANBUS_TX_MB_LOADED) &&
           ams_can_tx_token_requires_abort(&dev->tx_scheduler, &meta->token) &&
           (meta->controller_epoch == dev->tx_scheduler.controller_epoch))
        {
            meta->state = CANBUS_TX_MB_ABORT_REQUESTED;
            ams_can_tx_mark_abort_requested(&dev->tx_scheduler, &meta->token);
            abort_mask |= (CAN_TX_MAILBOX0 << i);
            canbus_increment_u32_sat(&dev->tx_abort_request_count);
        }
    }

    /* Still in the critical section: canbus_tx_fast() from a higher-priority
     * task switches the TX interrupt back on, and a marked mailbox could be
     * freed and filled again before the abort reaches it. */
    if(abort_mask != 0u)
    {
        HAL_StatusTypeDef status = canbus_abort_mailboxes(dev->hcan, abort_mask);
        if(status != HAL_OK)
        {
            for(uint8_t i = 0u; i < 3u; i++)
            {
                canbus_tx_mailbox_meta_t *meta = &dev->tx_mailbox_meta[i];
                if((meta->state == CANBUS_TX_MB_ABORT_REQUESTED) &&
                   ((abort_mask & (CAN_TX_MAILBOX0 << i)) != 0u) &&
                   (meta->controller_epoch == dev->tx_scheduler.controller_epoch))
                {
                    meta->state = CANBUS_TX_MB_LOADED;
                    ams_can_tx_mark_abort_failed(&dev->tx_scheduler,
                                                 &meta->token);
                    canbus_increment_u32_sat(&dev->tx_abort_request_fail_count);
                }
            }
        }
    }
    taskEXIT_CRITICAL();

    (void)canbus_tx_tme_irq_restore(dev);
}

void canbus_tx_reset_mailbox_metadata(canbus_device_t *dev)
{
    for(uint8_t i = 0u; i < 3u; i++)
    {
        memset(&dev->tx_mailbox_meta[i], 0, sizeof(dev->tx_mailbox_meta[i]));
        dev->tx_mailbox_meta[i].state = CANBUS_TX_MB_FREE;
    }
}

void canbus_tx_note_busoff(canbus_device_t *dev)
{
    if((dev == NULL) || (dev->hcan == NULL))
    {
        return;
    }
    taskENTER_CRITICAL();
    canbus_begin_settlement(dev);
    taskEXIT_CRITICAL();
    /* Keep tokens until hardware completes/aborts. ABOM must never retry an
     * old enable command after software has forgotten its mailbox owner. */
    (void)canbus_abort_mailboxes(dev->hcan,
        CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
}

bool canbus_tx_mailboxes_settled(const canbus_device_t *dev)
{
    if(dev->tx_pump_busy)
    {
        return false;
    }
#if AMS_HOST_TEST
    if(dev->hcan->Instance == NULL) return true;
#endif
    uint32_t tsr = dev->hcan->Instance->TSR;
    const uint32_t empty = CAN_TSR_TME0 | CAN_TSR_TME1 | CAN_TSR_TME2;
    if(((tsr & empty) != empty) ||
       ((tsr & (CAN_TSR_RQCP0 | CAN_TSR_RQCP1 | CAN_TSR_RQCP2)) != 0u))
    {
        return false;
    }
    for(uint8_t i = 0u; i < 3u; i++)
    {
        if((dev->tx_mailbox_meta[i].state != CANBUS_TX_MB_FREE) ||
           ((dev->hcan->Instance->sTxMailBox[i].TIR & CAN_TI0R_TXRQ) != 0u))
        {
            return false;
        }
    }
    return true;
}

bool canbus_tx_note_recovered_for_sequence(canbus_device_t *dev,
                                                     uint32_t expected_sequence)
{
    bool mailboxes_settled;
    bool transport_ready;

    if((dev == NULL) || (dev->hcan == NULL))
    {
        return false;
    }

    /* Recovery settlement and controller-epoch reset are one transaction with
     * respect to physical BOFF identity. The sequence is checked after the HAL
     * state read as well as the hardware BOFF bit so a new SCE event cannot be
     * erased even if ABOM has already cleared the electrical BOFF condition. */
    taskENTER_CRITICAL();
    transport_ready =
        (HAL_CAN_GetState(dev->hcan) == HAL_CAN_STATE_LISTENING) &&
        !canbus_hardware_busoff(dev) &&
        (dev->busoff_event_sequence == expected_sequence);
    mailboxes_settled = transport_ready && canbus_tx_mailboxes_settled(dev);
    if(!mailboxes_settled ||
       (dev->busoff_event_sequence != expected_sequence) ||
       canbus_hardware_busoff(dev))
    {
        taskEXIT_CRITICAL();
        if(!mailboxes_settled)
        {
            (void)canbus_abort_mailboxes(dev->hcan,
                CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
        }
        return false;
    }

    ams_can_tx_controller_epoch_reset(&dev->tx_scheduler);
    canbus_tx_reset_mailbox_metadata(dev);
    /* Recovery is a freshness boundary. The task republishes current charger
     * decisions and a complete protected bundle before TX resumes. */
    memset(&dev->tx_scheduler.critical_active, 0,
           sizeof(dev->tx_scheduler.critical_active));
    memset(&dev->tx_scheduler.protected_active, 0,
           sizeof(dev->tx_scheduler.protected_active));
    dev->tx_phase = CANBUS_TX_REFRESH;
    dev->settlement_timed = false;
    canbus_increment_u32_sat(&dev->tx_recovery_epoch_count);
    taskEXIT_CRITICAL();
    return true;
}

bool canbus_tx_note_recovered(canbus_device_t *dev)
{
    uint32_t sequence;

    if((dev == NULL) || (dev->hcan == NULL))
    {
        return false;
    }

    taskENTER_CRITICAL();
    sequence = dev->busoff_event_sequence;
    taskEXIT_CRITICAL();
    return canbus_tx_note_recovered_for_sequence(dev, sequence);
}

void canbus_tx_resume_after_refresh(canbus_device_t *dev)
{
    if((dev == NULL) || (dev->hcan == NULL)) return;
    taskENTER_CRITICAL();
    if(dev->tx_phase == CANBUS_TX_REFRESH &&
       dev->busoff_event_sequence == dev->busoff_event_consumed_sequence &&
       !dev->tx_latched_inhibit && !canbus_hardware_busoff(dev))
    {
        dev->tx_phase = CANBUS_TX_RUNNING;
    }
    taskEXIT_CRITICAL();
    canbus_tx_kick(dev);
}

static void canbus_tx_note_charger_complete_from_isr(const canbus_tx_mailbox_meta_t *meta)
{
    charger_t *ccs = &app.board.charger;
    if(meta->source_tag == CANBUS_TX_TAG_CHARGER_NORMAL)
    {
        ccs->tx_fail = false;
        ccs->last_tx_status = HAL_OK;
        canbus_increment_u32_sat(&ccs->tx_count);
    }
    else if(meta->source_tag == CANBUS_TX_TAG_CHARGER_SHUTDOWN)
    {
        ccs->tx_fail = false;
        ccs->last_tx_status = HAL_OK;
        ccs->last_shutdown_status = HAL_OK;
        canbus_increment_u32_sat(&ccs->tx_count);
        canbus_increment_u32_sat(&ccs->shutdown_tx_count);
        if(ccs->shutdown_pending &&
           (ccs->shutdown_request_count == meta->request_id))
        {
            if(ccs->shutdown_frames_remaining > 0u)
            {
                ccs->shutdown_frames_remaining--;
            }
            if(ccs->shutdown_frames_remaining == 0u)
            {
                ccs->shutdown_pending = false;
            }
        }
    }
}

static void canbus_tx_complete_callback(canbus_device_t *dev,
                                        uint8_t mailbox_index,
                                        bool aborted)
{
    canbus_tx_mailbox_meta_t meta;
    UBaseType_t mask;

    if((dev == NULL) || (mailbox_index >= 3u))
    {
        return;
    }

    mask = CANBUS_ISR_ENTER_CRITICAL();
    meta = dev->tx_mailbox_meta[mailbox_index];
    if((meta.state != CANBUS_TX_MB_LOADED) &&
       (meta.state != CANBUS_TX_MB_ABORT_REQUESTED))
    {
        canbus_increment_u32_sat(&dev->tx_unexpected_callback_count);
        CANBUS_ISR_EXIT_CRITICAL(mask);
        return;
    }

    if(meta.controller_epoch != dev->tx_scheduler.controller_epoch)
    {
        canbus_increment_u32_sat(&dev->tx_unexpected_callback_count);
        memset(&dev->tx_mailbox_meta[mailbox_index], 0,
               sizeof(dev->tx_mailbox_meta[mailbox_index]));
        dev->tx_mailbox_meta[mailbox_index].state = CANBUS_TX_MB_FREE;
        CANBUS_ISR_EXIT_CRITICAL(mask);
        return;
    }

    uint32_t age = CANBUS_ISR_TICK() - meta.loaded_tick;
    if(age > dev->tx_max_residence_ms) dev->tx_max_residence_ms = age;
    if(aborted)
    {
        canbus_increment_u32_sat(&dev->tx_abort_complete_count);
    }
    else
    {
        canbus_increment_u32_sat(&dev->tx_complete_count);
        if(meta.state == CANBUS_TX_MB_ABORT_REQUESTED)
        {
            canbus_increment_u32_sat(&dev->tx_abort_race_complete_count);
        }
        canbus_tx_note_charger_complete_from_isr(&meta);
    }
    ams_can_tx_mark_complete(&dev->tx_scheduler, &meta.token, !aborted, CANBUS_ISR_TICK());
    memset(&dev->tx_mailbox_meta[mailbox_index], 0,
           sizeof(dev->tx_mailbox_meta[mailbox_index]));
    dev->tx_mailbox_meta[mailbox_index].state = CANBUS_TX_MB_FREE;
    CANBUS_ISR_EXIT_CRITICAL(mask);

    /* Refill only after the HAL has dispatched its entire TSR snapshot. */
}

void canbus_irq_handler(CAN_HandleTypeDef *hcan)
{
    canbus_device_t *dev = &app.board.canbus;
    bool tx_enabled = (hcan->Instance->IER & CAN_IT_TX_MAILBOX_EMPTY) != 0u;
    /* HAL clears ERRI even if its initial snapshot did not contain it.
     * Only BOFF is enabled as an error source. Own ERRI here so an edge
     * arriving during HAL dispatch stays pending for the next interrupt. */
    bool errors_enabled = (hcan->Instance->IER & CAN_IT_ERROR) != 0u;
    if(errors_enabled)
    {
        hcan->Instance->IER &= ~CAN_IT_ERROR;
        if(hcan->Instance->MSR & CAN_MSR_ERRI)
        {
            canbus_sce_irq_note(hcan);
#if AMS_HOST_TEST
            hcan->Instance->MSR &= ~CAN_MSR_ERRI;
#else
            __HAL_CAN_CLEAR_FLAG(hcan, CAN_FLAG_ERRI);
#endif
        }
    }
    HAL_CAN_IRQHandler(hcan);
    if(errors_enabled) hcan->Instance->IER |= CAN_IT_ERROR;
    if(dev->hcan != hcan) return;

    /* HAL clears TERR/ALST without issuing a mailbox callback. With refill
     * deferred, an owned mailbox that is empty with RQCP already cleared is
     * exactly such a terminal failure. Newly arrived completions still have
     * RQCP set and belong to the next HAL dispatch. */
    if(tx_enabled)
    {
        uint32_t tsr = hcan->Instance->TSR;
        for(uint8_t i = 0u; i < 3u; i++)
        {
            if(((tsr & (CAN_TSR_TME0 << i)) != 0u) &&
               ((tsr & (CAN_TSR_RQCP0 << (8u * i))) == 0u) &&
               ((dev->tx_mailbox_meta[i].state == CANBUS_TX_MB_LOADED) ||
                (dev->tx_mailbox_meta[i].state == CANBUS_TX_MB_ABORT_REQUESTED)))
            {
                canbus_tx_complete_callback(dev, i, true);
            }
        }
    }
    /* RX/SCE may interrupt a task while it masks TME around a load or abort.
     * Do not start a new pump or re-enable TME inside that transaction. */
    if(tx_enabled) canbus_tx_kick_from_isr(dev);
}

void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *hcan)
{
    if(app.board.canbus.hcan == hcan)
    {
        canbus_tx_complete_callback(&app.board.canbus, 0u, false);
    }
}

void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *hcan)
{
    if(app.board.canbus.hcan == hcan)
    {
        canbus_tx_complete_callback(&app.board.canbus, 1u, false);
    }
}

void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *hcan)
{
    if(app.board.canbus.hcan == hcan)
    {
        canbus_tx_complete_callback(&app.board.canbus, 2u, false);
    }
}

void HAL_CAN_TxMailbox0AbortCallback(CAN_HandleTypeDef *hcan)
{
    if(app.board.canbus.hcan == hcan)
    {
        canbus_tx_complete_callback(&app.board.canbus, 0u, true);
    }
}

void HAL_CAN_TxMailbox1AbortCallback(CAN_HandleTypeDef *hcan)
{
    if(app.board.canbus.hcan == hcan)
    {
        canbus_tx_complete_callback(&app.board.canbus, 1u, true);
    }
}

void HAL_CAN_TxMailbox2AbortCallback(CAN_HandleTypeDef *hcan)
{
    if(app.board.canbus.hcan == hcan)
    {
        canbus_tx_complete_callback(&app.board.canbus, 2u, true);
    }
}
