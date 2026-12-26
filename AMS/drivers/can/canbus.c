/**
 * @file canbus.c
 * @author Mahad Faisal* (current implementation, 2026)
 * @note First version by Cole Bardin (cab572@drexel.edu)
 * @brief CAN start-up, receive filters and the error interrupt. Sending: canbus_tx.c, receiving:
 *        canbus_rx.c, faults and bus-off recovery: canbus_errors.c
 */
#include "drivers/can/canbus_internal.h"
#include "shared/values/values.h"

#define CANBUS_FILTER_BANK_CHARGER 0u
#define CANBUS_FILTER_BANK_HIL_0   1u
#define CANBUS_FILTER_BANK_HIL_1   2u
#define CANBUS_FILTER_BANK_MISSION 3u
#define CANBUS_FILTER_BANK_ECU_DIAG 4u
#define CANBUS_FILTER_BANK_VALUES   5u

_Static_assert(CANBUS_FILTER_BANK_VALUES < CANBUS_SLAVE_FILTER_START,
               "CAN1 filter ownership must stay below CAN2 split bank");

static uint16_t canbus_filter_ext_high(uint32_t id)
{
    return (uint16_t)((id >> 13u) & 0xFFFFu);
}

static uint16_t canbus_filter_ext_low(uint32_t id)
{
    return (uint16_t)(((id << 3u) & 0xFFF8u) | CAN_ID_EXT | CAN_RTR_DATA);
}

static uint16_t canbus_filter_std16(uint32_t id)
{
    return (uint16_t)(((id & 0x7FFu) << 5u) | CAN_ID_STD | CAN_RTR_DATA);
}

HAL_StatusTypeDef canbus_configure_rx_filters(CAN_HandleTypeDef *hcan)
{
    CAN_FilterTypeDef filter;

    if(hcan == NULL)
    {
        return HAL_ERROR;
    }

    memset(&filter, 0, sizeof(filter));
    filter.FilterBank = CANBUS_FILTER_BANK_CHARGER;
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    filter.FilterIdHigh = canbus_filter_ext_high(CHARGER_RX_ID);
    filter.FilterIdLow = canbus_filter_ext_low(CHARGER_RX_ID);
    filter.FilterMaskIdHigh = 0xFFFFu;
    /* Match all remaining identifier bits plus IDE and RTR. Bit zero in the
     * bxCAN filter word is reserved and intentionally ignored. */
    filter.FilterMaskIdLow = 0xFFFEu;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterActivation = ENABLE;
    filter.SlaveStartFilterBank = CANBUS_SLAVE_FILTER_START;
    if(HAL_CAN_ConfigFilter(hcan, &filter) != HAL_OK)
    {
        return HAL_ERROR;
    }

#if AMS_ENABLE_HIL_CAN
    /* HIL is an explicit non-production profile. Four standard identifiers fit
     * in the first 16-bit list bank; the fifth is repeated in the unused slots
     * of a second bank so no unrelated standard frames are admitted. */
    memset(&filter, 0, sizeof(filter));
    filter.FilterBank = CANBUS_FILTER_BANK_HIL_0;
    filter.FilterMode = CAN_FILTERMODE_IDLIST;
    filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    filter.FilterIdHigh = canbus_filter_std16(AMS_HIL_CAN_ID_MEAS);
    filter.FilterIdLow = canbus_filter_std16(AMS_HIL_CAN_ID_TRUTH);
    filter.FilterMaskIdHigh = canbus_filter_std16(AMS_HIL_CAN_ID_SUMMARY);
    filter.FilterMaskIdLow = canbus_filter_std16(AMS_HIL_CAN_ID_CELL_SAMPLE);
    filter.FilterScale = CAN_FILTERSCALE_16BIT;
    filter.FilterActivation = ENABLE;
    filter.SlaveStartFilterBank = CANBUS_SLAVE_FILTER_START;
    if(HAL_CAN_ConfigFilter(hcan, &filter) != HAL_OK)
    {
        return HAL_ERROR;
    }

    memset(&filter, 0, sizeof(filter));
    filter.FilterBank = CANBUS_FILTER_BANK_HIL_1;
    filter.FilterMode = CAN_FILTERMODE_IDLIST;
    filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    filter.FilterIdHigh = canbus_filter_std16(AMS_HIL_CAN_ID_TEMP_SAMPLE);
    filter.FilterIdLow = canbus_filter_std16(AMS_HIL_CAN_ID_TEMP_SAMPLE);
    filter.FilterMaskIdHigh = canbus_filter_std16(AMS_HIL_CAN_ID_TEMP_SAMPLE);
    filter.FilterMaskIdLow = canbus_filter_std16(AMS_HIL_CAN_ID_TEMP_SAMPLE);
    filter.FilterScale = CAN_FILTERSCALE_16BIT;
    filter.FilterActivation = ENABLE;
    filter.SlaveStartFilterBank = CANBUS_SLAVE_FILTER_START;
    if(HAL_CAN_ConfigFilter(hcan, &filter) != HAL_OK)
    {
        return HAL_ERROR;
    }
#endif

#if AMS_ENABLE_MISSION_CAN
    memset(&filter, 0, sizeof(filter));
    filter.FilterBank = CANBUS_FILTER_BANK_MISSION;
    filter.FilterMode = CAN_FILTERMODE_IDLIST;
    filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    filter.FilterIdHigh = canbus_filter_std16(AMS_MISSION_CAN_REQUEST_ID);
    filter.FilterIdLow = canbus_filter_std16(AMS_MISSION_CAN_REQUEST_ID);
    filter.FilterMaskIdHigh = canbus_filter_std16(AMS_MISSION_CAN_REQUEST_ID);
    filter.FilterMaskIdLow = canbus_filter_std16(AMS_MISSION_CAN_REQUEST_ID);
    filter.FilterScale = CAN_FILTERSCALE_16BIT;
    filter.FilterActivation = ENABLE;
    filter.SlaveStartFilterBank = CANBUS_SLAVE_FILTER_START;
    if(HAL_CAN_ConfigFilter(hcan, &filter) != HAL_OK)
    {
        return HAL_ERROR;
    }
#endif

#if !AMS_CHARGER_ONLY_BUILD
    /* DER26-CAN-V4 ECU->AMS application-level observability. List-mode
     * includes the RTR bit, so only a standard data frame at 0x6F0 reaches
     * FIFO0. Software still rejects RTR explicitly as defense in depth. */
    memset(&filter, 0, sizeof(filter));
    filter.FilterBank = CANBUS_FILTER_BANK_ECU_DIAG;
    filter.FilterMode = CAN_FILTERMODE_IDLIST;
    filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    filter.FilterIdHigh = canbus_filter_std16(AMS_ECU_DIAG_FEEDBACK_CAN_ID);
    filter.FilterIdLow = canbus_filter_std16(AMS_ECU_DIAG_FEEDBACK_CAN_ID);
#if AMS_CAN_BOOT
    filter.FilterMaskIdHigh = canbus_filter_std16(CAN_DFU_CLI_ID);
    filter.FilterMaskIdLow = canbus_filter_std16(CAN_DFU_CMD_ID);
#else
    filter.FilterMaskIdHigh = canbus_filter_std16(AMS_ECU_DIAG_FEEDBACK_CAN_ID);
    filter.FilterMaskIdLow = canbus_filter_std16(AMS_ECU_DIAG_FEEDBACK_CAN_ID);
#endif
    filter.FilterScale = CAN_FILTERSCALE_16BIT;
    filter.FilterActivation = ENABLE;
    filter.SlaveStartFilterBank = CANBUS_SLAVE_FILTER_START;
    if(HAL_CAN_ConfigFilter(hcan, &filter) != HAL_OK)
    {
        return HAL_ERROR;
    }

    /* Requests of a laptop, app/values_table.h. The only ones in FIFO1, whose interrupts stay
     * off, so that they can never push out a message above or count as a CAN error. */
    filter.FilterBank = CANBUS_FILTER_BANK_VALUES;
    filter.FilterFIFOAssignment = CAN_RX_FIFO1;
    filter.FilterIdHigh = canbus_filter_std16(DER_ID_TO_AMS);
    filter.FilterIdLow = canbus_filter_std16(DER_ID_TO_AMS);
    filter.FilterMaskIdHigh = canbus_filter_std16(DER_ID_TO_AMS);
    filter.FilterMaskIdLow = canbus_filter_std16(DER_ID_TO_AMS);
    if(HAL_CAN_ConfigFilter(hcan, &filter) != HAL_OK)
    {
        return HAL_ERROR;
    }
#endif
    return HAL_OK;
}

HAL_StatusTypeDef canbus_device_init(canbus_device_t *dev, CAN_HandleTypeDef *hcan)
{
    if(dev == NULL)
    {
        return HAL_ERROR;
    }

    dev->hcan = hcan;
    dev->tx_mailbox = 0u;
    memset(&dev->rx_packet, 0, sizeof(dev->rx_packet));
    ams_can_tx_scheduler_init(&dev->tx_scheduler);
    memset(&dev->tx_builder, 0, sizeof(dev->tx_builder));
    canbus_tx_reset_mailbox_metadata(dev);
    dev->tx_pump_busy = false;
    dev->tx_kick_pending = false;
    dev->tx_phase = CANBUS_TX_RUNNING;
    dev->settlement_timed = false;
    dev->tx_stall_count = 0u;
    dev->tx_settlement_timeout_count = 0u;
    dev->tx_max_residence_ms = 0u;
    dev->tx_authority_expiry_count = 0u;
    dev->tx_latched_inhibit = false;
    dev->error_isr_pending = false;
    dev->error_isr_code = HAL_CAN_ERROR_NONE;
    dev->busoff_event_sequence = 0u;
    dev->busoff_event_consumed_sequence = 0u;
    dev->busoff_event_pending = false;
    dev->busoff_event_tick = 0u;
    dev->busoff_event_state = (uint8_t)STATE_NULL;
    for(uint8_t i = 0u; i < CANBUS_BUSOFF_WINDOW_SLOTS; i++)
    {
        dev->busoff_recent_ticks[i] = 0u;
    }
    dev->tx_generation_counter = 0u;
    dev->tx_hal_load_error_count = 0u;
    dev->tx_hal_load_error_reported = 0u;
    dev->tx_hal_load_error_critical_count = 0u;
    dev->tx_hal_load_error_critical_reported = 0u;
    dev->tx_hal_load_error_protected_count = 0u;
    dev->tx_hal_load_error_protected_reported = 0u;
    dev->tx_hal_load_error_detail_count = 0u;
    dev->tx_hal_load_error_detail_reported = 0u;
    dev->tx_charger_normal_load_error_count = 0u;
    dev->tx_charger_normal_load_error_reported = 0u;
    dev->tx_charger_shutdown_load_error_count = 0u;
    dev->tx_charger_shutdown_load_error_reported = 0u;
    dev->tx_last_hal_load_error_source_tag = CANBUS_TX_TAG_NONE;
    dev->tx_last_hal_load_error_class = AMS_CAN_TX_CLASS_DETAIL;
    dev->tx_complete_count = 0u;
    dev->tx_abort_request_count = 0u;
    dev->tx_abort_complete_count = 0u;
    dev->tx_abort_race_complete_count = 0u;
    dev->tx_abort_request_fail_count = 0u;
    dev->tx_unexpected_callback_count = 0u;
    dev->tx_pump_kick_count = 0u;
    dev->tx_pump_deferred_kick_count = 0u;
    dev->tx_irq_mask_error_count = 0u;
    dev->tx_irq_mask_error_reported = 0u;
    dev->tx_build_overflow_count = 0u;
    dev->tx_build_detail_overflow_count = 0u;
    dev->tx_build_class_reject_count = 0u;
    dev->tx_build_commit_reject_count = 0u;
    dev->tx_recovery_epoch_count = 0u;
    dev->busoff_window_start_tick = 0u;
    dev->busoff_window_count = 0u;
    memset(dev->rx_queue, 0, sizeof(dev->rx_queue));
    dev->rx_queue_head = 0u;
    dev->rx_queue_tail = 0u;
    dev->rx_queue_high_water = 0u;
    dev->rx_isr_count = 0u;
    dev->rx_processed_count = 0u;
    dev->rx_filtered_count = 0u;
    dev->rx_remote_reject_count = 0u;
    dev->rx_malformed_count = 0u;
    dev->rx_fifo_overrun_count = 0u;
    dev->rx_queue_drop_count = 0u;
    dev->rx_hal_error_count = 0u;
    dev->rx_feedback_count = 0u;
    dev->rx_queue_drop_reported = 0u;
    dev->rx_hal_error_reported = 0u;
    dev->rx_fifo_overrun_reported = 0u;
    dev->ecu_feedback_version = 0u;
    dev->ecu_feedback_protected_sequence = 0u;
    dev->ecu_feedback_snapshot_sequence = 0u;
    dev->ecu_feedback_flags = 0u;
    dev->ecu_feedback_rx_diag = 0u;
    dev->ecu_feedback_uptime_counter = 0u;
    dev->ecu_feedback_last_tick = 0u;
	dev->init_status = HAL_ERROR;
	dev->start_status = HAL_ERROR;
	dev->notification_status = HAL_ERROR;
	dev->started = false;
	dev->notification_active = false;

    dev->tx_header.IDE = CAN_ID_STD;
    dev->tx_header.StdId = 0x00;
    dev->tx_header.ExtId = 0x00;
    dev->tx_header.RTR = CAN_RTR_DATA;
    dev->tx_header.DLC = DATALEN;
    dev->tx_header.TransmitGlobalTime = DISABLE;

    if(hcan == NULL)
    {
		return dev->init_status;
    }

	return canbus_start(dev);
}

HAL_StatusTypeDef canbus_start(canbus_device_t *dev)
{
	dev->start_status = HAL_CAN_Start(dev->hcan);
	dev->started = (dev->start_status == HAL_OK);
	if(!dev->started)
	{
		dev->init_status = dev->start_status;
		return dev->init_status;
	}

	dev->notification_status = HAL_CAN_ActivateNotification(
		dev->hcan, CAN_IT_RX_FIFO0_MSG_PENDING |
             CAN_IT_RX_FIFO0_OVERRUN |
             CAN_IT_TX_MAILBOX_EMPTY |
             CAN_IT_BUSOFF | CAN_IT_ERROR);
	dev->notification_active = (dev->notification_status == HAL_OK);
	dev->init_status = dev->notification_status;
	return dev->init_status;
}

const char *canbus_error_str(uint32_t err)
{
    if(err == HAL_CAN_ERROR_NONE) return "none";
    if((err & HAL_CAN_ERROR_BOF) != 0u) return "bus_off";
    if((err & HAL_CAN_ERROR_EPV) != 0u) return "error_passive";
    if((err & HAL_CAN_ERROR_EWG) != 0u) return "error_warning";
    if((err & HAL_CAN_ERROR_ACK) != 0u) return "ack";
    if((err & HAL_CAN_ERROR_CRC) != 0u) return "crc";
    if((err & HAL_CAN_ERROR_RX_FOV0) != 0u) return "rx_fifo0_overrun";
    if((err & HAL_CAN_ERROR_TIMEOUT) != 0u) return "timeout";
    if((err & HAL_CAN_ERROR_NOT_STARTED) != 0u) return "not_started";
    if((err & HAL_CAN_ERROR_NOT_READY) != 0u) return "not_ready";
    return "other";
}

void canbus_sce_irq_note(CAN_HandleTypeDef *hcan)
{
    canbus_device_t *dev = &app.board.canbus;

    if((hcan == NULL) || (dev->hcan != hcan) || (hcan->Instance == NULL))
    {
        return;
    }

    /* Shared IRQ entry owns ERRI. HAL_CAN_GetError() is intentionally not
     * used here because HAL ErrorCode accumulates BOF until reset and could
     * make a later unrelated error callback look like another bus-off. */
    if((hcan->Instance->MSR & CAN_MSR_ERRI) != 0u)
    {
        /* BOFF is the only enabled ERRI source. ABOM can already have
         * cleared ESR.BOFF by the time the interrupt runs. */
        canbus_record_busoff_event(dev, &app, CANBUS_ISR_TICK(),
                                   (uint8_t)app.state);
    }
}

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan)
{
    canbus_device_t *dev = &app.board.canbus;
    uint32_t isr_error;

    if((hcan == NULL) || (dev->hcan != hcan))
    {
        return;
    }

    isr_error = HAL_CAN_GetError(hcan);
    dev->error_isr_code |= isr_error;
#if AMS_HOST_TEST
    if(((isr_error & HAL_CAN_ERROR_BOF) != 0u) &&
       (dev->hcan->Instance == NULL))
    {
        /* Legacy host harness has no SCE register instance; treat the direct
         * callback as one physical-equivalent event for regression parity. */
        canbus_record_busoff_event(dev, &app, CANBUS_ISR_TICK(),
                                   (uint8_t)app.state);
    }
#endif
    if((isr_error & HAL_CAN_ERROR_BOF) != 0u)
    {
        /* Sticky HAL BOF is not physical event identity, but it remains safe
         * to keep TX suspended while task/SCE bookkeeping settles. */
        canbus_begin_settlement(dev);
        (void)canbus_abort_mailboxes(dev->hcan,
            CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2);
    }
    if((isr_error & HAL_CAN_ERROR_RX_FOV0) != 0u)
    {
        canbus_increment_u32_sat(&dev->rx_fifo_overrun_count);
    }
    dev->error_isr_pending = true;
}
