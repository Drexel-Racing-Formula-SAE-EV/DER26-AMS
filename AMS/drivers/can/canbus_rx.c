/**
 * @file canbus_rx.c
 * @author Mahad Faisal* (current implementation, 2026)
 * @note First version by Cole Bardin (cab572@drexel.edu)
 * @brief Receiving: the interrupt, the queue and the messages the AMS reads
 */
#include "drivers/can/canbus_internal.h"

static bool canbus_rx_header_allowed(const CAN_RxHeaderTypeDef *header)
{
    if((header == NULL) || (header->RTR != CAN_RTR_DATA))
    {
        return false;
    }

    if(header->IDE == CAN_ID_EXT)
    {
        return (header->ExtId == CHARGER_RX_ID) && (header->DLC >= 5u);
    }

#if !AMS_CHARGER_ONLY_BUILD
    if((header->IDE == CAN_ID_STD) &&
       (header->StdId == AMS_ECU_DIAG_FEEDBACK_CAN_ID))
    {
        return header->DLC == AMS_ECU_DIAG_FEEDBACK_DLC;
    }
#endif

#if AMS_ENABLE_HIL_CAN
    if(header->IDE == CAN_ID_STD)
    {
        switch(header->StdId)
        {
        case AMS_HIL_CAN_ID_MEAS:
            return header->DLC >= 7u;
        case AMS_HIL_CAN_ID_TRUTH:
        case AMS_HIL_CAN_ID_SUMMARY:
        case AMS_HIL_CAN_ID_CELL_SAMPLE:
        case AMS_HIL_CAN_ID_TEMP_SAMPLE:
            return header->DLC >= 8u;
        default:
            break;
        }
    }
#endif
#if AMS_ENABLE_MISSION_CAN
    if((header->IDE == CAN_ID_STD) &&
       (header->StdId == AMS_MISSION_CAN_REQUEST_ID))
    {
        return header->DLC == 8u;
    }
#endif
    return false;
}

static uint16_t canbus_queue_next(uint16_t index)
{
    index++;
    if(index >= (uint16_t)CANBUS_RX_QUEUE_DEPTH)
    {
        index = 0u;
    }
    return index;
}

static uint16_t canbus_queue_count_from_indices(uint16_t head, uint16_t tail)
{
    if(head >= tail)
    {
        return (uint16_t)(head - tail);
    }
    return (uint16_t)((uint16_t)CANBUS_RX_QUEUE_DEPTH - tail + head);
}

uint16_t canbus_rx_queue_count(const canbus_device_t *dev)
{
    uint16_t head;
    uint16_t tail;

    if(dev == NULL)
    {
        return 0u;
    }

    head = dev->rx_queue_head;
    tail = dev->rx_queue_tail;
    return canbus_queue_count_from_indices(head, tail);
}

static bool canbus_enqueue_from_isr(canbus_device_t *dev,
                                    const CAN_RxHeaderTypeDef *rx_header,
                                    const uint8_t rx_data[DATALEN],
                                    uint32_t tick)
{
    uint16_t head;
    uint16_t next;
    uint16_t tail;
    uint16_t queued;
    canbus_rx_frame_t *frame;

    if((dev == NULL) || (rx_header == NULL) || (rx_data == NULL))
    {
        return false;
    }

    head = dev->rx_queue_head;
    next = canbus_queue_next(head);
    tail = dev->rx_queue_tail;
    if(next == tail)
    {
        canbus_increment_u32_sat(&dev->rx_queue_drop_count);
        return false;
    }

    frame = &dev->rx_queue[head];
    frame->id = (rx_header->IDE == CAN_ID_EXT) ? rx_header->ExtId : rx_header->StdId;
    frame->tick = tick;
    frame->ide = (uint8_t)rx_header->IDE;
    frame->rtr = (uint8_t)rx_header->RTR;
    frame->dlc = (uint8_t)((rx_header->DLC <= DATALEN) ? rx_header->DLC : DATALEN);
    memset(frame->data, 0, sizeof(frame->data));
    memcpy(frame->data, rx_data, frame->dlc);

    /* Publish the entry only after every byte of the frame is visible. */
    canbus_memory_barrier();
    dev->rx_queue_head = next;

    queued = canbus_queue_count_from_indices(next, tail);
    if(queued > dev->rx_queue_high_water)
    {
        dev->rx_queue_high_water = queued;
    }
    return true;
}

static bool canbus_dequeue(canbus_device_t *dev, canbus_rx_frame_t *out)
{
    uint16_t tail;
    uint16_t head;

    if((dev == NULL) || (out == NULL))
    {
        return false;
    }

    tail = dev->rx_queue_tail;
    head = dev->rx_queue_head;
    if(tail == head)
    {
        return false;
    }

    /* Acquire the producer's published entry before copying it. */
    canbus_memory_barrier();
    *out = dev->rx_queue[tail];
    canbus_memory_barrier();
    dev->rx_queue_tail = canbus_queue_next(tail);
    return true;
}

#if AMS_ENABLE_HIL_CAN
static uint16_t be_u16(const uint8_t *data)
{
    return (uint16_t)(((uint16_t)data[0] << 8) | data[1]);
}

static int16_t be_i16(const uint8_t *data)
{
    return (int16_t)be_u16(data);
}

static void canbus_parse_hil_frame(app_data_t *data, const canbus_rx_frame_t *frame)
{
    if((data == NULL) || (frame == NULL) ||
       (frame->ide != CAN_ID_STD) || (frame->rtr != CAN_RTR_DATA))
    {
        return;
    }

    const uint8_t *rx_data = frame->data;
    uint32_t now = frame->tick;

    switch(frame->id)
    {
        case AMS_HIL_CAN_ID_MEAS:
            if(frame->dlc >= 7U)
            {
                const ams_hil_meas_t next = {
                    .fresh = 1u,
                    .counter = rx_data[6],
                    .last_rx_tick = now,
                    .v_pack_V = (float)be_u16(&rx_data[0]) * 0.01f,
                    .i_pack_A = (float)be_i16(&rx_data[2]) * 0.01f,
                    .t_surf_C = (float)be_i16(&rx_data[4]) * 0.01f
                };
                taskENTER_CRITICAL();
                data->hil.meas = next;
                taskEXIT_CRITICAL();
            }
            break;

        case AMS_HIL_CAN_ID_TRUTH:
            if(frame->dlc >= 8U)
            {
                const ams_hil_truth_t next = {
                    .fresh = 1u,
                    .counter = rx_data[4],
                    .last_rx_tick = now,
                    .plant_step = ((uint32_t)rx_data[5] << 16) |
                                  ((uint32_t)rx_data[6] << 8) |
                                  (uint32_t)rx_data[7],
                    .soc_true = (float)be_u16(&rx_data[0]) * 0.0001f,
                    .t_core_C = (float)be_i16(&rx_data[2]) * 0.01f
                };
                taskENTER_CRITICAL();
                data->hil.truth = next;
                taskEXIT_CRITICAL();
            }
            break;

        case AMS_HIL_CAN_ID_SUMMARY:
            if(frame->dlc >= 8U)
            {
                const ams_hil_summary_t next = {
                    .fresh = 1u,
                    .last_rx_tick = now,
                    .v_min_V = (float)be_u16(&rx_data[0]) * 0.001f,
                    .v_max_V = (float)be_u16(&rx_data[2]) * 0.001f,
                    .t_max_C = (float)be_i16(&rx_data[4]) * 0.01f,
                    .t_avg_C = (float)be_i16(&rx_data[6]) * 0.01f
                };
                taskENTER_CRITICAL();
                data->hil.summary = next;
                taskEXIT_CRITICAL();
            }
            break;

        case AMS_HIL_CAN_ID_CELL_SAMPLE:
            if(frame->dlc >= 8U)
            {
                uint16_t cell_mv[3] = {
                    be_u16(&rx_data[2]),
                    be_u16(&rx_data[4]),
                    be_u16(&rx_data[6])
                };

                adbms_spi_lock();
                (void)accumulator_hil_ingest_cell_triplet(&data->acc,
                                                          rx_data[0],
                                                          rx_data[1],
                                                          cell_mv,
                                                          now);
                adbms_spi_unlock();
            }
            break;

        case AMS_HIL_CAN_ID_TEMP_SAMPLE:
            if(frame->dlc >= 8U)
            {
                int16_t temp_deci_c[3] = {
                    be_i16(&rx_data[2]),
                    be_i16(&rx_data[4]),
                    be_i16(&rx_data[6])
                };

                adbms_spi_lock();
                (void)accumulator_hil_ingest_temp_triplet(&data->acc,
                                                          rx_data[0],
                                                          rx_data[1],
                                                          temp_deci_c,
                                                          now);
                adbms_spi_unlock();
            }
            break;

        default:
            break;
    }
}
#endif /* AMS_ENABLE_HIL_CAN */

static void canbus_record_rx_loss(canbus_device_t *dev, app_data_t *data)
{
    uint32_t drop_count;
    uint32_t hal_error_count;
    uint32_t fifo_overrun_count;
    uint32_t loss_delta;

    drop_count = dev->rx_queue_drop_count;
    hal_error_count = dev->rx_hal_error_count;
    fifo_overrun_count = dev->rx_fifo_overrun_count;
    loss_delta = (drop_count - dev->rx_queue_drop_reported) +
                 (hal_error_count - dev->rx_hal_error_reported) +
                 (fifo_overrun_count - dev->rx_fifo_overrun_reported);

    dev->rx_queue_drop_reported = drop_count;
    dev->rx_hal_error_reported = hal_error_count;
    dev->rx_fifo_overrun_reported = fifo_overrun_count;

    if(loss_delta == 0u)
    {
        return;
    }

    if((UINT32_MAX - data->can_error_count) < loss_delta)
    {
        data->can_error_count = UINT32_MAX;
    }
    else
    {
        data->can_error_count += loss_delta;
    }
    data->can_error_code |= HAL_CAN_ERROR_RX_FOV0;
    data->can_last_error_tick = osKernelGetTickCount();
    data->canbus_fault = true;
}

static void canbus_process_rx_frame(canbus_device_t *dev,
                                    app_data_t *data,
                                    const canbus_rx_frame_t *frame)
{
    charger_t *ccs;
    uint16_t v_raw;
    uint16_t i_raw;
    uint8_t flags;

    dev->rx_packet.id = frame->id;
    dev->rx_packet.ide = frame->ide;
    dev->rx_packet.rtr = frame->rtr;
    dev->rx_packet.dlc = frame->dlc;
    dev->rx_packet.tick = frame->tick;
    memset(dev->rx_packet.data, 0, sizeof(dev->rx_packet.data));
    memcpy(dev->rx_packet.data, frame->data, frame->dlc);

#if AMS_ENABLE_HIL_CAN
    canbus_parse_hil_frame(data, frame);
#endif

#if AMS_ENABLE_MISSION_CAN
    if((frame->rtr == CAN_RTR_DATA) && (frame->ide == CAN_ID_STD) &&
       (frame->id == AMS_MISSION_CAN_REQUEST_ID) && (frame->dlc == 8u))
    {
        taskENTER_CRITICAL();
        (void)ams_mission_request_ingest(&data->mission_request,
                                         frame->data,
                                         frame->tick);
        taskEXIT_CRITICAL();
        return;
    }
#endif

    if((frame->rtr == CAN_RTR_DATA) &&
       (frame->ide == CAN_ID_STD) &&
       (frame->id == AMS_ECU_DIAG_FEEDBACK_CAN_ID) &&
       (frame->dlc == AMS_ECU_DIAG_FEEDBACK_DLC))
    {
        dev->ecu_feedback_version = frame->data[0];
        dev->ecu_feedback_protected_sequence = frame->data[1];
        dev->ecu_feedback_snapshot_sequence = frame->data[2];
        dev->ecu_feedback_flags = frame->data[3];
        dev->ecu_feedback_rx_diag =
            (uint16_t)(((uint16_t)frame->data[4] << 8u) | frame->data[5]);
        dev->ecu_feedback_uptime_counter =
            (uint16_t)(((uint16_t)frame->data[6] << 8u) | frame->data[7]);
        dev->ecu_feedback_last_tick = frame->tick;
        canbus_increment_u32_sat(&dev->rx_feedback_count);
        return;
    }

    if((frame->rtr != CAN_RTR_DATA) ||
       (frame->ide != CAN_ID_EXT) ||
       (frame->id != CHARGER_RX_ID) ||
       (frame->dlc < 5u))
    {
        return;
    }

    ccs = &data->board.charger;
    v_raw = ((uint16_t)frame->data[0] << 8) | frame->data[1];
    i_raw = ((uint16_t)frame->data[2] << 8) | frame->data[3];
    flags = frame->data[4];

    taskENTER_CRITICAL();
#if AMS_BUILD_PROFILE == AMS_PROFILE_CHARGE_REVIEW
    /* A status already queued when CHARGE was entered cannot satisfy the
     * first-status interlock. Same-tick ordering is unknown at this resolution. */
    if(data->state == STATE_CHARGE && ccs->last_rx_tick == 0u &&
       (int32_t)(frame->tick - data->state_transition_last_tick) <= 0)
    {
        taskEXIT_CRITICAL();
        return;
    }
#endif
    ccs->read_voltage = (float)v_raw * 0.1f;
    ccs->read_current = (float)i_raw * 0.1f;
    ccs->flags = flags;
    ccs->hardware_fail = ((flags >> 0u) & 0x01u) != 0u;
    ccs->overtemp_fail = ((flags >> 1u) & 0x01u) != 0u;
    ccs->input_volt_fail = ((flags >> 2u) & 0x01u) != 0u;
    ccs->voltage_sense_fail = ((flags >> 3u) & 0x01u) != 0u;
    ccs->remote_communication_fail = (flags & 0x10u) != 0u;
    ccs->communication_fail = false;
    ccs->last_rx_tick = frame->tick;
    ccs->rx_count++;
#if AMS_BUILD_PROFILE == AMS_PROFILE_CHARGE_REVIEW
    if(data->state == STATE_CHARGE && charger_rx_fresh(ccs, osKernelGetTickCount()) &&
       (flags & 0x1Fu) == 0u)
    {
        ccs->charge_ready_seen = true;
    }
#endif
    taskEXIT_CRITICAL();
#if AMS_BUILD_PROFILE == AMS_PROFILE_CHARGE_REVIEW
    if(data->state == STATE_CHARGE && charger_charge_air_inhibit(ccs, osKernelGetTickCount()))
#else
    if(data->state == STATE_CHARGE && charger_status_inhibit(ccs))
#endif
    {
        const bool was_high = data->bms_state;
        set_bms(false);
        if(was_high)
            ams_fault_log_event(AMS_FAULT_LOG_BMS_CHARGER_RX_DROP, flags, 0u, 0u);
    }
}

uint32_t canbus_process_rx_queue(canbus_device_t *dev, app_data_t *data, uint32_t max_frames)
{
    canbus_rx_frame_t frame;
    uint32_t processed = 0u;

    if((dev == NULL) || (data == NULL))
    {
        return 0u;
    }

    canbus_record_rx_loss(dev, data);

    while((processed < max_frames) && canbus_dequeue(dev, &frame))
    {
        canbus_process_rx_frame(dev, data, &frame);
        processed++;
    }

    canbus_add_u32_sat(&dev->rx_processed_count, processed);
    return processed;
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8] = {0};
    canbus_device_t *dev = &app.board.canbus;

    if((hcan == NULL) || (dev->hcan != hcan))
    {
        return;
    }

    if(HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK)
    {
        canbus_increment_u32_sat(&dev->rx_hal_error_count);
        return;
    }

    canbus_increment_u32_sat(&dev->rx_isr_count);
    if(rx_header.RTR != CAN_RTR_DATA)
    {
        canbus_increment_u32_sat(&dev->rx_remote_reject_count);
        canbus_increment_u32_sat(&dev->rx_filtered_count);
        return;
    }
#if AMS_CAN_BOOT
    if((rx_header.IDE == CAN_ID_STD) &&
       ((rx_header.StdId == CAN_DFU_CMD_ID) || (rx_header.StdId == CAN_DFU_CLI_ID)))
    {
        if(rx_header.DLC == 8u)
        {
            if(rx_header.StdId == CAN_DFU_CMD_ID) can_dfu_app_on_frame_isr(rx_data);
            else can_link_on_frame_isr(rx_data);
        }
        return;
    }
#endif
    if(!canbus_rx_header_allowed(&rx_header))
    {
        /* Hardware filters should already reject almost all unrelated IDs. A
         * frame reaching this point with a known ID but wrong DLC is malformed;
         * all other unexpected data frames are simply filtered. */
        if(((rx_header.IDE == CAN_ID_STD) &&
            (rx_header.StdId == AMS_ECU_DIAG_FEEDBACK_CAN_ID)) ||
           ((rx_header.IDE == CAN_ID_EXT) &&
            (rx_header.ExtId == CHARGER_RX_ID)))
        {
            canbus_increment_u32_sat(&dev->rx_malformed_count);
        }
        canbus_increment_u32_sat(&dev->rx_filtered_count);
        return;
    }
    (void)canbus_enqueue_from_isr(dev, &rx_header, rx_data,
                                  CANBUS_ISR_TICK());
}
