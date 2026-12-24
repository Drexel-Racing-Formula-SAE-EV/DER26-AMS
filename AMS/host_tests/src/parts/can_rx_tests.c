/*
 * Author: Mahad Faisal* (2026)
 * AMS host tests: CAN receive filters and queue.
 * Included by ams_host_test_runner.c, not compiled on its own.
 */

static void test_can_rx_filter_matrix(void){
    static CAN_HandleTypeDef hcan;
    init_fake_app();
    app.board.canbus.hcan = &hcan;
    charger_init(&app.board.charger, &app.board.canbus);

    CHECK(canbus_configure_rx_filters(NULL) == HAL_ERROR);
    CHECK(canbus_configure_rx_filters(&hcan) == HAL_OK);
#if AMS_ENABLE_HIL_CAN && AMS_ENABLE_MISSION_CAN
    CHECK(fake_can_filter_count == 5u);
#elif AMS_ENABLE_HIL_CAN
    CHECK(fake_can_filter_count == 4u);
#elif AMS_ENABLE_MISSION_CAN
    CHECK(fake_can_filter_count == 3u);
#else
    CHECK(fake_can_filter_count == 2u);
#endif
    CHECK(fake_can_filter_log[0].FilterBank == 0u);
    CHECK(fake_can_filter_log[0].FilterMode == CAN_FILTERMODE_IDMASK);
    CHECK(fake_can_filter_log[0].FilterScale == CAN_FILTERSCALE_32BIT);
    CHECK(fake_can_filter_log[0].FilterIdHigh ==
          ((CHARGER_RX_ID >> 13u) & 0xFFFFu));
    CHECK(fake_can_filter_log[0].FilterIdLow ==
          (((CHARGER_RX_ID << 3u) & 0xFFF8u) | CAN_ID_EXT));
    CHECK(fake_can_filter_log[0].FilterMaskIdHigh == 0xFFFFu);
    CHECK(fake_can_filter_log[0].FilterMaskIdLow == 0xFFFEu);
    CHECK(fake_can_filter_log[0].FilterFIFOAssignment == CAN_RX_FIFO0);
    CHECK(fake_can_filter_log[0].FilterActivation == ENABLE);
#if AMS_ENABLE_HIL_CAN
    CHECK(fake_can_filter_log[1].FilterBank == 1u);
    CHECK(fake_can_filter_log[1].FilterMode == CAN_FILTERMODE_IDLIST);
    CHECK(fake_can_filter_log[1].FilterScale == CAN_FILTERSCALE_16BIT);
    CHECK(fake_can_filter_log[1].FilterIdHigh ==
          ((AMS_HIL_CAN_ID_MEAS & 0x7FFu) << 5u));
    CHECK(fake_can_filter_log[1].FilterIdLow ==
          ((AMS_HIL_CAN_ID_TRUTH & 0x7FFu) << 5u));
    CHECK(fake_can_filter_log[1].FilterMaskIdHigh ==
          ((AMS_HIL_CAN_ID_SUMMARY & 0x7FFu) << 5u));
    CHECK(fake_can_filter_log[1].FilterMaskIdLow ==
          ((AMS_HIL_CAN_ID_CELL_SAMPLE & 0x7FFu) << 5u));
    CHECK(fake_can_filter_log[2].FilterBank == 2u);
    CHECK(fake_can_filter_log[2].FilterIdHigh ==
          ((AMS_HIL_CAN_ID_TEMP_SAMPLE & 0x7FFu) << 5u));
    CHECK(fake_can_filter_log[2].FilterIdLow ==
          fake_can_filter_log[2].FilterIdHigh);
    CHECK(fake_can_filter_log[2].FilterMaskIdHigh ==
          fake_can_filter_log[2].FilterIdHigh);
    CHECK(fake_can_filter_log[2].FilterMaskIdLow ==
          fake_can_filter_log[2].FilterIdHigh);
#endif
#if AMS_ENABLE_MISSION_CAN
    const uint32_t mission_filter_index =
#if AMS_ENABLE_HIL_CAN
        3u;
#else
        1u;
#endif
    CHECK(fake_can_filter_log[mission_filter_index].FilterBank == 3u);
    CHECK(fake_can_filter_log[mission_filter_index].FilterMode ==
          CAN_FILTERMODE_IDLIST);
    CHECK(fake_can_filter_log[mission_filter_index].FilterScale ==
          CAN_FILTERSCALE_16BIT);
    CHECK(fake_can_filter_log[mission_filter_index].FilterIdHigh ==
          ((AMS_MISSION_CAN_REQUEST_ID & 0x7FFu) << 5u));
    CHECK(fake_can_filter_log[mission_filter_index].FilterIdLow ==
          fake_can_filter_log[mission_filter_index].FilterIdHigh);
#endif

    /* ECU diagnostic feedback is always an explicit standard DATA filter in
     * CAN1 bank 4; CAN2 starts at bank 14. */
    const uint32_t diag_filter_index = fake_can_filter_count - 1u;
    CHECK(fake_can_filter_log[diag_filter_index].FilterBank == 4u);
    CHECK(fake_can_filter_log[diag_filter_index].FilterMode ==
          CAN_FILTERMODE_IDLIST);
    CHECK(fake_can_filter_log[diag_filter_index].FilterScale ==
          CAN_FILTERSCALE_16BIT);
    CHECK(fake_can_filter_log[diag_filter_index].FilterIdHigh ==
          ((AMS_ECU_DIAG_FEEDBACK_CAN_ID & 0x7FFu) << 5u));

    fake_can_filter_count = 0u;
    fake_can_filter_status = HAL_ERROR;
    CHECK(canbus_configure_rx_filters(&hcan) == HAL_ERROR);
    CHECK(fake_can_filter_count == 0u);
    fake_can_filter_status = HAL_OK;

    fake_rx_status = HAL_ERROR;
    fake_rx_hdr.IDE = CAN_ID_EXT; fake_rx_hdr.ExtId = CHARGER_RX_ID; fake_rx_hdr.DLC = 8;
    memset(fake_rx_data, 0xAA, sizeof(fake_rx_data));
    (void)host_receive_can_frame(&hcan);
    CHECK(app.board.charger.rx_count == 0u);
    CHECK(app.board.charger.flags == 0u);

    fake_rx_status = HAL_OK;
    fake_rx_hdr.IDE = CAN_ID_STD; fake_rx_hdr.StdId = (uint32_t)CHARGER_RX_ID; fake_rx_hdr.DLC = 8;
    (void)host_receive_can_frame(&hcan);
    CHECK(app.board.canbus.rx_packet.dlc == 0u);
    CHECK(app.board.canbus.rx_filtered_count == 1u);
    CHECK(app.board.charger.rx_count == 0u);

    fake_rx_hdr.IDE = CAN_ID_EXT; fake_rx_hdr.ExtId = CHARGER_RX_ID ^ 0x10u; fake_rx_hdr.DLC = 8;
    (void)host_receive_can_frame(&hcan);
    CHECK(app.board.canbus.rx_packet.dlc == 0u);
    CHECK(app.board.canbus.rx_filtered_count == 2u);
    CHECK(app.board.charger.rx_count == 0u);

    fake_rx_hdr.IDE = CAN_ID_EXT; fake_rx_hdr.ExtId = CHARGER_RX_ID; fake_rx_hdr.DLC = 4;
    (void)host_receive_can_frame(&hcan);
    CHECK(app.board.canbus.rx_filtered_count == 3u);
    CHECK(app.board.charger.rx_count == 0u);

#if AMS_ENABLE_MISSION_CAN
    fake_rx_hdr.IDE = CAN_ID_STD;
    fake_rx_hdr.RTR = CAN_RTR_DATA;
    fake_rx_hdr.StdId = AMS_MISSION_CAN_REQUEST_ID;
    fake_rx_hdr.DLC = 7u;
    ams_mission_request_encode(AMS_MISSION_QUALIFY, 0u, true,
                               fake_rx_data);
    (void)host_receive_can_frame(&hcan);
    CHECK(app.mission_request.seen == 0u);
    fake_rx_hdr.DLC = 8u;
    ams_mission_request_encode(AMS_MISSION_QUALIFY, 1u, true,
                               fake_rx_data);
    fake_tick = 7700u;
    (void)host_receive_can_frame(&hcan);
    CHECK(app.mission_request.valid == 0u);
    ams_mission_request_encode(AMS_MISSION_QUALIFY, 2u, true,
                               fake_rx_data);
    fake_tick = 7710u;
    (void)host_receive_can_frame(&hcan);
    CHECK(app.mission_request.valid == 1u);
    CHECK(app.mission_request.requested_profile == AMS_MISSION_QUALIFY);
    CHECK(app.mission_request.stationary_confirmed == 1u);
    CHECK(app.mission_request.last_rx_ms == 7710u);
    fake_rx_data[7] ^= 0x01u;
    fake_tick = 7720u;
    (void)host_receive_can_frame(&hcan);
    CHECK(app.mission_request.valid == 0u);
#endif

    fake_rx_hdr.DLC = 8;
    fake_rx_hdr.IDE = CAN_ID_EXT;
    fake_rx_hdr.ExtId = CHARGER_RX_ID;
    fake_rx_data[0] = 0x0C; fake_rx_data[1] = 0x30; // 312.0 V
    fake_rx_data[2] = 0x00; fake_rx_data[3] = 0x0A; // 1.0 A
    fake_rx_data[4] = 0x0Fu;
    fake_tick = 7777u;
    (void)host_receive_can_frame(&hcan);
    CHECK(app.board.charger.rx_count == 1u);
    CHECK(fabsf(app.board.charger.read_voltage - 312.0f) < 0.01f);
    CHECK(fabsf(app.board.charger.read_current - 1.0f) < 0.01f);
    CHECK(app.board.charger.hardware_fail && app.board.charger.overtemp_fail && app.board.charger.input_volt_fail && app.board.charger.voltage_sense_fail);
    CHECK(app.board.charger.communication_fail == false);
    CHECK(app.board.charger.last_rx_tick == 7777u);
}

static void test_can_rx_isr_queue_ownership_and_overflow(void)
{
    static CAN_HandleTypeDef hcan;
    static CAN_HandleTypeDef wrong_hcan;
    const uint32_t queue_capacity = CANBUS_RX_QUEUE_DEPTH - 1u;

    init_fake_app();
    canbus_device_init(&app.board.canbus, &hcan);
    charger_init(&app.board.charger, &app.board.canbus);

    fake_rx_hdr.IDE = CAN_ID_EXT;
    fake_rx_hdr.RTR = CAN_RTR_DATA;
    fake_rx_hdr.ExtId = CHARGER_RX_ID;
    fake_rx_hdr.DLC = 5u;
    fake_rx_data[0] = 0x0Cu;
    fake_rx_data[1] = 0x34u;
    fake_rx_data[2] = 0x00u;
    fake_rx_data[3] = 0x2Au;
    fake_rx_data[4] = 0x00u;
    fake_tick = 1234u;

    host_can_rx_isr_only(&hcan);
    CHECK(app.board.canbus.rx_isr_count == 1u);
    CHECK(canbus_rx_queue_count(&app.board.canbus) == 1u);
    CHECK(app.board.canbus.rx_packet.dlc == 0u);
    CHECK(app.board.charger.rx_count == 0u);
    CHECK(app.board.charger.read_voltage == 0.0f);

    /* Parsing happens in task context, and freshness uses receipt time rather
     * than a potentially delayed task-processing time. */
    fake_tick = 2000u;
    CHECK(canbus_process_rx_queue(&app.board.canbus, &app, 1u) == 1u);
    CHECK(app.board.canbus.rx_processed_count == 1u);
    CHECK(canbus_rx_queue_count(&app.board.canbus) == 0u);
    CHECK(app.board.charger.rx_count == 1u);
    CHECK(fabsf(app.board.charger.read_voltage - 312.4f) < 0.01f);
    CHECK(app.board.charger.last_rx_tick == 1234u);
    CHECK(app.board.canbus.rx_packet.tick == 1234u);

    /* A callback from a different CAN peripheral must not consume or publish
     * a frame into this device's queue. */
    host_can_rx_isr_only(&wrong_hcan);
    CHECK(app.board.canbus.rx_isr_count == 1u);
    CHECK(canbus_rx_queue_count(&app.board.canbus) == 0u);

    /* Remote request frames carry no charger status payload. */
    fake_rx_hdr.RTR = CAN_RTR_REMOTE;
    fake_tick = 2100u;
    host_can_rx_isr_only(&hcan);
    CHECK(canbus_process_rx_queue(&app.board.canbus, &app, 1u) == 0u);
    CHECK(app.board.canbus.rx_filtered_count == 1u);
    CHECK(app.board.canbus.rx_packet.rtr == CAN_RTR_DATA);
    CHECK(app.board.charger.rx_count == 1u);

#if AMS_ENABLE_HIL_CAN
    /* HIL state follows the same ownership rule: no ISR-side mutation. */
    memset(&fake_rx_hdr, 0, sizeof(fake_rx_hdr));
    memset(fake_rx_data, 0, sizeof(fake_rx_data));
    fake_rx_hdr.IDE = CAN_ID_STD;
    fake_rx_hdr.RTR = CAN_RTR_DATA;
    fake_rx_hdr.StdId = AMS_HIL_CAN_ID_MEAS;
    fake_rx_hdr.DLC = 7u;
    fake_rx_data[0] = 0x7Bu;
    fake_rx_data[1] = 0x00u;
    fake_tick = 2200u;
    host_can_rx_isr_only(&hcan);
    CHECK(app.hil.meas.fresh == 0u);
    CHECK(canbus_process_rx_queue(&app.board.canbus, &app, 1u) == 1u);
    CHECK(app.hil.meas.fresh == 1u);
    CHECK(app.hil.meas.last_rx_tick == 2200u);
#endif

    /* A HAL receive failure is counted in the ISR, then converted into an
     * application-visible soft CAN fault by task context. */
    fake_rx_status = HAL_ERROR;
    host_can_rx_isr_only(&hcan);
    CHECK(app.board.canbus.rx_hal_error_count == 1u);
    CHECK(app.canbus_fault == false);
    CHECK(canbus_process_rx_queue(&app.board.canbus, &app, 0u) == 0u);
    CHECK(app.canbus_fault == true);
    CHECK(app.can_error_count == 1u);
    CHECK((app.can_error_code & HAL_CAN_ERROR_RX_FOV0) != 0u);
    CHECK(strcmp(canbus_error_str(app.can_error_code), "rx_fifo0_overrun") == 0);

    /* Reinitialize, fill past ring capacity without task service, and verify
     * exact loss accounting plus FIFO order during bounded draining. */
    init_fake_app();
    canbus_device_init(&app.board.canbus, &hcan);
    fake_rx_hdr.IDE = CAN_ID_EXT;
    fake_rx_hdr.RTR = CAN_RTR_DATA;
    fake_rx_hdr.ExtId = CHARGER_RX_ID;
    fake_rx_hdr.DLC = 5u;

    for(uint32_t i = 0u; i < (CANBUS_RX_QUEUE_DEPTH + 5u); i++)
    {
        fake_tick = i;
        fake_rx_data[0] = (uint8_t)i;
        host_can_rx_isr_only(&hcan);
    }

    CHECK(app.board.canbus.rx_isr_count == (CANBUS_RX_QUEUE_DEPTH + 5u));
    CHECK(canbus_rx_queue_count(&app.board.canbus) == queue_capacity);
    CHECK(app.board.canbus.rx_queue_high_water == queue_capacity);
    CHECK(app.board.canbus.rx_queue_drop_count == 6u);
    CHECK(app.board.canbus.rx_packet.dlc == 0u);

    CHECK(canbus_process_rx_queue(&app.board.canbus, &app, 7u) == 7u);
    CHECK(app.board.canbus.rx_packet.data[0] == 6u);
    CHECK(canbus_rx_queue_count(&app.board.canbus) == (queue_capacity - 7u));
    CHECK(app.canbus_fault == true);
    CHECK(app.can_error_count == 6u);
    CHECK((app.can_error_code & HAL_CAN_ERROR_RX_FOV0) != 0u);

    CHECK(canbus_process_rx_queue(&app.board.canbus, &app, CANBUS_RX_QUEUE_DEPTH) ==
          (queue_capacity - 7u));
    CHECK(canbus_rx_queue_count(&app.board.canbus) == 0u);
    CHECK(app.board.canbus.rx_processed_count == queue_capacity);
    CHECK(app.board.canbus.rx_packet.data[0] == (uint8_t)(queue_capacity - 1u));

    /* Exercise the physical end of the array after both indices stopped at
     * slot 95, proving that enqueue/dequeue preserve order across wrap. */
    for(uint8_t i = 0u; i < 12u; i++)
    {
        fake_rx_data[0] = (uint8_t)(0xA0u + i);
        host_can_rx_isr_only(&hcan);
    }
    CHECK(canbus_rx_queue_count(&app.board.canbus) == 12u);
    CHECK(canbus_process_rx_queue(&app.board.canbus, &app, 12u) == 12u);
    CHECK(app.board.canbus.rx_packet.data[0] == 0xABu);
    CHECK(canbus_rx_queue_count(&app.board.canbus) == 0u);

    /* Loss counters are edge-accounted; repeatedly servicing an empty queue
     * must not count the same six dropped frames again. */
    CHECK(canbus_process_rx_queue(&app.board.canbus, &app, CANBUS_RX_QUEUE_DEPTH) == 0u);
    CHECK(app.can_error_count == 6u);
}
