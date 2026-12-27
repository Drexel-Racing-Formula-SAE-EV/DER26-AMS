/*
 * Author: Mahad Faisal* (2026)
 * AMS host tests: CAN receive filters and queue.
 * Included by ams_host_test_runner.c, not compiled on its own.
 */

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
