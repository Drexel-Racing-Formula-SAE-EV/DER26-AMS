/*
 * Author: Mahad Faisal* (2026)
 * AMS host tests: CAN telemetry, priority, transmit queue, logger and charger messages.
 * Included by ams_host_test_runner.c, not compiled on its own.
 */

static void test_can_telemetry_packets(void){
    init_fake_app(); static CAN_HandleTypeDef hcan; app.board.canbus.hcan = &hcan;
    app.state = STATE_DISCARGE; app.air_state = true; app.current = -12.3f; app.imd_ok=true; app.imd_status=IMD_NORMAL; app.board.imd.duty=42.5f; app.max_temp=37.2f; app.min_voltage=3.201f; app.max_voltage=4.099f;
    for(int i=0;i<NFANS;i++) app.board.fans[i].duty_cycle = (float)(i*10);
    for(int ic=0; ic<NSMBS; ic++) for(int c=0;c<NCELLS;c++) app.acc.smb_ics[ic].cell.c_codes[c] = code_for_volts(3.0f + 0.001f*(float)(ic*NCELLS+c));
    host_mark_updated_cells(&app);
    accumulator_update_voltage_stats_at(&app.acc, fake_tick);
    for(int ic=0; ic<NSMBS; ic++) for(int s=0;s<NTEMPS;s++) app.acc.smb_ics[ic].temp.raw[s] = raw_for_temp_c(37.2f);
    host_mark_updated_temps(&app, (1UL << NTEMPS) - 1UL);
    accumulator_update_temp_stats_at(&app.acc, fake_tick);
    sil_publish_temp_state(&app);
    tx_count=0; tx_free_level=3;
    CHECK(send_ecu_ams_status(&app.board.canbus, &app) == HAL_OK);
    CHECK(send_ecu_ams_voltages(&app.board.canbus, &app) == HAL_OK);
    CHECK(send_ecu_ams_temps(&app.board.canbus, &app) == HAL_OK);
    CHECK(send_ecu_ams_fans(&app.board.canbus, &app) == HAL_OK);
    CHECK(tx_count == HOST_ECU_FRAME_COUNT);
    for(uint32_t i=0;i<tx_count;i++){ CHECK(tx_log[i].ide == CAN_ID_STD); CHECK(tx_log[i].stdid == AMS_LEGACY_TELEM_CAN_ID); CHECK(tx_log[i].dlc == 8u); CHECK(word_at(i,0) == i); }
    CHECK(word_at(0,1) == STATE_DISCARGE); CHECK(word_at(0,2) == 1u); CHECK((int16_t)word_at(0,3) == -123);
    CHECK(word_at(2,1) == 372u); CHECK(word_at(2,2) == 3201u); CHECK(word_at(2,3) == 4099u);
    // Last voltage packet of last segment carries cells 72,73,74, not zeroed.
    CHECK(word_at(27,1) > 3060u && word_at(27,3) > 3070u);
    // All eight packets carry the 24 real thermistors in each segment.
    CHECK(word_at(35,1) > 200u && word_at(35,2) > 200u && word_at(35,3) > 200u);
    // Fan packets include 6 real fans then zero padding.
    CHECK(word_at(68,1) == 0u && word_at(68,2) == 100u && word_at(68,3) == 200u);
    CHECK(word_at(69,1) == 300u && word_at(69,2) == 400u && word_at(69,3) == 500u);
    CHECK(word_at(70,1) == 0u && word_at(71,3) == 0u);

    tx_count=0; tx_free_level=0; fake_tick=0;
    CHECK(send_ecu_ams_status(&app.board.canbus, &app) == HAL_TIMEOUT);
}

static void test_can_telemetry_pacing_and_snapshot(void)
{
    static CAN_HandleTypeDef hcan;
    init_fake_app();
    app.board.canbus.hcan = &hcan;
    app.state = STATE_DISCARGE;
    fake_tick = 100u;
    fill_nominal_pack(&app, 3.900f);
    (void)host_publish_measurement_snapshot(
        &app,
        100u,
        12.0f,
        AMS_MEAS_VALID_VOLTAGE | AMS_MEAS_VALID_TEMPERATURE |
        AMS_MEAS_VALID_CURRENT | AMS_MEAS_BALANCE_RECOVERED);

    ams_measurement_snapshot_t frozen;
    CHECK(ams_measurement_store_copy_latest(&app.measurement_store, &frozen));
    can_measurement_view_t view;
    can_measurement_view_build(&app, &frozen, &view);
    CHECK(view.measurement_sequence == frozen.sequence);

    /* Mutating the live driver state after publication must not change the
     * values serialized for this CAN phase. */
    app.acc.cell_voltage_mv[0][0] = 4100u;

    uint32_t total_frames = 0u;
    for(uint8_t phase = 0u; phase < CAN_TELEMETRY_PHASE_COUNT; phase++)
    {
        tx_count = 0u;
        tx_free_level = 3u;
        CHECK(send_ecu_compact_telemetry(&app.board.canbus,
                                         &app,
                                         &view,
                                         phase) == HAL_OK);
        CHECK(send_ecu_ams_phase(&app.board.canbus,
                                 &app,
                                 &view,
                                 phase) == HAL_OK);
        CHECK(send_logger_phase(&app.board.canbus,
                                &app,
                                &view,
                                phase,
                                7u) == HAL_OK);

        uint32_t expected = (phase == 0u) ?
            (67u + (AMS_ENABLE_APM_2950 ? 3u : 0u)) : 39u;
        CHECK(tx_count == expected);
        CHECK(tx_count <= 70u);
        total_frames += tx_count;

        uint32_t meta_index =
            HOST_ECU_COMPACT_FRAME_COUNT +
            ((phase == 0u) ? HOST_ECU_PHASE0_FRAME_COUNT : 13u);
        CHECK(tx_log[meta_index].stdid == AMS_LOGGER_CAN_ID_SNAPSHOT_META);
        CHECK(tx_log[meta_index].data[1] == 7u);
        CHECK(tx_log[meta_index].data[2] == phase);
        CHECK(tx_log[meta_index].data[3] == CAN_TELEMETRY_PHASE_COUNT);
        uint32_t meta_sequence =
            ((uint32_t)tx_log[meta_index].data[4] << 24u) |
            ((uint32_t)tx_log[meta_index].data[5] << 16u) |
            ((uint32_t)tx_log[meta_index].data[6] << 8u) |
            (uint32_t)tx_log[meta_index].data[7];
        CHECK(meta_sequence == frozen.sequence);

        for(uint32_t frame = meta_index + 1u; frame < tx_count; frame++)
        {
            if((tx_log[frame].stdid == AMS_LOGGER_CAN_ID_CELL_DETAIL) ||
               (tx_log[frame].stdid == AMS_LOGGER_CAN_ID_TEMP_DETAIL))
            {
                CHECK(ams_logger_phase_from_tag(tx_log[frame].data[0]) == phase);
                CHECK(ams_logger_seq5_from_tag(tx_log[frame].data[0]) == (7u & 0x1Fu));
            }
        }

        if(phase == 0u)
        {
            /* Compact electrical is frame 1. The phase-0 legacy voltage
             * starts after five compact + three status + four fan frames. */
            CHECK(word_at(1u, 0u) == sat_u16_scaled(view.pack_voltage_V, 10.0f));
            CHECK(word_at(HOST_ECU_COMPACT_FRAME_COUNT + 7u, 1u) == frozen.cell_mv[0][0]);
            CHECK(word_at(HOST_ECU_COMPACT_FRAME_COUNT + 7u, 1u) != 4100u);
        }
    }

    CHECK(total_frames == ((67u + (AMS_ENABLE_APM_2950 ? 3u : 0u)) +
          ((uint32_t)(CAN_TELEMETRY_PHASE_COUNT - 1u) * 39u)));

    /* Mutate live thermal/fan state after the first compact frame.  The
     * thermal frame later in the same four-frame bundle must still contain
     * the values captured before transmission began. */
    for(uint8_t fan = 0u; fan < NFANS; fan++)
    {
        app.board.fans[fan].duty_cycle = 10.0f;
    }
    app.temp_warning = false;
    app.temp_fan_max = false;
    app.temp_charge_stop = false;
    app.temp_overtemp_pending = false;
    app.overtemp_fault = false;
    app.severe_overtemp_fault = false;
    app.fan_fault = false;
    app.temp_read_fault = false;
    tx_count = 0u;
    fake_can_add_tx_call_count = 0u;
    fake_can_mutate_after_tx_count = 1u;
    CHECK(send_ecu_compact_telemetry(&app.board.canbus,
                                     &app,
                                     &view,
                                     9u) == HAL_OK);
    CHECK(tx_count == HOST_ECU_COMPACT_FRAME_COUNT);
    CHECK(tx_log[2].stdid == AMS_ECU_CAN_ID_THERMAL);
    CHECK(tx_log[2].data[6] == 10u);
    CHECK(tx_log[2].data[7] == 0u);
    CHECK(app.temp_warning == true);
    CHECK(app.board.fans[0].duty_cycle == 100.0f);
    fake_can_mutate_after_tx_count = 0u;
}

static void test_can_priority_metrics_and_deadlines(void)
{
    static CAN_HandleTypeDef hcan;

    /* Legacy encoder-level compatibility check: advisory power-frame failures
     * do not reclassify the required scalar authority set.  Production V4 TX
     * uses the asynchronous scheduler below this encoding layer. */
    init_fake_app();
    app.board.canbus.hcan = &hcan;
    tx_count = 0u;
    tx_free_level = 3u;
    fake_can_add_tx_call_count = 0u;
    fake_can_fail_on_call = 5u;
    CHECK(send_ecu_power_bundle(&app.board.canbus, &app, 3u,
                                fake_tick) == HAL_OK);
    CHECK(fake_can_add_tx_call_count == 6u);
    CHECK(tx_count == 5u);
    CHECK(tx_log[0].stdid == AMS_POWER_CAN_DCL_ID);
    CHECK(tx_log[1].stdid == AMS_POWER_CAN_CCL_ID);
    CHECK(tx_log[2].stdid == AMS_POWER_CAN_SOH_ID);
    CHECK(tx_log[3].stdid == AMS_POWER_CAN_ENVELOPE_ID);
    CHECK(tx_log[4].stdid == AMS_POWER_CAN_BINDINGS_ID);

    tx_count = 0u;
    fake_can_add_tx_call_count = 0u;
    fake_can_fail_on_call = 6u;
    CHECK(send_ecu_power_bundle(&app.board.canbus, &app, 4u,
                                fake_tick) == HAL_OK);
    CHECK(fake_can_add_tx_call_count == 6u);
    CHECK(tx_count == 5u);
    CHECK(tx_log[4].stdid == AMS_POWER_CAN_STRATEGY_ID);
    fake_can_fail_on_call = 0u;

    /* In V4, publishing a critical command and loading it into bxCAN are
     * separate events. A HAL load failure leaves the frame pending, records a
     * real critical transport error, and suspends further pump retries for the
     * remainder of this CAN-task period. It is NOT a compact/detail builder
     * failure and cannot create a mailbox-timeout pseudo-fault. */
    init_fake_app();
    fill_nominal_pack(&app, 3.700f);
    app.board.canbus.hcan = &hcan;
    app.state = STATE_DISCARGE;
    app.board.charger.shutdown_pending = true;
    app.board.charger.shutdown_frames_remaining = 2u;
    app.board.charger.shutdown_request_count = 1u;
    tx_count = 0u;
    tx_free_level = 3u;
    fake_can_fail_on_call = 1u;
    run_one_canbus_task_iteration(&app);
    CHECK(app.can_tx_critical_attempt_count == 1u);
    CHECK(app.can_tx_critical_fail_count == 0u);
    CHECK(app.can_tx_compact_bundle_count == 1u);
    CHECK(app.can_tx_compact_bundle_fail_count == 0u);
    CHECK(app.can_tx_detail_phase_count == 0u);
    CHECK(app.can_tx_detail_phase_fail_count == 0u);
    CHECK(app.board.canbus.tx_hal_load_error_critical_count == 1u);
    CHECK(app.board.canbus.tx_charger_shutdown_load_error_count == 1u);
    CHECK(app.board.charger.tx_fail == true);
    CHECK(app.board.charger.shutdown_tx_fail_count == 1u);
    CHECK(app.canbus_fault == true);
    CHECK(app.can_task_cycle_count == 1u);

    /* A protected HAL-load failure is likewise a transport-health event while
     * detail is allowed to remain pending instead of being "suppressed" merely
     * because the hardware mailboxes/controller were temporarily unavailable. */
    init_fake_app();
    fill_nominal_pack(&app, 3.700f);
    app.board.canbus.hcan = &hcan;
    app.state = STATE_DISCARGE;
    fake_can_add_tx_status = HAL_ERROR;
    tx_count = 0u;
    tx_free_level = 3u;
    run_one_canbus_task_iteration(&app);
    CHECK(app.can_tx_compact_bundle_count == 1u);
    CHECK(app.can_tx_compact_bundle_fail_count == 0u);
    CHECK(app.can_tx_detail_phase_count == 0u);
    CHECK(app.can_tx_detail_phase_fail_count == 0u);
    CHECK(app.can_tx_detail_suppressed_count == 0u);
    CHECK(app.board.canbus.tx_hal_load_error_protected_count == 1u);
    CHECK(app.canbus_fault == true);
    CHECK(app.can_task_cycle_count == 1u);

    /* A load error that occurs only when observational detail is being loaded
     * is counted and retried later, but does not revoke CAN authority by itself.
     * Exercise the async detail publisher directly: the production task delays
     * its first detail snapshot by 500 ms to avoid a boot-time telemetry burst. */
    init_fake_app();
    app.board.canbus.hcan = &hcan;
    tx_count = 0u;
    tx_free_level = 3u;
    fake_can_add_tx_call_count = 0u;
    fake_can_fail_on_call = 1u;
    CHECK(canbus_tx_build_begin(&app.board.canbus, CANBUS_TX_BUILD_DETAIL,
                                77u, fake_tick, CANBUS_TX_TAG_NONE) == HAL_OK);
    CHECK(canbus_tx_build_append(&app.board.canbus, CAN_ID_STD,
                                 AMS_LOGGER_CAN_ID_HEARTBEAT,
                                 (uint8_t[8]){0}) == HAL_OK);
    CHECK(canbus_tx_build_commit(&app.board.canbus, 0u) == HAL_OK);
    CHECK(app.board.canbus.tx_hal_load_error_detail_count == 1u);
    CHECK(app.board.canbus.tx_hal_load_error_protected_count == 0u);
    canbus_poll_errors(&app.board.canbus, &app);
    CHECK(app.canbus_fault == false);
    CHECK(app.can_error_count == 1u); /* observable diagnostic, non-gating */

    /* Detail publication capacity failure is source-side and observable; it
     * must not be confused with normal ACTIVE/PENDING supersession. */
    init_fake_app();
    app.board.canbus.hcan = &hcan;
    CHECK(canbus_tx_build_begin(&app.board.canbus, CANBUS_TX_BUILD_DETAIL,
                                88u, fake_tick, CANBUS_TX_TAG_NONE) == HAL_OK);
    for(uint16_t i = 0u; i < AMS_CAN_TX_DETAIL_MAX_FRAMES; ++i)
    {
        CHECK(canbus_tx_build_append(&app.board.canbus, CAN_ID_STD,
                                     AMS_LOGGER_CAN_ID_HEARTBEAT,
                                     (uint8_t[8]){0}) == HAL_OK);
    }
    CHECK(canbus_tx_build_append(&app.board.canbus, CAN_ID_STD,
                                 AMS_LOGGER_CAN_ID_HEARTBEAT,
                                 (uint8_t[8]){0}) == HAL_ERROR);
    CHECK(app.board.canbus.tx_build_overflow_count == 1u);
    CHECK(app.board.canbus.tx_build_detail_overflow_count == 1u);
    CHECK(app.board.canbus.tx_build_commit_reject_count == 0u);
    canbus_tx_build_cancel(&app.board.canbus);

    /* The async architecture's task timing is encoding/publication work, not
     * simulated CAN wire serialization.  A normal host iteration therefore
     * stays inside the 100 ms task budget even though the idealized host pump
     * completes every accepted frame immediately. */
    init_fake_app();
    fill_nominal_pack(&app, 3.700f);
    app.board.canbus.hcan = &hcan;
    app.state = STATE_DISCARGE;
    fake_tick = 500u;
    tx_count = 0u;
    tx_free_level = 3u;
    run_one_canbus_task_iteration(&app);
    CHECK(app.can_task_cycle_count == 1u);
    CHECK(app.can_task_deadline_miss_count == 0u);
    CHECK(app.can_task_last_duration_ms <= AMS_CAN_ECU_FAST_PERIOD_MS);

    sil_prepare_cli_capture();
    CHECK(get_can_diag(0, NULL) == 0);
    CHECK(strstr(cli_capture, "CAN TX") != NULL);
    CHECK(strstr(cli_capture, "deadline:0") != NULL);
}


static void test_can_tx_pump_handoff_and_mailbox_fsm(void)
{
    static CAN_HandleTypeDef hcan;
    canbus_device_t *dev;

    init_fake_app();
    dev = &app.board.canbus;
    dev->hcan = &hcan;

    /* Lost-kick prevention: a deferred kick is consumed while ownership stays
     * held; only an atomic no-kick observation releases tx_pump_busy. */
    dev->tx_pump_busy = false;
    dev->tx_kick_pending = false;
    CHECK(canbus_tx_claim_task(dev) == true);
    CHECK(dev->tx_pump_busy == true);
    dev->tx_kick_pending = true;
    CHECK(canbus_tx_release_or_reloop_task(dev) == true);
    CHECK(dev->tx_pump_busy == true);
    CHECK(dev->tx_kick_pending == false);
    CHECK(canbus_tx_release_or_reloop_task(dev) == false);
    CHECK(dev->tx_pump_busy == false);

    dev->tx_pump_busy = true;
    dev->tx_kick_pending = false;
    uint32_t deferred_before = dev->tx_pump_deferred_kick_count;
    CHECK(canbus_tx_claim_task(dev) == false);
    CHECK(dev->tx_kick_pending == true);
    CHECK(dev->tx_pump_deferred_kick_count == deferred_before + 1u);
    dev->tx_pump_busy = false;
    dev->tx_kick_pending = false;

    /* Mailbox completion settles LOADED exactly once. */
    ams_can_tx_frame_t f = {0};
    f.id = AMS_ECU_CAN_ID_STATUS;
    f.ide = CAN_ID_STD;
    f.dlc = 8u;
    f.tx_class = AMS_CAN_TX_CLASS_PROTECTED_REQUIRED;
    CHECK(ams_can_tx_publish_protected(&dev->tx_scheduler, 1u, 0u,
                                       &f, 1u, 1u, NULL));
    ams_can_tx_token_t tok;
    ams_can_tx_frame_t out;
    CHECK(ams_can_tx_reserve_next(&dev->tx_scheduler, &tok, &out));
    ams_can_tx_mark_loaded(&dev->tx_scheduler, &tok);
    dev->tx_mailbox_meta[0].state = CANBUS_TX_MB_LOADED;
    dev->tx_mailbox_meta[0].token = tok;
    dev->tx_mailbox_meta[0].controller_epoch = dev->tx_scheduler.controller_epoch;
    canbus_tx_complete_callback(dev, 0u, false);
    CHECK(dev->tx_mailbox_meta[0].state == CANBUS_TX_MB_FREE);
    CHECK(dev->tx_complete_count == 1u);

    /* Abort requested but normal completion wins the race: one FREE
     * transition, on-wire completion recorded, no double-free. */
    CHECK(ams_can_tx_publish_protected(&dev->tx_scheduler, 2u, 0u,
                                       &f, 1u, 1u, NULL));
    CHECK(ams_can_tx_reserve_next(&dev->tx_scheduler, &tok, &out));
    ams_can_tx_mark_loaded(&dev->tx_scheduler, &tok);
    ams_can_tx_mark_abort_requested(&dev->tx_scheduler, &tok);
    dev->tx_mailbox_meta[1].state = CANBUS_TX_MB_ABORT_REQUESTED;
    dev->tx_mailbox_meta[1].token = tok;
    dev->tx_mailbox_meta[1].controller_epoch = dev->tx_scheduler.controller_epoch;
    canbus_tx_complete_callback(dev, 1u, false);
    CHECK(dev->tx_mailbox_meta[1].state == CANBUS_TX_MB_FREE);
    CHECK(dev->tx_abort_race_complete_count == 1u);

    /* Abort callback wins: generation settles as discarded, not falsely as an
     * on-wire completion. */
    CHECK(ams_can_tx_publish_protected(&dev->tx_scheduler, 3u, 0u,
                                       &f, 1u, 1u, NULL));
    CHECK(ams_can_tx_reserve_next(&dev->tx_scheduler, &tok, &out));
    ams_can_tx_mark_loaded(&dev->tx_scheduler, &tok);
    ams_can_tx_mark_abort_requested(&dev->tx_scheduler, &tok);
    dev->tx_mailbox_meta[2].state = CANBUS_TX_MB_ABORT_REQUESTED;
    dev->tx_mailbox_meta[2].token = tok;
    dev->tx_mailbox_meta[2].controller_epoch = dev->tx_scheduler.controller_epoch;
    canbus_tx_complete_callback(dev, 2u, true);
    CHECK(dev->tx_mailbox_meta[2].state == CANBUS_TX_MB_FREE);
    CHECK(dev->tx_abort_complete_count == 1u);

    /* A delayed callback from an old controller epoch is observable but cannot
     * mutate the recovered newest scheduler generation. */
    CHECK(ams_can_tx_publish_protected(&dev->tx_scheduler, 4u, 0u,
                                       &f, 1u, 1u, NULL));
    CHECK(ams_can_tx_reserve_next(&dev->tx_scheduler, &tok, &out));
    ams_can_tx_mark_loaded(&dev->tx_scheduler, &tok);
    dev->tx_mailbox_meta[0].state = CANBUS_TX_MB_LOADED;
    dev->tx_mailbox_meta[0].token = tok;
    dev->tx_mailbox_meta[0].controller_epoch = tok.controller_epoch;
    ams_can_tx_controller_epoch_reset(&dev->tx_scheduler);
    uint32_t unexpected_before = dev->tx_unexpected_callback_count;
    canbus_tx_complete_callback(dev, 0u, false);
    CHECK(dev->tx_unexpected_callback_count == unexpected_before + 1u);
    CHECK(dev->tx_mailbox_meta[0].state == CANBUS_TX_MB_FREE);
}

static void test_logger_can_contract_packets(void){
    init_fake_app(); static CAN_HandleTypeDef hcan; app.board.canbus.hcan = &hcan;
    app.state = STATE_DISCARGE;
    app.bms_state = true;
    app.air_state = true;
    app.imd_ok = true;
    app.current = -12.3f;
    app.current_valid = true;
    app.current_selected_range = CURRENT_SENSOR_RANGE_50A;
    app.current_meas_reason = CURRENT_SENSOR_REASON_OK;
    app.current_fault_reason = CURRENT_FAULT_REASON_NONE;
    app.current_fault_latched_reason = CURRENT_FAULT_REASON_NONE;
    app.current_fault_mode = CURRENT_FAULT_MODE_DRIVE;
    for(int i=0;i<NFANS;i++) app.board.fans[i].duty_cycle = (float)(i * 15);

    for(int ic=0; ic<NSMBS; ic++){
        for(int c=0;c<NCELLS;c++) app.acc.smb_ics[ic].cell.c_codes[c] = code_for_volts(3.500f + 0.001f * (float)(ic * NCELLS + c));
        for(int s=0;s<NTEMPS;s++) app.acc.smb_ics[ic].temp.raw[s] = raw_for_temp_c(25.0f + (float)s * 0.1f);
    }
    app.acc.smb_ics[NSMBS - 1u].cell.c_codes[NCELLS - 1u] = code_for_volts(4.014f);
    app.acc.smb_ics[NSMBS - 1u].temp.raw[NTEMPS - 1u] = raw_for_temp_c(44.4f);
    app.acc.smb_ics[0].temp.raw[5] = -1;
    fake_tick = 12345u;   /* read just before they are sent */
    host_mark_updated_cells(&app);
    host_mark_updated_temps(&app, (1UL << NTEMPS) - 1UL);
    accumulator_update_voltage_stats_at(&app.acc, fake_tick);
    accumulator_update_temp_stats_at(&app.acc, fake_tick);
    voltage_fault_update(&app.voltage_fault_state, &app.acc);
    app.voltage_valid = app.voltage_fault_state.voltage_valid;
    app.voltage_usable_cell_count = app.voltage_fault_state.usable_cell_count;
    app.voltage_updated_cell_count = app.voltage_fault_state.updated_cell_count;
    app.voltage_stale_cell_count = app.voltage_fault_state.stale_cell_count;
    app.max_voltage_seg = app.voltage_fault_state.max_cell_segment;
    app.max_voltage_cell = app.voltage_fault_state.max_cell_index;
    app.min_voltage_seg = app.voltage_fault_state.min_cell_segment;
    app.min_voltage_cell = app.voltage_fault_state.min_cell_index;
    sil_publish_temp_state(&app);
    /* One dead thermistor is within the fault rules; the others are logged. */
    app.temp_valid = app.temp_authority_valid = true;
    app.temp_fault = app.temp_read_fault = false;
    app.temp_authority_oldest_tick = fake_tick;

    app.acc.smb.spi_debug.enabled = true;
    app.acc.smb.spi_debug.last_status = CELL_TIMEOUT;
    app.acc.smb.spi_debug.last_xfer_status = CELL_BUSY;
    app.acc.smb.spi_debug.last_op = ADBMS6830_SPI_OP_READ_STATUS;
    app.acc.smb.spi_debug.error_count = 7u;
    app.acc.smb.spi_debug.cmd_counter_error_count = 3u;
    app.acc.smb.spi_debug.last_read_pec_pass_mask = 0x001Fu;
    app.acc.smb.spi_debug.last_read_pec_fail_mask = 0x0004u;
    app.acc.smb.spi_debug.cmd_counter_mismatch_mask = 0x0008u;
    app.acc.smb.spi_debug.last_cmd[0] = 0x00u;
    app.acc.smb.spi_debug.last_cmd[1] = 0x32u;
    app.acc.apm.spi_debug.enabled = true;
    app.acc.apm.spi_debug.last_status = HAL_ERROR;
    app.acc.apm.spi_debug.last_xfer_status = HAL_TIMEOUT;
    app.acc.apm.spi_debug.last_op = ADBMS2950_SPI_OP_PROBE;
    app.acc.apm.spi_debug.error_count = 2u;
    app.acc.apm.spi_debug.last_read_pec_fail_mask = 0x0001u;
    app.acc.pec_fail_voltage_mask[NSMBS - 1u] = 0x0101u;

    app.reset_flags = 0xA5A55A5Au;
    app.last_panic_reason = AMS_PANIC_ERROR_HANDLER;
    app.safety_panic_count = 2u;
    app.bms_output_block_count = 9u;
    app.watchdog_runtime_enabled = true;
    app.watchdog_hw_started = true;
    app.watchdog_feed_count = 42u;
    app.watchdog_block_count = 3u;
    app.watchdog_last_block_reason = AMS_WATCHDOG_BLOCK_HARD_FAULT;
    app.watchdog_last_feed_tick = 12000u;
    app.adbms_scan_count = 0x0123u;
    app.adbms_status_diag_count = 4u;
    app.adbms_config_diag_count = 5u;
    app.adbms_open_wire_diag_count = 6u;
    app.adbms_last_diag_status = CELL_BUSY;
    app.adbms_diag_fault = true;
    app.adbms_config_fault = true;
    app.adbms_balance_write_fault = true;
    app.adbms_balance_write_fail_count = 7u;
    app.adbms_scan_active = true;
    app.hil.meas.fresh = 1u;
    app.hil.truth.fresh = 1u;
    app.hil.summary.fresh = 1u;
    app.board.current_sensor.count_high = 0x0ABCu;
    app.board.current_sensor.count_low = 0x0123u;
    app.board.current_sensor.count_high_fresh = true;
    app.board.current_sensor.count_low_fresh = true;
    app.board.current_sensor.last_read_ok = true;
    app.board.current_sensor.current_valid = true;
    app.current_selected_range = CURRENT_SENSOR_RANGE_800A;
    app.current_meas_reason = CURRENT_SENSOR_REASON_SENSOR_SATURATION;
    app.board.charger.read_current = -4.2f;
    app.board.charger.disable_reason_mask = CHARGER_DISABLE_REASON_TX_FAIL;
    app.board.charger.last_tx_status = HAL_TIMEOUT;
    app.board.charger.tx_count = 9u;
    app.board.charger.rx_count = 10u;
    app.board.charger.tx_fail_count = 2u;

#if AMS_ENABLE_APM_2950
    app.acc.apm.health.initialized = true;
    app.acc.apm.health.sid_valid = true;
    app.acc.apm.health.config_valid = true;
    app.acc.apm.health.sample_valid = true;
    app.acc.apm.health.current_valid = true;
    app.acc.apm.health.pack_voltage_valid = true;
    app.acc.apm.health.refup = true;
    app.acc.apm.health.snapshot_active = true;
    app.acc.apm.health.last_stage = (adbms2950_stage_t)7u;
    app.acc.apm.health.last_reason = (adbms2950_reason_t)3u;
    app.acc.apm.health.device_id = 6u;
    app.acc.apm.health.i1_conversion_count = 0x1234u;
    app.acc.apm.health.last_update_ms = 12000u;
    app.acc.apm.health.current_a = 12.34f;
    app.acc.apm.health.pack_voltage_v = 321.5f;
    app.acc.apm.health.i1_raw = -123456;
    app.acc.apm.health.vb1_raw = -321;
    app.acc.apm.health.i1_conversion_phase = 7u;
    app.acc.apm.redundant_sample.valid = true;
    app.acc.apm.redundant_sample.current2_a = -4.56f;
    app.acc.apm.redundant_sample.pack_voltage2_v = 320.8f;
    app.acc.apm.calibration.profile = ADBMS2950_CAL_PROFILE_EVAL_BASIC;
#endif

    tx_count=0; tx_free_level=3; fake_tick=12345u;
    app.current_sample_tick = fake_tick;
    CHECK(send_logger_telemetry(&app.board.canbus, &app) == HAL_OK);
    CHECK(tx_count == HOST_LOGGER_FRAME_COUNT);

    CHECK(tx_log[0].ide == CAN_ID_STD && tx_log[0].stdid == AMS_LOGGER_CAN_ID_HEARTBEAT);
    CHECK(tx_log[0].data[0] == AMS_LOGGER_PROTOCOL_VERSION);
    CHECK(tx_log[0].data[2] == STATE_DISCARGE);
    CHECK((tx_log[0].data[3] & (1u << AMS_LOGGER_HEARTBEAT_FLAG_BMS_OK)) != 0u);
    CHECK((tx_log[0].data[4] & (1u << AMS_LOGGER_VALID_FLAG_CURRENT_VALID)) != 0u);
    CHECK(word_at(0,3) == 12u);

    CHECK(tx_log[1].stdid == AMS_LOGGER_CAN_ID_FAULT_REASONS);
    CHECK(tx_log[2].stdid == AMS_LOGGER_CAN_ID_PACK_ELECTRICAL);
    CHECK((int16_t)word_at(2,1) == -123);
    CHECK(tx_log[3].stdid == AMS_LOGGER_CAN_ID_TEMP_FAN);
    CHECK(tx_log[3].data[6] == 75u);
    CHECK(tx_log[8].stdid == AMS_LOGGER_CAN_ID_6830_LINK);
    CHECK(tx_log[8].data[0] == HAL_TIMEOUT);
    CHECK(tx_log[8].data[1] == HAL_BUSY);
    CHECK(word_at(8,2) == 0x0004u);
    CHECK(word_at(8,3) == 0x0008u);
    CHECK(tx_log[10].stdid == AMS_LOGGER_CAN_ID_2950_LINK);
    CHECK(tx_log[10].data[0] == HAL_ERROR);
    CHECK(tx_log[10].data[1] == HAL_TIMEOUT);
    CHECK(word_at(10,2) == 0x0001u);
    CHECK(tx_log[11].stdid == AMS_LOGGER_CAN_ID_TASK_HEALTH);
    CHECK(word_at(11,1) == app.heartbeat.stale_mask);
    CHECK(word_at(11,2) == app.heartbeat.seen_mask);
    CHECK(tx_log[12].stdid == AMS_LOGGER_CAN_ID_CAN_DIAG);
    CHECK(((uint32_t)tx_log[12].data[0] << 24 | (uint32_t)tx_log[12].data[1] << 16 | (uint32_t)tx_log[12].data[2] << 8 | tx_log[12].data[3]) == app.can_error_code);

    CHECK(tx_log[13].stdid == AMS_LOGGER_CAN_ID_TX_SCHED_DIAG);
    CHECK(word_at(13, 0) == sat_u16_u32(app.board.canbus.tx_scheduler.protected_deadline_miss));
    CHECK(word_at(13, 1) == sat_u16_u32(app.board.canbus.tx_scheduler.detail_superseded));
    CHECK(word_at(13, 2) == sat_u16_u32(app.board.canbus.tx_scheduler.detail_discarded_on_recovery));

    CHECK(tx_log[14].stdid == AMS_LOGGER_CAN_ID_SAFETY_DIAG);
    CHECK(((uint32_t)tx_log[14].data[0] << 24 | (uint32_t)tx_log[14].data[1] << 16 | (uint32_t)tx_log[14].data[2] << 8 | tx_log[14].data[3]) == app.reset_flags);
    CHECK(tx_log[14].data[4] == AMS_PANIC_ERROR_HANDLER);
    CHECK(tx_log[14].data[5] == 2u);
    CHECK(tx_log[14].data[6] == 9u);
    CHECK((tx_log[14].data[7] & (1u << AMS_LOGGER_SAFETY_FLAG_BMS_STATE)) != 0u);

    CHECK(tx_log[15].stdid == AMS_LOGGER_CAN_ID_WATCHDOG_DIAG);
    CHECK((tx_log[15].data[0] & (1u << AMS_LOGGER_WATCHDOG_FLAG_RUNTIME_ENABLED)) != 0u);
    CHECK((tx_log[15].data[0] & (1u << AMS_LOGGER_WATCHDOG_FLAG_HW_STARTED)) != 0u);
    CHECK(tx_log[15].data[1] == AMS_WATCHDOG_BLOCK_HARD_FAULT);
    CHECK(word_at(15,1) == 42u);
    CHECK(word_at(15,2) == 3u);

    CHECK(tx_log[16].stdid == AMS_LOGGER_CAN_ID_ADBMS_DIAG);
    CHECK(word_at(16,0) == 0x0123u);
    CHECK(tx_log[16].data[2] == 4u);
    CHECK(tx_log[16].data[3] == 5u);
    CHECK(tx_log[16].data[4] == 6u);
    CHECK(tx_log[16].data[5] == HAL_BUSY);
    CHECK((tx_log[16].data[6] & (1u << AMS_LOGGER_ADBMS_DIAG_FLAG_DIAG_FAULT)) != 0u);
    CHECK((tx_log[16].data[6] & (1u << AMS_LOGGER_ADBMS_DIAG_FLAG_CONFIG_FAULT)) != 0u);
    CHECK((tx_log[16].data[6] & (1u << AMS_LOGGER_ADBMS_DIAG_FLAG_SCAN_ACTIVE)) != 0u);
    CHECK((tx_log[16].data[6] & (1u << AMS_LOGGER_ADBMS_DIAG_FLAG_BALANCE_WRITE_FAULT)) != 0u);
    CHECK((tx_log[16].data[7] & 0x07u) == 0x07u);

    CHECK(tx_log[17].stdid == AMS_LOGGER_CAN_ID_CURRENT_ADC);
    CHECK(word_at(17,0) == 0x0ABCu);
    CHECK(word_at(17,1) == 0x0123u);
    CHECK(tx_log[17].data[4] == CURRENT_SENSOR_RANGE_800A);
    CHECK(tx_log[17].data[5] == CURRENT_SENSOR_REASON_SENSOR_SATURATION);
    CHECK((tx_log[17].data[6] & (1u << AMS_LOGGER_CURRENT_ADC_FLAG_HIGH_FRESH)) != 0u);
    CHECK((tx_log[17].data[6] & (1u << AMS_LOGGER_CURRENT_ADC_FLAG_LOW_FRESH)) != 0u);
    CHECK((tx_log[17].data[6] & (1u << AMS_LOGGER_CURRENT_ADC_FLAG_LAST_READ_OK)) != 0u);
    CHECK((tx_log[17].data[6] & (1u << AMS_LOGGER_CURRENT_ADC_FLAG_CURRENT_VALID)) != 0u);

    CHECK(tx_log[18].stdid == AMS_LOGGER_CAN_ID_CHARGER_DETAIL);
    CHECK((int16_t)word_at(18,0) == -42);
    CHECK(word_at(18,1) == CHARGER_DISABLE_REASON_TX_FAIL);
    CHECK(tx_log[18].data[4] == HAL_TIMEOUT);
    CHECK(tx_log[18].data[5] == 9u);
    CHECK(tx_log[18].data[6] == 10u);
    CHECK(tx_log[18].data[7] == 2u);

    CHECK(tx_log[19].stdid == AMS_LOGGER_CAN_ID_RTOS_DIAG);
    CHECK(word_at(19,0) == (app.rtos_heap_free_bytes / 16u));
    CHECK(word_at(19,1) == (app.rtos_heap_min_ever_free_bytes / 16u));
    CHECK(word_at(19,2) == app.rtos_stack_warn_mask);

#if AMS_ENABLE_APM_2950
    CHECK(tx_log[20].stdid == AMS_LOGGER_CAN_ID_APM_SAMPLE);
    CHECK((int16_t)word_at(20,0) == 1234);
    CHECK((int16_t)word_at(20,1) == -456);
    CHECK(word_at(20,2) == 3215u);
    CHECK(word_at(20,3) == 3208u);

    CHECK(tx_log[21].stdid == AMS_LOGGER_CAN_ID_APM_HEALTH);
    CHECK(tx_log[21].data[0] == 0xFFu);
    CHECK(tx_log[21].data[1] == 7u);
    CHECK(tx_log[21].data[2] == 3u);
    CHECK(tx_log[21].data[3] == 6u);
    CHECK(word_at(21,2) == 0x1234u);
    CHECK(word_at(21,3) == 345u);

    CHECK(tx_log[22].stdid == AMS_LOGGER_CAN_ID_APM_RAW);
    CHECK(((int32_t)((uint32_t)tx_log[22].data[0] << 24u |
                     (uint32_t)tx_log[22].data[1] << 16u |
                     (uint32_t)tx_log[22].data[2] << 8u |
                     (uint32_t)tx_log[22].data[3])) == -123456);
    CHECK((int16_t)word_at(22,2) == -321);
    CHECK(tx_log[22].data[6] == 7u);
    CHECK(tx_log[22].data[7] == ADBMS2950_CAL_PROFILE_EVAL_BASIC);
#endif

    uint32_t detail_base = 20u + (AMS_ENABLE_APM_2950 ? 3u : 0u);
    uint32_t last_cell_frame = detail_base +
        (((uint32_t)NSMBS - 1u) * 5u) + 4u;
    CHECK(tx_log[last_cell_frame].stdid == AMS_LOGGER_CAN_ID_CELL_DETAIL);
    CHECK(tx_log[last_cell_frame].data[0] == (NSMBS - 1u));
    CHECK(tx_log[last_cell_frame].data[1] == 12u);
    CHECK(word_at(last_cell_frame,3) == 4014u);

    uint32_t invalid_temp_frame = detail_base + (5u * NSMBS) + 1u;
    CHECK(tx_log[invalid_temp_frame].stdid == AMS_LOGGER_CAN_ID_TEMP_DETAIL);
    CHECK(tx_log[invalid_temp_frame].data[0] == 0u);
    CHECK(tx_log[invalid_temp_frame].data[1] == 3u);
    CHECK(word_at(invalid_temp_frame,3) == AMS_LOGGER_TEMP_INVALID_DECI_C);

    uint32_t last_temp_frame = detail_base + (5u * NSMBS) +
        (((uint32_t)NSMBS - 1u) * 8u) + 7u;
    CHECK(tx_log[last_temp_frame].stdid == AMS_LOGGER_CAN_ID_TEMP_DETAIL);
    CHECK(tx_log[last_temp_frame].data[0] == (NSMBS - 1u));
    CHECK(tx_log[last_temp_frame].data[1] == 21u);
    CHECK((int16_t)word_at(last_temp_frame,3) == 444);

    uint32_t voltage_pec_last = detail_base + (13u * NSMBS) +
        (((uint32_t)NSMBS - 1u) * 4u) + 1u;
    CHECK(tx_log[voltage_pec_last].stdid == AMS_LOGGER_CAN_ID_VOLTAGE_PEC);
    CHECK(tx_log[voltage_pec_last].data[0] == (NSMBS - 1u));
    CHECK(((uint16_t)tx_log[voltage_pec_last].data[1] << 8 | tx_log[voltage_pec_last].data[2]) == 0x0101u);
    CHECK(tx_log[voltage_pec_last].data[3] == 2u);

    uint32_t temp_mask_b_seg0 = detail_base + (13u * NSMBS) + 3u;
    CHECK(tx_log[temp_mask_b_seg0].stdid == AMS_LOGGER_CAN_ID_TEMP_MASKS_B);
    CHECK(tx_log[temp_mask_b_seg0].data[0] == 0u);
    CHECK(tx_log[temp_mask_b_seg0].data[4] == 0u);
    CHECK(tx_log[temp_mask_b_seg0].data[5] == 0u);
    CHECK(tx_log[temp_mask_b_seg0].data[6] == (1u << 5));
}

static void test_charger_rx_and_tx(void){
    init_fake_app(); static CAN_HandleTypeDef hcan; app.board.canbus.hcan=&hcan; charger_init(&app.board.charger, &app.board.canbus);
    memset(&fake_rx_hdr,0,sizeof(fake_rx_hdr)); fake_rx_hdr.IDE=CAN_ID_EXT; fake_rx_hdr.ExtId=CHARGER_RX_ID; fake_rx_hdr.DLC=5; fake_rx_data[0]=0x0C; fake_rx_data[1]=0x34; fake_rx_data[2]=0x00; fake_rx_data[3]=0x2A; fake_rx_data[4]=0x0B; fake_tick=1234;
    (void)host_receive_can_frame(&hcan);
    CHECK(fabsf(app.board.charger.read_voltage - 312.4f) < 0.01f);
    CHECK(fabsf(app.board.charger.read_current - 4.2f) < 0.01f);
    CHECK(app.board.charger.hardware_fail == true);
    CHECK(app.board.charger.overtemp_fail == true);
    CHECK(app.board.charger.input_volt_fail == false);
    CHECK(app.board.charger.voltage_sense_fail == true);
    CHECK(app.board.charger.rx_count == 1u);

    app.state=STATE_CHARGE; app.current_valid=true; app.hard_fault=false; app.voltage_fault=false; app.temp_fault=false; app.bms_state=true; app.board.charger.hardware_fail=false; app.board.charger.overtemp_fail=false; app.board.charger.input_volt_fail=false; app.board.charger.voltage_sense_fail=false; app.board.charger.communication_fail=false; app.board.charger.last_rx_tick=fake_tick;
    tx_count=0; tx_free_level=3; CHECK(canbus_send(&app.board.canbus, CAN_ID_EXT, CCS_CANBUS_ID, (uint8_t[8]){0x0C,0x30,0,0x64,0,0,0,0}) == HAL_OK);
    CHECK(tx_count == 1u && tx_log[0].ide == CAN_ID_EXT && tx_log[0].extid == CCS_CANBUS_ID);
}
