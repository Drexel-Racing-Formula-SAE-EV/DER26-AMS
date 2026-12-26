/*
 * Author: Mahad Faisal* (2026)
 * AMS host tests: charge state, charger shutdown, charger command and driver edge cases.
 * Included by ams_host_test_runner.c, not compiled on its own.
 */

static void test_accumulator_tick_wrap_freshness(void)
{
    const uint32_t before_wrap = UINT32_MAX - 100u;
    const uint32_t after_wrap = 50u;
    const uint16_t cell_mv[3] = {3700u, 3701u, 3702u};
    const int16_t temp_deci_c[3] = {250, 251, 252};

    init_fake_app();
    CHECK(accumulator_hil_ingest_cell_triplet(&app.acc,
                                               0u,
                                               0u,
                                               cell_mv,
                                               before_wrap) == 0);
    CHECK(accumulator_hil_ingest_temp_triplet(&app.acc,
                                               0u,
                                               0u,
                                               temp_deci_c,
                                               before_wrap) == 0);

    accumulator_hil_refresh_update_masks(&app.acc,
                                          after_wrap,
                                          AMS_HIL_ADBMS_IMAGE_TIMEOUT_MS);
    CHECK((app.acc.smb.last_cell_updated_mask[0] & 0x0007u) == 0x0007u);
    CHECK((app.acc.smb.last_temp_updated_mask[0] & 0x00000007u) == 0x00000007u);

    accumulator_hil_refresh_update_masks(
        &app.acc,
        (uint32_t)(before_wrap + AMS_HIL_ADBMS_IMAGE_TIMEOUT_MS + 1u),
        AMS_HIL_ADBMS_IMAGE_TIMEOUT_MS);
    CHECK((app.acc.smb.last_cell_updated_mask[0] & 0x0007u) == 0u);
    CHECK((app.acc.smb.last_temp_updated_mask[0] & 0x00000007u) == 0u);

    /* Exercise the independent cell/temperature stale timers across the same
     * wrap, not just the HIL image-age gate. */
    init_fake_app();
    app.acc.smb_ics[0].cell.c_codes[0] = code_for_volts(3.700f);
    app.acc.smb.last_cell_updated_mask[0] = 0x0001u;
    accumulator_update_voltage_stats_at(&app.acc, before_wrap);
    CHECK(app.acc.cell_voltage_valid[0][0] == true);
    app.acc.smb.last_cell_updated_mask[0] = 0u;
    accumulator_update_voltage_stats_at(&app.acc, after_wrap);
    CHECK(app.acc.cell_voltage_valid[0][0] == true);
    accumulator_update_voltage_stats_at(
        &app.acc,
        (uint32_t)(before_wrap + ACCUMULATOR_CELL_STALE_TIMEOUT_MS + 1u));
    CHECK(app.acc.cell_voltage_valid[0][0] == true);
    CHECK(accumulator_cell_voltage_usable(&app.acc, 0u, 0u) == false);
    CHECK((app.acc.stale_voltage_mask[0] & 0x0001u) != 0u);

    app.acc.smb_ics[0].temp.raw[0] = raw_for_temp_c(25.0f);
    app.acc.smb.last_temp_updated_mask[0] = 0x00000001u;
    accumulator_update_temp_stats_at(&app.acc, before_wrap);
    CHECK(app.acc.temp_sensor_valid[0][0] == true);
    app.acc.smb.last_temp_updated_mask[0] = 0u;
    accumulator_update_temp_stats_at(&app.acc, after_wrap);
    CHECK(app.acc.temp_sensor_valid[0][0] == true);
    accumulator_update_temp_stats_at(
        &app.acc,
        (uint32_t)(before_wrap + ACCUMULATOR_TEMP_STALE_TIMEOUT_MS + 1u));
    CHECK(app.acc.temp_sensor_valid[0][0] == true);
    CHECK(accumulator_temp_sensor_usable(&app.acc, 0u, 0u) == false);
    CHECK((app.acc.stale_temp_mask[0] & 0x00000001u) != 0u);
}

static void test_charge_state_disable_matrix(void){
    static CAN_HandleTypeDef hcan;
    struct Case { bool hard_fault, voltage_fault, temp_fault, temp_charge_stop, bms_state, hw, ot, input, sense, timeout; uint8_t disable; } cases[] = {
        {0,0,0,0,1,0,0,0,0,0,0},
        {1,0,0,0,1,0,0,0,0,0,1},
        {0,1,0,0,1,0,0,0,0,0,1},
        {0,0,1,0,1,0,0,0,0,0,1},
        {0,0,0,1,1,0,0,0,0,0,1},
        {0,0,0,0,0,0,0,0,0,0,1},
        {0,0,0,0,1,1,0,0,0,0,1},
        {0,0,0,0,1,0,1,0,0,0,1},
        {0,0,0,0,1,0,0,1,0,0,1},
        {0,0,0,0,1,0,0,0,1,0,1},
        {0,0,0,0,1,0,0,0,0,1,1},
    };
    for(size_t i=0; i<sizeof(cases)/sizeof(cases[0]); i++){
        init_fake_app(); fill_nominal_pack(&app, 3.700f); charger_init(&app.board.charger, &app.board.canbus);
        app.board.canbus.hcan = &hcan; app.state = STATE_CHARGE; app.current_valid = true;
        app.hard_fault = cases[i].hard_fault; app.voltage_fault = cases[i].voltage_fault; app.temp_fault = cases[i].temp_fault; app.temp_charge_stop = cases[i].temp_charge_stop; app.bms_state = cases[i].bms_state;
        app.board.charger.hardware_fail = cases[i].hw; app.board.charger.overtemp_fail = cases[i].ot; app.board.charger.input_volt_fail = cases[i].input; app.board.charger.voltage_sense_fail = cases[i].sense;
        fake_tick = cases[i].timeout ? 6001u : 1000u;
        app.board.charger.last_rx_tick = 1000u;
        tx_count = 0; tx_free_level = 3; bms_pin_state = app.bms_state ? GPIO_PIN_SET : GPIO_PIN_RESET;
        run_one_canbus_task_iteration(&app);
        CHECK(tx_count == HOST_CHARGE_CAN_FRAME_COUNT);
        CHECK(tx_log[HOST_CHARGER_FRAME_INDEX].ide == CAN_ID_EXT && tx_log[HOST_CHARGER_FRAME_INDEX].extid == CCS_CANBUS_ID);
        CHECK(word_at(HOST_CHARGER_FRAME_INDEX,0) == (uint16_t)(CHARGE_MAX_VOLTAGE * 10.0f));
        CHECK(word_at(HOST_CHARGER_FRAME_INDEX,1) == (uint16_t)(CHARGE_MAX_CURRENT * 10.0f));
        CHECK(tx_log[HOST_CHARGER_FRAME_INDEX].data[4] == cases[i].disable);
        if(cases[i].disable){ CHECK(app.bms_state == false); }
        else { CHECK(app.bms_state == true && app.charger_fault == false); }
    }
}

static void test_charger_state_exit_shutdown_burst(void)
{
    static CAN_HandleTypeDef hcan;

    init_fake_app();
    charger_init(&app.board.charger, &app.board.canbus);
    app.board.canbus.hcan = &hcan;
    app.state = STATE_CHARGE;
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;

    taskENTER_CRITICAL();
    set_bms(false);
    CHECK(ams_state_transition_begin(&app,
                                     STATE_DISCARGE,
                                     AMS_STATE_TRANSITION_SERVICE_COMMAND,
                                     fake_tick) == AMS_STATE_TRANSITION_APPLIED);
    ams_state_transition_finish(&app);
    taskEXIT_CRITICAL();

    CHECK(app.board.charger.shutdown_pending == true);
    CHECK(app.board.charger.shutdown_frames_remaining == CHARGER_EXIT_DISABLE_FRAMES);
    CHECK(app.charger_fault == true);

    for(uint8_t frame = 0u; frame < CHARGER_EXIT_DISABLE_FRAMES; frame++)
    {
        tx_count = 0u;
        tx_free_level = 3u;
        run_one_canbus_task_iteration(&app);

        CHECK(tx_count == (HOST_NONCHARGE_CAN_FRAME_COUNT + 1u));
        CHECK(tx_log[0].ide == CAN_ID_EXT);
        CHECK(tx_log[0].extid == CCS_CANBUS_ID);
        CHECK(word_at(0u, 0u) == 0u);
        CHECK(word_at(0u, 1u) == 0u);
        CHECK(tx_log[0].data[4] == CHARGER_CMD_DISABLE);
        CHECK(app.board.charger.shutdown_tx_count == (uint32_t)frame + 1u);
        CHECK(app.board.charger.shutdown_frames_remaining ==
              (uint8_t)(CHARGER_EXIT_DISABLE_FRAMES - frame - 1u));

        if((frame + 1u) < CHARGER_EXIT_DISABLE_FRAMES)
        {
            CHECK(app.board.charger.shutdown_pending == true);
            CHECK(app.charger_fault == true);
        }
    }

    CHECK(app.board.charger.shutdown_pending == false);
    CHECK(app.board.charger.shutdown_frames_remaining == 0u);
    CHECK(app.board.charger.shutdown_tx_fail_count == 0u);
    CHECK(app.board.charger.last_shutdown_status == HAL_OK);
    CHECK(app.board.charger.tx_fail == false);
    CHECK(app.charger_fault == false);

    /* A failed first queue attempt consumes no shutdown frame and cannot be
     * hidden by the ordinary non-charge cleanup path. */
    init_fake_app();
    charger_init(&app.board.charger, &app.board.canbus);
    app.board.canbus.hcan = &hcan;
    app.state = STATE_CHARGE;
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    taskENTER_CRITICAL();
    set_bms(false);
    CHECK(ams_state_transition_begin(&app,
                                     STATE_DISCARGE,
                                     AMS_STATE_TRANSITION_SERVICE_COMMAND,
                                     fake_tick) == AMS_STATE_TRANSITION_APPLIED);
    ams_state_transition_finish(&app);
    taskEXIT_CRITICAL();

    fake_can_add_tx_status = HAL_ERROR;
    tx_count = 0u;
    tx_free_level = 3u;
    run_one_canbus_task_iteration(&app);
    CHECK(app.board.charger.shutdown_pending == true);
    CHECK(app.board.charger.shutdown_frames_remaining == CHARGER_EXIT_DISABLE_FRAMES);
    CHECK(app.board.charger.shutdown_tx_count == 0u);
    CHECK(app.board.charger.shutdown_tx_fail_count == 1u);
    CHECK(app.board.charger.last_shutdown_status == HAL_ERROR);
    CHECK(app.board.charger.tx_fail == true);
    CHECK((app.board.charger.disable_reason_mask &
           (CHARGER_DISABLE_REASON_STATE_EXIT |
            CHARGER_DISABLE_REASON_TX_FAIL)) ==
          (CHARGER_DISABLE_REASON_STATE_EXIT |
           CHARGER_DISABLE_REASON_TX_FAIL));
    CHECK(app.charger_fault == true);
    CHECK(app.bms_state == false);

    fake_can_add_tx_status = HAL_OK;
    tx_count = 0u;
    tx_free_level = 3u;
    run_one_canbus_task_iteration(&app);
    CHECK(app.board.charger.shutdown_pending == true);
    CHECK(app.board.charger.shutdown_frames_remaining ==
          (CHARGER_EXIT_DISABLE_FRAMES - 1u));
    CHECK(app.board.charger.shutdown_tx_count == 1u);
    CHECK(app.board.charger.tx_fail == false);
    CHECK(app.charger_fault == true);
}

static void test_charger_command_priority_tx_failure_and_cli(void)
{
    static CAN_HandleTypeDef hcan;

    init_fake_app();
    fill_nominal_pack(&app, 3.700f);
    charger_init(&app.board.charger, &app.board.canbus);
    app.board.canbus.hcan = &hcan;
    app.state = STATE_CHARGE;
    app.current_valid = true;
    app.voltage_valid = true;
    app.temp_valid = true;
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    fake_tick = 1000u;
    app.board.charger.last_rx_tick = fake_tick;
    tx_count = 0u;
    tx_free_level = 3u;

    run_one_canbus_task_iteration(&app);
    CHECK(tx_count == HOST_CHARGE_CAN_FRAME_COUNT);
    CHECK(tx_log[HOST_CHARGER_FRAME_INDEX].ide == CAN_ID_EXT);
    CHECK(tx_log[HOST_CHARGER_FRAME_INDEX].extid == CCS_CANBUS_ID);
    CHECK(word_at(HOST_CHARGER_FRAME_INDEX, 0u) == (uint16_t)(CHARGE_MAX_VOLTAGE * 10.0f));
    CHECK(word_at(HOST_CHARGER_FRAME_INDEX, 1u) == (uint16_t)(CHARGE_MAX_CURRENT * 10.0f));
    CHECK(tx_log[HOST_CHARGER_FRAME_INDEX].data[4] == CHARGER_CMD_ENABLE);
    CHECK(app.board.charger.tx_count == 1u);
    CHECK(app.board.charger.tx_fail == false);

    init_fake_app();
    fill_nominal_pack(&app, 3.700f);
    charger_init(&app.board.charger, &app.board.canbus);
    app.board.canbus.hcan = &hcan;
    app.state = STATE_CHARGE;
    app.current_valid = true;
    app.voltage_valid = true;
    app.temp_valid = true;
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    fake_tick = 2000u;
    app.board.charger.last_rx_tick = fake_tick;
    fake_can_add_tx_status = HAL_ERROR;
    tx_count = 0u;
    tx_free_level = 3u;

    run_one_canbus_task_iteration(&app);
    CHECK(tx_count == 0u);
    CHECK(app.board.charger.tx_fail == true);
    CHECK(app.board.charger.tx_fail_count == 1u);
    CHECK(app.board.charger.last_tx_status == HAL_ERROR);
    CHECK((app.board.charger.disable_reason_mask & CHARGER_DISABLE_REASON_TX_FAIL) != 0u);
    CHECK(app.charger_fault == true);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);
    CHECK(app.canbus_fault == true);

    fake_can_add_tx_status = HAL_OK;
    sil_prepare_cli_capture();
    get_charger(0, NULL);
    CHECK(strstr(cli_capture, "Charger target:") != NULL);
    CHECK(strstr(cli_capture, "tx_fail:1") != NULL);
    CHECK(strstr(cli_capture, "disable_mask:") != NULL);
    CHECK(strstr(cli_capture, "tx:0x1806E5F4") != NULL);
    CHECK(strstr(cli_capture, "BYTE5/data[4] enable:0 disable:1") != NULL);
}

static void test_telemetry_absent_segments_and_invalid_channels(void){
    static CAN_HandleTypeDef hcan;
    init_fake_app();
    app.board.canbus.hcan = &hcan;
    app.state = STATE_DISCARGE;
    app.air_state = false;
    app.current = 42.0f;
    app.max_temp = 25.0f; app.min_voltage = 3.4f; app.max_voltage = 4.0f;
    app.acc.smb.num_ics = 2;
    app.acc.smb.ics = app.acc.smb_ics;
    for(int ic=0; ic<NSMBS; ic++){
        for(int c=0; c<NCELLS; c++) app.acc.smb_ics[ic].cell.c_codes[c] = code_for_volts(3.6f + 0.01f * (float)c);
        for(int s=0; s<NTEMPS; s++) app.acc.smb_ics[ic].temp.raw[s] = raw_for_temp_c(25.0f);
    }
    app.acc.smb_ics[0].cell.c_codes[1] = INT16_MIN;
    app.acc.smb_ics[1].temp.raw[3] = -1;
    host_mark_updated_cells(&app);
    accumulator_update_voltage_stats_at(&app.acc, fake_tick);
    host_mark_updated_temps(&app, (1UL << NTEMPS) - 1UL);
    accumulator_update_temp_stats_at(&app.acc, fake_tick);
    tx_count = 0; tx_free_level = 3;
    can_measurement_view_t view;
    can_measurement_view_build(&app, NULL, &view);
    CHECK(send_ecu_compact_telemetry(&app.board.canbus, &app, &view, 0u) == HAL_OK);
    CHECK(send_ecu_ams_status(&app.board.canbus, &app) == HAL_OK);
    CHECK(send_ecu_ams_voltages(&app.board.canbus, &app) == HAL_OK);
    CHECK(send_ecu_ams_temps(&app.board.canbus, &app) == HAL_OK);
    CHECK(send_ecu_ams_fans(&app.board.canbus, &app) == HAL_OK);
    CHECK(tx_count == (HOST_ECU_COMPACT_FRAME_COUNT + HOST_ECU_FRAME_COUNT));
    CHECK(word_at(HOST_LEGACY_ECU_FRAME_OFFSET + 3u,1) > 3500u && word_at(HOST_LEGACY_ECU_FRAME_OFFSET + 3u,2) == 0u && word_at(HOST_LEGACY_ECU_FRAME_OFFSET + 3u,3) > 3500u);
    CHECK(word_at(HOST_LEGACY_ECU_FRAME_OFFSET + 28u + 8u + 1u,1) == ECU_TEMP_INVALID_DECI_C);
    // Segments 2..4 are absent because num_ics=2; their voltage and temp packets must be zero-filled.
    for(uint32_t frame=HOST_LEGACY_ECU_FRAME_OFFSET + 13u; frame<=HOST_LEGACY_ECU_FRAME_OFFSET + 27u; frame++) CHECK(word_at(frame,1)==0u && word_at(frame,2)==0u && word_at(frame,3)==0u);
    for(uint8_t seg=2u; seg<NSMBS; seg++){
        for(uint8_t packet=0u; packet<8u; packet++){
            uint32_t frame = HOST_LEGACY_ECU_FRAME_OFFSET + 28u + ((uint32_t)seg * 8u) + packet;
            CHECK(word_at(frame,1) == ECU_TEMP_INVALID_DECI_C);
            CHECK(word_at(frame,2) == ECU_TEMP_INVALID_DECI_C);
            CHECK(word_at(frame,3) == ECU_TEMP_INVALID_DECI_C);
        }
    }
}

static void test_periods_and_driver_edge_cases(void){
    static CAN_HandleTypeDef hcan;
	static SPI_HandleTypeDef hspi;
	static GPIO_TypeDef cs_a;
	static GPIO_TypeDef cs_b;
    init_fake_app(); fill_nominal_pack(&app, 3.7f); app.board.canbus.hcan=&hcan; app.state=STATE_DISCARGE; fake_tick=123; tx_count=0; tx_free_level=3;
    run_one_canbus_task_iteration(&app); CHECK(fake_tick == 123u + CAN_ECU_FAST_PERIOD_MS);

    init_fake_app(); app.bms_state=true; fake_tick=100; run_one_error_task_iteration(&app); CHECK(fake_tick == 100u + (1000u / ERR_FREQ));

    fan_t fan={0}; uint32_t ccr=1234; static TIM_HandleTypeDef htim;
    CHECK(fan_init(&fan, NULL, &htim, 1000u, &ccr, 1) == 0);
    CHECK(set_fan_percent(&fan, NAN) == 0); CHECK(ccr == 0u && fan.duty_cycle == 0.0f);
    CHECK(set_fan_percent(&fan, INFINITY) == 0); CHECK(ccr == 0u && fan.duty_cycle == 0.0f);
    CHECK(set_fan_percent(&fan, -INFINITY) == 0); CHECK(ccr == 0u && fan.duty_cycle == 0.0f);
	fake_tim_pwm_start_status = HAL_ERROR;
	ccr = 1234u;
	CHECK(fan_init(&fan, NULL, &htim, 1000u, &ccr, 1) != 0);
	CHECK(fan.initialized == false);
	CHECK(fan.init_status == HAL_ERROR);
	CHECK(ccr == 0u);
	CHECK(set_fan_percent(&fan, 50.0f) != 0);
	fake_tim_pwm_start_status = HAL_OK;

	accumulator_t timer_acc;
	fake_tim_base_start_status = HAL_ERROR;
	accumulator_init(&timer_acc, &hspi, &cs_a, &cs_b, 1u, 2u, &htim);
	CHECK(timer_acc.delay_timer_ready == false);
	CHECK(timer_acc.delay_timer_status == HAL_ERROR);
	CHECK(timer_acc.smb_board.timer == NULL);
	fake_tim_base_start_status = HAL_OK;
	fake_adbms_init_status = CELL_TIMEOUT;
	accumulator_init(&timer_acc, &hspi, &cs_a, &cs_b, 1u, 2u, &htim);
	CHECK(timer_acc.delay_timer_ready == true);
	CHECK(timer_acc.smb_ready == false);
	CHECK(timer_acc.smb_init_status == CELL_TIMEOUT);
	fake_adbms_init_status = CELL_OK;
	accumulator_init(&timer_acc, &hspi, &cs_a, &cs_b, 1u, 2u, &htim);
	CHECK(timer_acc.delay_timer_ready == true);
	CHECK(timer_acc.delay_timer_status == HAL_OK);
	CHECK(timer_acc.smb_ready == true);
	CHECK(timer_acc.smb_init_status == CELL_OK);
	CHECK(timer_acc.smb_board.timer == &htim);
	fake_adbms_config_mismatch_mask = 0x0001u;
	accumulator_init(&timer_acc, &hspi, &cs_a, &cs_b, 1u, 2u, &htim);
	CHECK(timer_acc.smb_ready == false);
	CHECK(timer_acc.smb_init_status == CELL_ERROR);
	fake_adbms_config_mismatch_mask = 0u;
	fake_adbms_diag_status = CELL_TIMEOUT;
	accumulator_init(&timer_acc, &hspi, &cs_a, &cs_b, 1u, 2u, &htim);
	CHECK(timer_acc.smb_ready == false);
	CHECK(timer_acc.smb_init_status == CELL_TIMEOUT);
	fake_adbms_diag_status = CELL_OK;

	canbus_device_t cb = {0};
	CHECK(canbus_device_init(NULL, &hcan) == HAL_ERROR);
	fake_can_recover_status = HAL_ERROR;
	CHECK(canbus_device_init(&cb, &hcan) == HAL_ERROR);
	CHECK(cb.started == false);
	CHECK(cb.notification_active == false);
	fake_can_recover_status = HAL_OK;
	fake_can_notification_status = HAL_ERROR;
	CHECK(canbus_device_init(&cb, &hcan) == HAL_ERROR);
	CHECK(cb.started == true);
	CHECK(cb.notification_active == false);
	fake_can_notification_status = HAL_OK;
	CHECK(canbus_device_init(&cb, &hcan) == HAL_OK);
	CHECK(cb.started == true);
	CHECK(cb.notification_active == true);

	CHECK(canbus_send(NULL, CAN_ID_STD, AMS_LEGACY_TELEM_CAN_ID, (uint8_t[8]){0}) == HAL_ERROR);
	cb.hcan = NULL;
    CHECK(canbus_send(&cb, CAN_ID_STD, AMS_LEGACY_TELEM_CAN_ID, (uint8_t[8]){0}) == HAL_ERROR);
    cb.hcan = &hcan; CHECK(canbus_send(&cb, CAN_ID_STD, AMS_LEGACY_TELEM_CAN_ID, NULL) == HAL_ERROR);
}
