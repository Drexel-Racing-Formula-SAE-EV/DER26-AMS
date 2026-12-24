/*
 * Author: Mahad Faisal* (2026)
 * AMS host tests: whole system: temperature faults, fans and charge stop.
 * Included by ams_host_test_runner.c, not compiled on its own.
 */

static void test_temp_invalid_and_cold_valid_fault_behavior(void){
    fake_mux_write_enable = 0;

    init_fake_app();
    fill_nominal_pack(&app, 3.700f);
    sil_clear_temp_history(&app);
    for(int ic=0; ic<NSMBS; ic++) for(int s=0; s<NTEMPS; s++) app.acc.smb_ics[ic].temp.raw[s] = -1;
    app.state = STATE_DISCARGE; app.bms_state = true; bms_pin_state = GPIO_PIN_SET; fake_tick = 0;
    run_one_adbms_task_iteration(&app);
    CHECK(app.voltage_fault == false);
    CHECK(app.temp_fault == true);
    CHECK(app.acc.valid_temp_count == 0u);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);

    init_fake_app();
    fill_nominal_pack(&app, 3.700f);
    sil_set_all_temps(&app, 0.0f, (1UL << NTEMPS) - 1UL);
    app.state = STATE_DISCARGE; app.current_valid = true; app.bms_state = true; bms_pin_state = GPIO_PIN_SET; fake_tick = 0;
    run_one_adbms_task_iteration(&app);
    CHECK(app.voltage_fault == false);
    CHECK(app.temp_fault == false);
    CHECK(app.acc.valid_temp_count == (uint16_t)(NSMBS * NTEMPS));
    CHECK(app.max_temp > -2.0f && app.max_temp < 2.0f);
    CHECK(app.temp_charge_stop == true);
    CHECK(app.temp_warning == true);
    CHECK(app.temp_fault_reason == TEMPERATURE_FAULT_REASON_COLD_CHARGE_STOP);
    CHECK(app.bms_state == true);

    fake_mux_write_enable = 1;
}

static void test_system_sil_temperature_mux_cadence_no_false_stale(void)
{
    init_fake_app();
    fake_tick = 0u;
    fill_nominal_pack(&app, 3.700f);
    sil_attach_current_adcs(&app);
    sil_clear_temp_history(&app);

    for(uint8_t ic = 0u; ic < NSMBS; ic++)
    {
        for(uint8_t sensor = 0u; sensor < NTEMPS; sensor++)
        {
            app.acc.smb_ics[ic].temp.raw[sensor] = raw_for_temp_c(25.0f);
        }
    }

    for(uint8_t sweep = 0u; sweep < 2u; sweep++)
    {
        for(uint8_t mux = 0u; mux < (NTEMPS / 3u); mux++)
        {
            uint32_t mask = (1UL << mux) | (1UL << (mux + 8u)) | (1UL << (mux + 16u));
            host_mark_updated_temps(&app, mask);
            accumulator_update_temp_stats_at(&app.acc, fake_tick);
            sil_publish_temp_state(&app);

            CHECK(app.temp_invalid_sensor_count == 0u);
            CHECK(app.acc.temp_startup_scan_complete == (sweep > 0u || mux == ((NTEMPS / 3u) - 1u)));
            CHECK(app.temp_fault_reason != TEMPERATURE_FAULT_REASON_INVALID_SENSOR);
            if(sweep > 0u || mux == ((NTEMPS / 3u) - 1u))
            {
                CHECK(app.temp_valid == true);
                CHECK(app.temp_fault == false);
                CHECK(app.temp_usable_sensor_count == AMS_EXPECTED_TEMP_SENSOR_COUNT);
                CHECK(app.temp_warning == false);
                CHECK(app.temp_fault_reason == TEMPERATURE_FAULT_REASON_NONE);
            }
            else
            {
                CHECK(app.temp_valid == false);
                CHECK(app.temp_fault == true);
                CHECK(app.temp_fault_reason == TEMPERATURE_FAULT_REASON_NOT_READY);
            }

            fake_tick += 1000u;
        }
    }
}

static void test_system_sil_temperature_invalid_update_overrides_history(void)
{
    sil_prepare_ready_system(STATE_DISCARGE, 0.0f, 3.700f);

    CHECK(accumulator_temp_sensor_usable(&app.acc, 2u, 5u));
    app.acc.smb_ics[2].temp.raw[5] = -1;
    app.acc.smb.last_temp_updated_mask[2] = (uint32_t)(1UL << 5);
    accumulator_update_temp_stats_at(&app.acc, fake_tick);
    sil_publish_temp_state(&app);

    CHECK(!accumulator_temp_sensor_usable(&app.acc, 2u, 5u));
    CHECK(app.temp_valid == false);
    CHECK(app.temp_fault == true);
    CHECK(app.temp_read_fault == true);
    CHECK(app.temp_invalid_sensor_count > 0u);
    CHECK(app.temp_fault_reason == TEMPERATURE_FAULT_REASON_INVALID_SENSOR);
    CHECK(temp_deci_c_for_ecu(&app, 2u, 5u) == ECU_TEMP_INVALID_DECI_C);
}

static void test_system_sil_temperature_startup_partial_and_stale_fail_closed(void)
{
    init_fake_app();
    fake_tick = 0u;
    bms_pin_state = GPIO_PIN_RESET;
    app.state = STATE_DISCARGE;
    sil_attach_current_adcs(&app);
    fill_nominal_pack(&app, 3.700f);
    sil_clear_temp_history(&app);
    sil_run_current_sample(&app, 0.0f);
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;

    run_one_adbms_task_iteration(&app);
    CHECK(app.voltage_valid == true);
    CHECK(app.current_valid == true);
    CHECK(app.temp_valid == false);
    CHECK(app.temp_fault == true);
    CHECK(app.temp_fault_reason == TEMPERATURE_FAULT_REASON_NOT_READY);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);

    sil_set_all_temps(&app, 25.0f, (1UL << NTEMPS) - 1UL);
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    fake_tick += ACCUMULATOR_TEMP_STALE_TIMEOUT_MS + 100u;
    run_one_adbms_task_iteration(&app);
    CHECK(app.temp_valid == false);
    CHECK(app.temp_fault == true);
    CHECK(app.temp_read_fault == true);
    CHECK(app.temp_fault_reason == TEMPERATURE_FAULT_REASON_STALE_SCAN);
    CHECK(app.bms_state == false);
}

static void test_system_sil_temperature_fan_ramp_warning_and_recovery(void)
{
    sil_prepare_ready_system(STATE_DISCARGE, 0.0f, 3.700f);
    sil_attach_fans(&app);

    sil_set_all_temps(&app, 34.0f, (1UL << NTEMPS) - 1UL);
    run_one_fan_task_iteration(&app);
    CHECK(app.temp_valid == true);
    CHECK(app.temp_fault == false);
    CHECK(app.fan_state == false);
    for(int i = 0; i < NFANS; i++) CHECK(app.board.fans[i].duty_cycle == 0.0f);

    sil_set_all_temps(&app, 42.5f, (1UL << NTEMPS) - 1UL);
    run_one_fan_task_iteration(&app);
    CHECK(app.temp_fault == false);
    CHECK(app.temp_warning == false);
    CHECK(app.fan_state == true);
    for(int i = 0; i < NFANS; i++) CHECK(app.board.fans[i].duty_cycle > 49.0f && app.board.fans[i].duty_cycle < 51.0f);

    sil_set_all_temps(&app, TEMP_FAN_MAX_C, (1UL << NTEMPS) - 1UL);
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    run_one_fan_task_iteration(&app);
    CHECK(app.temp_fault == false);
    CHECK(app.temp_warning == true);
    CHECK(app.temp_fan_max == true);
    CHECK(app.temp_charge_stop == true);
    CHECK(app.temp_fault_reason == TEMPERATURE_FAULT_REASON_HOT_FAN_MAX);
    CHECK(app.bms_state == true);
    for(int i = 0; i < NFANS; i++) CHECK(app.board.fans[i].duty_cycle == 100.0f);

    sil_set_all_temps(&app, 25.0f, (1UL << NTEMPS) - 1UL);
    run_one_fan_task_iteration(&app);
    CHECK(app.temp_fault == false);
    CHECK(app.temp_warning == false);
    CHECK(app.temp_fan_max == false);
    CHECK(app.temp_charge_stop == false);
    CHECK(app.fan_state == false);
}

static void test_system_sil_temperature_charge_stop_thresholds(void)
{
    static CAN_HandleTypeDef hcan;

    sil_prepare_ready_system(STATE_CHARGE, 0.0f, 3.700f);
    app.board.canbus.hcan = &hcan;
    charger_init(&app.board.charger, &app.board.canbus);
    app.board.charger.last_rx_tick = fake_tick;

    sil_set_all_temps(&app, TEMP_CHARGE_MAX_C - 0.1f, (1UL << NTEMPS) - 1UL);
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    tx_count = 0u;
    tx_free_level = 3u;
    run_one_canbus_task_iteration(&app);
    CHECK(app.temp_charge_stop == false);
    CHECK(tx_log[HOST_CHARGER_FRAME_INDEX].data[4] == 0u);

    sil_set_all_temps(&app, TEMP_CHARGE_MAX_C, (1UL << NTEMPS) - 1UL);
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    app.board.charger.last_rx_tick = fake_tick;
    tx_count = 0u;
    run_one_canbus_task_iteration(&app);
    CHECK(app.temp_fault == false);
    CHECK(app.temp_charge_stop == true);
    CHECK(app.temp_fault_reason == TEMPERATURE_FAULT_REASON_HOT_CHARGE_STOP);
    CHECK(tx_log[HOST_CHARGER_FRAME_INDEX].data[4] == 1u);
    CHECK(app.bms_state == false);

    temperature_fault_reset_latch(&app.temp_fault_state);
    sil_set_all_temps(&app, TEMP_CHARGE_MIN_C, (1UL << NTEMPS) - 1UL);
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    app.board.charger.last_rx_tick = fake_tick;
    tx_count = 0u;
    run_one_canbus_task_iteration(&app);
    CHECK(app.temp_fault == false);
    CHECK(app.temp_charge_stop == true);
    CHECK(app.temp_fault_reason == TEMPERATURE_FAULT_REASON_COLD_CHARGE_STOP);
    CHECK(tx_log[HOST_CHARGER_FRAME_INDEX].data[4] == 1u);
    CHECK(app.bms_state == false);
}

static void test_system_sil_temperature_hard_latch_and_reset_path(void)
{
    sil_prepare_ready_system(STATE_DISCARGE, 0.0f, 3.700f);

    sil_set_all_temps(&app, TEMP_HOT_HARD_C - 0.1f, (1UL << NTEMPS) - 1UL);
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    run_one_adbms_task_iteration(&app);
    CHECK(app.temp_valid == true);
    CHECK(app.temp_fault == false);
    CHECK(app.bms_state == true);

    sil_set_all_temps(&app, TEMP_HOT_HARD_C, (1UL << NTEMPS) - 1UL);
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    CHECK(app.temp_fault == true);
    CHECK(app.temp_overtemp_pending == false);
    CHECK(app.temp_fault_latched_reason == TEMPERATURE_FAULT_REASON_HOT_HARD);
    CHECK(app.temp_charge_stop == true);
    for(uint32_t guard = 0u;
        !app.temp_fault &&
        (guard <= ((TEMP_HOT_HARD_CONFIRM_MS / AMS_ADBMS_TASK_PERIOD_MS) + 1u));
        guard++)
    {
        temperature_fault_update_with_period(&app.temp_fault_state,
                                             &app.acc,
                                             AMS_ADBMS_TASK_PERIOD_MS);
        sil_copy_temp_state(&app);
    }
    sil_mark_all_heartbeats_alive(&app);
    error_task_update(&app, fake_tick);
    CHECK(app.temp_fault == true);
    CHECK(app.overtemp_fault == true);
    CHECK(app.temp_fault_latched == true);
    CHECK(app.temp_fault_latched_reason == TEMPERATURE_FAULT_REASON_HOT_HARD);
    CHECK(app.bms_state == false);

    sil_set_all_temps(&app, 25.0f, (1UL << NTEMPS) - 1UL);
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    run_one_adbms_task_iteration(&app);
    CHECK(app.temp_valid == true);
    CHECK(app.temp_fault == true);
    CHECK(app.temp_fault_latched == true);
    CHECK(app.bms_state == false);

    temperature_fault_reset_latch(&app.temp_fault_state);
    sil_set_all_temps(&app, 25.0f, (1UL << NTEMPS) - 1UL);
    app.current_valid = true;
    app.current_fault = false;
    app.hard_fault = false;
    app.bms_state = false;
    bms_pin_state = GPIO_PIN_RESET;
    run_one_adbms_task_iteration(&app);
    sil_mark_all_heartbeats_alive(&app);
    error_task_update(&app, fake_tick);
    CHECK(app.temp_valid == true);
    CHECK(app.temp_fault == false);
    CHECK(app.temp_fault_latched == false);
    CHECK(app.bms_state == true);

    sil_set_all_temps(&app, TEMP_HOT_SEVERE_C, (1UL << NTEMPS) - 1UL);
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    CHECK(app.temp_fault == true);
    CHECK(app.temp_overtemp_pending == false);
    CHECK(app.temp_fault_latched_reason == TEMPERATURE_FAULT_REASON_HOT_SEVERE);
    CHECK(app.temp_charge_stop == true);
    for(uint32_t guard = 0u;
        !app.temp_fault &&
        (guard <= ((TEMP_HOT_SEVERE_CONFIRM_MS / AMS_ADBMS_TASK_PERIOD_MS) + 1u));
        guard++)
    {
        temperature_fault_update_with_period(&app.temp_fault_state,
                                             &app.acc,
                                             AMS_ADBMS_TASK_PERIOD_MS);
        sil_copy_temp_state(&app);
    }
    sil_mark_all_heartbeats_alive(&app);
    error_task_update(&app, fake_tick);
    CHECK(app.temp_fault == true);
    CHECK(app.severe_overtemp_fault == true);
    CHECK(app.temp_fault_latched_reason == TEMPERATURE_FAULT_REASON_HOT_SEVERE);
    CHECK(app.bms_state == false);
}

static void test_system_sil_temperature_cli_can_diagnostics(void)
{
    static CAN_HandleTypeDef hcan;

    sil_prepare_ready_system(STATE_DISCARGE, 0.0f, 3.700f);
    app.board.canbus.hcan = &hcan;
    sil_set_all_temps(&app, 25.0f, (1UL << NTEMPS) - 1UL);
    app.acc.smb_ics[2].temp.raw[5] = -1;
    app.acc.smb.last_temp_updated_mask[2] |= (uint32_t)(1UL << 5);
    accumulator_update_temp_stats_at(&app.acc, fake_tick);
    sil_publish_temp_state(&app);

    CHECK(app.temp_valid == false);
    CHECK(app.temp_fault == true);
    CHECK(app.temp_fault_reason == TEMPERATURE_FAULT_REASON_INVALID_SENSOR);

    sil_prepare_cli_capture();
    get_status(1, (char *[]){"status", NULL});
    CHECK(strstr(cli_capture, "Temps usable:") != NULL);
    CHECK(strstr(cli_capture, "chargestop:") != NULL);
    CHECK(strstr(cli_capture, "reason:") != NULL);
    cli_capture_clear();
    get_faults(1, (char *[]){"faults", NULL});
    CHECK(strstr(cli_capture, "temp: fault:1") != NULL);
    CHECK(strstr(cli_capture, "pending:") != NULL);

    tx_count = 0u;
    tx_free_level = 3u;
    CHECK(send_ecu_ams_temps(&app.board.canbus, &app) == HAL_OK);
    CHECK(tx_count == 40u);
    CHECK(word_at(17u, 3u) == ECU_TEMP_INVALID_DECI_C);

    tx_count = 0u;
    CHECK(send_ecu_ams_status(&app.board.canbus, &app) == HAL_OK);
    CHECK(tx_count == 3u);
    CHECK(word_at(2u, 1u) == ECU_TEMP_INVALID_DECI_C);
}
