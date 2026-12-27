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
