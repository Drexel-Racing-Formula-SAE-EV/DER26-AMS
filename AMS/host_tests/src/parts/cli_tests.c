/*
 * Author: Mahad Faisal* (2026)
 * AMS host tests: commands, diagnostics, heartbeat supervisor and bring-up summaries.
 * Included by ams_host_test_runner.c, not compiled on its own.
 */

static void test_current_service_calibration_boundary(void)
{
    init_fake_app();
    app.board.current_sensor.zero_calibrated = true;
    app.board.current_sensor.zero_offset_50a = 1.0f;
    app.board.current_sensor.zero_offset_800a = 2.0f;
    app.bms_output_inhibit = false;
    app.bms_state = true;
    app.state = STATE_DISCARGE;
    char *clear_args[] = {"current", "zero", "clear", NULL};

    sil_prepare_cli_capture();
    CHECK(get_current(3, clear_args) == 0);
    CHECK(strstr(cli_capture, "refused") != NULL);
    CHECK(app.board.current_sensor.zero_calibrated == true);

    app.bms_output_inhibit = true;
    app.bms_state = false;
    app.state = STATE_START;
    ams_current_window_init(&app.current_window, fake_tick);
    ams_current_window_update(&app.current_window,
                              fake_tick,
                              0.0f,
                              0.0f,
                              true,
                              true,
                              91u);
    app.current_valid = true;
    app.current_meas_reason = CURRENT_SENSOR_REASON_OK;

    sil_prepare_cli_capture();
    CHECK(get_current(3, clear_args) == 0);
    CHECK(strstr(cli_capture, "cleared") != NULL);
    CHECK(app.board.current_sensor.zero_calibrated == false);
    CHECK(app.board.current_sensor.current_valid == false);
    CHECK(app.current_valid == false);
    CHECK(app.current_meas_reason ==
          CURRENT_SENSOR_REASON_CALIBRATION_CHANGED);
    CHECK(app.current_window.active.invalid_sample_count == 1u);
    CHECK(app.current_window.last_sample_valid == false);
}

static void test_adbms_periodic_diagnostics_and_safe_open_wire(void)
{
    init_fake_app();
    fill_nominal_pack(&app, 3.700f);
    app.state = STATE_DISCARGE;
    app.current_valid = true;
    app.current_fault = false;
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;

    /* The bring-up profile intentionally scans at 1 Hz while the normal
     * profile scans at 10 Hz.  Prove the same nominal wall-clock diagnostic
     * contract in both profiles instead of baking the normal-profile loop
     * counts into the test. */
    for(uint32_t i = 0u; i < ADBMS_STATUS_DIAG_PERIOD_CYCLES; i++)
    {
        run_one_adbms_task_iteration(&app);
    }
    CHECK(app.adbms_status_diag_count == 0u);
    CHECK(app.adbms_config_diag_count == 0u);
    CHECK(app.adbms_open_wire_diag_count == 0u);
    CHECK(app.adbms_diag_fault == false);

    run_one_adbms_task_iteration(&app);
    CHECK(app.adbms_status_diag_count == 0u);
    run_one_adbms_task_iteration(&app);
    CHECK(app.adbms_status_diag_count == 1u);
    CHECK(app.adbms_config_diag_count == 0u);
    CHECK(app.adbms_open_wire_diag_count == 0u);
    CHECK(app.adbms_diag_fault == false);

    while(fake_tick < ADBMS_CONFIG_DIAG_PERIOD_MS)
    {
        run_one_adbms_task_iteration(&app);
    }
    CHECK(app.adbms_config_diag_count == 0u);

    fake_adbms_config_mismatch_mask = 0x0004u;
    run_one_adbms_task_iteration(&app);
    if(app.adbms_config_diag_count == 0u)
        run_one_adbms_task_iteration(&app);
    CHECK(app.adbms_config_diag_count == 1u);
    CHECK(app.adbms_config_fault == true);
    CHECK(app.adbms_diag_fault == true);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);
    fake_adbms_config_mismatch_mask = 0u;
    run_one_adbms_task_iteration(&app);
    CHECK(app.adbms_config_diag_count == 1u);
    CHECK(app.adbms_config_fault == true);
    CHECK(app.adbms_diag_fault == true);

    /* Automatic C-path open-wire is compiled out in bench/HIL and is never
     * permitted in DISCHARGE/BALANCE. A separately evidenced vehicle build
     * permits only START/CHARGE at near-zero current with balancing off. */
    init_fake_app();
    fill_nominal_pack(&app, 3.700f);
    app.state = STATE_BALANCE;
    app.current = 0.0f;
    app.current_valid = true;
    app.current_fault = false;
    app.bms_state = true;
    app.adbms_scan_count = ADBMS_OPEN_WIRE_DIAG_PERIOD_CYCLES - 1u;
    app.adbms_diag_schedule_initialized = true;
    app.adbms_status_next_due_tick = fake_tick + ADBMS_STATUS_DIAG_PERIOD_MS;
    app.adbms_config_next_due_tick = fake_tick + ADBMS_CONFIG_DIAG_PERIOD_MS;
    app.adbms_open_wire_next_due_tick = fake_tick;
    run_one_adbms_task_iteration(&app);
    CHECK(app.adbms_open_wire_diag_count == 0u);

#if AMS_ENABLE_AUTO_C_OPEN_WIRE
    init_fake_app();
    fill_nominal_pack(&app, 3.700f);
    app.state = STATE_CHARGE;
    app.current = 0.0f;
    app.current_valid = true;
    app.current_fault = false;
    app.bms_state = true;
    app.adbms_scan_count = ADBMS_OPEN_WIRE_DIAG_PERIOD_CYCLES - 1u;
    app.adbms_diag_schedule_initialized = true;
    app.adbms_status_next_due_tick = fake_tick + ADBMS_STATUS_DIAG_PERIOD_MS;
    app.adbms_config_next_due_tick = fake_tick + ADBMS_CONFIG_DIAG_PERIOD_MS;
    app.adbms_open_wire_next_due_tick = fake_tick;
    run_one_adbms_task_iteration(&app);
    CHECK(app.adbms_open_wire_diag_count == 1u);
    CHECK(app.acc.smb.health.open_wire_c_full_count == 1u);
    CHECK(app.acc.smb.health.open_wire_even_count == 1u);
    CHECK(app.acc.smb.health.open_wire_odd_count == 1u);
    CHECK(app.acc.smb.health.open_wire_baseline_count == 1u);
    CHECK(app.adbms_open_wire_fault == false);

    /* An incomplete/failed diagnostic is a reboot latch. A later clean
     * diagnostic may refresh channel data but cannot silently re-authorize the
     * pack during the same boot. */
    fake_adbms_diag_status = CELL_ERROR;
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    app.adbms_scan_count = ADBMS_OPEN_WIRE_DIAG_PERIOD_CYCLES - 1u;
    app.adbms_diag_schedule_initialized = true;
    app.adbms_status_next_due_tick = fake_tick + ADBMS_STATUS_DIAG_PERIOD_MS;
    app.adbms_config_next_due_tick = fake_tick + ADBMS_CONFIG_DIAG_PERIOD_MS;
    app.adbms_open_wire_next_due_tick = fake_tick;
    run_one_adbms_task_iteration(&app);
    CHECK(app.adbms_open_wire_fault == true);
    CHECK(app.adbms_diag_fault == true);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);

    fake_adbms_diag_status = CELL_OK;
    app.adbms_scan_count = ADBMS_OPEN_WIRE_DIAG_PERIOD_CYCLES - 1u;
    app.adbms_diag_schedule_initialized = true;
    app.adbms_status_next_due_tick = fake_tick + ADBMS_STATUS_DIAG_PERIOD_MS;
    app.adbms_config_next_due_tick = fake_tick + ADBMS_CONFIG_DIAG_PERIOD_MS;
    app.adbms_open_wire_next_due_tick = fake_tick;
    run_one_adbms_task_iteration(&app);
    CHECK(app.adbms_open_wire_fault == true);
    CHECK(app.adbms_diag_fault == true);
    CHECK(app.bms_state == false);
#endif

	init_fake_app();
	fill_nominal_pack(&app, 3.700f);
	app.state = STATE_DISCARGE;
	app.current_valid = true;
	app.bms_state = true;
	bms_pin_state = GPIO_PIN_SET;
	app.acc.delay_timer_ready = false;
	app.acc.delay_timer_status = HAL_ERROR;
	app.adbms_scan_count = ADBMS_STATUS_DIAG_PERIOD_CYCLES - 1u;
    app.adbms_diag_schedule_initialized = true;
    app.adbms_status_next_due_tick = fake_tick;
    app.adbms_config_next_due_tick = fake_tick + ADBMS_CONFIG_DIAG_PERIOD_MS;
    app.adbms_open_wire_next_due_tick = fake_tick + ADBMS_OPEN_WIRE_DIAG_PERIOD_MS;
	run_one_adbms_task_iteration(&app);
	CHECK(app.adbms_status_fault == true);
	CHECK(app.adbms_diag_fault == true);
	CHECK(app.bms_state == false);
	CHECK(bms_pin_state == GPIO_PIN_RESET);

	init_fake_app();
	fill_nominal_pack(&app, 3.700f);
	app.state = STATE_DISCARGE;
	app.current_valid = true;
	app.bms_state = true;
	bms_pin_state = GPIO_PIN_SET;
	app.acc.smb_transport_ready = false;
	app.acc.smb_ready = false;
	app.acc.smb_init_status = CELL_TIMEOUT;
	app.adbms_scan_count = ADBMS_STATUS_DIAG_PERIOD_CYCLES - 1u;
    app.adbms_diag_schedule_initialized = true;
    app.adbms_status_next_due_tick = fake_tick;
    app.adbms_config_next_due_tick = fake_tick + ADBMS_CONFIG_DIAG_PERIOD_MS;
    app.adbms_open_wire_next_due_tick = fake_tick + ADBMS_OPEN_WIRE_DIAG_PERIOD_MS;
	run_one_adbms_task_iteration(&app);
	CHECK(app.adbms_status_fault == true);
	CHECK(app.adbms_diag_fault == true);
	CHECK(app.bms_state == false);
	CHECK(bms_pin_state == GPIO_PIN_RESET);
}

static void test_supervisor_rejects_non_operating_and_corrupt_states(void)
{
    static const state_t rejected_states[] =
    {
        STATE_NULL,
        STATE_ERROR,
        (state_t)0x7F
    };

    for(size_t i = 0u; i < (sizeof(rejected_states) / sizeof(rejected_states[0])); i++)
    {
        init_fake_app();
        fake_tick = 1000u;
        sil_make_measurement_gates_ready(&app);
        sil_mark_all_heartbeats_alive(&app);
        app.current_overcurrent_fault = false;
        app.current_fault_latched = false;
        app.state = rejected_states[i];
        app.bms_state = true;
        bms_pin_state = GPIO_PIN_SET;

        error_task_update(&app, fake_tick);

        CHECK(app.bms_supervisor_ready == false);
        CHECK(app.bms_state == false);
        CHECK(bms_pin_state == GPIO_PIN_RESET);
        if(i == 2u)
        {
            CHECK(app.state == STATE_ERROR);
        }
    }
}
