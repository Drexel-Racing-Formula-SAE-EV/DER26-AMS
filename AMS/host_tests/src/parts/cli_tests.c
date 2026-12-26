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

static void test_cli_numeric_and_telemetry_conversion_guards(void)
{
    static CAN_HandleTypeDef hcan;
    uint16_t repeat = 77u;
    int whole = 123;
    int decimal = 456;

    init_fake_app();
    sil_prepare_cli_capture();

    /* Malformed channel strings must not fall through atoi() as channel 0 or
     * execute any mux delays/SPI activity. */
    uint32_t tick_before = fake_tick;
    char *bad_ic[] = {"tempsns", "abc", "0", NULL};
    CHECK(get_temperature_sensor(3, bad_ic) == 0);
    CHECK(fake_tick == tick_before);
    CHECK(strstr(cli_capture, "Error: ic") != NULL);

    sil_prepare_cli_capture();
    char *bad_sensor[] = {"tempsns", "0", "1junk", NULL};
    CHECK(get_temperature_sensor(3, bad_sensor) == 0);
    CHECK(fake_tick == tick_before);
    CHECK(strstr(cli_capture, "sensor out of range") != NULL);

    sil_prepare_cli_capture();
    char *overflow_ic[] = {"tempsns", "999999999999999999999999", "0", NULL};
    CHECK(get_temperature_sensor(3, overflow_ic) == 0);
    CHECK(fake_tick == tick_before);
    CHECK(strstr(cli_capture, "Error: ic") != NULL);

    CHECK(!cli_parse_scope_repeat("12junk", &repeat));
    CHECK(repeat == 77u);
    CHECK(!cli_parse_scope_repeat("101", &repeat));
    CHECK(repeat == 77u);
    CHECK(cli_parse_scope_repeat("100", &repeat));
    CHECK(repeat == 100u);

    cli_fixed1(NAN, &whole, &decimal);
    CHECK(whole == 0 && decimal == 0);
    cli_fixed3(INFINITY, &whole, &decimal);
    CHECK(whole == 0 && decimal == 0);
    cli_fixed1(1.0e30f, &whole, &decimal);
    CHECK(whole == (INT_MAX / 10) && decimal == (INT_MAX % 10));
    cli_fixed1(-1.0e30f, &whole, &decimal);
    CHECK(whole == (INT_MIN / 10) && decimal == abs(INT_MIN % 10));

    app.board.canbus.hcan = &hcan;
    app.temp_valid = true;
    app.current = NAN;
    app.board.imd.duty = INFINITY;
    app.max_temp = NAN;
    app.min_voltage = -INFINITY;
    app.max_voltage = INFINITY;
    app.board.fans[0].duty_cycle = INFINITY;
    tx_count = 0u;
    tx_free_level = 3u;
    CHECK(send_ecu_ams_status(&app.board.canbus, &app) == HAL_OK);
    CHECK(tx_count == 3u);
    CHECK(word_at(0u, 3u) == 0u);
    CHECK(word_at(1u, 3u) == 0u);
    CHECK(word_at(2u, 1u) == ECU_TEMP_INVALID_DECI_C);
    CHECK(word_at(2u, 2u) == 0u);
    CHECK(word_at(2u, 3u) == 0u);

    tx_count = 0u;
    CHECK(send_ecu_ams_fans(&app.board.canbus, &app) == HAL_OK);
    CHECK(word_at(0u, 1u) == 0u);

    app.current = 1.0e30f;
    app.max_temp = -1.0e30f;
    app.min_voltage = 1.0e30f;
    app.max_voltage = 1.0e30f;
    tx_count = 0u;
    CHECK(send_ecu_ams_status(&app.board.canbus, &app) == HAL_OK);
    CHECK((int16_t)word_at(0u, 3u) == INT16_MAX);
    CHECK((int16_t)word_at(2u, 1u) == INT16_MIN);
    CHECK(word_at(2u, 2u) == UINT16_MAX);
    CHECK(word_at(2u, 3u) == UINT16_MAX);

    CHECK(current_task_abs_deciamps(NAN) == 0u);
    CHECK(current_task_abs_deciamps(1.0e30f) == UINT32_MAX);

    fan_t fan = {0};
    uint32_t ccr = 0u;
    static TIM_HandleTypeDef htim;
    CHECK(fan_init(&fan, NULL, &htim, UINT32_MAX, &ccr, 1) == 0);
    CHECK(set_fan_percent(&fan, 100.0f) == 0);
    CHECK(ccr == UINT32_MAX);
}

static void test_adbms6830_diagnostic_commands_and_cli_health(void)
{
    static SPI_HandleTypeDef hspi;
    char *cfgchk[] = {"spi", "cfgchk"};
    char *cellst[] = {"spi", "cellst"};
    char *stat[] = {"spi", "stat"};
    char *oweven[] = {"spi", "oweven"};
    char *owodd[] = {"spi", "owodd"};
    char *auxdiag[] = {"spi", "auxdiag"};
    char *diagclear[] = {"spi", "diagclear"};

    init_fake_app();
    hspi.Init.CLKPolarity = SPI_POLARITY_HIGH;
    hspi.Init.CLKPhase = SPI_PHASE_2EDGE;
    hspi.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_256;
    hspi.Init.FirstBit = SPI_FIRSTBIT_MSB;
    test_cell_spi(&hspi);
    app.acc.apm.hspi = &hspi;
    app.acc.smb.num_ics = NSMBS;
    app.acc.smb.ics = app.acc.smb_ics;
    app.acc.smb.monitored_cell_count = NCELLS;
    fake_adbms_diag_status = CELL_OK;
    fake_adbms_config_mismatch_mask = 0x0002u;

    app.acc.smb.health.sticky_pec_fail_mask = 0x0004u;
    app.acc.smb.health.last_pec_pass_mask = 0x001Bu;
    app.acc.smb.health.last_pec_fail_mask = 0x0004u;
    app.acc.smb.health.sticky_cmd_counter_mismatch_mask = 0x0008u;
    app.acc.smb.health.pec_pass_count[0] = 12u;
    app.acc.smb.health.pec_fail_count[2] = 3u;
    app.acc.smb.health.cmd_counter_mismatch_count[3] = 2u;

    sil_prepare_cli_capture();
    get_spi_debug(2, stat);
    CHECK(strstr(cli_capture, "ADAX + RDSTATA-E api:OK transport:OK non_cs:OK S_redundancy:OK") != NULL);
    CHECK(strstr(cli_capture, "topology logical:5 physical:6 monitored_cells:15") != NULL);
    CHECK(strstr(cli_capture, "diag startup:1 refresh:1") != NULL);
    CHECK(strstr(cli_capture, "IC0 refs A:1 B:1 valid:1") != NULL);
    CHECK(app.acc.smb.health.diagnostic_refresh_count == 1u);

    sil_prepare_cli_capture();
    get_spi_debug(2, cfgchk);
    CHECK(strstr(cli_capture, "CFGA/CFGB readback check status: OK") != NULL);
    CHECK(strstr(cli_capture, "diag op:config_check") != NULL);
    CHECK(strstr(cli_capture, "cfgB:0x0002 cfg:0x0002") != NULL);
    CHECK(strstr(cli_capture, "IC1 health") != NULL);
    CHECK(app.acc.smb.health.config_readback_count == 1u);
    CHECK(app.acc.smb.health.config_mismatch_count[1] == 1u);

    sil_prepare_cli_capture();
    get_spi_debug(2, cellst);
    CHECK(strstr(cli_capture, "Cell ADC conversion diagnostic status: OK") != NULL);
    CHECK(strstr(cli_capture, "diag op:cell_adc_diag") != NULL);
    CHECK(app.acc.smb.health.cell_adc_self_test_count == 1u);

    app.state = STATE_CHARGE;
    app.voltage_valid = true;
    app.bms_state = false;
    sil_prepare_cli_capture();
    get_spi_debug(2, oweven);
    CHECK(strstr(cli_capture, "S-path even-channel result:OK") != NULL);
    CHECK(strstr(cli_capture, "diag op:open_wire_even") != NULL);
    CHECK(app.acc.smb.health.open_wire_even_count == 1u);
    CHECK(app.acc.smb.health.open_wire_baseline_count == 1u);
    CHECK(app.acc.smb.health.open_wire_baseline_valid_ic_mask == 0x001Fu);

    sil_prepare_cli_capture();
    get_spi_debug(2, owodd);
    CHECK(strstr(cli_capture, "S-path odd-channel result:OK") != NULL);
    CHECK(strstr(cli_capture, "diag op:open_wire_odd") != NULL);
    CHECK(app.acc.smb.health.open_wire_odd_count == 1u);
    CHECK(app.acc.smb.health.open_wire_baseline_count == 2u);

    sil_prepare_cli_capture();
    get_spi_debug(2, auxdiag);
    CHECK(strstr(cli_capture, "AUX/GPIO diagnostic hook status: OK") != NULL);
    CHECK(strstr(cli_capture, "diag op:aux_gpio_diag") != NULL);
    CHECK(app.acc.smb.health.aux_gpio_diag_count == 1u);

    sil_prepare_cli_capture();
    get_spi_debug(2, diagclear);
    CHECK(strstr(cli_capture, "diagnostic counters cleared") != NULL);
    CHECK(strstr(cli_capture, "safety latches require reset") != NULL);
    CHECK(app.acc.smb.health.config_readback_count == 0u);
    CHECK(app.acc.smb.health.sticky_pec_fail_mask == 0u);
    CHECK(app.acc.smb.health.last_status == CELL_OK);
    CHECK(app.acc.smb.health.startup_baseline_passed == true);

    fake_adbms_diag_status = CELL_ERROR;
    sil_prepare_cli_capture();
    get_spi_debug(2, cellst);
    CHECK(strstr(cli_capture, "Cell ADC conversion diagnostic status: ERROR") != NULL);
    CHECK(strstr(cli_capture, "status:ERROR") != NULL);
    fake_adbms_diag_status = CELL_OK;
    fake_adbms_config_mismatch_mask = 0u;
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

static void test_adbms_cli_scan_guard_and_cs_probe_commands(void)
{
    static SPI_HandleTypeDef hspi;
    static GPIO_TypeDef cs_a;
    static GPIO_TypeDef cs_b;
    static TIM_HandleTypeDef htim;
    uint32_t rx_count_before_guarded_command;
    char *probe[] = {"spi", "probe"};
    char *probea[] = {"spi", "probea"};
    char *probeb[] = {"spi", "probeb"};
    char *cspins[] = {"spi", "cspins", "both", "3"};
    char *scope[] = {"spi", "scope", "b", "read", "20"};
    char *scope_default[] = {"spi", "scope"};
    char *preset_status[] = {"spi", "preset", "status"};
    char *preset_cmd[] = {"spi", "preset", "cmd"};
    char *preset_toggle[] = {"spi", "toggle"};
    char *oweven[] = {"spi", "oweven"};
    char *owcheck[] = {"spi", "owcheck"};
    char *apm_probe[] = {"apm", "probe"};

    init_fake_app();
    hspi.Init.CLKPolarity = SPI_POLARITY_HIGH;
    hspi.Init.CLKPhase = SPI_PHASE_2EDGE;
    hspi.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_256;
    hspi.Init.FirstBit = SPI_FIRSTBIT_MSB;
    accumulator_init(&app.acc, &hspi, &cs_a, &cs_b, 0x0002u, 0x0004u, &htim);
    CHECK(app.acc.smb_board.end[STRING_A].cs_port == &cs_a);
    CHECK(app.acc.smb_board.end[STRING_B].cs_port == &cs_b);
    CHECK(app.acc.smb_board.end[STRING_A].cs_pin == 0x0002u);
    CHECK(app.acc.smb_board.end[STRING_B].cs_pin == 0x0004u);
	CHECK(app.acc.smb.string == STRING_A);
    test_cell_spi(&hspi);
    app.acc.smb.num_ics = NSMBS;
    app.acc.smb.ics = app.acc.smb_ics;
	app.acc.smb.string = STRING_A;
	fake_counter_resync_calls = 0u;

    app.adbms_scan_active = true;
    rx_count_before_guarded_command = app.acc.smb.spi_debug.rx_count;
    sil_prepare_cli_capture();
    CHECK(get_spi_debug(2, probe) == 0);
    CHECK(strstr(cli_capture, "spi probe refused") != NULL);
    CHECK(app.acc.smb.spi_debug.rx_count == rx_count_before_guarded_command);

    sil_prepare_cli_capture();
    CHECK(get_spi_debug(5, scope) == 0);
    CHECK(strstr(cli_capture, "spi scope refused") != NULL);
    CHECK(app.acc.smb.spi_debug.rx_count == rx_count_before_guarded_command);

    sil_prepare_cli_capture();
    CHECK(get_spi_debug(4, cspins) == 0);
    CHECK(strstr(cli_capture, "spi cspins refused") != NULL);

    app.adbms_scan_active = false;
    fake_spi_cli_lock_available = false;
    sil_prepare_cli_capture();
    CHECK(get_spi_debug(2, probe) == 0);
    CHECK(strstr(cli_capture, "ADBMS SPI busy; retry after scan") != NULL);
    CHECK(app.acc.smb.spi_debug.rx_count == rx_count_before_guarded_command);
    CHECK(fake_adbms_lock_depth == 0u);
    sil_prepare_cli_capture();
    CHECK(get_spi_debug(2, (char *[]){"spi", "lockdiag"}) == 0);
    CHECK(strstr(cli_capture, "SPI owner lock acquires:") != NULL);
    fake_spi_cli_lock_available = true;
    fake_uart_tx_while_spi_lock = 0u;
    sil_prepare_cli_capture();
    CHECK(get_spi_debug(3, (char *[]){"spi", "status", "detail"}) == 0);
    CHECK(strstr(cli_capture, "SPI6 mode CPOL:") != NULL);
    CHECK(fake_uart_tx_while_spi_lock == 0u);
    sil_prepare_cli_capture();
    CHECK(get_spi_debug(4, cspins) == 0);
    CHECK(strstr(cli_capture, "pulsing PE4 block, then PF4 block") != NULL);
    CHECK(strstr(cli_capture, "PE4/PF4 left idle high") != NULL);

    sil_prepare_cli_capture();
    CHECK(get_spi_debug(2, (char *[]){"spi", "pins"}) == 0);
    CHECK(strstr(cli_capture, "CS_B:PE4") != NULL);

    sil_prepare_cli_capture();
    rx_count_before_guarded_command = app.acc.smb.spi_debug.rx_count;
    uint32_t locks_before_onboard = app.adbms_spi_lock_acquire_count;
    CHECK(get_spi_debug(2, (char *[]){"spi", "onboard"}) == 0);
    CHECK(strstr(cli_capture, "hardware not detected") != NULL);
    CHECK(strstr(cli_capture, "path:A/J1 PE2") != NULL);
    CHECK(strstr(cli_capture, "mode3:YES") != NULL);
    CHECK(app.adbms_spi_lock_acquire_count == locks_before_onboard);
    CHECK(app.acc.smb.spi_debug.rx_count == rx_count_before_guarded_command);
    CHECK(app.acc.smb.string == STRING_A);
    hspi.Init.CLKPolarity = SPI_POLARITY_LOW;
    sil_prepare_cli_capture();
    CHECK(get_spi_debug(2, (char *[]){"spi", "onboard"}) == 0);
    CHECK(strstr(cli_capture, "mode3:NO") != NULL);
    CHECK(app.adbms_spi_lock_acquire_count == locks_before_onboard);
    hspi.Init.CLKPolarity = SPI_POLARITY_HIGH;

    sil_prepare_cli_capture();
    CHECK(get_spi_debug(2, (char *[]){"spi", "cspins"}) == 0);
    CHECK(strstr(cli_capture, "alternating PE4 then PF4") != NULL);

    sil_prepare_cli_capture();
    CHECK(get_spi_debug(2, probea) == 0);
    CHECK(strstr(cli_capture, "CS_A/stringA probe status: OK") != NULL);
    CHECK(app.acc.smb.spi_debug.last_string == STRING_A);
	CHECK(app.acc.smb.string == STRING_A);
	CHECK(fake_counter_resync_calls == 1u);

    sil_prepare_cli_capture();
    CHECK(get_spi_debug(2, probeb) == 0);
	CHECK(strstr(cli_capture, "ADBMS2950 RDSID CS_B/stringB probe status: OK") != NULL);
	CHECK(app.acc.apm.spi_debug.last_op == ADBMS2950_SPI_OP_PROBE);
	CHECK(app.acc.apm.spi_debug.rx_count == 1u);
	CHECK(app.acc.smb.string == STRING_A);
	CHECK(fake_counter_resync_calls == 2u);

    adbms6830_spi_debug_clear(&app.acc.smb);
    sil_prepare_cli_capture();
    CHECK(get_spi_debug(5, scope) == 0);
    CHECK(strstr(cli_capture, "scope string:CS_B mode:read repeat:20 status:OK") != NULL);
    CHECK(strstr(cli_capture, "Probe MCU: SCK PG13") != NULL);
    CHECK(app.acc.smb.spi_debug.last_op == ADBMS6830_SPI_OP_SCOPE);
    CHECK(app.acc.smb.spi_debug.last_string == STRING_B);
    CHECK(app.acc.smb.spi_debug.rx_count == 20u);
	CHECK(app.acc.smb.string == STRING_A);
	CHECK(fake_counter_resync_calls == 3u);

    sil_prepare_cli_capture();
    CHECK(get_spi_debug(3, preset_status) == 0);
	CHECK(strstr(cli_capture, "scope preset string:CS_A mode:read repeat:20") != NULL);

    sil_prepare_cli_capture();
    CHECK(get_spi_debug(3, preset_cmd) == 0);
	CHECK(strstr(cli_capture, "scope preset string:CS_A mode:cmd repeat:50") != NULL);

    adbms6830_spi_debug_clear(&app.acc.smb);
    sil_prepare_cli_capture();
    CHECK(get_spi_debug(2, scope_default) == 0);
	CHECK(strstr(cli_capture, "scope string:CS_A mode:cmd repeat:50 status:OK") != NULL);
    CHECK(app.acc.smb.spi_debug.last_op == ADBMS6830_SPI_OP_SCOPE);
	CHECK(app.acc.smb.spi_debug.last_string == STRING_A);
    CHECK(app.acc.smb.spi_debug.tx_count == 50u);
    CHECK(app.acc.smb.spi_debug.rx_count == 0u);

    sil_prepare_cli_capture();
    CHECK(get_spi_debug(2, preset_toggle) == 0);
	CHECK(strstr(cli_capture, "scope preset string:CS_A mode:pattern repeat:20") != NULL);

    app.state = STATE_START;
    sil_prepare_cli_capture();
    CHECK(get_spi_debug(2, oweven) == 0);
    CHECK(strstr(cli_capture, "Open-wire refused") != NULL);
    CHECK(app.acc.smb.health.open_wire_even_count == 0u);

    /* Service open-wire operations are permitted only from a known-normal
     * C image with BMS_OK physically low and transport authority established. */
    app.state = STATE_DISCARGE;
    app.acc.smb_transport_ready = true;
    app.voltage_valid = true;
    app.bms_state = false;
    bms_pin_state = GPIO_PIN_RESET;
    sil_prepare_cli_capture();
    CHECK(get_spi_debug(2, oweven) == 0);
    CHECK(strstr(cli_capture, "S-path even-channel result:OK") != NULL);
    CHECK(app.acc.smb.health.open_wire_even_count == 1u);

    sil_prepare_cli_capture();
    CHECK(get_spi_debug(2, owcheck) == 0);
    CHECK(strstr(cli_capture, "C-path sense-open diag:OK restore:OK") != NULL);
    CHECK(app.acc.smb.health.open_wire_full_count == 1u);
    CHECK(app.acc.smb.health.open_wire_even_count == 2u);
    CHECK(app.acc.smb.health.open_wire_odd_count == 1u);
    CHECK(app.acc.smb.health.last_op == ADBMS6830_SPI_OP_OPEN_WIRE_FULL);

    /* A live BMS permit must block the intrusive service diagnostic before
     * any bus command is sent. */
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    sil_prepare_cli_capture();
    CHECK(get_spi_debug(2, owcheck) == 0);
    CHECK(strstr(cli_capture, "C open-wire refused") != NULL);
    CHECK(app.adbms_open_wire_fault == false);
    CHECK(app.bms_state == true);

    /* With BMS held low, an injected diagnostic failure must latch the ADBMS
     * diagnostic path and can never re-enable BMS_OK from the CLI. */
    fake_adbms_diag_status = CELL_ERROR;
    app.bms_state = false;
    bms_pin_state = GPIO_PIN_RESET;
    sil_prepare_cli_capture();
    CHECK(get_spi_debug(2, owcheck) == 0);
    CHECK(strstr(cli_capture, "C-path sense-open diag:ERROR") != NULL);
    CHECK(app.adbms_open_wire_fault == true);
    CHECK(app.adbms_diag_fault == true);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);
    fake_adbms_diag_status = CELL_OK;

    app.acc.apm.hspi = &hspi;
    app.acc.apm.num_ics = 1u;
    app.adbms_scan_active = true;
    sil_prepare_cli_capture();
    CHECK(get_apm_debug(2, apm_probe) == 0);
    CHECK(strstr(cli_capture, "apm sid refused") != NULL);
}

static void test_software_heartbeat_monitor_faults_and_recovery(void)
{
    init_fake_app();
    fake_tick = 1000u;
    ams_heartbeat_init(&app, fake_tick);
    sil_make_measurement_gates_ready(&app);
    app.state = STATE_DISCARGE;
    app.current_fault_mode = CURRENT_FAULT_MODE_DRIVE;
    app.current_overcurrent_fault = false;
    app.current_fault_latched = false;
    app.fuse_fault = false;
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;

    for(uint8_t i = 0u; i < (uint8_t)AMS_HEARTBEAT_COUNT; i++)
    {
        ams_heartbeat_kick(&app, (ams_heartbeat_id_t)i, fake_tick);
    }

    run_one_error_task_iteration(&app);
    CHECK(app.task_heartbeat_fault == false);
    CHECK(app.logger_heartbeat_fault == false);
    CHECK(app.hard_fault == false);
    CHECK(app.bms_state == true);

    fake_tick = 2000u;
    ams_heartbeat_kick(&app, AMS_HEARTBEAT_ADBMS, fake_tick);
    ams_heartbeat_kick(&app, AMS_HEARTBEAT_TEMP, fake_tick);
    ams_heartbeat_kick(&app, AMS_HEARTBEAT_CAN, fake_tick);
    ams_heartbeat_kick(&app, AMS_HEARTBEAT_LOGGER, fake_tick);
    ams_heartbeat_kick(&app, AMS_HEARTBEAT_IMD, fake_tick);
    ams_heartbeat_kick(&app, AMS_HEARTBEAT_FAN, fake_tick);
    fake_tick += AMS_HEARTBEAT_CURRENT_TIMEOUT_MS + 1u;
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;

    run_one_error_task_iteration(&app);
    CHECK(app.task_heartbeat_fault == true);
    CHECK((app.heartbeat_stale_mask & AMS_HEARTBEAT_BIT(AMS_HEARTBEAT_CURRENT)) != 0u);
    CHECK(app.hard_fault == true);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);

    ams_heartbeat_kick(&app, AMS_HEARTBEAT_CURRENT, fake_tick);
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    run_one_error_task_iteration(&app);
    CHECK(app.task_heartbeat_fault == false);
    CHECK((app.heartbeat_stale_mask & AMS_HEARTBEAT_BIT(AMS_HEARTBEAT_CURRENT)) == 0u);
    CHECK(app.hard_fault == false);

    /* A fan-task stall is independently safety critical even while the
     * temperature producer and every other critical service remain alive. */
    fake_tick += AMS_HEARTBEAT_FAN_TIMEOUT_MS + 1u;
    ams_heartbeat_kick(&app, AMS_HEARTBEAT_ADBMS, fake_tick);
    ams_heartbeat_kick(&app, AMS_HEARTBEAT_CURRENT, fake_tick);
    ams_heartbeat_kick(&app, AMS_HEARTBEAT_TEMP, fake_tick);
    ams_heartbeat_kick(&app, AMS_HEARTBEAT_CAN, fake_tick);
    ams_heartbeat_kick(&app, AMS_HEARTBEAT_LOGGER, fake_tick);
    ams_heartbeat_kick(&app, AMS_HEARTBEAT_IMD, fake_tick);
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    run_one_error_task_iteration(&app);
    CHECK(app.task_heartbeat_fault == true);
    CHECK((app.heartbeat_stale_mask & AMS_HEARTBEAT_BIT(AMS_HEARTBEAT_FAN)) != 0u);
    CHECK(app.bms_state == false);

    ams_heartbeat_kick(&app, AMS_HEARTBEAT_FAN, fake_tick);
    run_one_error_task_iteration(&app);
    CHECK(app.task_heartbeat_fault == false);
    CHECK((app.heartbeat_stale_mask & AMS_HEARTBEAT_BIT(AMS_HEARTBEAT_FAN)) == 0u);

    init_fake_app();
    fake_tick = 5000u;
    ams_heartbeat_init(&app, fake_tick);
    sil_make_measurement_gates_ready(&app);
    app.state = STATE_DISCARGE;
    app.current_fault_mode = CURRENT_FAULT_MODE_DRIVE;
    app.current_overcurrent_fault = false;
    app.current_fault_latched = false;
    app.fuse_fault = false;
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    ams_heartbeat_kick(&app, AMS_HEARTBEAT_ADBMS, fake_tick);
    ams_heartbeat_kick(&app, AMS_HEARTBEAT_CURRENT, fake_tick);
    ams_heartbeat_kick(&app, AMS_HEARTBEAT_TEMP, fake_tick);
    ams_heartbeat_kick(&app, AMS_HEARTBEAT_CAN, fake_tick);
    ams_heartbeat_kick(&app, AMS_HEARTBEAT_LOGGER, fake_tick);
    ams_heartbeat_kick(&app, AMS_HEARTBEAT_IMD, fake_tick);
    ams_heartbeat_kick(&app, AMS_HEARTBEAT_FAN, fake_tick);
    fake_tick += AMS_HEARTBEAT_LOGGER_TIMEOUT_MS + 1u;
    ams_heartbeat_kick(&app, AMS_HEARTBEAT_ADBMS, fake_tick);
    ams_heartbeat_kick(&app, AMS_HEARTBEAT_CURRENT, fake_tick);
    ams_heartbeat_kick(&app, AMS_HEARTBEAT_TEMP, fake_tick);
    ams_heartbeat_kick(&app, AMS_HEARTBEAT_CAN, fake_tick);
    ams_heartbeat_kick(&app, AMS_HEARTBEAT_IMD, fake_tick);
    ams_heartbeat_kick(&app, AMS_HEARTBEAT_FAN, fake_tick);

    run_one_error_task_iteration(&app);
    CHECK(app.task_heartbeat_fault == false);
    CHECK(app.logger_heartbeat_fault == true);
    CHECK((app.heartbeat_stale_mask & AMS_HEARTBEAT_BIT(AMS_HEARTBEAT_LOGGER)) != 0u);
    CHECK(app.hard_fault == false);
    CHECK(app.soft_fault == true);
    CHECK(app.bms_state == true);

    init_fake_app();
    fake_tick = 10000u;
    ams_heartbeat_init(&app, fake_tick);
    sil_make_measurement_gates_ready(&app);
    app.state = STATE_DISCARGE;
    app.current_fault_mode = CURRENT_FAULT_MODE_DRIVE;
    app.current_overcurrent_fault = false;
    app.current_fault_latched = false;
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    fake_tick += AMS_HEARTBEAT_STARTUP_GRACE_MS - 1u;
    run_one_error_task_iteration(&app);
    CHECK(app.task_heartbeat_fault == false);
    CHECK(app.bms_state == true);

    fake_tick = 10000u + AMS_HEARTBEAT_STARTUP_GRACE_MS + 1u;
    run_one_error_task_iteration(&app);
    CHECK(app.task_heartbeat_fault == true);
    CHECK((app.heartbeat_stale_mask & AMS_HEARTBEAT_SAFETY_MASK) == AMS_HEARTBEAT_SAFETY_MASK);
    CHECK(app.bms_state == false);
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

static void test_system_sil_bringup_status_and_bmsok_inhibit(void)
{
    static SPI_HandleTypeDef hspi;
    char *status_argv[] = {"bmsok", "status", NULL};
    char *release_argv[] = {"bmsok", "release", NULL};
    char *inhibit_argv[] = {"bmsok", "inhibit", NULL};
    char *balance_status_argv[] = {"balance", "status", NULL};
    char *balance_inhibit_argv[] = {"balance", "inhibit", NULL};
    char *balance_release_argv[] = {"balance", "release", NULL};

    init_fake_app();
    hspi.Init.CLKPolarity = SPI_POLARITY_HIGH;
    hspi.Init.CLKPhase = SPI_PHASE_2EDGE;
    hspi.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_256;
    test_cell_spi(&hspi);
    app.acc.apm.hspi = &hspi;
    app.current_valid = true;
    app.current_fault = false;
    app.voltage_valid = true;
    app.voltage_fault = false;
    app.bms_output_inhibit = true;
    bms_pin_state = GPIO_PIN_RESET;

    set_bms(true);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);
    CHECK(app.bms_output_block_count == 1u);

    sil_prepare_cli_capture();
    CHECK(bmsok_control(2, status_argv) == 0);
    CHECK(strstr(cli_capture, "inhibit:1") != NULL);
    CHECK(strstr(cli_capture, "blocked_assertions:1") != NULL);

    sil_prepare_cli_capture();
    CHECK(bmsok_control(2, release_argv) == 0);
    CHECK(app.bms_output_inhibit == false);
    CHECK(strstr(cli_capture, "release enabled") != NULL);
    set_bms(true);
    CHECK(app.bms_state == true);
    CHECK(bms_pin_state == GPIO_PIN_SET);

    sil_prepare_cli_capture();
    CHECK(bmsok_control(2, inhibit_argv) == 0);
    CHECK(app.bms_output_inhibit == true);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);

    sil_prepare_cli_capture();
    CHECK(get_status(0, NULL) == 0);
    CHECK(strstr(cli_capture, "BMS_OK:0 inhibit:1") != NULL);
    CHECK(strstr(cli_capture, "balance_inhibit:") != NULL);
    CHECK(strstr(cli_capture, "CPOL:HIGH CPHA:2EDGE") != NULL);

    app.acc.smb_ics[0].PwmA.pwma[1] = BALANCE_PWM_DUTY;
    sil_prepare_cli_capture();
    CHECK(balance_control(2, balance_status_argv) == 0);
#if AMS_HW_BRINGUP_BALANCE_INHIBIT_DEFAULT
    CHECK(strstr(cli_capture, "balance inhibit:1") != NULL);
#else
    CHECK(strstr(cli_capture, "balance inhibit:0") != NULL);
#endif

    sil_prepare_cli_capture();
    CHECK(balance_control(2, balance_inhibit_argv) == 0);
    CHECK(app.balance_inhibit == true);
    CHECK(strstr(cli_capture, "Balancing inhibited") != NULL);
    sil_expect_balancing_clear(&app);

    sil_prepare_cli_capture();
    CHECK(balance_control(2, balance_release_argv) == 0);
    CHECK(app.balance_inhibit == false);
    CHECK(strstr(cli_capture, "release enabled") != NULL);
}

static void test_bringup_cli_board_ready_and_adbms_summaries(void)
{
    static SPI_HandleTypeDef hspi;
    char *board_argv[] = {"bringup", "board", NULL};
    char *ready_argv[] = {"bringup", "ready", NULL};
    char *adbms_argv[] = {"bringup", "adbms6830", NULL};

    init_fake_app();
    hspi.Init.CLKPolarity = SPI_POLARITY_HIGH;
    hspi.Init.CLKPhase = SPI_PHASE_2EDGE;
    hspi.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_256;
    hspi.Init.FirstBit = SPI_FIRSTBIT_MSB;
    test_cell_spi(&hspi);
    app.acc.apm.hspi = &hspi;
    app.bms_output_inhibit = true;
    app.board.current_sensor.last_read_ok = true;
    app.board.current_sensor.sensor_voltage_high = 2.50f;
    app.board.current_sensor.sensor_voltage_low = 2.50f;
    app.board.current_sensor.count_high = 1861u;
    app.board.current_sensor.count_low = 1861u;
    app.current_valid = true;
    app.current = 0.0f;
    app.current_meas_reason = CURRENT_SENSOR_REASON_OK;

    sil_prepare_cli_capture();
    CHECK(get_bringup(2, board_argv) == 0);
    CHECK(strstr(cli_capture, "BRINGUP BOARD") != NULL);
    CHECK(strstr(cli_capture, "spi6=PASS") != NULL);
    CHECK(strstr(cli_capture, "current_zero=PASS") != NULL);
    CHECK(strstr(cli_capture, "expected_not_ready_without_cells") != NULL);

    sil_prepare_cli_capture();
    CHECK(get_bringup(2, ready_argv) == 0);
    CHECK(strstr(cli_capture, "BRINGUP READY") != NULL);
    CHECK(strstr(cli_capture, "release_allowed=NO") != NULL);
    CHECK(strstr(cli_capture, "does not run bmsok release") != NULL);
    CHECK(app.bms_output_inhibit == true);
    CHECK(app.bms_state == false);

    app.acc.smb.spi_debug.enabled = true;
    app.acc.smb.spi_debug.rx_count = 1u;
    app.acc.smb.spi_debug.last_status = CELL_OK;
    app.acc.smb.spi_debug.last_xfer_status = CELL_OK;
    memset(app.acc.smb.spi_debug.last_rx_preview, 0xFF, sizeof(app.acc.smb.spi_debug.last_rx_preview));
    app.acc.smb.spi_debug.last_read_pec_fail_mask = 0x001Fu;

    sil_prepare_cli_capture();
    CHECK(get_bringup(2, adbms_argv) == 0);
    CHECK(strstr(cli_capture, "BRINGUP ADBMS6830") != NULL);
    CHECK(strstr(cli_capture, "startup=PASS init:OK timer=PASS") != NULL);
    CHECK(strstr(cli_capture, "mode=PASS") != NULL);
    CHECK(strstr(cli_capture, "response=FAIL all_ff") != NULL);
    CHECK(strstr(cli_capture, "pec=FAIL") != NULL);

    for(uint8_t i = 0u; i < ADBMS6830_SPI_DEBUG_PREVIEW_BYTES; i++)
    {
        app.acc.smb.spi_debug.last_rx_preview[i] = (uint8_t)(0x20u + i);
    }
    app.acc.smb.spi_debug.last_read_pec_fail_mask = 0u;
    app.acc.smb.spi_debug.last_read_pec_pass_mask = 0x001Fu;
    for(uint8_t ic = 0u; ic < NSMBS; ic++)
    {
        app.acc.smb.diag[ic].sid_valid = true;
        app.acc.smb.diag[ic].statc_valid = true;
        app.acc.smb.diag[ic].statd_valid = true;
        app.acc.smb.diag[ic].state_valid = true;
    }

    sil_prepare_cli_capture();
    CHECK(get_bringup(2, adbms_argv) == 0);
    CHECK(strstr(cli_capture, "response=PASS changing") != NULL);
    CHECK(strstr(cli_capture, "pec=PASS") != NULL);
    CHECK(strstr(cli_capture, "sid=PASS") != NULL);
    CHECK(strstr(cli_capture, "stat=PASS") != NULL);
}

static void test_bringup_cli_apm_and_charger_phase_split(void)
{
    static SPI_HandleTypeDef hspi;
    static CAN_HandleTypeDef hcan;
    char *apm_argv[] = {"bringup", "apm2950", NULL};
    char *charger_lv_argv[] = {"bringup", "charger-lv", NULL};
    char *charger_battery_argv[] = {"bringup", "charger-battery", NULL};

    init_fake_app();
	app.acc.apm_ready = false;
	app.acc.apm_init_status = HAL_ERROR;
	app.acc.apm.health.initialized = false;
    sil_prepare_cli_capture();
    CHECK(get_bringup(2, apm_argv) == 0);
    CHECK(strstr(cli_capture, "FINAL_RING APM2950") != NULL);
    CHECK(strstr(cli_capture, "initialized:0") != NULL);
    CHECK(strstr(cli_capture, "ADVISORY_NON_GATING") != NULL);

    hspi.Init.CLKPolarity = SPI_POLARITY_HIGH;
    hspi.Init.CLKPhase = SPI_PHASE_2EDGE;
    hspi.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_256;
    hspi.Init.FirstBit = SPI_FIRSTBIT_MSB;
    app.acc.apm.hspi = &hspi;
    app.acc.apm.num_ics = 1u;
	app.acc.apm_ready = true;
	app.acc.apm_init_status = HAL_OK;
	app.acc.apm.health.initialized = true;
	app.acc.apm.health.sid_valid = true;
	app.acc.apm.health.config_valid = true;
    app.acc.apm.spi_debug.rx_count = 1u;
    app.acc.apm.spi_debug.last_status = HAL_OK;
    memset(app.acc.apm.spi_debug.last_rx_preview, 0xFF, sizeof(app.acc.apm.spi_debug.last_rx_preview));

    sil_prepare_cli_capture();
    CHECK(get_bringup(2, apm_argv) == 0);
    CHECK(strstr(cli_capture, "initialized:1") != NULL);
    CHECK(strstr(cli_capture, "mode=PASS") != NULL);
    CHECK(strstr(cli_capture, "response=FAIL all_ff") != NULL);
    CHECK(strstr(cli_capture, "scaling=BENCH_UNVALIDATED") != NULL);
	CHECK(strstr(cli_capture, "sid:1 cfg:1 dividers:OFF") != NULL);

    init_fake_app();
    charger_init(&app.board.charger, &app.board.canbus);
    sil_prepare_cli_capture();
    CHECK(get_bringup(2, charger_lv_argv) == 0);
    CHECK(strstr(cli_capture, "BRINGUP CHARGER_LV") != NULL);
    CHECK(strstr(cli_capture, "BYTE5/data[4] 0=allow 1=disable") != NULL);
    CHECK(strstr(cli_capture, "allow_frame:0C 30 00 64 00") != NULL);
    CHECK(strstr(cli_capture, "timeout_test=TODO") != NULL);

    sil_prepare_cli_capture();
    CHECK(get_bringup(2, charger_battery_argv) == 0);
    CHECK(strstr(cli_capture, "BRINGUP CHARGER_BATTERY") != NULL);
    CHECK(strstr(cli_capture, "verdict=BLOCKED") != NULL);

    sil_prepare_ready_system(STATE_CHARGE, 0.0f, 3.700f);
    app.board.canbus.hcan = &hcan;
    charger_init(&app.board.charger, &app.board.canbus);
    app.board.charger.rx_count = 1u;
    app.board.charger.last_rx_tick = fake_tick;
    app.board.charger.disable_reason_mask = CHARGER_DISABLE_REASON_NONE;

    sil_prepare_cli_capture();
    CHECK(get_bringup(2, charger_battery_argv) == 0);
    CHECK(strstr(cli_capture, "verdict=PASS") != NULL);
    CHECK(strstr(cli_capture, "charger_clean:1") != NULL);
}
