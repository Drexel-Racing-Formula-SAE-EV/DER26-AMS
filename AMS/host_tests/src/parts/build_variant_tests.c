/*
 * Author: Mahad Faisal* (2026)
 * AMS host tests: cell policy, charger-only, charge review and vehicle builds.
 * Included by ams_host_test_runner.c, not compiled on its own.
 */

#if defined(AMS_HOST_TESTDAY_CELL_POLICY_TEST)
static void test_testday_known_missing_cell(void)
{
    CHECK(AMS_BUILD_PROFILE == AMS_PROFILE_TESTDAY);
    CHECK(NSMBS == 4 && accumulator_required_cell_count() == 60u);
    CHECK(ACCUMULATOR_SMB_STRING == STRING_B);
    CHECK(AMS_ENABLE_AUTO_TEMP_MUX_SCAN && AMS_TEMP_PULLUPS_TARGET_VALIDATED);
    CHECK(AMS_EXPECTED_TEMP_SENSOR_COUNT == 96u);
    init_fake_app();
    fill_nominal_pack(&app, 3.700f);
    accumulator_update_voltage_stats_at(&app.acc, fake_tick);
    CHECK(app.acc.usable_voltage_count == 60u);
    CHECK(fabsf(app.acc.total_volt - 222.0f) < 0.02f);
    for(uint8_t seg=0;seg<NSMBS;seg++) for(uint8_t cell=0;cell<NCELLS;cell++) {
        fill_nominal_pack(&app, 3.700f);
        memset(&app.voltage_fault_state,0,sizeof(app.voltage_fault_state));
        app.acc.smb_ics[seg].cell.c_codes[cell]=code_for_volts(4.190f);
        accumulator_update_voltage_stats_at(&app.acc, fake_tick);
        voltage_fault_update(&app.voltage_fault_state,&app.acc);
        CHECK(app.voltage_fault_state.charge_stop);
        fill_nominal_pack(&app, 3.700f);
        memset(&app.voltage_fault_state,0,sizeof(app.voltage_fault_state));
        app.acc.smb_ics[seg].cell.c_codes[cell]=code_for_volts(4.300f);
        accumulator_update_voltage_stats_at(&app.acc, fake_tick);
        voltage_fault_update(&app.voltage_fault_state,&app.acc);
        CHECK(app.voltage_fault_state.overvoltage_fault);
        fill_nominal_pack(&app, 3.700f);
        memset(&app.voltage_fault_state,0,sizeof(app.voltage_fault_state));
        app.acc.smb_ics[seg].cell.c_codes[cell]=code_for_volts(2.000f);
        accumulator_update_voltage_stats_at(&app.acc, fake_tick);
        voltage_fault_update(&app.voltage_fault_state,&app.acc);
        CHECK(app.voltage_fault_state.undervoltage_fault);
    }
    fill_nominal_pack(&app,3.700f);
    app.acc.smb_ics[0].cell.c_codes[0]=code_for_volts(0.100f);
    app.acc.cell_voltage_valid[0][0]=false;
    accumulator_update_voltage_stats_at(&app.acc,fake_tick);
    CHECK(!app.acc.voltage_full_usable && app.acc.total_volt==0.0f);
    voltage_fault_update(&app.voltage_fault_state,&app.acc);
    CHECK(app.voltage_fault_state.charge_stop);
    CHECK(!AMS_PROFILE_BMS_RUNTIME_AUTHORITY_ALLOWED);
    CHECK(!AMS_PROFILE_BALANCE_RUNTIME_AUTHORITY_ALLOWED);
}
#endif

#if defined(AMS_HOST_CHARGER_ONLY_TEST) || defined(AMS_HOST_CHARGE_REVIEW_TEST)
static void test_power_command_shows_both_fuse_models(void)
{
    init_fake_app();
    sil_prepare_cli_capture();
    ams_power_state_init(&app.power_state);
    app.power_state.fuse_result.discharge_current_cap_a[1] = 71.0f;
    const ams_fuse_heat_input_t input = { .rms_a = 20.0f, .uncertainty_a = 5.0f,
        .hottest_cell_c = 45.0f, .tick_ms = fake_tick,
        .current_valid = true, .temperature_valid = true };
    ams_fuse_heat_update(&app.power_state.fuse_heat, &app.power_state.sop_config, &input);
    CHECK(cli_handle_cmd(1, (char *[]){"power"}) == HAL_OK);
    CHECK(strstr(cli_capture, "Fuse limits now (0.1/1/10/30s): 0/71/0/0A\n") != NULL);
    CHECK(strstr(cli_capture, "New fuse model (not used): 115/80/70/70A lowest 115/80/70/70A valid:1\n") != NULL);
    CHECK(strstr(cli_capture, "New fuse heat:89% peak:89% stages:3.2/5.9/21.3/58.1% restarts:0\n") != NULL);
    ams_power_state_init(&app.power_state);
}

static void test_charger_cli_dispatch_outcomes(void)
{
    test_power_command_shows_both_fuse_models();
    init_fake_app();
    sil_prepare_cli_capture();
    app.state = STATE_START;
    app.bms_output_inhibit = true;
    app.bms_state = false;

    uint32_t locks = fake_adbms_lock_entries;
    fake_spi_cli_lock_available = false;
    CHECK(cli_handle_cmd(2, (char *[]){"spi", "help"}) == HAL_OK);
    CHECK(strstr(cli_capture, "spi cfgchk\n") != NULL);
    CHECK(strstr(cli_capture, "spi owc\n") != NULL);
    CHECK(strstr(cli_capture, "spi cfgrepeat") == NULL);
    CHECK(cli_handle_cmd(2, (char *[]){"spi", "unknown"}) == CLI_RESULT_NOT_FOUND);
    CHECK(cli_handle_cmd(3, (char *[]){"spi", "cfgchk", "extra"}) == CLI_RESULT_BAD_ARGS);
    CHECK(cli_handle_cmd(2, (char *[]){"spi", "cfgrepeat"}) == CLI_RESULT_REFUSED);
    CHECK(cli_handle_cmd(2, (char *[]){"spi", "cfgchk"}) == CLI_RESULT_BUSY);
    app.adbms_scan_active = true;
    app.adbms_scan_count = 17u;
    CHECK(cli_handle_cmd(2, (char *[]){"spi", "status"}) == HAL_OK);
    CHECK(strstr(cli_capture, "SPI scan count:17 active:1") != NULL);
    CHECK(cli_handle_cmd(2, (char *[]){"spi", "faults"}) == HAL_OK);
    CHECK(cli_handle_cmd(2, (char *[]){"spi", "ages"}) == HAL_OK);
    CHECK(cli_handle_cmd(3, (char *[]){"spi", "status", "detail"}) == CLI_RESULT_BUSY);
    CHECK(fake_adbms_lock_entries == locks);
    puts("PASS passive SPI status, faults and ages do not wait for the SPI mutex");

    app.balance_inhibit = false;
    CHECK(cli_handle_cmd(2, (char *[]){"balance", "inhibit"}) == CLI_RESULT_BUSY);
    CHECK(app.balance_inhibit && app.adbms_urgent_mute_requested);
    CHECK(cli_handle_cmd(2, (char *[]){"balance", "clear"}) == CLI_RESULT_BUSY);
    CHECK(cli_handle_cmd(2, (char *[]){"balance", "release"}) == CLI_RESULT_REFUSED);
    CHECK(app.balance_inhibit);
    CHECK(fake_adbms_lock_entries == locks);
    fake_spi_cli_lock_available = true;
    app.adbms_scan_active = false;
    fake_adbms_balance_verify_status = CELL_ERROR;
    CHECK(cli_handle_cmd(2, (char *[]){"balance", "clear"}) == CLI_RESULT_HW_ERROR);
    CHECK(!app.adbms_balance_durable_zero_verified);
    fake_adbms_balance_verify_status = CELL_OK;
    CHECK(cli_handle_cmd(2, (char *[]){"balance", "clear"}) == HAL_OK);
    CHECK(app.adbms_balance_durable_zero_verified);
    CHECK(app.balance_inhibit);
    puts("PASS balance busy, failed verification and verified PWM/DCC clear");

    app.adbms_scan_active = true;
    CHECK(cli_handle_cmd(2, (char *[]){"spi", "cfgchk"}) == CLI_RESULT_BUSY);
    app.adbms_scan_active = false;
    fake_adbms_diag_status = CELL_ERROR;
    fake_adbms_config_mismatch_mask = 1u;
    CHECK(cli_handle_cmd(2, (char *[]){"spi", "cfgchk"}) == CLI_RESULT_HW_ERROR);
    fake_adbms_config_mismatch_mask = 0u;
    fake_adbms_diag_status = CELL_OK;
    CHECK(cli_handle_cmd(2, (char *[]){"spi", "cfgchk"}) == HAL_OK);
    CHECK(fake_adbms_lock_depth == 0u);

    cli_capture_clear();
    app.acc.smb.session.frame_trace_count = 2u;
    app.acc.smb.session.frame_trace_sequence = 33u;
    app.acc.smb.session.frame_trace[31] = (adbms6830_frame_trace_t){100u, 930u, 36u, CELL_OK, 1u};
    app.acc.smb.session.frame_trace[0] = (adbms6830_frame_trace_t){950u, 999u, 4u, CELL_ERROR, 0u};
    app.acc.smb.session.frame_trace_wire[31] = AMS_SPI_WIRE_COMPLETE;
    app.acc.smb.session.frame_trace_wire[0] = AMS_SPI_WIRE_UNKNOWN;
    fake_uart_tx_while_spi_lock = 0u;
    CHECK(cli_handle_cmd(3, (char *[]){"spi", "trace", "2"}) == HAL_OK);
    CHECK(strstr(cli_capture, "seq:31 start_us:100 elapsed_us:830 bytes:36 status:OK coherent:1 wire:complete") != NULL);
    CHECK(strstr(cli_capture, "seq:32 start_us:950 elapsed_us:49 bytes:4 status:ERROR coherent:0 wire:unknown") != NULL);
    CHECK(fake_uart_tx_while_spi_lock == 0u);
    CHECK(cli_handle_cmd(3, (char *[]){"spi", "trace", "33"}) == CLI_RESULT_BAD_ARGS);

    cli_capture_clear();
    app.bms_supervisor_ready = false;
    CHECK(cli_handle_cmd(2, (char *[]){"bringup", "ready"}) == HAL_OK);
    CHECK(strstr(cli_capture, "supervisor_ready:0") != NULL);
    CHECK(strstr(cli_capture, "release_allowed") == NULL);
    CHECK(cli_handle_cmd(2, (char *[]){"uart", "invalid"}) == CLI_RESULT_BAD_ARGS);
    CHECK(cli_handle_cmd(2, (char *[]){"bmsok", "invalid"}) == CLI_RESULT_BAD_ARGS);
    CHECK(!app.cli_fault);
    puts("PASS CLI help, rejected arguments, busy/config outcomes and supervisor reporting");
}
#endif

#if defined(AMS_HOST_CHARGER_ONLY_TEST)
static void test_charger_only_project(void)
{
    CHECK(DER26_CAN_BITRATE_KBPS == 250u);
    CHECK(DER26_CAN_PRESCALER == 12u);
    CHECK(AMS_ENABLE_TUNING_CAN == 0);
    CHECK(AMS_ENABLE_MISSION_CAN == 0);
    CHECK(NSMBS == 4 && ACCUMULATOR_PHYSICAL_CHAIN_COUNT == 4);
    CHECK(AMS_ENABLE_APM_2950 == 0 && AMS_ENABLE_FAN_TASK == 0);
    CHECK(AMS_PROFILE_BMS_RUNTIME_AUTHORITY_ALLOWED == 0);
    CHECK(!ams_state_allows_bms_ok(STATE_DISCARGE));
    CHECK(!ams_state_allows_bms_ok(STATE_BALANCE));
    CHECK(!ams_state_transition_allowed(STATE_START, STATE_DISCARGE,
                                       AMS_STATE_TRANSITION_STARTUP_READY));
    init_fake_app();
    char *charge[] = {"state", "charge", NULL};
    char *stop[] = {"state", "stop", NULL};
    char *drive[] = {"state", "discharge", NULL};
    sil_prepare_cli_capture();
    CHECK(set_state(2, drive) == 1 && app.state == STATE_START);
    CHECK(set_state(2, charge) == 0 && app.state == STATE_CHARGE);
    CHECK(app.board.charger.communication_fail && app.charger_fault);
    CHECK(app.board.charger.last_rx_tick == 0u);
    CHECK(set_state(2, drive) == 1 && app.state == STATE_CHARGE);
    CHECK(set_state(2, stop) == 0 && app.state == STATE_START);
    CHECK(app.board.charger.shutdown_pending);
    CHECK(app.board.charger.shutdown_frames_remaining == CHARGER_EXIT_DISABLE_FRAMES);
    CHECK(app.bms_state == false && bms_pin_state == GPIO_PIN_RESET);
    CHECK(set_state(2, stop) == 0 && app.state == STATE_START);
    CHECK(!ams_state_transition_allowed(STATE_ERROR, STATE_CHARGE,
                                       AMS_STATE_TRANSITION_SERVICE_COMMAND));
    /* No ECU/logger packets or mission receive dependency on this bus. */
    static CAN_HandleTypeDef charger_hcan;
    app.board.canbus.hcan = &charger_hcan;
    can_measurement_view_t view = {0};
    uint32_t tx_before = fake_can_add_tx_call_count;
    CHECK(canbus_publish_protected_generation(&app.board.canbus, &app, &view, 0u, 0u) == HAL_OK);
    CHECK(canbus_publish_detail_snapshot(&app.board.canbus, &app, &view, 0u, 0u) == HAL_OK);
    CHECK(fake_can_add_tx_call_count == tx_before);
    CAN_RxHeaderTypeDef rx = {0};
    rx.IDE = CAN_ID_STD; rx.StdId = AMS_ECU_DIAG_FEEDBACK_CAN_ID;
    rx.RTR = CAN_RTR_DATA; rx.DLC = AMS_ECU_DIAG_FEEDBACK_DLC;
    CHECK(!canbus_rx_header_allowed(&rx));
    rx.IDE = CAN_ID_EXT; rx.ExtId = CHARGER_RX_ID; rx.DLC = 5u;
    CHECK(canbus_rx_header_allowed(&rx));
    /* Even spoofed runtime permission cannot load an enabled charger frame. */
    app.state = STATE_CHARGE;
    app.bms_state = true;
    app.board.charger.shutdown_pending = false;
    app.board.charger.tx_fail = false;
    ams_can_tx_frame_t frame = {0};
    frame.source_tag = CANBUS_TX_TAG_CHARGER_NORMAL;
    frame.data[0] = 0x0Cu; frame.data[1] = 0x30u;
    frame.data[2] = 0u; frame.data[3] = 0x64u;
    frame.data[4] = CHARGER_CMD_ENABLE;
    canbus_charger_fail_safe_at_load(&frame);
    CHECK(frame.data[0] == 0u && frame.data[1] == 0u);
    CHECK(frame.data[2] == 0u && frame.data[3] == 0u);
    CHECK(frame.data[4] == CHARGER_CMD_DISABLE);
}
#endif

#if defined(AMS_HOST_CHARGE_REVIEW_TEST)
static void test_charge_review_project(void)
{
    CHECK(AMS_BUILD_PROFILE == AMS_PROFILE_CHARGE_REVIEW);
    CHECK(AMS_PROFILE_BMS_RUNTIME_AUTHORITY_ALLOWED == 1);
    CHECK(AMS_TEMP_PULLUPS_TARGET_VALIDATED == 1);
    for(uint8_t seg=0; seg<NSMBS; seg++) CHECK(ams_observed_cell_mask(seg)==0x7FFFu);
    CHECK(ams_observed_segment_cell_count(NSMBS)==0u);
    CHECK(AMS_PROFILE_BALANCE_RUNTIME_AUTHORITY_ALLOWED == 0);
    CHECK(DER26_CAN_BITRATE_KBPS == 250u);
    CHECK(NSMBS == 4 && AMS_ENABLE_FAN_TASK == 0);
    CHECK(AMS_SERIES_CELLS == 60u);
    CHECK(accumulator_required_cell_count() == 60u);
    CHECK(ams_observed_cell_mask(0u) == 0x7FFFu);
    CHECK(CHARGE_MAX_VOLTAGE == 249.6f && CHARGE_MAX_CURRENT == 10.0f);
    init_fake_app();
    sil_prepare_cli_capture();
    char *on[] = {"chargerpower", "on", NULL};
    CHECK(charger_power_control(2, on) == CLI_RESULT_REFUSED);
    CHECK(!app.charger_service_power_requested);
    fill_nominal_pack(&app, 3.700f);
    accumulator_update_voltage_stats_at(&app.acc, fake_tick);
    CHECK(app.acc.usable_voltage_count == 60u);
    CHECK(fabsf(app.acc.total_volt - 222.0f) < 0.02f);
    app.acc.cell_voltage_valid[0][1] = false;
    app.acc.smb_ics[0].cell.c_codes[1] = code_for_volts(0.100f);
    accumulator_update_voltage_stats_at(&app.acc, fake_tick);
    CHECK(!app.acc.voltage_full_usable);
    CHECK(app.acc.total_volt == 0.0f);
    fill_nominal_pack(&app, 3.700f);
    app.acc.smb_ics[1].cell.c_codes[0] = code_for_volts(4.300f);
    accumulator_update_voltage_stats_at(&app.acc, fake_tick);
    voltage_fault_update(&app.voltage_fault_state, &app.acc);
    CHECK(app.voltage_fault_state.overvoltage_fault);
    static CAN_TypeDef regs;
    static CAN_HandleTypeDef hcan;
    hcan.Instance = &regs;
    app.board.canbus.hcan = &hcan;
    app.board.canbus.started = true;
    app.board.canbus.notification_active = true;
    app.can_authority_refresh_pending = true;
    app.can_busoff_fault = true;
    canbus_update_authority_from_wire_completion(&app, &app.board.canbus);
    CHECK(app.can_authority_refresh_pending && !app.can_authority_ready);
    app.can_busoff_fault = false;
    app.canbus_fault = false;
    canbus_update_authority_from_wire_completion(&app, &app.board.canbus);
    CHECK(!app.can_authority_refresh_pending && !app.can_authority_ready);
    app.state = STATE_CHARGE;
    app.charge_open_wire_passed = true; /* Fixture: successful session entry. */
    app.bms_state = true;
    app.bms_output_inhibit = false;
    app.hard_fault = app.task_heartbeat_fault = app.fuse_fault = app.adbms_diag_fault = false;
    app.imd_valid = app.imd_ok = true; app.imd_fault = false;
    app.voltage_valid = app.temp_valid = app.current_valid = true;
    app.voltage_usable_cell_count = AMS_PACK_SERIES_CELLS;
    app.temp_authority_valid = true;
    app.temp_authority_oldest_tick = 100u;
    app.temp_read_fault = false;
    app.voltage_fault = app.temp_fault = app.current_fault = false;
    app.charge_voltage_stop = app.temp_charge_stop = false;
    app.charger_fault = false;
    app.board.charger.shutdown_pending = app.board.charger.tx_fail = false;
    app.board.charger.communication_fail = false;
    app.board.charger.hardware_fail = app.board.charger.overtemp_fail = false;
    app.board.charger.input_volt_fail = app.board.charger.voltage_sense_fail = false;
    fake_tick = 100u; app.board.charger.last_rx_tick = fake_tick;
    app.voltage_updated_cell_count = AMS_PACK_SERIES_CELLS;
    app.adbms_c_last_valid_tick = fake_tick;
    app.current_sample_tick = fake_tick;
    app.current_sample_sequence = 1u;
    app.current_fault_mode = CURRENT_FAULT_MODE_CHARGE;
    app.temp_authority_valid = true;
    app.temp_authority_oldest_tick = fake_tick;
    ams_can_tx_frame_t frame = {0};
    frame.source_tag = CANBUS_TX_TAG_CHARGER_NORMAL;
    frame.data[0] = 0x09u; frame.data[1] = 0xC0u;
    frame.data[3] = 100u; frame.data[4] = CHARGER_CMD_ENABLE;
    app.board.charger.charge_ready_seen = true;
    canbus_charger_fail_safe_at_load(&frame);
    CHECK(frame.data[4] == CHARGER_CMD_DISABLE && app.bms_state);
    app.charger_output_enabled = true;
    frame.data[0] = 0x09u; frame.data[1] = 0xC0u;
    frame.data[3] = 100u; frame.data[4] = CHARGER_CMD_ENABLE;
    canbus_charger_fail_safe_at_load(&frame);
    /* All gates satisfied: the enable survives the final-load guard. */
    CHECK(frame.data[4] == CHARGER_CMD_ENABLE);
    CHECK(frame.data[0] == 0x09u && frame.data[1] == 0xC0u);
    /* Missing OW evidence or either charger inhibit cannot load ENABLE. */
    for(unsigned n=0;n<3;n++)
    {
        app.charge_open_wire_passed=(n!=0u);
        app.board.charger.remote_communication_fail=(n==1u);
        app.board.charger.voltage_sense_fail=(n==2u);
        frame.data[0]=0x09u; frame.data[1]=0xC0u;
        frame.data[3]=100u; frame.data[4]=CHARGER_CMD_ENABLE;
        canbus_charger_fail_safe_at_load(&frame);
        CHECK(frame.data[4]==CHARGER_CMD_DISABLE && frame.data[0]==0 && frame.data[3]==0);
    }
    app.charge_open_wire_passed=true;
    app.board.charger.remote_communication_fail=false;
    app.board.charger.voltage_sense_fail=false;
    frame.data[0]=0x09u; frame.data[1]=0xC0u;
    frame.data[3]=100u; frame.data[4]=CHARGER_CMD_ENABLE;
    /* Exercise the actual supervisor gate, not just the transmit guard. */
    app.adbms_balance_durable_zero_verified=true;
    app.current_fault_mode=CURRENT_FAULT_MODE_CHARGE;
    app.board.charger.charge_ready_seen=false;
    CHECK(error_task_bms_ready(&app,fake_tick));
    app.charge_open_wire_passed=false;
    CHECK(!error_task_bms_ready(&app,fake_tick));
    app.charge_open_wire_passed=true;
    app.board.charger.remote_communication_fail=true;
    CHECK(!error_task_bms_ready(&app,fake_tick));
    app.board.charger.remote_communication_fail=false;
    /* Battery detection can coexist with AIR permission during startup.
     * The transmit guard already proved that it blocks charger demand. */
    app.board.charger.voltage_sense_fail=true;
    CHECK(error_task_bms_ready(&app,fake_tick));
    app.board.charger.charge_ready_seen=true;
    CHECK(!error_task_bms_ready(&app,fake_tick));
    app.board.charger.voltage_sense_fail=false;
    puts("PASS pre-charge OW, startup and post-ready charger status gates");

    frame.data[0]=0x0Cu; frame.data[1]=0x30u;
    canbus_charger_fail_safe_at_load(&frame);
    CHECK(frame.data[4]==CHARGER_CMD_DISABLE && frame.data[0]==0 && frame.data[1]==0);
    frame.data[0]=0x09u; frame.data[1]=0xC0u; frame.data[3]=101u; frame.data[4]=CHARGER_CMD_ENABLE;
    canbus_charger_fail_safe_at_load(&frame);
    CHECK(frame.data[4]==CHARGER_CMD_DISABLE && frame.data[3]==0);
    frame.data[0]=0x09u; frame.data[1]=0xC0u; frame.data[3]=100u; frame.data[4]=CHARGER_CMD_ENABLE;
    app.voltage_usable_cell_count=59u;
    canbus_charger_fail_safe_at_load(&frame);
    CHECK(frame.data[4]==CHARGER_CMD_DISABLE);
    app.voltage_usable_cell_count=60u;
    frame.data[0]=0x09u; frame.data[1]=0xC0u; frame.data[3]=100u;
    canbus_charger_fail_safe_at_load(&frame);
    CHECK(frame.data[4]==CHARGER_CMD_DISABLE && frame.data[0]==0 && frame.data[3]==0);
    frame.data[0]=0x09u; frame.data[1]=0xC0u; frame.data[3]=100u; frame.data[4]=CHARGER_CMD_ENABLE;
    app.charge_voltage_stop=true;
    canbus_charger_fail_safe_at_load(&frame);
    CHECK(frame.data[4]==CHARGER_CMD_DISABLE);
    app.charge_voltage_stop=false;
    frame.data[0]=0x09u; frame.data[1]=0xC0u; frame.data[3]=100u; frame.data[4]=CHARGER_CMD_ENABLE;
    /* Exercise stalled-acquisition freshness at both real decision paths. */
    app.adbms_balance_durable_zero_verified = true;
    for(uint32_t age=ACCUMULATOR_TEMP_REVISIT_TIMEOUT_MS-1u;
        age<=ACCUMULATOR_TEMP_REVISIT_TIMEOUT_MS+1u;age++)
    {
        fake_tick=100u+age;
        app.adbms_c_last_valid_tick=fake_tick;
        app.current_sample_tick=fake_tick;
        frame.data[0]=0x09u; frame.data[1]=0xC0u; frame.data[3]=100u;
        frame.data[4]=CHARGER_CMD_ENABLE;
        canbus_charger_fail_safe_at_load(&frame);
        CHECK((frame.data[4]==CHARGER_CMD_ENABLE)==
              (age<=ACCUMULATOR_TEMP_REVISIT_TIMEOUT_MS));
        CHECK(error_task_operating_inputs_ready(&app,fake_tick)==
              (age<=ACCUMULATOR_TEMP_REVISIT_TIMEOUT_MS));
    }
    app.temp_authority_valid=false;
    fake_tick=100u;frame.data[4]=CHARGER_CMD_ENABLE;
    canbus_charger_fail_safe_at_load(&frame);
    CHECK(frame.data[4]==CHARGER_CMD_DISABLE);
    app.temp_authority_valid=true;
    app.temp_authority_oldest_tick=UINT32_MAX-5u;
    fake_tick=5u;app.board.charger.last_rx_tick=5u;
    app.adbms_c_last_valid_tick=UINT32_MAX-5u;
    app.current_sample_tick=UINT32_MAX-5u;
    frame.data[4]=CHARGER_CMD_ENABLE;
    canbus_charger_fail_safe_at_load(&frame);
    CHECK(frame.data[4]==CHARGER_CMD_ENABLE);
    app.temp_authority_oldest_tick=100u;
    fake_tick=100u;app.board.charger.last_rx_tick=100u;
    puts("PASS temperature authority boundaries at supervisor and final charger load");
    fake_tick=6000u;
    app.board.charger.last_rx_tick=fake_tick;
    app.temp_authority_oldest_tick=fake_tick;
    for(unsigned kind=0u;kind<2u;kind++)
    {
        uint32_t limit=kind==0u ? ACCUMULATOR_CELL_STALE_TIMEOUT_MS :
                                 AMS_CURRENT_WINDOW_MAX_SAMPLE_AGE_MS;
        for(uint32_t age=limit-1u;age<=limit+1u;age++)
        {
            app.adbms_c_last_valid_tick=fake_tick-(kind==0u?age:0u);
            app.current_sample_tick=fake_tick-(kind==1u?age:0u);
            bool expected=age<=limit;
            CHECK(error_task_bms_ready(&app,fake_tick)==expected);
            CHECK((charger_disable_reasons(&app,false)==0u)==expected);
            frame.data[0]=0x09u;frame.data[1]=0xC0u;
            frame.data[3]=100u;frame.data[4]=CHARGER_CMD_ENABLE;
            canbus_charger_fail_safe_at_load(&frame);
            CHECK((frame.data[4]==CHARGER_CMD_ENABLE)==expected);
            if(!expected) CHECK(frame.data[0]==0u && frame.data[1]==0u && frame.data[3]==0u);
        }
    }
    app.adbms_c_last_valid_tick=fake_tick;
    app.current_sample_tick=fake_tick;
    app.voltage_updated_cell_count=59u;
    CHECK(!error_task_bms_ready(&app,fake_tick));
    CHECK(charger_disable_reasons(&app,false)&CHARGER_DISABLE_REASON_VOLTAGE_INVALID);
    app.voltage_updated_cell_count=60u;
    app.current_sample_sequence=0u;
    CHECK(!error_task_bms_ready(&app,fake_tick));
    CHECK(charger_disable_reasons(&app,false)&CHARGER_DISABLE_REASON_CURRENT_INVALID);
    app.current_sample_sequence=1u;
    CHECK(error_task_bms_ready(&app,fake_tick));
    puts("PASS voltage/current freshness boundaries, missing sample and complete-scan gates");
    /* Runtime inhibit (default at boot) must still force disable. */
    app.bms_output_inhibit = true;
    canbus_charger_fail_safe_at_load(&frame);
    CHECK(frame.data[4] == CHARGER_CMD_DISABLE);
    CHECK(frame.data[0] == 0u && frame.data[1] == 0u);
    CHECK(frame.data[2] == 0u && frame.data[3] == 0u);
    app.bms_output_inhibit = false;
    frame.data[0] = 0x09u; frame.data[1] = 0xC0u; frame.data[3] = 100u;
    frame.data[4] = CHARGER_CMD_ENABLE;
    fake_tick += CHARGER_RX_TIMEOUT_MS + 1u;
    canbus_charger_fail_safe_at_load(&frame);
    CHECK(frame.data[0] == 0u && frame.data[1] == 0u);
    CHECK(frame.data[2] == 0u && frame.data[3] == 0u);
    CHECK(frame.data[4] == CHARGER_CMD_DISABLE);
    /* A complete fresh charge-stop sample latches completion across relaxation. */
    fill_nominal_pack(&app,3.700f);
    app.state=STATE_CHARGE;
    app.acc.smb_ics[0].cell.c_codes[0]=code_for_volts(4.190f);
    accumulator_update_voltage_stats_at(&app.acc,fake_tick);
    voltage_fault_state_t completion={0};
    voltage_fault_update(&completion,&app.acc);
    adbms_task_publish_voltage_state(&app,&completion,&app.acc);
    CHECK(app.charge_complete_latched && app.charge_voltage_stop && !app.bms_state);
    fill_nominal_pack(&app,3.700f);
    accumulator_update_voltage_stats_at(&app.acc,fake_tick);
    voltage_fault_update(&completion,&app.acc);
    adbms_task_publish_voltage_state(&app,&completion,&app.acc);
    CHECK(app.charge_complete_latched && app.charge_voltage_stop);
    CHECK(ams_state_transition_begin(&app,STATE_CHARGE,AMS_STATE_TRANSITION_SERVICE_COMMAND,fake_tick)==AMS_STATE_TRANSITION_NO_CHANGE);
    CHECK(app.charge_complete_latched);
    ams_state_transition_finish(&app);
    CHECK(ams_state_transition_begin(&app,STATE_START,AMS_STATE_TRANSITION_SERVICE_COMMAND,fake_tick)==AMS_STATE_TRANSITION_APPLIED);
    CHECK(!app.charge_complete_latched);
    ams_state_transition_finish(&app);
    puts("PASS charge completion latch, voltage relaxation and explicit session reset");
    /* STOP bypasses the worker queue and stale accepted commands cannot undo it. */
    app.state=STATE_CHARGE; app.bms_state=true; app.bms_output_inhibit=false;
    cli_device_t *console=&app.board.cli;
    const char *queued="state charge\r";
    for(const char *c=queued;*c;c++)cli_rx_byte(console,(uint8_t)*c);
    CHECK(console->rx_count==1u);
    const char *stop="state stop\r";
    for(const char *c=stop;*c;c++)cli_rx_byte(console,(uint8_t)*c);
    CHECK(console->stop_requested && console->rx_count==0u);
    error_task_update(&app,fake_tick);
    CHECK(!console->stop_requested && console->stop_count==1u);
    CHECK(app.bms_output_inhibit && !app.bms_state);
    CHECK(app.board.charger.shutdown_pending);
    char *release[]={"bmsok","release",NULL};
    CHECK(bmsok_control(2,release)==CLI_RESULT_REFUSED);
    CHECK(app.bms_output_inhibit);
    app.state=STATE_START; app.state_transition_in_progress=false;
    console->report_cancel=false;
    uint32_t before_scope=app.acc.smb.spi_debug.tx_count;
    uint32_t before_locks=fake_adbms_lock_entries;
    CHECK(get_spi_debug(5,(char *[]){"spi","scope","b","wake","3"})==0);
    CHECK(app.acc.smb.spi_debug.tx_count==before_scope+3u);
    CHECK(fake_adbms_lock_entries==before_locks+3u);
    CHECK(fake_adbms_lock_depth==0u);
    puts("PASS supervisor STOP bypass, queued command purge and stale release rejection");
    app.state=STATE_CHARGE; app.bms_state=true; app.bms_output_inhibit=false;
    app.board.charger.shutdown_pending=false;
    for(const char *c="bmsok release\r";*c;c++)cli_rx_byte(console,(uint8_t)*c);
    for(const char *c="chargerpower off\r";*c;c++)cli_rx_byte(console,(uint8_t)*c);
    CHECK(console->stop_requested && console->rx_count==0u);
    error_task_update(&app,fake_tick);
    CHECK(app.state==STATE_START && app.bms_output_inhibit && !app.bms_state);
    CHECK(app.board.charger.shutdown_pending);
    error_task_update(&app,fake_tick+50u);
    CHECK(!app.bms_state && app.bms_output_inhibit);
    CHECK(charger_power_control(2,(char *[]) {"chargerpower","off",NULL})==0);
    CHECK(console->stop_requested && !app.bms_state && app.bms_output_inhibit);
    error_task_update(&app,fake_tick+100u);
    puts("PASS chargerpower off is persistent STOP, purges queue and requests shutdown");

    /* Charging protection is independent of DHAB sign. */
    for(int sign=-1; sign<=1; sign+=2)
    {
        current_fault_state_t cf;
        current_fault_init(&cf);
        current_fault_update(&cf, CURRENT_FAULT_MODE_CHARGE, sign*10.0f, true, CURRENT_SENSOR_REASON_OK, 500u);
        CHECK(!cf.warning && !cf.latched);
        current_fault_update(&cf, CURRENT_FAULT_MODE_CHARGE, sign*10.5f, true, CURRENT_SENSOR_REASON_OK, 1u);
        CHECK(cf.warning && cf.reason == CURRENT_FAULT_REASON_CHARGE_WARNING);
        current_fault_update(&cf, CURRENT_FAULT_MODE_CHARGE, sign*12.0f, true, CURRENT_SENSOR_REASON_OK, 499u);
        CHECK(cf.pending && !cf.latched);
        current_fault_update(&cf, CURRENT_FAULT_MODE_CHARGE, sign*12.0f, true, CURRENT_SENSOR_REASON_OK, 1u);
        CHECK(cf.latched && cf.latched_reason == CURRENT_FAULT_REASON_CHARGE_OVERCURRENT);
        current_fault_init(&cf);
        current_fault_update(&cf, CURRENT_FAULT_MODE_CHARGE, sign*15.0f, true, CURRENT_SENSOR_REASON_OK, 99u);
        CHECK(!cf.latched);
        current_fault_update(&cf, CURRENT_FAULT_MODE_CHARGE, sign*15.0f, true, CURRENT_SENSOR_REASON_OK, 1u);
        CHECK(cf.latched && cf.latched_reason == CURRENT_FAULT_REASON_CHARGE_FAST_OVERCURRENT);
        current_fault_init(&cf);
        current_fault_update(&cf, CURRENT_FAULT_MODE_CHARGE, sign*30.0f, true, CURRENT_SENSOR_REASON_OK, 1u);
        CHECK(cf.latched && cf.latched_reason == CURRENT_FAULT_REASON_CHARGE_EXTREME);
    }
    puts("PASS bidirectional charge-mode warning, sustained, fast and extreme limits");

    /* Status-D OV on every populated cell must stop even with normal C readings. */
    for(uint8_t seg=0; seg<NSMBS; seg++)
    {
        init_fake_app(); fill_nominal_pack(&app, 3.700f);
        accumulator_update_voltage_stats_at(&app.acc, fake_tick);
        app.acc.smb.health.status_invalid_ic_mask=0u;
        app.acc.smb.diag[seg].statd_valid=true;
        for(uint8_t cell=0; cell<NCELLS; cell++)
        {
            voltage_fault_state_t vf={0};
            app.acc.smb.diag[seg].cell_ov_mask=(uint16_t)(1u<<cell);
            voltage_fault_update(&vf,&app.acc);
            CHECK(vf.latched && vf.overvoltage_fault && vf.charge_stop);
            CHECK(vf.latched_reason == VOLTAGE_FAULT_REASON_OV_HARD);
            app.acc.smb.diag[seg].cell_ov_mask=0u;
            voltage_fault_update(&vf,&app.acc);
            CHECK(vf.latched);
        }
        voltage_fault_state_t vf={0};
        app.acc.smb.diag[seg].cell_ov_mask=0x8000u;
        voltage_fault_update(&vf,&app.acc);
        CHECK(!vf.latched);
        app.acc.smb.diag[seg].cell_ov_mask=0u;
        app.acc.smb.diag[seg].cell_uv_mask=1u;
        voltage_fault_update(&vf,&app.acc);
        CHECK(vf.hardware_warning && !vf.latched && !vf.charge_stop);
        app.acc.smb.diag[seg].cell_uv_mask=0u;
        app.acc.smb.diag[seg].cell_ov_mask=1u;
        app.acc.smb.health.status_invalid_ic_mask=(uint16_t)(1u<<seg);
        voltage_fault_update(&vf,&app.acc);
        CHECK(!vf.latched);
    }
    puts("PASS Status-D OV latches all 60 channels; UV, C16 and invalid status kept distinct");

    /* Use real CLI diagnostic + transition; low-voltage fake driver proves policy, not hardware OW detection. */
    init_fake_app(); sil_prepare_cli_capture();
    fill_nominal_pack(&app,3.700f);
    accumulator_update_voltage_stats_at(&app.acc,fake_tick);
    app.acc.smb_transport_ready=true;
    app.voltage_valid=true; app.voltage_usable_cell_count=60u;
    app.state=STATE_START; app.bms_state=false; app.bms_output_inhibit=true;
    CHECK(set_state(2,(char *[]) {"state","charge"})==CLI_RESULT_REFUSED);
    CHECK(app.state==STATE_START);
    CHECK(get_spi_debug(2,(char *[]) {"spi","owc"})==0);
    CHECK(app.charge_open_wire_passed);
    CHECK(!ams_charge_open_wire_entry_ready(&app,fake_tick));
    app.adbms_scan_count++;
    fake_tick+=100u; app.adbms_c_last_valid_tick=fake_tick;
    CHECK(ams_charge_open_wire_entry_ready(&app,fake_tick));
    CHECK(!ams_charge_open_wire_entry_ready(&app,app.charge_open_wire_tick+60001u));
    CHECK(bmsok_control(2,(char *[]) {"bmsok","release"})==0);
    CHECK(!app.bms_output_inhibit);
    CHECK(set_state(2,(char *[]) {"state","charge"})==0);
    CHECK(app.state==STATE_CHARGE && app.charge_open_wire_passed);
    CHECK(app.board.charger.last_rx_tick==0u && app.board.charger.communication_fail);
    canbus_rx_frame_t status_frame = {
        .id = CHARGER_RX_ID, .ide = CAN_ID_EXT, .rtr = CAN_RTR_DATA, .dlc = 8u
    };
    status_frame.tick = app.state_transition_last_tick - 1u;
    canbus_process_rx_frame(&app.board.canbus, &app, &status_frame);
    CHECK(!charger_rx_fresh(&app.board.charger, fake_tick));
    status_frame.tick = app.state_transition_last_tick;
    canbus_process_rx_frame(&app.board.canbus, &app, &status_frame);
    CHECK(!charger_rx_fresh(&app.board.charger, fake_tick));
    status_frame.tick = ++fake_tick;
    canbus_process_rx_frame(&app.board.canbus, &app, &status_frame);
    CHECK(charger_rx_fresh(&app.board.charger, fake_tick));
    CHECK(set_state(2,(char *[]) {"state","charge"})==0);
    CHECK(charger_rx_fresh(&app.board.charger, fake_tick));
    CHECK(set_state(2,(char *[]) {"state","stop"})==0);
    CHECK(!app.charge_open_wire_passed);
    CHECK(set_state(2,(char *[]) {"state","charge"})==CLI_RESULT_REFUSED);
    app.bms_output_inhibit=true;
    fake_adbms_diag_status=CELL_ERROR;
    CHECK(get_spi_debug(2,(char *[]) {"spi","owc"})!=0);
    CHECK(!app.charge_open_wire_passed && app.adbms_open_wire_fault);
    fake_adbms_diag_status=CELL_OK;
    puts("PASS manual OW evidence, fresh scan, expiry, single session and failed diagnostic rejection");

    /* Bit 3 stays fail-safe; bit 4 is a separate remote timeout. */
    init_fake_app(); sil_prepare_cli_capture();
    fake_tick=100u;
    canbus_rx_frame_t rx={0};
    rx.id=CHARGER_RX_ID; rx.ide=CAN_ID_EXT; rx.rtr=CAN_RTR_DATA; rx.dlc=8u; rx.tick=fake_tick;
    rx.data[0]=0x08u; rx.data[1]=0xACu; rx.data[3]=100u; rx.data[4]=0x10u;
    canbus_process_rx_frame(&app.board.canbus,&app,&rx);
    CHECK(app.board.charger.remote_communication_fail && !app.board.charger.communication_fail);
    CHECK(charger_status_inhibit(&app.board.charger));
    rx.data[4]=0x08u; canbus_process_rx_frame(&app.board.canbus,&app,&rx);
    CHECK(!app.board.charger.remote_communication_fail && app.board.charger.voltage_sense_fail);
    CHECK(charger_status_inhibit(&app.board.charger));
    rx.data[4]=0u; canbus_process_rx_frame(&app.board.canbus,&app,&rx);
    CHECK(!charger_status_inhibit(&app.board.charger));
    CHECK(charger_rx_fresh(&app.board.charger,fake_tick));
    CHECK(!charger_rx_fresh(&app.board.charger,fake_tick+CHARGER_RX_TIMEOUT_MS+1u));
    CHECK(fabsf(app.board.charger.read_voltage-222.0f)<0.01f);
    CHECK(fabsf(app.board.charger.read_current-10.0f)<0.01f);
    puts("PASS charger status bit 3/4 decoding and independent RX freshness");

}

#endif

#if AMS_ECU_CAN_BENCH && (defined(AMS_HOST_VEHICLE_VARIANT_TEST) || defined(AMS_HOST_WHEELS_UP_SIL))
static void test_60s_hall_polarity(void)
{
    init_fake_app();
    sil_attach_current_adcs(&app);
    current_sensor_t *sensor = &app.board.current_sensor;
    const float native_samples[] = {7.0f, -7.0f, 80.0f, -80.0f};
    for(unsigned i = 0u; i < sizeof(native_samples) / sizeof(native_samples[0]); ++i)
    {
        const float native = native_samples[i];
        sil_run_current_sample(&app, native);
        CHECK(sensor->current_valid);
        CHECK(fabsf(sensor->current + native) < 1.0f);
        if(fabsf(native) < 50.0f)
        {
            CHECK(sensor->selected_range == CURRENT_SENSOR_RANGE_50A);
            CHECK(fabsf(sensor->current_50a + native) < 0.3f);
            CHECK(fabsf(sensor->current_800a + native) < 1.0f);
        }
        else
        {
            CHECK(sensor->selected_range == CURRENT_SENSOR_RANGE_800A);
        }
    }
}
#endif

#if defined(AMS_HOST_VEHICLE_VARIANT_TEST)
static void test_vehicle_variant(void)
{
    CHECK(AMS_CHARGER_ONLY_BUILD==0 && AMS_VEHICLE_ONLY_BUILD==1);
    CHECK(DER26_CAN_BITRATE_KBPS==1000u && DER26_CAN_PRESCALER==3u);
    CHECK(AMS_ENABLE_MISSION_CAN==1 && AMS_ENABLE_TUNING_CAN==0);
    const unsigned expected_smbs = AMS_ECU_CAN_BENCH ? 4u : 5u;
    CHECK(NSMBS==expected_smbs && ACCUMULATOR_PHYSICAL_CHAIN_COUNT==expected_smbs);
    CHECK(AMS_ENABLE_APM_2950==0 && AMS_ENABLE_FAN_TASK==0);
    CHECK(ACCUMULATOR_SMB_STRING==STRING_B);
    CHECK(AMS_PROFILE_BMS_RUNTIME_AUTHORITY_ALLOWED==0);
    CHECK(AMS_PROFILE_BALANCE_RUNTIME_AUTHORITY_ALLOWED==0);
#if AMS_ECU_CAN_BENCH
    test_60s_hall_polarity();
    puts("PASS 60S bench Hall polarity in both directions on both ranges");
#endif
    CHECK(!ams_state_allows_bms_ok(STATE_CHARGE));
    CHECK(ams_state_allows_bms_ok(STATE_DISCARGE));
    CHECK(!ams_state_transition_allowed(STATE_START,STATE_CHARGE,AMS_STATE_TRANSITION_SERVICE_COMMAND));
    CHECK(ams_state_transition_allowed(STATE_START,STATE_DISCARGE,AMS_STATE_TRANSITION_STARTUP_READY));
    init_fake_app();sil_prepare_cli_capture();
    CHECK(set_state(2,(char *[]){"state","charge"})==1);
    CHECK(app.state==STATE_START);
    CHECK(set_state(2,(char *[]){"state","discharge"})==0);
    CHECK(app.state==STATE_DISCARGE);
    cli_device_t *c=&app.board.cli;
    for(const char *s="state stop\r";*s;s++)cli_rx_byte(c,(uint8_t)*s);
    error_task_update(&app,fake_tick);
    CHECK(app.state==STATE_START && app.bms_output_inhibit && !app.bms_state);
    CHECK(!c->stop_requested && c->stop_count==1u);
    CAN_RxHeaderTypeDef rx={0};rx.IDE=CAN_ID_STD;rx.StdId=AMS_ECU_DIAG_FEEDBACK_CAN_ID;
    rx.RTR=CAN_RTR_DATA;rx.DLC=AMS_ECU_DIAG_FEEDBACK_DLC;
    CHECK(canbus_rx_header_allowed(&rx));
    /* Run the real CAN task once: charger build used to compile this bundle out. */
    static CAN_HandleTypeDef hcan;
    init_fake_app();sil_prepare_cli_capture();
    fill_nominal_pack(&app,3.700f);
    app.board.canbus.hcan=&hcan;
    app.board.stm32f767z.hcan1=&hcan;   /* the CAN task starts the controller from here */
    app.state = AMS_ECU_CAN_BENCH ? STATE_START : STATE_DISCARGE;
    CHECK(cli_handle_cmd(2, (char *[]){"bmsok", "release"}) == CLI_RESULT_REFUSED);
    CHECK(app.bms_output_inhibit && !app.bms_state && bms_pin_state == GPIO_PIN_RESET);
    tx_count=0u;
    tx_free_level=3u;fake_can_add_tx_status=HAL_OK;
    run_one_canbus_task_iteration(&app);
    CHECK(app.can_tx_compact_bundle_count==1u);
    CHECK(app.can_tx_compact_bundle_fail_count==0u);
    CHECK(fake_can_add_tx_call_count>0u);
    CHECK(tx_count > 0u && tx_log[0].stdid == AMS_ECU_CAN_ID_STATUS);
    CHECK(tx_log[0].ide == CAN_ID_STD && tx_log[0].dlc == 8u);
    CHECK((tx_log[0].data[3] & 0x03u) == 0x02u);
    puts("PASS actual CAN task stages vehicle protected telemetry and loads hardware mailbox fixture");

    const canbus_rx_frame_t feedback = {
        .id = AMS_ECU_DIAG_FEEDBACK_CAN_ID, .ide = CAN_ID_STD,
        .rtr = CAN_RTR_DATA, .dlc = AMS_ECU_DIAG_FEEDBACK_DLC, .tick = 100u,
        .data = {AMS_ECU_DIAG_FEEDBACK_VERSION, 42u, 7u, 1u}
    };
    canbus_process_rx_frame(&app.board.canbus, &app, &feedback);
    CHECK(app.board.canbus.rx_feedback_count == 1u);
    CHECK(app.board.canbus.ecu_feedback_protected_sequence == 42u);
    CHECK(!app.bms_state && bms_pin_state == GPIO_PIN_RESET);
    ams_can_tx_frame_t f={0};f.source_tag=CANBUS_TX_TAG_CHARGER_NORMAL;
    f.data[0]=12;f.data[1]=48;f.data[3]=100;f.data[4]=CHARGER_CMD_ENABLE;
    app.state=STATE_CHARGE;app.bms_state=true;app.bms_output_inhibit=false;
    canbus_charger_fail_safe_at_load(&f);
    CHECK(f.data[4]==CHARGER_CMD_DISABLE);
    CHECK(f.data[0]==0 && f.data[1]==0 && f.data[2]==0 && f.data[3]==0);
    CHECK(charger_disable_reasons(&app,false)!=CHARGER_DISABLE_REASON_NONE);
    printf("PASS 1-Mbit/s vehicle CAN, %u SMBs, locked outputs, STOP, ECU RX and charger disable\n",
           expected_smbs);
}
#endif
