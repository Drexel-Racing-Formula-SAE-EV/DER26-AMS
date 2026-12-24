/*
 * Author: Mahad Faisal* (2026)
 * AMS host tests: test-day, production and contactor feedback locks.
 * Included by ams_host_test_runner.c, not compiled on its own.
 */

#if defined(AMS_HOST_TESTDAY_LOCK_TEST) && AMS_HOST_TESTDAY_LOCK_TEST
static void test_testday_source_owned_inhibits(void)
{
    CHECK((AMS_BUILD_PROFILE == AMS_PROFILE_TESTDAY) ||
          (AMS_BUILD_PROFILE == AMS_PROFILE_BENCH_VALIDATION));
    CHECK(AMS_ENABLE_SERVICE_CLI == 1);
    CHECK(AMS_PROFILE_BMS_OUTPUT_INHIBIT_DEFAULT == 1);
    CHECK(AMS_PROFILE_BALANCE_INHIBIT_DEFAULT == 1);
    if(AMS_BUILD_PROFILE == AMS_PROFILE_TESTDAY)
    {
        CHECK(AMS_TESTDAY_BMS_RELEASE_ALLOWED == 0);
        CHECK(AMS_TESTDAY_BALANCE_RELEASE_ALLOWED == 0);
    }
    else
    {
        CHECK(AMS_BENCH_VALIDATION_BMS_RELEASE_ALLOWED == 0);
        CHECK(AMS_BENCH_VALIDATION_BALANCE_RELEASE_ALLOWED == 0);
    }
    CHECK(AMS_PROFILE_BMS_RUNTIME_AUTHORITY_ALLOWED == 0);
    CHECK(AMS_PROFILE_BALANCE_RUNTIME_AUTHORITY_ALLOWED == 0);
    CHECK(NSMBS == AMS_PACK_SEGMENTS);
    CHECK(ACCUMULATOR_PHYSICAL_CHAIN_COUNT == AMS_PACK_SEGMENTS);
    CHECK(AMS_ENABLE_APM_2950 == 0);

    init_fake_app();

    /* Even corrupted runtime state is driven back to the compile-time
     * immutable observation-profile source lock.  The release alias must also force BMS_OK physically low. */
    app.bms_output_inhibit = false;
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    char *bms_release[] = {"bmsok", "release", NULL};
    sil_prepare_cli_capture();
    CHECK(bmsok_control(2, bms_release) == CLI_RESULT_REFUSED);
    CHECK(app.bms_output_inhibit == true);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);
    CHECK(strstr(cli_capture, "REFUSED: build-profile source lock is immutable") != NULL);

    app.bms_output_inhibit = false;
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    char *bms_enable[] = {"bmsok", "enable", NULL};
    sil_prepare_cli_capture();
    CHECK(bmsok_control(2, bms_enable) == CLI_RESULT_REFUSED);
    CHECK(app.bms_output_inhibit == true);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);

    /* Balancing release/enable must restore inhibit and issue a durable clear,
     * not merely refuse the CLI text while leaving a stale PWM/DCC image. */
    app.balance_inhibit = false;
    app.acc.last_balance_mute_ok = false;
    app.acc.last_balance_durable_zero_verified = false;
    char *balance_release[] = {"balance", "release", NULL};
    sil_prepare_cli_capture();
    CHECK(balance_control(2, balance_release) == CLI_RESULT_REFUSED);
    CHECK(app.balance_inhibit == true);
    CHECK(strstr(cli_capture, "REFUSED: build-profile source lock is immutable") != NULL);

    app.balance_inhibit = false;
    char *balance_enable[] = {"balance", "enable", NULL};
    sil_prepare_cli_capture();
    CHECK(balance_control(2, balance_enable) == CLI_RESULT_REFUSED);
    CHECK(app.balance_inhibit == true);
}
#endif

#if AMS_HOST_PRODUCTION_GATE_TEST
static void test_production_safety_gates(void)
{
    static CAN_HandleTypeDef hcan;

    CHECK(AMS_ENABLE_HIL_CAN == 0);
    CHECK(AMS_ENABLE_SERVICE_CLI == 0);
    CHECK(AMS_ENABLE_AIR_AUX_FEEDBACK == 0);
    CHECK(AMS_AIR_AUX_BOARD_ADAPTER_READY == 0);
    CHECK(AMS_AIR_MONITOR_PERIOD_MS == 0u);
    CHECK(AMS_AIR_MONITOR_PUBLICATION_TIMEOUT_MS == 0u);

    /* Production CAN builds must record the frame for diagnostics without
     * allowing HIL IDs to overwrite authoritative accumulator measurements. */
    init_fake_app();
    app.acc.smb.num_ics = NSMBS;
    app.acc.smb.ics = app.acc.smb_ics;
    app.acc.smb_ics[0].cell.c_codes[0] = 12345;
    app.acc.smb_ics[0].temp.raw[0] = 2345;
    app.hil.meas.fresh = 0u;
    app.hil.truth.fresh = 0u;
    app.hil.summary.fresh = 0u;

    host_send_hil_cell_triplet(0u, 0u, 4100u, 4090u, 4080u);
    host_send_hil_temp_triplet(0u, 0u, 550, 560, 570);
    CHECK(app.acc.smb_ics[0].cell.c_codes[0] == 12345);
    CHECK(app.acc.smb_ics[0].temp.raw[0] == 2345);

    memset(&fake_rx_hdr, 0, sizeof(fake_rx_hdr));
    memset(fake_rx_data, 0, sizeof(fake_rx_data));
    fake_rx_hdr.IDE = CAN_ID_STD;
    fake_rx_hdr.StdId = AMS_HIL_CAN_ID_MEAS;
    fake_rx_hdr.DLC = 7u;
    fake_rx_data[0] = 0x0Bu;
    fake_rx_data[1] = 0xB8u;
    app.board.canbus.hcan = &hcan;
    (void)host_receive_can_frame(&hcan);
    CHECK(app.hil.meas.fresh == 0u);

    /* Service actions remain visible for diagnosis but are immutable in the
     * production profile.  Safe inhibit/status commands remain available. */
    sil_prepare_cli_capture();
    app.bms_output_inhibit = true;
    char *bms_release[] = {"bmsok", "release", NULL};
    CHECK(bmsok_control(2, bms_release) == CLI_RESULT_REFUSED);
    CHECK(app.bms_output_inhibit == true);
    CHECK(strstr(cli_capture, "refused") != NULL);

    sil_prepare_cli_capture();
    app.balance_inhibit = true;
    char *balance_release[] = {"balance", "release", NULL};
    CHECK(balance_control(2, balance_release) == CLI_RESULT_REFUSED);
    CHECK(app.balance_inhibit == true);
    CHECK(strstr(cli_capture, "refused") != NULL);

    sil_prepare_cli_capture();
    app.state = STATE_START;
    app.board.charger.last_rx_tick = 777u;
    app.board.charger.communication_fail = false;
    char *state_charge[] = {"state", "charge", NULL};
    CHECK(set_state(2, state_charge) == 0);
    CHECK(app.state == STATE_START);
    CHECK(app.board.charger.last_rx_tick == 777u);
    CHECK(app.board.charger.communication_fail == false);
    CHECK(strstr(cli_capture, "refused") != NULL);

    ams_fault_log_clear();
    ams_fault_log_event(AMS_FAULT_LOG_BMS_OK_DROPPED, 0u, 1u, 2u);
    uint32_t log_count_before = ams_fault_log_get()->count;
    sil_prepare_cli_capture();
    char *fault_clear[] = {"fault", "log", "clear", NULL};
    CHECK(get_faults(3, fault_clear) == 0);
    CHECK(ams_fault_log_get()->count == log_count_before);
    CHECK(strstr(cli_capture, "refused") != NULL);

    sil_prepare_cli_capture();
    uint32_t spi_tx_before = app.acc.smb.spi_debug.tx_count;
    char *spi_scope[] = {"spi", "scope", "b", "read", "1", NULL};
    CHECK(get_spi_debug(5, spi_scope) == 0);
    CHECK(app.acc.smb.spi_debug.tx_count == spi_tx_before);
    CHECK(strstr(cli_capture, "refused") != NULL);

    sil_prepare_cli_capture();
    char *apm_probe[] = {"apm", "probe", NULL};
    CHECK(get_apm_debug(2, apm_probe) == 0);
    CHECK(strstr(cli_capture, "refused") != NULL);

    /* The IMD driver and application state are fail-closed until a validated
     * PWM/status result is produced. */
    imd_t imd;
    memset(&imd, 0xA5, sizeof(imd));
    imd_init(&imd, 1000000u, NULL, NULL, TIM_CHANNEL_1, TIM_CHANNEL_2, NULL, 0u);
    CHECK(imd.ret != 0);
    CHECK(imd.OK_HS == false);
    CHECK(imd.status == IMD_UNKNOWN);

    init_fake_app();
    sil_make_measurement_gates_ready(&app);
    sil_mark_all_heartbeats_alive(&app);
    app.imd_valid = false;
    app.imd_ok = false;
    app.imd_fault = true;
    app.imd_status = IMD_UNKNOWN;
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    error_task_update(&app, fake_tick);
    CHECK(app.hard_fault == true);
    CHECK(app.bms_supervisor_ready == false);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);
}
#endif

#if AMS_HOST_AIR_FEEDBACK_GATE_TEST
static void test_air_feedback_future_gate_is_fail_closed(void)
{
    init_fake_app();
    sil_make_measurement_gates_ready(&app);
    sil_mark_all_heartbeats_alive(&app);
    ams_air_monitor_init(&app.air_monitor, true);
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;

    /* Enabling the future gate without a published feedback snapshot cannot
     * accidentally inherit the old AIR_CONTROL_MCU signal as "healthy". */
    error_task_update(&app, fake_tick);
    CHECK(app.air_state == true);
    CHECK(app.air_monitor.feedback_valid == false);
    CHECK(app.air_monitor.reason == AMS_AIR_FAULT_WAITING_FOR_INPUTS);
    CHECK(app.hard_fault == true);
    CHECK(app.bms_supervisor_ready == false);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);

    /* Synthetic future steady-state snapshot: AIR- and AIR+ closed, precharge
     * open. This only proves the software gate contract; no pin/timing values
     * are claimed by this host test. */
    app.air_monitor.configuration_valid = true;
    app.air_monitor.command_valid = true;
    app.air_monitor.feedback_valid = true;
    app.air_monitor.steady_state_valid = true;
    app.air_monitor.boot_open_verified = true;
    app.air_monitor.transition_authorized = true;
    app.air_monitor.permit = true;
    app.air_monitor.fault = false;
    app.air_monitor.fault_latched = false;
    app.air_monitor.phase = AMS_AIR_PHASE_RUN;
    app.air_monitor.pos_aux = AMS_AIR_CONTACT_CLOSED;
    app.air_monitor.neg_aux = AMS_AIR_CONTACT_CLOSED;
    app.air_monitor.precharge_aux = AMS_AIR_CONTACT_OPEN;
    app.air_monitor.reason = AMS_AIR_FAULT_NONE;
    app.air_monitor.last_update_tick = fake_tick;
    error_task_update(&app, fake_tick);
    CHECK(app.state == STATE_DISCARGE);
    CHECK(app.bms_supervisor_ready == false);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);

    /* START -> DISCARGE deliberately cannot assert BMS_OK using a current
     * result evaluated against the old startup/precharge thresholds.  Model
     * the next current-task publication before asking the supervisor again. */
    app.current_fault_mode = CURRENT_FAULT_MODE_DRIVE;
    error_task_update(&app, fake_tick);
    CHECK(app.hard_fault == false);
    CHECK(app.bms_supervisor_ready == true);
    CHECK(app.bms_state == true);
    CHECK(bms_pin_state == GPIO_PIN_SET);

    /* Even an internally inconsistent/corrupted snapshot cannot turn the
     * terminal SHUTDOWN phase or a nonzero mask into a healthy supervisor
     * decision. */
    app.air_monitor.phase = AMS_AIR_PHASE_SHUTDOWN;
    error_task_update(&app, fake_tick);
    CHECK(app.hard_fault == false);
    CHECK(app.bms_supervisor_ready == false);
    CHECK(app.bms_state == false);
    app.air_monitor.phase = AMS_AIR_PHASE_RUN;
    app.air_monitor.active_fault_mask = AMS_AIR_FAULT_BIT_COMMAND;
    error_task_update(&app, fake_tick);
    CHECK(app.hard_fault == true);
    CHECK(app.bms_supervisor_ready == false);
    CHECK(app.bms_state == false);
    app.air_monitor.active_fault_mask = 0u;
    error_task_update(&app, fake_tick);
    CHECK(app.hard_fault == false);
    CHECK(app.bms_supervisor_ready == true);
    CHECK(app.bms_state == true);

    /* The supervisor independently ages the publication itself. A frozen AIR
     * task cannot leave its last healthy snapshot authoritative forever. */
    fake_tick += AMS_AIR_MONITOR_PUBLICATION_TIMEOUT_MS + 1u;
    error_task_update(&app, fake_tick);
    CHECK(app.hard_fault == true);
    CHECK(app.bms_supervisor_ready == false);
    CHECK(app.bms_state == false);
    app.air_monitor.last_update_tick = fake_tick;
    error_task_update(&app, fake_tick);
    CHECK(app.hard_fault == false);
    CHECK(app.bms_supervisor_ready == true);
    CHECK(app.bms_state == true);

    /* A validated closing transition may retain permission while the contact
     * moves inside its deadline; it is not yet a fault. */
    app.air_monitor.steady_state_valid = false;
    app.air_monitor.transition_pending = true;
    app.air_monitor.reason = AMS_AIR_FAULT_TRANSITION_PENDING;
    error_task_update(&app, fake_tick);
    CHECK(app.hard_fault == false);
    CHECK(app.bms_supervisor_ready == true);
    CHECK(app.bms_state == true);

    /* Opening transitions deliberately do not retain that permission. */
    app.air_monitor.permit = false;
    error_task_update(&app, fake_tick);
    CHECK(app.hard_fault == false);
    CHECK(app.bms_supervisor_ready == false);
    CHECK(app.bms_state == false);

    app.air_monitor.fault = true;
    app.air_monitor.fault_latched = true;
    app.air_monitor.reason = AMS_AIR_FAULT_POS_WELDED;
    error_task_update(&app, fake_tick);
    CHECK(app.hard_fault == true);
    CHECK(app.bms_supervisor_ready == false);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);
}
#endif
