/*
 * Author: Mahad Faisal* (2026)
 * AMS host tests: thermal observer adapter and charger set-up diagnostics.
 * Included by ams_host_test_runner.c, not compiled on its own.
 */

/* Production adapter integration: immutable thermistor provenance and
 * no writes into the existing estimator/power/driver contracts. */
static void test_thermal_shadow_adapter(void)
{
    static app_data_t a;
    static ams_measurement_snapshot_t m;
    static ams_estimator_t before;
    static ams_power_state_t power_before;
    memset(&a,0,sizeof(a)); memset(&m,0,sizeof(m));
    ams_thermal_default_config(&a.thermal_config);
    a.estimator.instance_count=AMS_THERMAL_SEGMENTS;
    for(unsigned seg=0;seg<AMS_THERMAL_SEGMENTS;seg++) {
        ams_thermal_init(&a.thermal_shadow[seg]);
        ams_ekf_instance_t *e=&a.estimator.inst[seg];
        e->cfg.first_series_group=seg*NCELLS;
        e->cfg.series_group_count=NCELLS; e->cfg.parallel_cell_count=6;
        e->valid=1; e->soc=0.5f; e->t_core_C=25; e->r0_ohm=0.015f;
        e->last_voltage_tick=100;
        if(seg<NSMBS) {
            m.temp_usable_mask[seg]=0xffffffu;
            for(unsigned sensor=0;sensor<NTEMPS;sensor++) m.temp_deci_c[seg][sensor]=250;
        }
    }
    m.current.valid=true; m.current.sample_count=5;
    m.current.rms_A=6; m.current.latest_sample_tick=100;
    m.current.end_tick=100; m.current.start_tick=0;
    m.publication_tick=100; m.voltage_complete_tick=100;
    m.validity_flags=AMS_MEAS_VALID_CURRENT|AMS_MEAS_BALANCE_RECOVERED;
    before=a.estimator; power_before=a.power_state;
    estimator_update_thermal_shadow(&a,&m,100);
    for(unsigned seg=0;seg<NSMBS && seg<5;seg++) {
        CHECK(a.thermal_shadow[seg].available);
        CHECK(fabsf(a.thermal_shadow[seg].heat_w-0.015f)<0.00001f);
        CHECK(a.thermal_shadow[seg].flags&AMS_THERMAL_CURRENT_UNCALIBRATED);
    }
    CHECK(memcmp(&before,&a.estimator,sizeof(before))==0);
    CHECK(memcmp(&power_before,&a.power_state,sizeof(power_before))==0);
    m.publication_tick=200; m.voltage_complete_tick=200;
    m.current.start_tick=100; m.current.end_tick=200; m.current.latest_sample_tick=200;
    for(unsigned seg=0;seg<NSMBS;seg++)
        for(unsigned sensor=0;sensor<NTEMPS;sensor++) m.temp_age_ms[seg][sensor]=100;
    estimator_update_thermal_shadow(&a,&m,200);
    CHECK(a.thermal_shadow[0].predictions==1 && a.thermal_shadow[0].corrections==0);
    estimator_update_thermal_shadow(&a,&m,210);
    CHECK(a.thermal_shadow[0].available && a.thermal_shadow[0].predictions==1);
    m.publication_tick=300; m.voltage_complete_tick=300;
    m.current.start_tick=200; m.current.end_tick=300; m.current.latest_sample_tick=300;
    for(unsigned seg=0;seg<NSMBS;seg++)
        for(unsigned sensor=0;sensor<NTEMPS;sensor++) m.temp_age_ms[seg][sensor]=200;
    m.temp_age_ms[0][0]=0;
    estimator_update_thermal_shadow(&a,&m,300);
    CHECK(a.thermal_shadow[0].corrections==1);
    CHECK(a.thermal_shadow[0].surface_tick[0]==300);
    CHECK(a.thermal_shadow[0].surface_tick[1]==100);
    /* Missing an entire current interval must not integrate the latest RMS
     * value backward over that unobserved gap. */
    m.publication_tick=500; m.voltage_complete_tick=500;
    m.current.start_tick=400; m.current.end_tick=500; m.current.latest_sample_tick=500;
    estimator_update_thermal_shadow(&a,&m,500);
    CHECK(!a.thermal_shadow[0].available);
    estimator_update_thermal_shadow(&a,NULL,600);
    CHECK(!a.thermal_shadow[0].available);
    CHECK(memcmp(&before,&a.estimator,sizeof(before))==0);
    CHECK(memcmp(&power_before,&a.power_state,sizeof(power_before))==0);
    puts("PASS thermal adapter: five segments, RMS/per-cell scaling, no repeat fusion, gap rejection, no estimator/power mutation");
}

#if defined(AMS_HOST_SSA_DIAGNOSTICS_TEST)
static void ssa_publish_nominal_smbs(void)
{
    for(unsigned smb = 0u; smb < NSMBS; ++smb)
        for(unsigned cell = 0u; cell < NCELLS; ++cell)
            app.acc.smb_ics[smb].cell.c_codes[cell] = code_for_volts(3.700f);
    host_mark_updated_cells(&app);
    accumulator_update_voltage_stats_at(&app.acc, fake_tick);
    voltage_fault_update(&app.voltage_fault_state, &app.acc);
    for(unsigned smb = 0u; smb < NSMBS; ++smb)
    {
        app.acc.smb.temp_capture_tick_valid_mask[smb] = (UINT32_C(1) << NTEMPS) - 1u;
        for(unsigned sensor = 0u; sensor < NTEMPS; ++sensor)
        {
            app.acc.smb.temp_capture_tick_ms[smb][sensor] = fake_tick;
            ++app.acc.smb.temp_sample_generation[smb][sensor];
        }
    }
    sil_set_all_temps(&app, 25.0f, (1UL << NTEMPS) - 1UL);
    adbms_task_publish_voltage_state(&app, &app.voltage_fault_state, &app.acc);
    adbms_task_publish_temperature_state(&app, &app.temp_fault_state, &app.acc);
    app.adbms_c_last_valid_tick = fake_tick;
    CHECK(app.voltage_valid && app.voltage_updated_cell_count == 60u &&
          app.voltage_usable_cell_count == 60u);
    if(!app.temp_authority_valid || app.acc.usable_temp_count != 96u)
        fprintf(stderr, "SSA temp valid:%d usable:%u updated:%u full:%d read_fault:%d oldest:%lu\n",
                app.temp_valid, (unsigned)app.acc.usable_temp_count,
                (unsigned)app.acc.updated_temp_count, app.acc.temp_full_usable,
                app.temp_read_fault, (unsigned long)app.acc.temp_oldest_required_age_ms);
    CHECK(app.temp_authority_valid && app.acc.usable_temp_count == 96u);
}

static void test_ssa_unplugged_charger_setup(void)
{
    static CAN_HandleTypeDef hcan;
    init_fake_app();
    sil_prepare_cli_capture();
    charger_init(&app.board.charger, &app.board.canbus);
    app.board.canbus.hcan = &hcan;
    app.current = 0.0f;
    app.bms_output_inhibit = true;
    fake_tick = 100u;
    tx_count = 0u;
    tx_free_level = 3u;
    ssa_publish_nominal_smbs();

    CHECK(app.state == STATE_START);
    CHECK(app.imd_valid && app.imd_ok && !app.imd_fault); /* Host IMD fixture. */
    CHECK(!app.charge_open_wire_passed); /* This fixture runs no open-wire command. */
    CHECK(cli_handle_cmd(2, (char *[]){"state", "charge"}) == HAL_OK);
    CHECK(app.state == STATE_CHARGE && app.bms_output_inhibit);
    CHECK(cli_handle_cmd(2, (char *[]){"bmsok", "release"}) == HAL_OK);
    CHECK(!app.bms_output_inhibit && bms_pin_state == GPIO_PIN_RESET);

    sil_mark_all_heartbeats_alive(&app);
    error_task_update(&app, fake_tick);
    CHECK(!app.bms_state && bms_pin_state == GPIO_PIN_RESET);
    CHECK((app.bms_supervisor_blockers & AMS_BMS_BLOCK_CURRENT_FRESH) != 0u);
    puts("PASS SSA setup: CHARGE and release with no charger CAN; PE0 stays low until the Hall sample is valid");

    sil_attach_current_adcs(&app);
    const uint32_t charge_entry_tick = app.state_transition_last_tick;
    for(unsigned i = 0u; i <= CHARGER_RX_TIMEOUT_MS / 100u + 5u; ++i)
    {
        fake_tick += 100u;
        ssa_publish_nominal_smbs();
        sil_run_current_sample(&app, 0.0f);
        CHECK(app.current_valid && fabsf(app.current) < 0.2f);
        CHECK(app.current_fault_mode == CURRENT_FAULT_MODE_CHARGE);
        sil_mark_all_heartbeats_alive(&app);
        error_task_update(&app, fake_tick);
        CHECK(app.bms_supervisor_ready && app.bms_state && bms_pin_state == GPIO_PIN_SET);
        CHECK(app.bms_supervisor_blockers == 0u);
        if(i % 10u == 0u)
        {
            uint16_t charger_div = CAN_CHARGER_DIV - 1u;
            CHECK(canbus_run_periodic_charger_command(&app, &app.board.canbus,
                  &app.board.charger, &charger_div, false,
                  CHARGE_MAX_VOLTAGE_DECIV, CHARGE_MAX_CURRENT_DECIA) == HAL_OK);
            CHECK(app.bms_state && app.board.charger.target_current == 0.0f);
        }
    }
    CHECK(fake_tick - charge_entry_tick > CHARGER_RX_TIMEOUT_MS);
    CHECK(app.board.charger.rx_count == 0u && app.board.charger.last_rx_tick == 0u);
    CHECK(!app.charge_open_wire_passed && tx_count == 0u);
    CHECK(cli_handle_cmd(3, (char *[]){"charge", "output", "enable"}) == CLI_RESULT_REFUSED);
    CHECK(!app.charger_output_enabled && app.bms_state);
    app.board.charger.last_rx_tick = fake_tick;
    app.board.charger.charge_ready_seen = true;
    app.board.charger.communication_fail = false;
    CHECK(cli_handle_cmd(3, (char *[]){"charge", "output", "enable"}) == HAL_OK);
    CHECK(app.charger_output_enabled);
    CHECK(cli_handle_cmd(3, (char *[]){"charge", "output", "disable"}) == HAL_OK);
    CHECK(!app.charger_output_enabled && app.bms_state && bms_pin_state == GPIO_PIN_SET);
    printf("PASS SSA setup: PE0 high with 60/60 cells, 96/96 temperatures, near-zero Hall current, "
           "IMD OK and zero charger frames after %lu ms, with zero charger TX\n",
           (unsigned long)(fake_tick - charge_entry_tick));

    CHECK(cli_handle_cmd(2, (char *[]){"bmsok", "inhibit"}) == HAL_OK);
    CHECK(!app.bms_state && bms_pin_state == GPIO_PIN_RESET);
    CHECK(cli_handle_cmd(2, (char *[]){"bmsok", "release"}) == HAL_OK);
    sil_mark_all_heartbeats_alive(&app);
    error_task_update(&app, fake_tick);
    CHECK(app.bms_state && bms_pin_state == GPIO_PIN_SET);
    app.imd_ok = false;
    app.imd_fault = true;
    error_task_update(&app, fake_tick);
    CHECK(!app.bms_state && bms_pin_state == GPIO_PIN_RESET);
    CHECK((app.bms_supervisor_blockers & AMS_BMS_BLOCK_IMD) != 0u);
    puts("PASS SSA setup: inhibit drops PE0, valid release restores it, and IMD fault drops it again");
}

static void ssa_cancel_watch(void)
{
    for(const char *c = "state stop\r"; *c; ++c)
        cli_rx_byte(cli, (uint8_t)*c);
}

static void test_ssa_diagnostics(void)
{
    init_fake_app();
    sil_prepare_cli_capture();
    app.state = STATE_CHARGE;
    app.bms_output_inhibit = true;
    app.board.charger.communication_fail = true;
    app.voltage_usable_cell_count = 59u;
    CHECK(!error_task_bms_ready(&app, ++fake_tick));
    CHECK(cli_handle_cmd(2, (char *[]){"bmsok", "why"}) == HAL_OK);
    CHECK(strstr(cli_capture, "inhibit:1 cmd:0 pe0:0") != NULL);
    CHECK(strstr(cli_capture, "cells:59/60") != NULL);
    CHECK(strstr(cli_capture, "blocker:voltage\n") != NULL);
    CHECK(strstr(cli_capture, "blocker:current_policy\n") != NULL);
    CHECK(strstr(cli_capture, "phase:waiting_for_first_status") != NULL);
    CHECK(strstr(cli_capture, "blocker:charger\n") == NULL);
    app.board.charger.charge_ready_seen = true;
    CHECK(!error_task_bms_ready(&app, fake_tick));
    cli_capture_clear();
    CHECK(cli_handle_cmd(2, (char *[]){"bmsok", "why"}) == HAL_OK);
    CHECK(strstr(cli_capture, "phase:status_lost_after_ready") != NULL);
    CHECK(strstr(cli_capture, "blocker:charger\n") != NULL);
    CHECK(cli_handle_cmd(2, (char *[]){"bmsok", "status"}) == HAL_OK);
    CHECK(strstr(cli_capture, "BMS_OK state:0 inhibit:1 supervisor_ready:0") != NULL);

    app.voltage_valid = true;
    app.voltage_usable_cell_count = AMS_PACK_SERIES_CELLS;
    app.voltage_updated_cell_count = AMS_PACK_SERIES_CELLS;
    app.adbms_c_last_valid_tick = fake_tick;
    app.temp_fault = app.temp_read_fault = false;
    app.temp_valid = app.temp_authority_valid = true;
    app.temp_authority_oldest_tick = fake_tick;
    app.current_valid = true;
    app.current_fault_mode = CURRENT_FAULT_MODE_CHARGE;
    app.current_sample_sequence = 1u;
    app.current_sample_tick = fake_tick;
    app.board.charger.charge_ready_seen = false;
    CHECK(error_task_bms_ready(&app, fake_tick));
    CHECK(app.bms_supervisor_blockers == 0u);
    CHECK(!error_task_bms_ready(&app, fake_tick + AMS_CURRENT_WINDOW_MAX_SAMPLE_AGE_MS + 1u));
    CHECK(app.bms_supervisor_blockers == AMS_BMS_BLOCK_CURRENT_FRESH);

    static CAN_HandleTypeDef hcan;
    charger_init(&app.board.charger, &app.board.canbus);
    app.board.canbus.hcan = &hcan;
    tx_count = 0u;
    tx_free_level = 3u;
    CHECK(canbus_publish_charger_command(&app.board.canbus, 0u, CANBUS_TX_TAG_CHARGER_NORMAL,
          CHARGE_MAX_VOLTAGE_DECIV, CHARGE_MAX_CURRENT_DECIA, false) == HAL_OK);
    CHECK(tx_count == 1u && tx_log[0].data[4] == CHARGER_CMD_DISABLE);
    CHECK(app.board.charger.mailbox_sample.valid);
    CHECK(app.board.charger.mailbox_sample.command == CHARGER_CMD_DISABLE);
    CHECK(app.board.charger.mailbox_sample.voltage_deciv == 0u);
    CHECK(app.board.charger.mailbox_sample.current_decia == 0u);
    cli_capture_clear();
    const uint32_t watch_start = fake_tick;
    CHECK(cli_handle_cmd(3, (char *[]){"charger", "watch", "1"}) == HAL_OK);
    CHECK(fake_tick - watch_start == 800u);
    CHECK(tx_count == 1u);
    CHECK(strstr(cli_capture, "CHGW load n:4 valid:1") != NULL);
    CHECK(strstr(cli_capture, "cmd:1 dV:0 dA:0") != NULL);
    CHECK(strstr(cli_capture, "CHGW end") != NULL);
    CHECK(cli_handle_cmd(3, (char *[]){"charger", "watch", "31"}) == CLI_RESULT_BAD_ARGS);
    delay_test_hook = ssa_cancel_watch;
    cli_capture_clear();
    const uint32_t cancel_start = fake_tick;
    CHECK(cli_handle_cmd(2, (char *[]){"charger", "watch"}) == CLI_RESULT_BUSY);
    CHECK(fake_tick - cancel_start == 20u);
    CHECK(cli->stop_requested && cli->tx_discard_pending);
    CHECK(strstr(cli_capture, "CHGW end") == NULL);
    cli->stop_requested = false;
    cli->tx_discard_pending = false;
    cli->report_cancel = false;
    delay_test_hook = NULL;
    CHECK(cli_handle_cmd(1, (char *[]){"charger"}) == HAL_OK);
    CHECK(strstr(cli_capture, "Charger counts tx:") != NULL);

    ams_fault_log_clear();
    app.bms_output_inhibit = false;
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    CHECK(cli_handle_cmd(2, (char *[]){"bmsok", "inhibit"}) == HAL_OK);
    CHECK(!app.bms_state && bms_pin_state == GPIO_PIN_RESET);
    CHECK(cli_handle_cmd(2, (char *[]){"bmsok", "release"}) == HAL_OK);
    CHECK(bms_pin_state == GPIO_PIN_RESET);
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    const uint32_t edge_tick = ++fake_tick;
    canbus_record_busoff_event(&app.board.canbus, &app, edge_tick, STATE_CHARGE);
    CHECK(!app.bms_state && app.bms_can_drop_pending && bms_pin_state == GPIO_PIN_RESET);
    error_task_update(&app, ++fake_tick);
    CHECK(!app.bms_can_drop_pending);
    cli->stop_requested = true;
    error_task_update(&app, ++fake_tick);

    cli_capture_clear();
    CHECK(cli_handle_cmd(2, (char *[]){"shutdown", "log"}) == HAL_OK);
    CHECK(strstr(cli_capture, "BMS_INHIBIT") != NULL);
    CHECK(strstr(cli_capture, "BMS_RELEASE") != NULL);
    char expected[64];
    snprintf(expected, sizeof(expected), "tick:%lu BMS_CAN_ISR_DROP", (unsigned long)edge_tick);
    CHECK(strstr(cli_capture, expected) != NULL);
    CHECK(strstr(cli_capture, "BMS_STOP") != NULL);
    cli_capture_clear();
    CHECK(cli_handle_cmd(3, (char *[]){"shutdown", "log", "1"}) == HAL_OK);
    CHECK(strstr(cli_capture, "shown:1 partial:1") != NULL);
    CHECK(strstr(cli_capture, "BMS_RELEASE") == NULL);
    CHECK(cli_handle_cmd(3, (char *[]){"shutdown", "log", "33"}) == CLI_RESULT_BAD_ARGS);
    puts("PASS SSA supervisor reasons, guarded mailbox watch, cancellation and shutdown history");
}
#endif
