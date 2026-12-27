/*
 * Author: Mahad Faisal* (2026)
 * AMS host tests: flight recorder, cell statistics, balancing, inhibit and scan timing.
 * Included by ams_host_test_runner.c, not compiled on its own.
 */

#if AMS_ENABLE_FLIGHT_RECORDER
static void test_flight_recorder_error_task_integration(void)
{
    ams_flight_recorder_status_t status;
    ams_flight_record_v1_t record;

    init_fake_app();
    ams_runtime_identity_refresh(&app, true);
    CHECK(ams_runtime_manifest_valid(&app.runtime_manifest));
    CHECK(app.runtime_manifest.manifest_crc != 0u);
    CHECK(app.flight_recorder.header.runtime_manifest_crc ==
          app.runtime_manifest.manifest_crc);
    app.current = 12.345f;
    app.current_selected_range = CURRENT_SENSOR_RANGE_50A;
    app.estimator.enabled = 1u;
    app.estimator.pack_soc = 0.625f;
    app.power_can_snapshot.discharge_power_w_1s = 42000.0f;
    app.power_can_snapshot.charge_power_w_1s = 17000.0f;
    app.can_authority_ready = true;
    app.state = STATE_DISCARGE;
    app.bms_state = true;

    /* Normal 20 Hz samples do not alter authority or trigger state. */
    for(uint32_t i = 0u; i < 5u; i++)
    {
        error_task_flight_capture(&app, 1000u + (50u * i));
    }
    ams_flight_recorder_get_status(&app.flight_recorder, &status);
    CHECK(status.valid_count == 5u);
    CHECK(status.triggered == false);
    CHECK(app.bms_state == true);
    CHECK(ams_flight_recorder_copy_chronological(
        &app.flight_recorder, 4u, &record));
    CHECK(record.pack_current_mA == 12345);
    CHECK(record.soc_permille == 625u);
    CHECK(record.discharge_power_limit_W == 42000);
    CHECK(record.charge_power_limit_W == 17000);
    CHECK(record.can_authority == 1u);

    /* The first hard fault owns the trigger. Recorder sampling itself must not
     * change the physical BMS output state. */
    app.hard_fault = true;
    app.voltage_fault = true;
    error_task_flight_capture(&app, 1300u);
    ams_flight_recorder_get_status(&app.flight_recorder, &status);
    CHECK(status.triggered == true);
    CHECK(status.trigger_tick_ms == 1300u);
    CHECK(status.trigger_event == AMS_FLIGHT_EVENT_HARD_FAULT);
    CHECK((status.trigger_reason & AMS_FLIGHT_FAULT_VOLTAGE) != 0u);
    CHECK(status.post_trigger_remaining ==
          AMS_FLIGHT_RECORDER_POST_SAMPLES - 1u);
    CHECK(app.bms_state == true);

    app.temp_fault = true;
    error_task_flight_capture(&app, 1350u);
    ams_flight_recorder_get_status(&app.flight_recorder, &status);
    CHECK(status.trigger_tick_ms == 1300u);
    CHECK(status.trigger_event == AMS_FLIGHT_EVENT_HARD_FAULT);

    for(uint32_t i = 2u; i < AMS_FLIGHT_RECORDER_POST_SAMPLES; i++)
    {
        error_task_flight_capture(&app, 1300u + (50u * i));
    }
    ams_flight_recorder_get_status(&app.flight_recorder, &status);
    CHECK(status.frozen == true);
    CHECK(status.post_trigger_remaining == 0u);
    CHECK(!ams_flight_recorder_push(&app.flight_recorder, &record));
}
#endif

static void test_emergency_mute_before_readiness(void)
{
    init_fake_app();
    app.acc.smb_transport_ready = false;
    app.acc.smb_ready = false;
    app.acc.smb.post.passed = false;
    CHECK(accumulator_emergency_balance_inhibit(&app.acc,
          ACCUMULATOR_BALANCE_INHIBIT_SHUTDOWN) == 0);
    CHECK(app.acc.balance.muted);
    CHECK(app.acc.balance.off_checked);
    CHECK(!app.acc.smb_transport_ready);
    CHECK(!app.acc.smb_ready);
    CHECK(!app.acc.smb.post.passed);
    CHECK(accumulator_read_volt(&app.acc) == -1);
    CHECK(accumulator_read_temp(&app.acc) == -1);
    CHECK(accumulator_balance_requalify_and_unmute(&app.acc) == -1);

    /* Invalid timer/topology must erase old proof and refuse the operation. */
    app.acc.delay_timer_ready = false;
    CHECK(accumulator_emergency_balance_inhibit(&app.acc,
          ACCUMULATOR_BALANCE_INHIBIT_SHUTDOWN) == -1);
    CHECK(!app.acc.balance.muted);
    CHECK(!app.acc.balance.off_checked);
    app.acc.delay_timer_ready = true;
    app.acc.smb_board.end[STRING_A].handle = NULL;
    CHECK(accumulator_emergency_balance_inhibit(&app.acc,
          ACCUMULATOR_BALANCE_INHIBIT_SHUTDOWN) == -1);
}

static void queue_inhibit_during_delay(void)
{
    app.adbms_urgent_mute_requested = true;
    app.adbms_urgent_mute_edge = true;
    app.adbms_urgent_mute_generation++;
}

static void test_inhibit_wait_cannot_cancel_itself(void)
{
    init_fake_app();
    adbms6830_bind_runtime_hooks(&app.acc.smb, adbms_task_cooperative_wait,
                                NULL, &app);
    fake_balance_verify_cooperative_wait = true;
    delay_test_hook = queue_inhibit_during_delay;
    CHECK(accumulator_emergency_balance_inhibit(&app.acc,
          ACCUMULATOR_BALANCE_INHIBIT_SHUTDOWN) == 0);
    CHECK(fake_tick == 3u);
    CHECK(app.adbms_urgent_mute_requested);
    CHECK(app.acc.balance.muted);
    CHECK(app.acc.balance.off_checked);
    CHECK(!app.acc.smb.balance_inhibit_in_progress);
    CHECK(fake_adbms_lock_depth == 0u);
    CHECK(adbms_task_cooperative_wait(&app, 3000u) == CELL_BUSY);
    CHECK(fake_tick == 3u);

    /* A real readback failure still fails closed and releases the scope. */
    fake_adbms_balance_verify_status = CELL_ERROR;
    CHECK(accumulator_emergency_balance_inhibit(&app.acc,
          ACCUMULATOR_BALANCE_INHIBIT_SHUTDOWN) == -1);
    CHECK(!app.acc.balance.off_checked);
    CHECK(!app.acc.smb.balance_inhibit_in_progress);
    CHECK(app.adbms_urgent_mute_requested);
    CHECK(fake_adbms_lock_depth == 0u);
    delay_test_hook = NULL;
    fake_balance_verify_cooperative_wait = false;
    fake_adbms_balance_verify_status = CELL_OK;
}

static void rearm_maintenance_inhibit(void)
{
    if(!app.adbms_mute_asserted || !app.adbms_balance_durable_zero_verified ||
       app.adbms_balance_write_fault)
    {
        app.adbms_urgent_mute_requested = true;
    }
    critical_exit_hook = rearm_maintenance_inhibit;
}

static void test_inhibit_retry_cadence_and_recovery(void)
{
    init_fake_app();
    fill_nominal_pack(&app, 3.700f);
    app.adbms_mute_asserted = false;
    app.adbms_balance_durable_zero_verified = false;
    app.adbms_urgent_mute_requested = true;
    fake_adbms_wrcfgb_status = CELL_ERROR;
    uint32_t before = app.acc.smb.health.mute_count;
    for(uint32_t i = 0u; i < 40u; i++)
    {
        uint32_t services = app.adbms_urgent_mute_service_count;
        critical_exit_hook = rearm_maintenance_inhibit;
        run_one_adbms_task_iteration(&app);
        CHECK(app.adbms_urgent_mute_service_count - services <= 1u);
        CHECK(!app.bms_state);
        CHECK(!app.adbms_balance_durable_zero_verified);
        CHECK(fake_adbms_lock_depth == 0u);
        CHECK(!app.acc.smb.session.active);
    }
    critical_exit_hook = NULL;
    uint32_t attempts = app.acc.smb.health.mute_count - before;
    CHECK(attempts >= AMS_ADBMS_MUTE_FAST_RETRIES);
    CHECK(attempts <= AMS_ADBMS_MUTE_FAST_RETRIES +
                     fake_tick / AMS_ADBMS_MUTE_BACKOFF_MS + 1u);
    CHECK(app.adbms_urgent_mute_fail_count == attempts);
    CHECK(app.adbms_balance_write_fault);
    CHECK(adbms_task_cooperative_wait(&app, 3000u) == CELL_OK);

    fake_adbms_wrcfgb_status = CELL_OK;
    fake_tick = app.adbms_urgent_mute_retry_tick;
    CHECK(adbms_task_service_urgent_mute_at(&app,
          ACCUMULATOR_BALANCE_INHIBIT_SHUTDOWN, true));
    CHECK(!app.adbms_balance_write_fault);
    CHECK(!app.adbms_urgent_mute_requested);
    CHECK(app.adbms_balance_durable_zero_verified);
    CHECK(app.adbms_urgent_mute_fail_streak == 0u);
    CHECK(app.adbms_urgent_mute_service_count == attempts + 1u);
    for(uint32_t i = 0u; i < 5u; i++)
    {
        critical_exit_hook = rearm_maintenance_inhibit;
        run_one_adbms_task_iteration(&app);
    }
    critical_exit_hook = NULL;
    CHECK(app.adbms_urgent_mute_service_count == attempts + 1u);
}

static void test_inhibit_new_edge_and_cli_busy(void)
{
    init_fake_app();
    adbms6830_bind_runtime_hooks(&app.acc.smb, adbms_task_cooperative_wait,
                                adbms_task_time_us, &app);
    app.adbms_urgent_mute_requested = true;
    app.adbms_urgent_mute_edge = true;
    app.adbms_urgent_mute_fail_streak = 50u;
    app.adbms_urgent_mute_retry_tick = fake_tick + 100000u;
    CHECK(adbms_task_cooperative_wait(&app, 3000u) == CELL_BUSY);
    fake_balance_verify_cooperative_wait = true;
    delay_test_hook = queue_inhibit_during_delay;
    CHECK(adbms_task_service_urgent_mute(&app,
          ACCUMULATOR_BALANCE_INHIBIT_SHUTDOWN));
    CHECK(app.adbms_urgent_mute_requested);
    CHECK(app.adbms_urgent_mute_edge);
    delay_test_hook = NULL;
    fake_balance_verify_cooperative_wait = false;
    CHECK(adbms_task_service_urgent_mute(&app,
          ACCUMULATOR_BALANCE_INHIBIT_SHUTDOWN));
    CHECK(!app.adbms_urgent_mute_requested);
    CHECK(!app.adbms_urgent_mute_edge);

    data = &app;
    cli = &app.board.cli;
    fake_spi_cli_lock_available = false;
    uint32_t mutes = app.acc.smb.health.mute_count;
    CHECK(cli_clear_balance_recorded() == CLI_RESULT_BUSY);
    CHECK(app.acc.smb.health.mute_count == mutes);
    CHECK(app.adbms_urgent_mute_edge);
    CHECK(fake_adbms_lock_depth == 0u);
    fake_spi_cli_lock_available = true;
}

static void test_diagnostics_elapsed_time_not_scan_count(void)
{
    init_fake_app();
    app.adbms_scan_count = 1234567u;
    adbms_task_run_periodic_diagnostics(&app, true);
    CHECK(app.adbms_status_diag_count == 0u);
    fake_tick = 999u;
    adbms_task_run_periodic_diagnostics(&app, true);
    CHECK(app.adbms_status_diag_count == 0u);
    fake_tick = 1000u;
    adbms_task_run_periodic_diagnostics(&app, true);
    CHECK(app.adbms_status_diag_count == 0u);
    fake_tick = 1100u;
    adbms_task_run_periodic_diagnostics(&app, false);
    CHECK(app.adbms_status_diag_count == 1u);
    fake_tick = 6000u;
    adbms_task_run_periodic_diagnostics(&app, true);
    CHECK(app.adbms_config_diag_count == 0u);
    fake_tick = 6100u;
    adbms_task_run_periodic_diagnostics(&app, false);
    adbms_task_run_periodic_diagnostics(&app, true);
    CHECK(app.adbms_config_diag_count == 1u);
    fake_tick = 100000u;
    adbms_task_run_periodic_diagnostics(&app, true);
    fake_tick = 100100u;
    adbms_task_run_periodic_diagnostics(&app, false);
    adbms_task_run_periodic_diagnostics(&app, true);
    CHECK(app.adbms_config_diag_count == 2u);
    CHECK(!adbms_tick_due(fake_tick, app.adbms_config_next_due_tick));
    adbms_task_run_periodic_diagnostics(&app, true);
    CHECK(app.adbms_config_diag_count == 2u);
    init_fake_app();
    fake_tick = UINT32_MAX - 500u;
    adbms_task_run_periodic_diagnostics(&app, true);
    fake_tick = 498u;
    adbms_task_run_periodic_diagnostics(&app, true);
    CHECK(app.adbms_status_diag_count == 0u);
    fake_tick = 499u;
    adbms_task_run_periodic_diagnostics(&app, true);
    CHECK(app.adbms_status_diag_count == 0u);
    fake_tick = 599u;
    adbms_task_run_periodic_diagnostics(&app, false);
    CHECK(app.adbms_status_diag_count == 1u);
}

static void test_phased_diagnostic_admission(void)
{
    init_fake_app(); fake_phased_diag_timing=true; fake_compact_diag_calls=0;
    adbms_task_run_periodic_diagnostics(&app,true);
    unsigned pending_seen=0, resumed_seen=0;
    for(unsigned scan=1;scan<=250;scan++) {
        fake_tick=scan*100;
        app.adbms_diag_scan_start=fake_tick;
        adbms_task_run_periodic_diagnostics(&app,false);
        fake_tick=app.adbms_diag_scan_start+(scan%3==0 ? 95 : (scan%5==0 ? 25 : 55));
        bool before=app.acc.smb.therm_phase.pending;
        uint32_t old=app.adbms_therm_ow_diag_count+app.adbms_aux2_diag_count+app.adbms_config_diag_count+app.adbms_open_wire_diag_count;
        uint32_t start=fake_tick;
        adbms_task_run_periodic_diagnostics(&app,true);
        uint32_t after=app.adbms_therm_ow_diag_count+app.adbms_aux2_diag_count+app.adbms_config_diag_count+app.adbms_open_wire_diag_count;
        CHECK(after-old<=1);
        if(scan%3==0) CHECK(fake_tick==start); /* overdue advisory work cannot force an overrun */
        if(!before && app.acc.smb.therm_phase.pending) {
            pending_seen++; CHECK(app.adbms_therm_completed_mask==0 || app.adbms_therm_ow_diag_count>0);
        }
        if(before && !app.acc.smb.therm_phase.pending) resumed_seen++;
        CHECK(fake_tick-app.adbms_diag_scan_start<=100);
    }
    CHECK(pending_seen>0 && resumed_seen>0 && app.adbms_therm_ow_diag_count>0);
    CHECK(app.adbms_diag_deferred[0]+app.adbms_diag_deferred[1]>0);
    CHECK(app.adbms_aux2_diag_count>0 && app.adbms_config_diag_count>0);
    CHECK(fake_compact_diag_calls>0);
    app.acc.smb.therm_phase.pending=true;
    app.acc.smb.therm_phase.started_ms=fake_tick-1001;
    app.adbms_diag_cost_ms[1]=500;
    app.adbms_diag_scan_start=fake_tick-95;
    uint32_t old_fail=app.adbms_therm_ow_diag_fail_count;
    adbms_task_run_periodic_diagnostics(&app,true);
    CHECK(!app.acc.smb.therm_phase.pending && app.adbms_therm_ow_diag_fail_count==old_fail+1);
    fake_phased_diag_timing=false;
    puts("PASS production diagnostic scheduler: mixed budgets, status/config collisions, pending phases, strict admission and coverage");
}

static void test_temp_stats(void){
    init_fake_app();
    for(int ic=0; ic<NSMBS; ic++) for(int s=0;s<NTEMPS;s++) app.acc.smb_ics[ic].temp.raw[s] = raw_for_ntc_voltage(2.5f);
    app.acc.smb_ics[1].temp.raw[2] = -1; // ADBMS reset sentinel
    app.acc.smb_ics[3].temp.raw[5] = INT16_MIN; // invalid skip
    host_mark_updated_temps(&app, (1UL << NTEMPS) - 1UL);
    accumulator_update_temp_stats(&app.acc);
    CHECK(app.acc.max_temp > 20.0f && app.acc.max_temp < 30.0f);
    CHECK(app.acc.avg_temp > 20.0f && app.acc.avg_temp < 30.0f);
    CHECK(app.acc.usable_temp_count == (uint16_t)(NSMBS * NTEMPS - 2));
    CHECK(app.acc.invalid_temp_count == 2u);
    CHECK(app.acc.temp_startup_scan_complete == false);
}
