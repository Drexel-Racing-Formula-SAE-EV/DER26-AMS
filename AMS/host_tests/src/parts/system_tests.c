/*
 * Author: Mahad Faisal* (2026)
 * AMS host tests: whole system: boot, balancing, voltage, current, pack monitor, charger and fault injection.
 * Included by ams_host_test_runner.c, not compiled on its own.
 */

static void test_system_sil_boot_ready_and_bms_conjunction(void)
{
    init_fake_app();
    fake_tick = 0u;
    bms_pin_state = GPIO_PIN_RESET;
    app.state = STATE_DISCARGE;
    sil_attach_current_adcs(&app);
    fill_nominal_pack(&app, 3.700f);
    sil_clear_voltage_history(&app);

    sil_run_current_sample(&app, 0.0f);
    CHECK(app.current_valid == true);
    CHECK(app.current_fault == false);
    CHECK(app.bms_state == false);

    fake_adbms_voltage_masks_all_missing(false);
    sil_run_voltage_sample(&app);
    CHECK(app.voltage_valid == false);
    CHECK(app.voltage_read_fault == true);
    CHECK(app.voltage_fault == true);
    CHECK(app.voltage_fault_reason == VOLTAGE_FAULT_REASON_NOT_READY);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);

    fake_adbms_voltage_masks_full_update();
    sil_run_current_sample(&app, 0.0f);
    sil_run_voltage_sample(&app);
    CHECK(app.current_valid == true);
    CHECK(app.voltage_valid == true);
    CHECK(app.current_fault == false);
    CHECK(app.voltage_fault == false);
    CHECK(app.bms_state == true);
    CHECK(bms_pin_state == GPIO_PIN_SET);

    init_fake_app();
    fake_tick = 0u;
    app.state = STATE_DISCARGE;
    sil_attach_current_adcs(&app);
    fill_nominal_pack(&app, 3.700f);
    fake_adbms_voltage_masks_full_update();
    sil_run_current_adc_status(&app, HAL_TIMEOUT, HAL_OK);
    CHECK(app.current_valid == false);
    CHECK(app.current_fault == false);
    sil_run_voltage_sample(&app);
    CHECK(app.voltage_valid == true);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);

    init_fake_app();
    fake_tick = 0u;
    app.state = STATE_DISCARGE;
    sil_attach_current_adcs(&app);
    fill_nominal_pack(&app, 3.700f);
    sil_clear_voltage_history(&app);
    fake_adbms_voltage_masks_all_missing(true);
    sil_run_current_sample(&app, 0.0f);
    sil_run_voltage_sample(&app);
    CHECK(app.current_valid == true);
    CHECK(app.voltage_valid == false);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);
}

static void test_system_sil_single_pec_miss_degrades_authority_then_recovers(void)
{
    sil_prepare_ready_system(STATE_DISCARGE, 0.0f, 3.700f);

    fake_adbms_voltage_masks_one_missing(0u, 0u, true);
    sil_run_voltage_sample(&app);
    CHECK(app.voltage_valid == true);
    CHECK(app.voltage_read_fault == true);
    CHECK(app.voltage_read_fault_pending == true);
    CHECK(app.voltage_read_fault_streak == 1u);
    CHECK(app.voltage_warning == true);
    CHECK(app.charge_voltage_stop == true);
    CHECK(app.voltage_fault == true);
    CHECK(app.voltage_fault_reason == VOLTAGE_FAULT_REASON_PEC_FAILURE);
    CHECK(app.voltage_usable_cell_count == AMS_EXPECTED_CELL_COUNT);
    CHECK(app.voltage_updated_cell_count == (AMS_EXPECTED_CELL_COUNT - 1u));
    CHECK(app.voltage_stale_cell_count == 0u);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);

    /* read_fault remains true, so the measurement snapshot cannot advertise
     * AMS_MEAS_VALID_VOLTAGE during the grace scan. */
    CHECK((app.measurement_store.buffer[app.measurement_store.published_index].validity_flags &
           AMS_MEAS_VALID_VOLTAGE) == 0u);

    fake_adbms_voltage_masks_full_update();
    sil_run_voltage_sample(&app);
    CHECK(app.voltage_valid == true);
    CHECK(app.voltage_read_fault == false);
    CHECK(app.voltage_read_fault_pending == false);
    CHECK(app.voltage_read_fault_streak == 0u);
    CHECK(app.voltage_warning == false);
    CHECK(app.voltage_fault == false);
    CHECK(app.voltage_fault_reason == VOLTAGE_FAULT_REASON_NONE);
    CHECK(app.voltage_updated_cell_count == AMS_EXPECTED_CELL_COUNT);
    CHECK(app.bms_state == true);
}

static void test_system_sil_persistent_voltage_stale_drops_bms_ok(void)
{
    sil_prepare_ready_system(STATE_DISCARGE, 0.0f, 3.700f);

    fake_adbms_voltage_masks_one_missing(1u, 2u, true);
    sil_run_voltage_sample(&app);
    CHECK(app.voltage_valid == true);
    CHECK(app.voltage_read_fault == true);
    CHECK(app.voltage_read_fault_pending == true);
    CHECK(app.voltage_read_fault_streak == 1u);
    CHECK(app.voltage_fault == true);
    CHECK(app.voltage_fault_reason == VOLTAGE_FAULT_REASON_PEC_FAILURE);
    CHECK(app.bms_state == false);

    sil_run_voltage_sample(&app);
    CHECK(app.voltage_valid == true);
    CHECK(app.voltage_read_fault_pending == true);
    CHECK(app.voltage_read_fault_streak == 2u);
    CHECK(app.voltage_fault == true);
    CHECK(app.bms_state == false);

    sil_run_voltage_sample(&app);
    CHECK(app.voltage_valid == false);
    CHECK(app.voltage_read_fault == true);
    CHECK(app.voltage_read_fault_pending == false);
    CHECK(app.voltage_read_fault_streak == VOLTAGE_READ_FAULT_CONFIRM_SCANS);
    CHECK(app.voltage_fault == true);
    CHECK(app.voltage_fault_reason == VOLTAGE_FAULT_REASON_PEC_FAILURE);
    CHECK(app.voltage_usable_cell_count == (AMS_EXPECTED_CELL_COUNT - 1u));
    CHECK(app.voltage_stale_cell_count == 1u);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);

    fake_adbms_voltage_masks_full_update();
    sil_run_voltage_sample(&app);
    CHECK(app.voltage_valid == true);
    CHECK(app.voltage_fault == false);
    CHECK(app.bms_state == true);
    CHECK(bms_pin_state == GPIO_PIN_SET);
}

static void test_system_sil_charge_stop_allows_balance_before_hard_ov(void)
{
    sil_prepare_ready_system(STATE_CHARGE, 0.0f, 3.700f);
    app.balance_inhibit = false;

    sil_set_cell_voltage(&app, 0u, 0u, 4.100f);
    sil_set_cell_voltage(&app, 0u, 1u, 4.180f);
    fake_adbms_voltage_masks_full_update();
    sil_run_voltage_sample(&app);
    CHECK(app.voltage_valid == true);
    CHECK(app.charge_voltage_stop == true);
    CHECK(app.overvoltage_fault == false);
    CHECK(app.voltage_fault == false);
    CHECK(app.voltage_fault_latched == false);
    CHECK(app.voltage_fault_reason == VOLTAGE_FAULT_REASON_CHARGE_STOP);
    CHECK(app.bms_state == true);
    CHECK(app.acc.smb_ics[0].tx_cfgb.dcc == 0u);
    CHECK(sil_balance_pwm_duty(&app, 0u, 0u) == 0u);
    CHECK(sil_balance_pwm_duty(&app, 0u, 1u) == BALANCE_PWM_DUTY);

    app.balance_inhibit = true;
    sil_run_voltage_sample(&app);
    CHECK(app.bms_state == true);
    sil_expect_balancing_clear(&app);
    app.balance_inhibit = false;

    sil_set_cell_voltage(&app, 0u, 1u, 4.200f);
    sil_run_voltage_sample(&app);
    CHECK(app.overvoltage_fault == true);
    CHECK(app.voltage_fault_latched == true);
    CHECK(app.voltage_fault_latched_reason == VOLTAGE_FAULT_REASON_OV_HARD);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);
    sil_expect_balancing_clear(&app);

    sil_set_cell_voltage(&app, 0u, 0u, 3.700f);
    sil_run_voltage_sample(&app);
    CHECK(app.voltage_fault_latched == true);
    CHECK(app.bms_state == false);
}

static void test_system_sil_balance_inhibit_ladder_bringup_lockout(void)
{
    char *balance_status_argv[] = {"balance", "status", NULL};
    char *balance_inhibit_argv[] = {"balance", "inhibit", NULL};
    char *balance_release_argv[] = {"balance", "release", NULL};
    char *balance_clear_argv[] = {"balance", "clear", NULL};

    sil_prepare_ready_system(STATE_CHARGE, 0.0f, 3.700f);

#if AMS_HW_BRINGUP_BALANCE_INHIBIT_DEFAULT
    CHECK(app.balance_inhibit == true);
#else
    CHECK(app.balance_inhibit == false);
#endif

    app.balance_inhibit = false;
    sil_set_cell_voltage(&app, 0u, 0u, 4.100f);
    sil_set_cell_voltage(&app, 0u, 1u, 4.180f);
    fake_adbms_voltage_masks_full_update();
    sil_run_voltage_sample(&app);
    CHECK(app.bms_state == true);
    CHECK(app.charge_voltage_stop == true);
    CHECK(sil_balance_pwm_duty(&app, 0u, 1u) == BALANCE_PWM_DUTY);

    app.balance_inhibit = true;
    sil_run_voltage_sample(&app);
    CHECK(app.bms_state == true);
    CHECK(app.charge_voltage_stop == true);
    sil_expect_balancing_clear(&app);

    app.acc.smb_ics[0].PwmA.pwma[0] = BALANCE_PWM_DUTY;
    app.acc.smb_ics[0].PwmB.pwmb[0] = BALANCE_PWM_DUTY;
    app.acc.smb_ics[0].tx_cfgb.dcc = 0x0003u;
    fake_adbms_lock_depth = 0u;
    fake_adbms_lock_max_depth = 0u;
    sil_prepare_cli_capture();
    CHECK(balance_control(2, balance_clear_argv) == 0);
    CHECK(fake_adbms_lock_depth == 0u);
    CHECK(fake_adbms_lock_max_depth >= 2u);
    CHECK(strstr(cli_capture, "Balancing PWM/DCC cleared") != NULL);
    sil_expect_balancing_clear(&app);

    CHECK(balance_control(2, balance_release_argv) == 0);
    CHECK(app.balance_inhibit == false);
    sil_run_voltage_sample(&app);
    CHECK(sil_balance_pwm_duty(&app, 0u, 1u) == BALANCE_PWM_DUTY);

    app.acc.smb_ics[0].PwmA.pwma[1] = BALANCE_PWM_DUTY;
    fake_adbms_wrpwm_status = CELL_ERROR;
    sil_prepare_cli_capture();
    CHECK(balance_control(2, balance_inhibit_argv) == 0);
    CHECK(app.balance_inhibit == true);
    CHECK(strstr(cli_capture, "WARNING clear write failed") != NULL);
    CHECK(app.acc.smb_ics[0].PwmA.pwma[1] == 0u);
    fake_adbms_wrpwm_status = CELL_OK;

    sil_prepare_cli_capture();
    CHECK(balance_control(2, balance_status_argv) == 0);
    CHECK(strstr(cli_capture, "balance inhibit:1") != NULL);
    CHECK(strstr(cli_capture, "resistor-ladder/bench") != NULL);
}

static void test_system_sil_bench_cli_abuse_and_balance_idempotence(void)
{
    char *balance_bad[] = {"balance", "wat", NULL};
    char *balance_disable[] = {"balance", "disable", NULL};
    char *balance_enable[] = {"balance", "enable", NULL};
    char *balance_clear[] = {"balance", "clear", NULL};
    char *bmsok_bad[] = {"bmsok", "wat", NULL};
    char *bmsok_status[] = {"bmsok", "status", NULL};
    char *state_bad[] = {"state", "launch", NULL};
    char *state_charge[] = {"state", "charge", NULL};
    char *state_discharge[] = {"state", "discharge", NULL};

    sil_prepare_ready_system(STATE_CHARGE, 0.0f, 3.700f);
    app.balance_inhibit = false;
    app.bms_output_inhibit = true;
    bms_pin_state = GPIO_PIN_RESET;

    sil_prepare_cli_capture();
    CHECK(balance_control(2, balance_bad) == CLI_RESULT_BAD_ARGS);
    CHECK(strstr(cli_capture, "Usage: balance") != NULL);
    CHECK(app.balance_inhibit == false);

    sil_prepare_cli_capture();
    CHECK(bmsok_control(2, bmsok_bad) == 0);
    CHECK(strstr(cli_capture, "Usage: bmsok") != NULL);
    CHECK(app.bms_output_inhibit == true);

    sil_prepare_cli_capture();
    CHECK(bmsok_control(2, bmsok_status) == 0);
    CHECK(strstr(cli_capture, "inhibit:1") != NULL);

    state_t before_state = app.state;
    sil_prepare_cli_capture();
    CHECK(set_state(2, state_bad) == 1);
    CHECK(app.state == before_state);
    CHECK(strstr(cli_capture, "Usage: state") != NULL);

    app.acc.smb_ics[0].tx_cfgb.dcc = 0x0002u;
    app.acc.smb_ics[0].PwmA.pwma[1] = BALANCE_PWM_DUTY;
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    sil_prepare_cli_capture();
    CHECK(set_state(2, state_discharge) == 0);
    CHECK(app.state == STATE_DISCARGE);
    CHECK(app.state_previous == STATE_CHARGE);
    CHECK(app.state_transition_reason == AMS_STATE_TRANSITION_SERVICE_COMMAND);
    CHECK(app.state_transition_count == 1u);
    CHECK(app.state_transition_in_progress == false);
    CHECK(app.board.charger.shutdown_pending == true);
    CHECK(app.board.charger.shutdown_frames_remaining == CHARGER_EXIT_DISABLE_FRAMES);
    CHECK(app.charger_fault == true);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);
    sil_expect_balancing_clear(&app);

    app.acc.smb_ics[0].tx_cfgb.dcc = 0x0002u;
    app.acc.smb_ics[0].PwmA.pwma[1] = BALANCE_PWM_DUTY;
    fake_adbms_wrpwm_status = CELL_ERROR;
    sil_prepare_cli_capture();
    CHECK(set_state(2, state_charge) == 0);
    CHECK(app.state == STATE_CHARGE);
    CHECK(app.adbms_balance_write_fault == true);
    CHECK(app.adbms_diag_fault == true);
    CHECK(app.bms_state == false);
    CHECK(strstr(cli_capture, "balance-clear write failure") != NULL);
    sil_expect_balancing_clear(&app);

    fake_adbms_wrpwm_status = CELL_OK;
    sil_prepare_cli_capture();
    CHECK(set_state(2, state_discharge) == 0);
    CHECK(app.adbms_balance_write_fault == false);
    CHECK(app.adbms_diag_fault == false);

    for(uint8_t i = 0u; i < 12u; i++)
    {
        app.acc.smb_ics[i % NSMBS].tx_cfgb.dcc = (uint16_t)(1u << (i % NCELLS));
        app.acc.smb_ics[i % NSMBS].PwmA.pwma[i % PWMA] = BALANCE_PWM_DUTY;
        app.acc.smb_ics[i % NSMBS].PwmB.pwmb[i % PWMB] = BALANCE_PWM_DUTY;

        sil_prepare_cli_capture();
        CHECK(balance_control(2, (i & 1u) ? balance_disable : balance_clear) == 0);
        if(i & 1u)
        {
            CHECK(app.balance_inhibit == true);
        }
        sil_expect_balancing_clear(&app);

        sil_prepare_cli_capture();
        CHECK(balance_control(2, balance_enable) == CLI_RESULT_REFUSED);
        CHECK(app.balance_inhibit == false);
    }

    app.state = STATE_ERROR;
    sil_prepare_cli_capture();
    CHECK(set_state(2, state_discharge) == 1);
    CHECK(app.state == STATE_ERROR);
    CHECK(app.state_transition_in_progress == false);
    CHECK(strstr(cli_capture, "reset required") != NULL);

    ams_fault_log_t state_log;
    uint32_t state_event_count = 0u;
    CHECK(ams_fault_log_snapshot(&state_log));
    for(uint32_t i = 0u; i < AMS_FAULT_LOG_DEPTH; i++)
    {
        if(state_log.entry[i].event == AMS_FAULT_LOG_STATE_TRANSITION)
        {
            state_event_count++;
        }
    }
    CHECK(state_event_count >= 3u);
}

static void test_system_sil_bench_state_transition_balance_cleanup(void)
{
    const state_t states[] = {STATE_DISCARGE, STATE_START, STATE_BALANCE};

    for(size_t i = 0u; i < (sizeof(states) / sizeof(states[0])); i++)
    {
        sil_prepare_ready_system(STATE_CHARGE, 0.0f, 3.700f);
        app.balance_inhibit = false;
        sil_set_cell_voltage(&app, 0u, 0u, 4.100f);
        sil_set_cell_voltage(&app, 0u, 1u, 4.180f);
        fake_adbms_voltage_masks_full_update();
        sil_run_voltage_sample(&app);
        CHECK(app.bms_state == true);
        CHECK(sil_balance_pwm_duty(&app, 0u, 1u) == BALANCE_PWM_DUTY);

        app.state = states[i];
        sil_run_voltage_sample(&app);
        sil_expect_balancing_clear(&app);

        /* A mode transition must not reuse the current-policy result from the
         * prior charge state.  The supervisor holds BMS_OK low until the
         * current task has published under the new policy. */
        CHECK(app.bms_state == false);
        CHECK(bms_pin_state == GPIO_PIN_RESET);
        sil_run_current_sample(&app, 0.0f);
        sil_mark_all_heartbeats_alive(&app);
        error_task_update(&app, fake_tick);

        CHECK((states[i] != STATE_START) || (app.state == STATE_DISCARGE));
        CHECK(app.bms_state == true);
        CHECK(bms_pin_state == GPIO_PIN_SET);
    }
}

static void test_system_sil_state_transition_guard_and_audit(void)
{
    static CAN_HandleTypeDef hcan;

    /* A same-state service operation still holds the transition guard while
     * its blocking cleanup runs.  With all ordinary gates healthy, the
     * supervisor must not reassert BMS_OK until finish is published. */
    sil_prepare_ready_system(STATE_CHARGE, 0.0f, 3.700f);
    charger_init(&app.board.charger, &app.board.canbus);
    app.board.canbus.hcan = &hcan;
    app.board.charger.last_rx_tick = fake_tick;
    taskENTER_CRITICAL();
    set_bms(false);
    CHECK(ams_state_transition_begin(&app,
                                     STATE_CHARGE,
                                     AMS_STATE_TRANSITION_SERVICE_COMMAND,
                                     123u) == AMS_STATE_TRANSITION_NO_CHANGE);
    taskEXIT_CRITICAL();
    CHECK(app.state_transition_in_progress == true);
    sil_mark_all_heartbeats_alive(&app);
    error_task_update(&app, fake_tick);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);

    taskENTER_CRITICAL();
    ams_state_transition_finish(&app);
    taskEXIT_CRITICAL();
    sil_mark_all_heartbeats_alive(&app);
    error_task_update(&app, fake_tick);
    CHECK(app.bms_state == true);
    CHECK(bms_pin_state == GPIO_PIN_SET);

    /* An applied charge exit creates an auditable transition and a blocking
     * charger shutdown request; current-policy refresh alone cannot reopen
     * BMS_OK before the CAN owner finishes that request. */
    taskENTER_CRITICAL();
    set_bms(false);
    CHECK(ams_state_transition_begin(&app,
                                     STATE_DISCARGE,
                                     AMS_STATE_TRANSITION_SERVICE_COMMAND,
                                     456u) == AMS_STATE_TRANSITION_APPLIED);
    taskEXIT_CRITICAL();
    CHECK(app.state == STATE_DISCARGE);
    CHECK(app.state_previous == STATE_CHARGE);
    CHECK(app.state_transition_reason == AMS_STATE_TRANSITION_SERVICE_COMMAND);
    CHECK(app.state_transition_count == 1u);
    CHECK(app.state_transition_last_tick == 456u);
    CHECK(app.board.charger.shutdown_pending == true);
    CHECK(app.board.charger.shutdown_frames_remaining == CHARGER_EXIT_DISABLE_FRAMES);
    CHECK(app.board.charger.shutdown_request_count == 1u);
    CHECK(app.charger_fault == true);
    taskENTER_CRITICAL();
    ams_state_transition_finish(&app);
    taskEXIT_CRITICAL();

    sil_run_current_sample(&app, 0.0f);
    sil_mark_all_heartbeats_alive(&app);
    error_task_update(&app, fake_tick);
    CHECK(app.current_fault_mode == CURRENT_FAULT_MODE_DRIVE);
    CHECK(app.bms_state == false);

    /* Corrupt enums are contained as ERROR, request a conservative charger
     * shutdown, and cannot wrap the transition diagnostic counter. */
    init_fake_app();
    app.state = (state_t)99;
    app.state_transition_count = UINT32_MAX;
    taskENTER_CRITICAL();
    CHECK(ams_state_transition_begin(&app,
                                     STATE_DISCARGE,
                                     AMS_STATE_TRANSITION_SERVICE_COMMAND,
                                     789u) == AMS_STATE_TRANSITION_APPLIED);
    taskEXIT_CRITICAL();
    CHECK(app.state == STATE_ERROR);
    CHECK(app.state_previous == (state_t)99);
    CHECK(app.state_transition_reason == AMS_STATE_TRANSITION_CORRUPT_CURRENT_STATE);
    CHECK(app.state_transition_count == UINT32_MAX);
    CHECK(app.board.charger.shutdown_pending == true);
    CHECK(app.charger_fault == true);
    taskENTER_CRITICAL();
    ams_state_transition_finish(&app);
    taskEXIT_CRITICAL();

    CHECK(ams_state_transition_begin(&app,
                                     STATE_DISCARGE,
                                     AMS_STATE_TRANSITION_SERVICE_COMMAND,
                                     790u) == AMS_STATE_TRANSITION_REJECTED);
    CHECK(app.state == STATE_ERROR);
    CHECK(app.state_transition_in_progress == false);
    CHECK(app.state_transition_count == UINT32_MAX);

    init_fake_app();
    app.state = STATE_DISCARGE;
    CHECK(ams_state_transition_begin(&app,
                                     (state_t)77,
                                     AMS_STATE_TRANSITION_SERVICE_COMMAND,
                                     791u) == AMS_STATE_TRANSITION_APPLIED);
    CHECK(app.state == STATE_ERROR);
    CHECK(app.state_transition_reason == AMS_STATE_TRANSITION_INVALID_REQUEST);
    CHECK(app.board.charger.shutdown_pending == true);
    ams_state_transition_finish(&app);
}

static void test_system_sil_bench_bmsok_inhibit_survives_ready_tasks(void)
{
    char *release_argv[] = {"bmsok", "release", NULL};
    char *inhibit_argv[] = {"bmsok", "inhibit", NULL};
    static CAN_HandleTypeDef hcan;

    sil_prepare_ready_system(STATE_CHARGE, 0.0f, 3.700f);
    app.board.canbus.hcan = &hcan;
    charger_init(&app.board.charger, &app.board.canbus);
    app.board.charger.last_rx_tick = fake_tick;

    sil_prepare_cli_capture();
    CHECK(bmsok_control(2, inhibit_argv) == 0);
    CHECK(app.bms_output_inhibit == true);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);
    set_bms(true);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);

    for(uint8_t i = 0u; i < 8u; i++)
    {
        sil_run_current_sample(&app, 0.0f);
        fake_adbms_voltage_masks_full_update();
        sil_run_voltage_sample(&app);
        sil_run_can_charge_iteration(&app, &hcan);
        run_one_error_task_iteration(&app);
        CHECK(app.current_valid == true);
        CHECK(app.voltage_valid == true);
        CHECK(app.bms_state == false);
        CHECK(bms_pin_state == GPIO_PIN_RESET);
    }

    sil_prepare_cli_capture();
    CHECK(bmsok_control(2, release_argv) == 0);
    CHECK(app.bms_output_inhibit == false);
    app.current_valid = true;
    app.current_fault = false;
    app.voltage_valid = true;
    app.voltage_fault = false;
    app.temp_valid = true;
    app.temp_fault = false;
    app.temp_charge_stop = false;
    app.adbms_diag_fault = false;
    app.task_heartbeat_fault = false;
    app.fuse_fault = false;
    app.charger_fault = false;
    app.hard_fault = false;
    set_bms(true);
    CHECK(app.bms_state == true);
    CHECK(bms_pin_state == GPIO_PIN_SET);
}

static void test_system_sil_bench_adbms_write_failures_and_recovery(void)
{
    sil_prepare_ready_system(STATE_DISCARGE, 0.0f, 3.700f);
    app.acc.smb_ics[0].tx_cfgb.dcc = 0x0003u;
    app.acc.smb_ics[0].PwmA.pwma[1] = BALANCE_PWM_DUTY;
    fake_adbms_wrcfgb_status = CELL_ERROR;
    sil_run_voltage_sample(&app);
    CHECK(app.adbms_diag_fault == true);
    CHECK(app.adbms_balance_write_fault == true);
    CHECK(app.adbms_balance_write_fail_count >= 1u);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);
    sil_expect_balancing_clear(&app);

    fake_adbms_wrcfgb_status = CELL_OK;
    /* Recovery must survive long enough to refresh both Status/identity and
     * configuration authority.  Derive the horizon from the production
     * diagnostic schedule rather than assuming the 1 Hz bring-up rate. */
    for(uint32_t i = 0u; i < (ADBMS_CONFIG_DIAG_PERIOD_CYCLES + 2u); i++)
    {
        sil_run_voltage_sample(&app);
    }
    CHECK(app.adbms_diag_fault == false);
    CHECK(app.adbms_status_fault == false);
    CHECK((app.adbms_c_authority_mask & AMS_ADBMS_C_AUTH_REQUIRED_MASK) ==
          AMS_ADBMS_C_AUTH_REQUIRED_MASK);
    CHECK(app.adbms_c_authority_valid == true);
    CHECK(app.adbms_balance_write_fault == false);
    /* Measurement tasks are allowed to revoke BMS_OK immediately, but they
     * are not allowed to re-authorize it by themselves.  Recovery therefore
     * remains fail-low until the independent error/safety supervisor evaluates
     * a fresh complete snapshot. */
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);
    /* The long config-authority recovery horizon spans multiple seconds in
     * the production 10 Hz schedule.  Other independent measurement tasks
     * would continue publishing during that interval, so refresh their host
     * model snapshots before asking the safety supervisor to re-authorize. */
    sil_set_all_temps(&app, 25.0f, (1UL << NTEMPS) - 1UL);
    sil_run_current_sample(&app, 0.0f);
    sil_mark_all_heartbeats_alive(&app);
    run_one_error_task_iteration(&app);
    CHECK(app.hard_fault == false);
    CHECK(app.bms_supervisor_ready == true);
    CHECK(app.bms_state == true);
    CHECK(bms_pin_state == GPIO_PIN_SET);

    sil_prepare_ready_system(STATE_CHARGE, 0.0f, 3.700f);
    app.balance_inhibit = false;
    sil_set_cell_voltage(&app, 0u, 0u, 4.100f);
    sil_set_cell_voltage(&app, 0u, 1u, 4.180f);
    fake_adbms_voltage_masks_full_update();
    /* The scheduler no longer performs a redundant all-off write before a
     * non-balancing scan, so fail the first PWM write in the apply operation. */
    fake_adbms_wrpwm_fail_after_ok = 0;
    sil_run_voltage_sample(&app);
    CHECK(app.bms_state == false);
    CHECK(app.adbms_diag_fault == true);
    CHECK(app.adbms_balance_write_fault == true);
    CHECK(app.charge_voltage_stop == true);
    /* A partial CFG/PWM write now triggers an immediate all-off rollback. */
    sil_expect_balancing_clear(&app);

    app.state = STATE_DISCARGE;
    fake_adbms_wrpwm_fail_after_ok = -1;
    sil_run_voltage_sample(&app);
    sil_expect_balancing_clear(&app);
    CHECK(app.adbms_balance_write_fault == false);
    CHECK(app.adbms_diag_fault == false);
    CHECK(app.bms_state == false);
    sil_run_current_sample(&app, 0.0f);
    sil_mark_all_heartbeats_alive(&app);
    error_task_update(&app, fake_tick);
    CHECK(app.bms_state == true);
}

static void test_system_sil_voltage_uv_ov_severe_diagnostics_and_latch(void)
{
    sil_prepare_ready_system(STATE_DISCARGE, 0.0f, 3.700f);

    sil_set_cell_voltage(&app, 2u, 3u, 2.800f);
    fake_adbms_voltage_masks_full_update();
    sil_run_voltage_sample(&app);
    CHECK(app.voltage_warning == true);
    CHECK(app.undervoltage_fault == false);
    CHECK(app.voltage_fault == false);
    CHECK(app.voltage_fault_reason == VOLTAGE_FAULT_REASON_UV_SOFT);
    CHECK(app.bms_state == true);

    sil_set_cell_voltage(&app, 2u, 3u, 2.500f);
    sil_run_voltage_sample(&app);
    CHECK(app.undervoltage_fault == true);
    CHECK(app.voltage_fault_latched == true);
    CHECK(app.voltage_fault_latched_reason == VOLTAGE_FAULT_REASON_UV_HARD);
    CHECK(app.bms_state == false);

    sil_prepare_ready_system(STATE_DISCARGE, 0.0f, 3.700f);
    sil_set_cell_voltage(&app, 4u, 14u, 4.250f);
    sil_run_voltage_sample(&app);
    CHECK(app.overvoltage_fault == true);
    CHECK(app.voltage_fault_latched == true);
    CHECK(app.voltage_fault_latched_reason == VOLTAGE_FAULT_REASON_OV_SEVERE);
    CHECK(app.bms_state == false);

    sil_prepare_ready_system(STATE_DISCARGE, 0.0f, 3.700f);
    sil_set_cell_voltage(&app, 3u, 9u, 2.300f);
    sil_run_voltage_sample(&app);
    CHECK(app.undervoltage_fault == true);
    CHECK(app.voltage_fault_latched == true);
    CHECK(app.voltage_fault_latched_reason == VOLTAGE_FAULT_REASON_UV_SEVERE);
    CHECK(app.bms_state == false);
}

static void test_system_sil_current_warning_fast_trip_and_latch_persistence(void)
{
    sil_prepare_ready_system(STATE_DISCARGE, 0.0f, 3.700f);

    sil_run_current_sample(&app, 75.0f);
    CHECK(app.current_valid == true);
    CHECK(app.current_overcurrent_warning == true);
    CHECK(app.current_overcurrent_fault == false);
    CHECK(app.current_fault == false);
    sil_run_voltage_sample(&app);
    CHECK(app.bms_state == true);
    run_one_error_task_iteration(&app);
    CHECK(app.soft_fault == true);
    CHECK(app.hard_fault == false);
    CHECK(app.bms_state == true);

    for(int i = 0; i < 5; i++)
    {
        sil_run_current_sample(&app, 130.0f);
    }
    CHECK(app.current_valid == true);
    CHECK(app.current_overcurrent_fault == true);
    CHECK(app.current_fault_latched == true);
    CHECK(app.current_fault_latched_reason == CURRENT_FAULT_REASON_DISCHARGE_FAST_OVERCURRENT);
    CHECK(app.current_fault == true);
    CHECK(app.bms_state == false);

    fake_adbms_voltage_masks_full_update();
    sil_run_voltage_sample(&app);
    CHECK(app.voltage_valid == true);
    CHECK(app.voltage_fault == false);
    CHECK(app.bms_state == false);

    for(int i = 0; i < 5; i++)
    {
        sil_run_current_sample(&app, 0.0f);
    }
    CHECK(app.current_valid == true);
    CHECK(app.current_fault_latched == true);
    CHECK(app.current_fault == true);
    sil_run_voltage_sample(&app);
    CHECK(app.bms_state == false);
}

static void test_system_sil_current_stale_adc_pair_fails_safe(void)
{
    sil_prepare_ready_system(STATE_DISCARGE, 0.0f, 3.700f);

    sil_run_current_adc_status(&app, HAL_OK, HAL_TIMEOUT);
    CHECK(app.current_valid == false);
    CHECK(app.current_fault == false);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);
    sil_run_voltage_sample(&app);
    CHECK(app.bms_state == false);

    for(int i = 0; i < 25; i++)
    {
        sil_run_current_adc_status(&app, HAL_OK, HAL_TIMEOUT);
    }
    CHECK(app.current_valid == false);
    CHECK(app.current_sensor_fault == true);
    CHECK(app.current_fault == true);
    CHECK(app.current_fault_reason == CURRENT_FAULT_REASON_SENSOR_ADC_READ);
    CHECK(app.bms_state == false);
}

static void test_system_sil_regen_and_charge_current_placeholders(void)
{
    sil_prepare_ready_system(STATE_DISCARGE, 0.0f, 3.700f);

    sil_run_current_sample(&app, -6.0f);
    CHECK(app.current_valid == true);
    CHECK(app.current_overcurrent_warning == true);
    CHECK(app.current_fault_reason == CURRENT_FAULT_REASON_REGEN_UNEXPECTED);
    CHECK(app.current_fault == false);
    sil_run_voltage_sample(&app);
    CHECK(app.bms_state == true);

    for(int i = 0; i < 5; i++)
    {
        sil_run_current_sample(&app, -35.0f);
    }
    CHECK(app.current_fault == true);
    CHECK(app.current_fault_latched == true);
    CHECK(app.current_fault_latched_reason == CURRENT_FAULT_REASON_REGEN_FAST_OVERCURRENT);
    CHECK(app.bms_state == false);

    sil_prepare_ready_system(STATE_CHARGE, 0.0f, 3.700f);
    for(int i = 0; i < 5; i++)
    {
        sil_run_current_sample(&app, -16.0f);
    }
    CHECK(app.current_fault == true);
    CHECK(app.current_fault_latched == true);
    CHECK(app.current_fault_latched_reason == CURRENT_FAULT_REASON_CHARGE_FAST_OVERCURRENT);
    CHECK(app.bms_state == false);
}

static void test_system_sil_2950_advisory_sampling_and_cli(void)
{
    static SPI_HandleTypeDef hspi;
    uint32_t prior_sample_count;
    uint32_t prior_resync_count;
    char *help[] = {"apm", "help"};
    char *status[] = {"apm", "status"};
    char *sample[] = {"apm", "sample"};
    char *sid[] = {"apm", "sid"};
    char *refup[] = {"apm", "refup"};
    char *config[] = {"apm", "config"};
    char *flags[] = {"apm", "flags"};
    char *raw[] = {"apm", "raw"};
    char *redundant[] = {"apm", "redundant"};
    char *eeprom[] = {"apm", "eeprom"};
    char *recover[] = {"apm", "recover"};
    char *profile_eval[] = {"apm", "profile", "eval"};
    char *trace_off[] = {"apm", "trace", "off"};
    char *trace_on[] = {"apm", "trace", "on"};
    char *clear[] = {"apm", "clear"};
    char *scope[] = {"apm", "scope", "sid", "3"};
    char *scope_sample[] = {"apm", "scope", "sample", "3"};
    char *scope_bad[] = {"apm", "scope", "0"};

    /* This focused target validates the complete bench CLI without first
     * forcing the five-SMB system-SIL readiness helper through a package that
     * may be built for a different physical SMB count.  Final-ring ownership
     * and shared-counter coordination are covered by their dedicated tests. */
    init_fake_app();
    fake_external_counter_note_calls = 0u;
    fake_external_counter_increment_total = 0u;
    fake_counter_resync_calls = 0u;
    hspi.Init.CLKPolarity = SPI_POLARITY_HIGH;
    hspi.Init.CLKPhase = SPI_PHASE_2EDGE;
    hspi.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_256;
    hspi.Init.FirstBit = SPI_FIRSTBIT_MSB;
    /* Both logical drivers share the one physical SPI6 peripheral. */
    app.acc.smb.hspi = &hspi;
    app.acc.apm.hspi = &hspi;
    app.acc.apm.health.initialized = true;
    app.acc.apm.health.sid_valid = true;
    app.acc.apm.health.config_valid = true;
    app.acc.apm.health.refup_valid = true;
    app.acc.apm.health.refup = true;
    app.acc.apm.health.i1_calibrated = true;
    app.acc.apm.health.i1_continuous_ready = true;
    app.acc.apm.health.device_id = ADBMS2950B_DEVICE_ID;
    app.acc.apm.health.sid[5] = (uint8_t)(ADBMS2950B_DEVICE_ID << 1u);
    prior_sample_count = app.acc.apm.health.sample_count;

    fake_apm_i1_raw = -250;
    fake_apm_vb1_raw = 18000;
    fake_tick = 1000u;
    fake_apm_sample_status = HAL_OK;
    CHECK(adbms2950_read_primary_sample(&app.acc.apm, fake_tick) == HAL_OK);
    CHECK(app.acc.apm.health.sample_count == prior_sample_count + 1u);
    CHECK(app.acc.apm.health.sample_valid == true);
    CHECK(app.acc.apm.health.current_valid == true);
    CHECK(app.acc.apm.health.pack_voltage_valid == false);
    CHECK(fabsf(app.acc.apm.health.current_a - (-2.5f)) < 0.001f);
    CHECK(app.acc.apm.health.last_update_ms == 1000u);
    sil_prepare_cli_capture();
    CHECK(get_apm_debug(2, help) == 0);
    CHECK(strstr(cli_capture, "apm refup") != NULL);
    CHECK(strstr(cli_capture, "apm raw") != NULL);
    CHECK(strstr(cli_capture, "apm recover") != NULL);

    sil_prepare_cli_capture();
    CHECK(get_apm_debug(2, status) == 0);
#if AMS_APM_STANDALONE_EVAL_BENCH
    CHECK(strstr(cli_capture, "APM topology:standalone_eval_1x2950 selected:CS_B") != NULL);
#else
    CHECK(strstr(cli_capture, "APM topology:final_ring_5x6830+1x2950 selected:CS_B") != NULL);
#endif
    CHECK(strstr(cli_capture, "ADVISORY_NON_GATING") != NULL);
    CHECK(strstr(cli_capture, "HV divider build:0 active:0") != NULL);

    sil_prepare_cli_capture();
    CHECK(get_apm_debug(2, sample) == 0);
    CHECK(strstr(cli_capture, "ADBMS2950 coherent I1/VB1 sample: OK") != NULL);
    CHECK(strstr(cli_capture, "rawI:-250 -2.500A") != NULL);

    fake_apm_probe_status = HAL_OK;
    prior_resync_count = fake_counter_resync_calls;
    sil_prepare_cli_capture();
    CHECK(get_apm_debug(2, sid) == 0);
    CHECK(strstr(cli_capture, "ADBMS2950 RDSID: OK") != NULL);
    CHECK(app.acc.apm.health.device_id == ADBMS2950B_DEVICE_ID);
#if AMS_APM_STANDALONE_EVAL_BENCH
    CHECK(fake_counter_resync_calls == prior_resync_count);
#else
    CHECK(fake_counter_resync_calls == prior_resync_count + 1u);
#endif

    sil_prepare_cli_capture();
    CHECK(get_apm_debug(2, refup) == 0);
    CHECK(strstr(cli_capture, "ADBMS2950 REFUP verification: OK") != NULL);

    sil_prepare_cli_capture();
    CHECK(get_apm_debug(2, config) == 0);
    CHECK(strstr(cli_capture, "ADBMS2950 config readback: OK") != NULL);

    sil_prepare_cli_capture();
    CHECK(get_apm_debug(2, flags) == 0);
    CHECK(strstr(cli_capture, "ADBMS2950 STAT+FLAG: OK") != NULL);

    sil_prepare_cli_capture();
    CHECK(get_apm_debug(2, raw) == 0);
    CHECK(strstr(cli_capture, "ADBMS2950 raw snapshot:OK valid:1") != NULL);
    CHECK(strstr(cli_capture, "APM CFGA:") != NULL);
    CHECK(strstr(cli_capture, "APM FLAG:") != NULL);

    sil_prepare_cli_capture();
    CHECK(get_apm_debug(2, redundant) == 0);
    CHECK(strstr(cli_capture, "ADBMS2950 I1/I2+VB1/VB2:OK valid:1") != NULL);

    sil_prepare_cli_capture();
    CHECK(get_apm_debug(2, eeprom) == 0);
    CHECK(strstr(cli_capture, "EEPROM 0x50:OK addrACK:1 dataACK:1") != NULL);
    CHECK(strstr(cli_capture, "postRDCOMM:") != NULL);

    sil_prepare_cli_capture();
    CHECK(get_apm_debug(3, profile_eval) == 0);
    CHECK(strstr(cli_capture, "EVAL_BASIC_50uR status:OK") != NULL);

    sil_prepare_cli_capture();
    CHECK(get_apm_debug(3, trace_off) == 0);
    CHECK(strstr(cli_capture, "SPI trace disabled") != NULL);
    sil_prepare_cli_capture();
    CHECK(get_apm_debug(3, trace_on) == 0);
    CHECK(strstr(cli_capture, "SPI trace enabled") != NULL);

    sil_prepare_cli_capture();
    CHECK(get_apm_debug(4, scope) == 0);
    CHECK(strstr(cli_capture, "scope sid requested:3 completed:3 status:OK") != NULL);

    sil_prepare_cli_capture();
    CHECK(get_apm_debug(4, scope_sample) == 0);
    CHECK(strstr(cli_capture, "scope sample requested:3 completed:3 status:OK") != NULL);
    CHECK(strstr(cli_capture, "scope range current:") != NULL);

    sil_prepare_cli_capture();
    CHECK(get_apm_debug(3, scope_bad) == 0);
    CHECK(strstr(cli_capture, "Usage: apm scope [sid|sample] [1-100]") != NULL);

    sil_prepare_cli_capture();
    CHECK(get_apm_debug(2, recover) == 0);
#if AMS_APM_STANDALONE_EVAL_BENCH
    CHECK(strstr(cli_capture, "ADBMS2950 recovery reset:1 status:OK") != NULL);
#else
    CHECK(strstr(cli_capture, "ADBMS2950 recovery reset:0 status:OK") != NULL);
#endif

    app.acc.apm.health.sample_count = 5u;
    app.acc.apm.health.unexpected_counter_reset_count = 2u;
    app.acc.apm.spi_debug.sticky_cmd_counter_mismatch_mask = 1u;
    sil_prepare_cli_capture();
    CHECK(get_apm_debug(2, clear) == 0);
    CHECK(strstr(cli_capture, "counters cleared") != NULL);

    app.adbms_scan_active = true;
    sil_prepare_cli_capture();
    CHECK(get_apm_debug(2, sample) == 0);
    CHECK(strstr(cli_capture, "apm sample refused") != NULL);
    app.adbms_scan_active = false;
}

static void test_system_sil_2950_standalone_init_ownership(void)
{
    accumulator_t acc;
    SPI_HandleTypeDef hspi;
    GPIO_TypeDef cs_a;
    GPIO_TypeDef cs_b;
    TIM_HandleTypeDef timer;
    const adbms2950_calibration_t *calibration;

    init_fake_app();
    memset(&acc, 0, sizeof(acc));
    memset(&hspi, 0, sizeof(hspi));
    memset(&cs_a, 0, sizeof(cs_a));
    memset(&cs_b, 0, sizeof(cs_b));
    memset(&timer, 0, sizeof(timer));
    accumulator_init(&acc, &hspi, &cs_a, &cs_b, 0x0002u, 0x0004u, &timer);

#if AMS_APM_STANDALONE_EVAL_BENCH
    CHECK(acc.smb_ready == false);
    CHECK(acc.smb_transport_ready == false);
    CHECK(acc.apm_ready == true);
    CHECK(acc.apm_init_status == HAL_OK);
    CHECK(acc.apm.string == STRING_B);
    CHECK(acc.apm.write_string == STRING_B);
    CHECK(fake_apm_init_string == STRING_B);
    CHECK(fake_apm_init_requested_reset == true);
    CHECK(fake_apm_init_enabled_dividers == false);
    CHECK(acc.apm.health.hv_dividers_enabled == false);
    calibration = adbms2950_calibration_get(&acc.apm);
    CHECK(calibration != NULL);
    CHECK(calibration->profile == ADBMS2950_CAL_PROFILE_EVAL_BASIC);
    CHECK(fabsf(calibration->shunt_resistance_ohm -
                ADBMS2950_EVAL_SHUNT_RESISTANCE_OHM) < 1.0e-9f);
    CHECK(!accumulator_final_ring_topology_valid(&acc));

    fake_external_counter_note_calls = 0u;
    fake_counter_resync_calls = 0u;
    fake_apm_i1_raw = 375;
    fake_apm_vb1_raw = 12000;
    CHECK(accumulator_read_apm(&acc, 250u) == 0);
    CHECK(acc.apm.health.sample_valid == true);
    CHECK(acc.apm.health.current_valid == true);
    CHECK(acc.apm.health.pack_voltage_valid == false);
    CHECK(fabsf(acc.apm.health.current_a - 3.75f) < 0.001f);
    CHECK(acc.apm.health.last_update_ms == 250u);
    CHECK(fake_external_counter_note_calls == 0u);
    CHECK(fake_counter_resync_calls == 0u);

    /* The normal periodic dispatcher must also sample the standalone APM
     * without claiming that an SMB voltage scan occurred. */
    init_fake_app();
    fake_tick = 500u;
    fake_apm_i1_raw = 425;
    app.acc.apm.health.sample_count = 0u;
    run_one_adbms_task_iteration(&app);
    CHECK(app.acc.apm.health.sample_count == 1u);
    CHECK(app.acc.apm.health.sample_valid == true);
    CHECK(fabsf(app.acc.apm.health.current_a - 4.25f) < 0.001f);
    CHECK(app.adbms_voltage_scan_attempted == false);
    CHECK(app.adbms_last_voltage_scan_ok == false);

    fake_apm_init_status = HAL_TIMEOUT;
    memset(&acc, 0, sizeof(acc));
    accumulator_init(&acc, &hspi, &cs_a, &cs_b, 0x0002u, 0x0004u, &timer);
    CHECK(acc.smb_ready == false);
    CHECK(acc.apm_ready == false);
    CHECK(acc.apm_init_status == HAL_TIMEOUT);
    CHECK(fake_apm_init_requested_reset == true);
    CHECK(fake_apm_init_enabled_dividers == false);
    fake_apm_init_status = HAL_OK;
#else
    (void)calibration;
#endif
}

static void test_system_sil_2950_final_ring_init_ownership(void)
{
    accumulator_t acc;
    SPI_HandleTypeDef hspi;
    GPIO_TypeDef cs_a;
    GPIO_TypeDef cs_b;
    TIM_HandleTypeDef timer;

    init_fake_app();
	fake_external_counter_note_calls = 0u;
	fake_external_counter_increment_total = 0u;
	fake_counter_resync_calls = 0u;
    memset(&acc, 0, sizeof(acc));
    memset(&hspi, 0, sizeof(hspi));
    memset(&cs_a, 0, sizeof(cs_a));
    memset(&cs_b, 0, sizeof(cs_b));
    memset(&timer, 0, sizeof(timer));
    accumulator_init(&acc, &hspi, &cs_a, &cs_b, 0x0002u, 0x0004u, &timer);

    CHECK(acc.smb_ready == true);
    CHECK(acc.smb.string == STRING_A);
    CHECK(acc.smb.write_string == STRING_A);
    CHECK(acc.apm_ready == true);
    CHECK(acc.apm.string == STRING_B);
    CHECK(acc.apm.write_string == STRING_B);
    CHECK(accumulator_final_ring_topology_valid(&acc));
    CHECK(fake_apm_init_string == STRING_B);
    CHECK(fake_apm_init_requested_reset == false);
    CHECK(fake_apm_init_enabled_dividers == false);
    CHECK(acc.apm.health.hv_dividers_enabled == false);
	CHECK(fake_external_counter_note_calls == 0u);
	CHECK(fake_external_counter_increment_total == 0u);
	CHECK(fake_counter_resync_calls == 1u);

    /* APM startup failure does not erase a verified SMB chain or become a
     * hidden BMS_OK gate while the path is advisory. */
    fake_apm_init_status = HAL_TIMEOUT;
    memset(&acc, 0, sizeof(acc));
    accumulator_init(&acc, &hspi, &cs_a, &cs_b, 0x0002u, 0x0004u, &timer);
    CHECK(acc.smb_ready == true);
    CHECK(acc.apm_ready == false);
    CHECK(acc.apm_init_status == HAL_TIMEOUT);
    CHECK(accumulator_final_ring_topology_valid(&acc));
    CHECK(fake_apm_init_requested_reset == false);
	CHECK(fake_counter_resync_calls == 2u);

    fake_apm_init_status = HAL_OK;
}

static void test_system_sil_final_ring_topology_corruption_fails_closed(void)
{
    init_fake_app();
    CHECK(accumulator_final_ring_topology_valid(&app.acc));

    /* A stale diagnostic that leaves the SMB driver pointed at String B must
     * not turn its five-packet subset write/read sequence into a different
     * physical device selection. */
    app.acc.apm_full_ring_awake_token = true;
    app.acc.smb.write_string = STRING_B;
    CHECK(!accumulator_final_ring_topology_valid(&app.acc));
    CHECK(accumulator_read_volt(&app.acc) == -1);
    CHECK(app.acc.apm_full_ring_awake_token == false);
    CHECK(accumulator_set_balance(&app.acc) == -1);
    CHECK(accumulator_clear_balance(&app.acc) == -1);

    app.acc.smb.write_string = STRING_A;
    app.acc.apm.string = STRING_A;
    CHECK(!accumulator_final_ring_topology_valid(&app.acc));
    CHECK(accumulator_read_apm(&app.acc, fake_tick) == -1);

    app.acc.apm.string = STRING_B;
    CHECK(accumulator_final_ring_topology_valid(&app.acc));
}

static void test_system_sil_2950_requires_successful_full_ring_scan(void)
{
	uint32_t prior_sample_count;

	init_fake_app();
	fake_external_counter_note_calls = 0u;
	fake_external_counter_increment_total = 0u;
	fake_counter_resync_calls = 0u;
	app.acc.apm.health.counter_seen = true;
	app.acc.apm.health.counter_advanced = true;
	app.acc.apm.health.sample_valid = true;
	app.acc.apm.health.current_valid = true;
	prior_sample_count = app.acc.apm.health.sample_count;

	/* ADCV reached the mixed ring, but a later cell read failed. The APM
	 * freshness epoch must still reset, while no full-ring sample token may be
	 * published and no SNAP/UNSNAP transaction may be attempted. */
	fake_adbms_read_cell_status = CELL_TIMEOUT;
	CHECK(accumulator_read_volt(&app.acc) == -1);
	CHECK(app.acc.apm.health.counter_seen == false);
	CHECK(app.acc.apm.health.counter_advanced == false);
	CHECK(app.acc.apm.health.sample_valid == false);
	CHECK(app.acc.apm.health.current_valid == false);
	CHECK(app.acc.apm_full_ring_awake_token == false);
	CHECK(accumulator_read_apm(&app.acc, 1000u) == -1);
	CHECK(app.acc.apm.health.sample_count == prior_sample_count);
	CHECK(fake_external_counter_note_calls == 0u);
	CHECK(fake_counter_resync_calls == 0u);

	/* The periodic task applies the same rule: a failed SMB scan skips the APM
	 * transaction rather than pretending every physical device was awake. */
	run_one_adbms_task_iteration(&app);
	CHECK(app.acc.apm.health.sample_count == prior_sample_count);
	CHECK(fake_external_counter_note_calls == 0u);

	/* A complete subsequent scan re-arms exactly one coordinated APM sample. */
	fake_adbms_read_cell_status = CELL_OK;
	CHECK(accumulator_read_volt(&app.acc) == 0);
	CHECK(app.acc.apm_full_ring_awake_token == true);
	CHECK(accumulator_read_apm(&app.acc, 2000u) == 0);
	CHECK(app.acc.apm_full_ring_awake_token == false);
	CHECK(app.acc.apm.health.sample_count == prior_sample_count + 1u);
	CHECK(fake_external_counter_note_calls == 1u);
	CHECK(fake_external_counter_increment_total ==
	      ADBMS2950_SHARED_COUNTER_INCREMENTS_PER_SAMPLE);
}

static void test_system_sil_combined_fault_precedence_and_reset_path(void)
{
    sil_prepare_ready_system(STATE_DISCARGE, 0.0f, 3.700f);

    for(int i = 0; i < 5; i++)
    {
        sil_run_current_sample(&app, 130.0f);
    }
    CHECK(app.current_fault_latched == true);
    CHECK(app.current_fault_latched_reason == CURRENT_FAULT_REASON_DISCHARGE_FAST_OVERCURRENT);
    CHECK(app.bms_state == false);

    sil_set_cell_voltage(&app, 1u, 1u, 4.250f);
    fake_adbms_voltage_masks_full_update();
    sil_run_voltage_sample(&app);
    CHECK(app.current_fault_latched == true);
    CHECK(app.voltage_fault_latched == true);
    CHECK(app.voltage_fault_latched_reason == VOLTAGE_FAULT_REASON_OV_SEVERE);
    CHECK(app.bms_state == false);

    sil_set_cell_voltage(&app, 1u, 1u, 3.700f);
    voltage_fault_reset_latch(&app.voltage_fault_state);
    sil_run_voltage_sample(&app);
    CHECK(app.voltage_fault == false);
    CHECK(app.current_fault == true);
    CHECK(app.bms_state == false);

    current_fault_reset_latch(&app.current_fault_state);
    for(int i = 0; i < 3; i++)
    {
        sil_run_current_sample(&app, 0.0f);
    }
    sil_run_voltage_sample(&app);
    CHECK(app.current_fault == false);
    CHECK(app.voltage_fault == false);
    CHECK(app.current_valid == true);
    CHECK(app.voltage_valid == true);
    CHECK(app.bms_state == true);
    CHECK(bms_pin_state == GPIO_PIN_SET);
}

static void test_system_sil_harsh_timeline_no_false_enable(void)
{
    init_fake_app();
    fake_tick = 0u;
    bms_pin_state = GPIO_PIN_RESET;
    app.state = STATE_START;
    sil_attach_current_adcs(&app);
    fill_nominal_pack(&app, 3.700f);
    sil_clear_voltage_history(&app);

    fake_adbms_voltage_masks_all_missing(true);
    sil_run_current_sample(&app, 0.3f);
    sil_run_voltage_sample(&app);
    CHECK(app.bms_state == false);
    CHECK(app.voltage_fault == true);

    fake_adbms_voltage_masks_full_update();
    sil_run_current_sample(&app, 0.3f);
    sil_run_voltage_sample(&app);
    CHECK(app.state == STATE_DISCARGE);
    CHECK(app.bms_state == false);
    sil_run_current_sample(&app, 0.3f);
    sil_run_voltage_sample(&app);
    CHECK(app.bms_state == true);

    fake_adbms_voltage_masks_one_missing(0u, 4u, true);
    sil_run_voltage_sample(&app);
    CHECK(app.voltage_valid == true);
    CHECK(app.voltage_read_fault == true);
    CHECK(app.voltage_read_fault_pending == true);
    CHECK(app.voltage_warning == true);
    CHECK(app.voltage_fault == true);
    CHECK(app.voltage_fault_reason == VOLTAGE_FAULT_REASON_PEC_FAILURE);
    CHECK(app.bms_state == false);

    sil_run_current_sample(&app, 250.0f);
    CHECK(app.current_fault == true);
    CHECK(app.current_fault_latched == true);
    CHECK(app.current_fault_latched_reason == CURRENT_FAULT_REASON_DISCHARGE_EXTREME);
    CHECK(app.bms_state == false);

    app.state = STATE_DISCARGE;
    current_fault_reset_latch(&app.current_fault_state);
    for(int i = 0; i < 3; i++)
    {
        sil_run_current_sample(&app, 0.0f);
    }
    fake_adbms_voltage_masks_full_update();
    sil_run_voltage_sample(&app);
    CHECK(app.current_fault == false);
    CHECK(app.voltage_fault == false);
    CHECK(app.bms_state == true);

    fake_adbms_voltage_masks_all_missing(true);
    sil_run_voltage_sample(&app);
    CHECK(app.voltage_valid == true);
    CHECK(app.voltage_read_fault_pending == true);
    CHECK(app.voltage_fault == true);
    CHECK(app.bms_state == false);
    sil_run_voltage_sample(&app);
    CHECK(app.voltage_valid == true);
    CHECK(app.voltage_read_fault_streak == 2u);
    CHECK(app.bms_state == false);
    sil_run_voltage_sample(&app);
    CHECK(app.voltage_valid == false);
    CHECK(app.voltage_fault == true);
    CHECK(app.bms_state == false);
}


static void test_system_sil_current_invalid_immediate_bms_drop_and_recovery(void)
{
    sil_prepare_ready_system(STATE_DISCARGE, 0.0f, 3.700f);
    CHECK(app.bms_state == true);
    CHECK(bms_pin_state == GPIO_PIN_SET);

    sil_run_current_adc_status(&app, HAL_TIMEOUT, HAL_OK);
    CHECK(app.current_valid == false);
    CHECK(app.current_fault == false);
    CHECK(app.current_meas_reason == CURRENT_SENSOR_REASON_ADC_READ);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);

    sil_run_current_sample(&app, 0.0f);
    CHECK(app.current_valid == true);
    CHECK(app.current_fault == false);
    CHECK(app.bms_state == false);

    fake_adbms_voltage_masks_full_update();
    sil_run_voltage_sample(&app);
    CHECK(app.voltage_valid == true);
    CHECK(app.current_valid == true);
    CHECK(app.bms_state == true);
    CHECK(bms_pin_state == GPIO_PIN_SET);
}

static void test_system_sil_hard_fault_and_corrupt_smb_config_fail_closed(void)
{
    sil_prepare_ready_system(STATE_CHARGE, 0.0f, 3.700f);
    CHECK(app.bms_state == true);

    app.fuse_fault = true;
    sil_set_cell_voltage(&app, 0u, 1u, 4.000f);
    fake_adbms_voltage_masks_full_update();
    sil_run_voltage_sample(&app);
    CHECK(app.voltage_valid == true);
    CHECK(app.voltage_fault == false);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);
    sil_expect_balancing_clear(&app);

    app.fuse_fault = false;
    fake_adbms_voltage_masks_full_update();
    sil_run_voltage_sample(&app);
    CHECK(app.bms_state == true);

    init_fake_app();
    fake_tick = 0u;
    app.state = STATE_DISCARGE;
    sil_attach_current_adcs(&app);
    fill_nominal_pack(&app, 3.700f);
    app.acc.smb.num_ics = 2;
    app.acc.smb.ics = app.acc.smb_ics;
    fake_adbms_voltage_masks_full_update();
    sil_run_current_sample(&app, 0.0f);
    sil_run_voltage_sample(&app);
    CHECK(app.current_valid == true);
    CHECK(app.voltage_valid == false);
    CHECK(app.voltage_fault == true);
    CHECK(app.voltage_fault_reason == VOLTAGE_FAULT_REASON_PARTIAL_SCAN);
    CHECK(app.voltage_updated_cell_count == (uint16_t)(2u * NCELLS));
    CHECK(app.bms_state == false);

    init_fake_app();
    fake_tick = 0u;
    app.state = STATE_DISCARGE;
    sil_attach_current_adcs(&app);
    fill_nominal_pack(&app, 3.700f);
    app.acc.smb.ics = NULL;
    fake_adbms_voltage_masks_full_update();
    sil_run_current_sample(&app, 0.0f);
    sil_run_voltage_sample(&app);
    CHECK(app.voltage_valid == false);
    CHECK(app.voltage_fault == true);
    CHECK(app.voltage_fault_reason == VOLTAGE_FAULT_REASON_PARTIAL_SCAN);
    CHECK(app.bms_state == false);
}

static void test_system_sil_voltage_threshold_exact_edges(void)
{
    sil_prepare_ready_system(STATE_CHARGE, 0.0f, 3.700f);
    sil_set_cell_voltage(&app, 0u, 0u, 4.179f);
    fake_adbms_voltage_masks_full_update();
    sil_run_voltage_sample(&app);
    CHECK(app.charge_voltage_stop == false);
    CHECK(app.overvoltage_fault == false);
    CHECK(app.voltage_fault == false);
    CHECK(app.bms_state == true);

    sil_prepare_ready_system(STATE_CHARGE, 0.0f, 3.700f);
    sil_set_cell_voltage(&app, 0u, 0u, 4.180f);
    sil_run_voltage_sample(&app);
    CHECK(app.charge_voltage_stop == true);
    CHECK(app.overvoltage_fault == false);
    CHECK(app.voltage_fault == false);
    CHECK(app.voltage_fault_reason == VOLTAGE_FAULT_REASON_CHARGE_STOP);
    CHECK(app.bms_state == true);

    sil_prepare_ready_system(STATE_CHARGE, 0.0f, 3.700f);
    sil_set_cell_voltage(&app, 0u, 0u, 4.199f);
    sil_run_voltage_sample(&app);
    CHECK(app.charge_voltage_stop == true);
    CHECK(app.overvoltage_fault == false);
    CHECK(app.voltage_fault == false);
    CHECK(app.bms_state == true);

    sil_prepare_ready_system(STATE_CHARGE, 0.0f, 3.700f);
    sil_set_cell_voltage(&app, 0u, 0u, 4.200f);
    sil_run_voltage_sample(&app);
    CHECK(app.overvoltage_fault == true);
    CHECK(app.voltage_fault_latched == true);
    CHECK(app.voltage_fault_latched_reason == VOLTAGE_FAULT_REASON_OV_HARD);
    CHECK(app.bms_state == false);

    sil_prepare_ready_system(STATE_DISCARGE, 0.0f, 3.700f);
    sil_set_cell_voltage(&app, 1u, 1u, 2.501f);
    sil_run_voltage_sample(&app);
    CHECK(app.voltage_warning == true);
    CHECK(app.undervoltage_fault == false);
    CHECK(app.voltage_fault == false);
    CHECK(app.voltage_fault_reason == VOLTAGE_FAULT_REASON_UV_SOFT);
    CHECK(app.bms_state == true);

    sil_prepare_ready_system(STATE_DISCARGE, 0.0f, 3.700f);
    sil_set_cell_voltage(&app, 1u, 1u, 2.500f);
    sil_run_voltage_sample(&app);
    CHECK(app.undervoltage_fault == true);
    CHECK(app.voltage_fault_latched == true);
    CHECK(app.voltage_fault_latched_reason == VOLTAGE_FAULT_REASON_UV_HARD);
    CHECK(app.bms_state == false);
}

static void test_system_sil_charger_disable_from_dynamic_gates(void)
{
    static CAN_HandleTypeDef hcan;

    sil_prepare_ready_system(STATE_CHARGE, 0.0f, 3.700f);
    app.board.canbus.hcan = &hcan;
    charger_init(&app.board.charger, &app.board.canbus);
    app.board.charger.last_rx_tick = fake_tick;
    sil_set_cell_voltage(&app, 0u, 0u, 4.180f);
    fake_adbms_voltage_masks_full_update();
    sil_run_voltage_sample(&app);
    CHECK(app.charge_voltage_stop == true);
    CHECK(app.bms_state == true);
    tx_count = 0u;
    tx_free_level = 3u;
    run_one_canbus_task_iteration(&app);
    CHECK(tx_count == HOST_CHARGE_CAN_FRAME_COUNT);
    CHECK(tx_log[HOST_CHARGER_FRAME_INDEX].data[4] == 1u);
    CHECK((app.board.charger.disable_reason_mask & CHARGER_DISABLE_REASON_VOLTAGE_CHARGE_STOP) != 0u);
    CHECK(app.bms_state == true);

    sil_prepare_ready_system(STATE_CHARGE, 0.0f, 3.700f);
    app.board.canbus.hcan = &hcan;
    charger_init(&app.board.charger, &app.board.canbus);
    app.board.charger.last_rx_tick = fake_tick;
    sil_run_current_sample(&app, -11.0f);
    CHECK(app.current_overcurrent_warning == true);
    CHECK(app.current_fault == false);
    CHECK(app.bms_state == true);
    tx_count = 0u;
    tx_free_level = 3u;
    run_one_canbus_task_iteration(&app);
    CHECK(tx_count == HOST_CHARGE_CAN_FRAME_COUNT);
    CHECK(tx_log[HOST_CHARGER_FRAME_INDEX].data[4] == 0u);
    CHECK(app.bms_state == true);

    sil_prepare_ready_system(STATE_CHARGE, 0.0f, 3.700f);
    app.board.canbus.hcan = &hcan;
    charger_init(&app.board.charger, &app.board.canbus);
    app.board.charger.last_rx_tick = fake_tick;
    sil_run_current_adc_status(&app, HAL_OK, HAL_TIMEOUT);
    CHECK(app.current_valid == false);
    CHECK(app.bms_state == false);
    tx_count = 0u;
    tx_free_level = 3u;
    run_one_canbus_task_iteration(&app);
    CHECK(tx_count == HOST_CHARGE_CAN_FRAME_COUNT);
    CHECK(tx_log[HOST_CHARGER_FRAME_INDEX].data[4] == 1u);
    CHECK((app.board.charger.disable_reason_mask & CHARGER_DISABLE_REASON_CURRENT_INVALID) != 0u);
    CHECK(app.bms_state == false);

    sil_prepare_ready_system(STATE_CHARGE, 0.0f, 3.700f);
    app.board.canbus.hcan = &hcan;
    charger_init(&app.board.charger, &app.board.canbus);
    app.board.charger.last_rx_tick = fake_tick;
    app.bms_state = false;
    bms_pin_state = GPIO_PIN_RESET;
    tx_count = 0u;
    tx_free_level = 3u;
    run_one_canbus_task_iteration(&app);
    CHECK(tx_count == HOST_CHARGE_CAN_FRAME_COUNT);
    CHECK(tx_log[HOST_CHARGER_FRAME_INDEX].data[4] == 1u);
    CHECK(app.board.charger.disable_reason_mask == CHARGER_DISABLE_REASON_BMS_NOT_OK);
    CHECK(app.charger_fault == false);
    CHECK(app.bms_state == false);

    sil_run_voltage_sample(&app);
    CHECK(app.bms_state == true);
    tx_count = 0u;
    tx_free_level = 3u;
    run_one_canbus_task_iteration(&app);
    CHECK(tx_log[HOST_CHARGER_FRAME_INDEX].data[4] == 0u);
    CHECK(app.board.charger.disable_reason_mask == CHARGER_DISABLE_REASON_NONE);
    CHECK(app.bms_state == true);
}

static void test_system_sil_deterministic_fault_injection_invariants(void)
{
    for(uint32_t i = 0u; i < 192u; i++)
    {
        init_fake_app();
        fake_tick = 0u;
        bms_pin_state = GPIO_PIN_RESET;
        app.state = (i % 5u == 0u) ? STATE_CHARGE :
                    (i % 5u == 1u) ? STATE_START :
                    (i % 5u == 2u) ? STATE_BALANCE : STATE_DISCARGE;
        sil_attach_current_adcs(&app);
        fill_nominal_pack(&app, 3.700f);
        sil_clear_voltage_history(&app);

        switch(i % 12u)
        {
            case 0u: sil_set_cell_voltage(&app, (uint8_t)(i % NSMBS), (uint8_t)(i % NCELLS), 4.250f); break;
            case 1u: sil_set_cell_voltage(&app, (uint8_t)(i % NSMBS), (uint8_t)(i % NCELLS), 4.200f); break;
            case 2u: sil_set_cell_voltage(&app, (uint8_t)(i % NSMBS), (uint8_t)(i % NCELLS), 4.180f); break;
            case 3u: sil_set_cell_voltage(&app, (uint8_t)(i % NSMBS), (uint8_t)(i % NCELLS), 2.300f); break;
            case 4u: sil_set_cell_voltage(&app, (uint8_t)(i % NSMBS), (uint8_t)(i % NCELLS), 2.500f); break;
            case 5u: sil_set_cell_voltage(&app, (uint8_t)(i % NSMBS), (uint8_t)(i % NCELLS), 2.800f); break;
            default: break;
        }

        if((i % 17u) == 0u)
        {
            fake_adbms_voltage_masks_all_missing(true);
        }
        else if((i % 13u) == 0u)
        {
            fake_adbms_voltage_masks_one_missing((uint8_t)(i % NSMBS), (uint8_t)(i % NCELLS), true);
        }
        else
        {
            fake_adbms_voltage_masks_full_update();
        }

        if((i % 19u) == 0u)
        {
            app.hard_fault = true;
        }
        if((i % 23u) == 0u)
        {
            app.fuse_fault = true;
        }
        if((i % 29u) == 0u)
        {
            app.charger_fault = true;
        }

        if((i % 31u) == 0u)
        {
            sil_run_current_adc_status(&app, HAL_TIMEOUT, HAL_OK);
        }
        else
        {
            float current_a;
            switch(i % 10u)
            {
                case 0u: current_a = 0.0f; break;
                case 1u: current_a = 75.0f; break;
                case 2u: current_a = 130.0f; break;
                case 3u: current_a = 260.0f; break;
                case 4u: current_a = -6.0f; break;
                case 5u: current_a = -11.0f; break;
                case 6u: current_a = -16.0f; break;
                case 7u: current_a = -35.0f; break;
                case 8u: current_a = 0.9f; break;
                default: current_a = 2.5f; break;
            }
            sil_run_current_sample(&app, current_a);
        }

        sil_run_voltage_sample(&app);

        if(app.bms_state)
        {
            CHECK(bms_pin_state == GPIO_PIN_SET);
            CHECK(app.current_valid == true);
            CHECK(app.current_fault == false);
            CHECK(app.voltage_valid == true);
            CHECK(app.voltage_fault == false);
            CHECK(app.temp_fault == false);
            CHECK(app.fuse_fault == false);
            CHECK(app.charger_fault == false);
            CHECK(app.hard_fault == false);
        }
        else
        {
            CHECK(bms_pin_state == GPIO_PIN_RESET);
        }

        if(app.voltage_fault_latched || app.current_fault_latched || app.hard_fault || app.fuse_fault)
        {
            CHECK(app.bms_state == false);
        }
        if(!app.current_valid || !app.voltage_valid)
        {
            CHECK(app.bms_state == false);
        }
    }
}
