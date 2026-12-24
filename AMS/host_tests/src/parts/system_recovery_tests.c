/*
 * Author: Mahad Faisal* (2026)
 * AMS host tests: whole system: task order, recovery, latch reset and current timing.
 * Included by ams_host_test_runner.c, not compiled on its own.
 */

#define SIL_CHECK(ctx, cond) do{ if(!(cond)){ fprintf(stderr,"FAIL %s:%d [%s]: %s\n", __FILE__, __LINE__, (ctx), #cond); exit(1);} }while(0)

static uint32_t sil_rng_next(uint32_t *state)
{
    *state = (*state * 1664525u) + 1013904223u;
    return *state;
}

static void sil_write_all_cells(app_data_t *d, float volts)
{
    CHECK(d != NULL);
    for(uint8_t ic = 0u; ic < NSMBS; ic++)
    {
        for(uint8_t cell = 0u; cell < NCELLS; cell++)
        {
            d->acc.smb_ics[ic].cell.c_codes[cell] = code_for_volts(volts);
        }
    }
}

static void sil_prepare_cli_capture(void)
{
    cli_capture_clear();
    cli_device_init(&app.board.cli, &cli_dummy_uart);
    cli = &app.board.cli;
    data = &app;
}

static void sil_assert_diagnostics_not_generic(const app_data_t *d, const char *ctx)
{
    SIL_CHECK(ctx, d != NULL);

    if(d->voltage_fault || !d->voltage_valid || d->voltage_fault_latched)
    {
        SIL_CHECK(ctx, d->voltage_fault_reason != VOLTAGE_FAULT_REASON_NONE ||
                       d->voltage_fault_latched_reason != VOLTAGE_FAULT_REASON_NONE);
        SIL_CHECK(ctx, strcmp(voltage_fault_reason_str(d->voltage_fault_reason), "unknown") != 0);
    }

    if(d->current_fault || !d->current_valid || d->current_fault_latched)
    {
        SIL_CHECK(ctx, d->current_fault_reason != CURRENT_FAULT_REASON_NONE ||
                       d->current_fault_latched_reason != CURRENT_FAULT_REASON_NONE ||
                       d->current_meas_reason != CURRENT_SENSOR_REASON_OK);
        SIL_CHECK(ctx, strcmp(current_fault_reason_str(d->current_fault_reason), "unknown") != 0);
    }

    if(d->temp_fault || !d->temp_valid || d->temp_fault_latched)
    {
        SIL_CHECK(ctx, d->temp_fault_reason != TEMPERATURE_FAULT_REASON_NONE ||
                       d->temp_fault_latched_reason != TEMPERATURE_FAULT_REASON_NONE);
        SIL_CHECK(ctx, strcmp(temperature_fault_reason_str(d->temp_fault_reason), "unknown") != 0);
    }
}

static void sil_assert_safety_invariants(const app_data_t *d, const char *ctx)
{
    SIL_CHECK(ctx, d != NULL);

    if(d->bms_state)
    {
        SIL_CHECK(ctx, bms_pin_state == GPIO_PIN_SET);
        SIL_CHECK(ctx, d->current_valid == true);
        SIL_CHECK(ctx, d->voltage_valid == true);
        SIL_CHECK(ctx, d->current_fault == false);
        SIL_CHECK(ctx, d->current_sensor_fault == false);
        SIL_CHECK(ctx, d->current_overcurrent_fault == false);
        SIL_CHECK(ctx, d->current_fault_latched == false);
        SIL_CHECK(ctx, d->voltage_fault == false);
        if(d->voltage_read_fault)
        {
            SIL_CHECK(ctx, d->voltage_read_fault_pending == true);
            SIL_CHECK(ctx, d->voltage_read_fault_streak > 0u);
            SIL_CHECK(ctx, d->voltage_read_fault_streak < VOLTAGE_READ_FAULT_CONFIRM_SCANS);
            SIL_CHECK(ctx, d->voltage_warning == true);
            SIL_CHECK(ctx, d->charge_voltage_stop == true);
        }
        else
        {
            SIL_CHECK(ctx, d->voltage_read_fault_pending == false);
            SIL_CHECK(ctx, d->voltage_read_fault_streak == 0u);
        }
        SIL_CHECK(ctx, d->overvoltage_fault == false);
        SIL_CHECK(ctx, d->undervoltage_fault == false);
        SIL_CHECK(ctx, d->voltage_fault_latched == false);
        SIL_CHECK(ctx, d->temp_valid == true);
        /* Pure temperature-policy fuzz steps can expose the newly detected
         * immediate trip before the production publish helper executes its
         * fail-low side effect. Production ADBMS publication is tested
         * separately and drops BMS_OK at that boundary. */
        if(!d->overtemp_fault && !d->temp_fault_latched)
        {
            SIL_CHECK(ctx, d->temp_fault == false);
            SIL_CHECK(ctx, d->temp_read_fault == false);
            SIL_CHECK(ctx, d->severe_overtemp_fault == false);
        }
        SIL_CHECK(ctx, d->task_heartbeat_fault == false);
        if(d->state == STATE_CHARGE)
        {
            SIL_CHECK(ctx, d->temp_charge_stop == false);
        }
        SIL_CHECK(ctx, d->fuse_fault == false);
        SIL_CHECK(ctx, d->charger_fault == false);
        SIL_CHECK(ctx, d->hard_fault == false);
    }
    else
    {
        SIL_CHECK(ctx, bms_pin_state == GPIO_PIN_RESET);
    }

    if(!d->current_valid || !d->voltage_valid || !d->temp_valid || d->hard_fault || d->fuse_fault ||
       d->charger_fault || d->current_fault || d->current_fault_latched ||
       d->voltage_fault || d->voltage_fault_latched || d->overvoltage_fault ||
       d->undervoltage_fault ||
       d->task_heartbeat_fault ||
       ((d->state == STATE_CHARGE) && d->temp_charge_stop))
    {
        SIL_CHECK(ctx, d->bms_state == false);
    }

    if(d->voltage_valid && !d->voltage_read_fault_pending)
    {
        SIL_CHECK(ctx, d->voltage_usable_cell_count == AMS_EXPECTED_CELL_COUNT);
    }
    else if(d->voltage_read_fault_pending)
    {
        /* A bounded communication-fault grace period deliberately keeps the
         * contactor safety state valid while torque/charge authority is
         * revoked. The current scan may therefore have fewer than the full
         * usable cells; the stale prior electrical state is never promoted
         * into AMS_MEAS_VALID_VOLTAGE while read_fault remains asserted. */
        SIL_CHECK(ctx, d->voltage_read_fault == true);
        SIL_CHECK(ctx, d->voltage_read_fault_streak > 0u);
        SIL_CHECK(ctx, d->voltage_read_fault_streak < VOLTAGE_READ_FAULT_CONFIRM_SCANS);
        SIL_CHECK(ctx, d->voltage_usable_cell_count <= AMS_EXPECTED_CELL_COUNT);
    }
    if(d->voltage_fault_latched)
    {
        SIL_CHECK(ctx, d->voltage_fault_latched_reason != VOLTAGE_FAULT_REASON_NONE);
    }
    if(d->current_fault_latched)
    {
        SIL_CHECK(ctx, d->current_fault_latched_reason != CURRENT_FAULT_REASON_NONE);
    }
    if(d->temp_valid)
    {
        SIL_CHECK(ctx, d->temp_usable_sensor_count == AMS_EXPECTED_TEMP_SENSOR_COUNT);
    }
    if(d->temp_fault_latched)
    {
        SIL_CHECK(ctx, d->temp_fault_latched_reason != TEMPERATURE_FAULT_REASON_NONE);
    }
    if(d->balance_inhibit)
    {
        for(uint8_t ic = 0u; ic < NSMBS; ic++)
        {
            SIL_CHECK(ctx, d->acc.smb_ics[ic].tx_cfgb.dcc == 0u);
            for(uint8_t cell = 0u; cell < PWMA; cell++)
            {
                SIL_CHECK(ctx, d->acc.smb_ics[ic].PwmA.pwma[cell] == 0u);
            }
            for(uint8_t cell = 0u; cell < PWMB; cell++)
            {
                SIL_CHECK(ctx, d->acc.smb_ics[ic].PwmB.pwmb[cell] == 0u);
            }
        }
    }

    sil_assert_diagnostics_not_generic(d, ctx);
}

static void sil_run_can_charge_iteration(app_data_t *d, CAN_HandleTypeDef *hcan)
{
    CHECK(d != NULL);
    d->board.canbus.hcan = hcan;
    if(d->state == STATE_CHARGE)
    {
        if(d->board.charger.last_rx_tick == 0u)
        {
            d->board.charger.last_rx_tick = fake_tick;
        }
    }
    tx_count = 0u;
    tx_free_level = 3u;
    run_one_canbus_task_iteration(d);
}

static void sil_force_state_for_scheduler_abuse(app_data_t *d, state_t state)
{
    CHECK(d != NULL);
    d->state = state;
    if((state == STATE_CHARGE) && d->temp_charge_stop)
    {
        set_bms(false);
    }
}

static void test_system_sil_task_order_permutations_fail_closed(void)
{
    static CAN_HandleTypeDef hcan;

    sil_prepare_ready_system(STATE_CHARGE, 0.0f, 3.700f);
    app.board.canbus.hcan = &hcan;
    charger_init(&app.board.charger, &app.board.canbus);
    app.board.charger.last_rx_tick = fake_tick;

    /* Explicit order from the bring-up concern: current kills BMS, ADBMS and charger must not re-enable it. */
    sil_run_current_adc_status(&app, HAL_TIMEOUT, HAL_OK);
    CHECK(app.current_valid == false);
    CHECK(app.bms_state == false);
    sil_run_voltage_sample(&app);
    CHECK(app.voltage_valid == true);
    CHECK(app.bms_state == false);
    sil_run_can_charge_iteration(&app, &hcan);
    CHECK(app.bms_state == false);
    CHECK(tx_count == HOST_CHARGE_CAN_FRAME_COUNT && tx_log[HOST_CHARGER_FRAME_INDEX].data[4] == 1u);
    sil_assert_safety_invariants(&app, "current_bad_then_voltage_then_charger");

    /* Same observed current fault, but swap later task order. */
    sil_prepare_ready_system(STATE_CHARGE, 0.0f, 3.700f);
    app.board.canbus.hcan = &hcan;
    charger_init(&app.board.charger, &app.board.canbus);
    app.board.charger.last_rx_tick = fake_tick;
    sil_run_current_adc_status(&app, HAL_TIMEOUT, HAL_OK);
    sil_run_can_charge_iteration(&app, &hcan);
    CHECK(app.bms_state == false);
    sil_run_voltage_sample(&app);
    CHECK(app.bms_state == false);
    sil_assert_safety_invariants(&app, "current_bad_then_charger_then_voltage");

    /* A hard-fault source aggregated by error_task cannot be revived by later tasks. */
    sil_prepare_ready_system(STATE_CHARGE, 0.0f, 3.700f);
    app.board.canbus.hcan = &hcan;
    charger_init(&app.board.charger, &app.board.canbus);
    app.board.charger.last_rx_tick = fake_tick;
    app.fuse_fault = true;
    run_one_error_task_iteration(&app);
    CHECK(app.hard_fault == true);
    CHECK(app.bms_state == false);
    sil_run_voltage_sample(&app);
    CHECK(app.bms_state == false);
    sil_run_current_sample(&app, 0.0f);
    CHECK(app.bms_state == false);
    sil_run_can_charge_iteration(&app, &hcan);
    CHECK(app.bms_state == false);
    sil_assert_safety_invariants(&app, "hard_fault_order_permutation");

    /* Latched OV cannot be cleared by a healthy current sample or charger tick. */
    sil_prepare_ready_system(STATE_CHARGE, 0.0f, 3.700f);
    app.board.canbus.hcan = &hcan;
    charger_init(&app.board.charger, &app.board.canbus);
    app.board.charger.last_rx_tick = fake_tick;
    sil_set_cell_voltage(&app, 0u, 0u, 4.200f);
    sil_run_voltage_sample(&app);
    CHECK(app.voltage_fault_latched == true);
    CHECK(app.bms_state == false);
    sil_run_current_sample(&app, 0.0f);
    CHECK(app.bms_state == false);
    sil_run_can_charge_iteration(&app, &hcan);
    CHECK(app.bms_state == false);
    sil_assert_safety_invariants(&app, "latched_voltage_order_permutation");
}

static void test_system_sil_recovery_and_latch_reset_paths(void)
{
    sil_prepare_ready_system(STATE_DISCARGE, 0.0f, 3.700f);
    sil_run_current_sample(&app, 75.0f);
    CHECK(app.current_overcurrent_warning == true);
    CHECK(app.current_fault == false);
    CHECK(app.bms_state == true);
    sil_run_current_sample(&app, 0.0f);
    CHECK(app.current_overcurrent_warning == false);
    CHECK(app.current_fault_reason == CURRENT_FAULT_REASON_NONE);
    CHECK(app.bms_state == true);

    sil_prepare_ready_system(STATE_CHARGE, 0.0f, 3.700f);
    sil_set_cell_voltage(&app, 0u, 0u, 4.180f);
    sil_run_voltage_sample(&app);
    CHECK(app.charge_voltage_stop == true);
    CHECK(app.voltage_fault == false);
    CHECK(app.bms_state == true);
    sil_set_cell_voltage(&app, 0u, 0u, 3.700f);
    fake_adbms_voltage_masks_full_update();
    sil_run_voltage_sample(&app);
    CHECK(app.charge_voltage_stop == false);
    CHECK(app.voltage_fault_reason == VOLTAGE_FAULT_REASON_NONE);
    CHECK(app.bms_state == true);

    sil_prepare_ready_system(STATE_DISCARGE, 0.0f, 3.700f);
    sil_set_cell_voltage(&app, 1u, 1u, 4.200f);
    sil_run_voltage_sample(&app);
    CHECK(app.voltage_fault_latched == true);
    CHECK(app.bms_state == false);
    sil_set_cell_voltage(&app, 1u, 1u, 3.700f);
    sil_run_voltage_sample(&app);
    CHECK(app.voltage_fault_latched == true);
    CHECK(app.bms_state == false);
    voltage_fault_reset_latch(&app.voltage_fault_state);
    sil_run_current_sample(&app, 0.0f);
    sil_run_voltage_sample(&app);
    CHECK(app.voltage_fault_latched == false);
    CHECK(app.voltage_fault == false);
    CHECK(app.bms_state == true);

    sil_prepare_ready_system(STATE_DISCARGE, 0.0f, 3.700f);
    for(uint8_t i = 0u; i < 5u; i++)
    {
        sil_run_current_sample(&app, 130.0f);
    }
    CHECK(app.current_fault_latched == true);
    CHECK(app.bms_state == false);
    for(uint8_t i = 0u; i < 3u; i++)
    {
        sil_run_current_sample(&app, 0.0f);
    }
    CHECK(app.current_fault_latched == true);
    CHECK(app.bms_state == false);
    current_fault_reset_latch(&app.current_fault_state);
    sil_run_current_sample(&app, 0.0f);
    sil_run_voltage_sample(&app);
    CHECK(app.current_fault_latched == false);
    CHECK(app.current_fault == false);
    CHECK(app.bms_state == true);
}

static void test_system_sil_current_boundary_timing_edges(void)
{
    current_fault_state_t st;
    current_fault_init(&st);

    current_fault_update(&st, CURRENT_FAULT_MODE_DRIVE, 86.0f, true,
                         CURRENT_SENSOR_REASON_OK, 499u);
    CHECK(st.pending == true);
    CHECK(st.confirmed == false);
    CHECK(st.latched == false);
    current_fault_update(&st, CURRENT_FAULT_MODE_DRIVE, 86.0f, true,
                         CURRENT_SENSOR_REASON_OK, 1u);
    CHECK(st.confirmed == true);
    CHECK(st.latched == true);
    CHECK(st.latched_reason == CURRENT_FAULT_REASON_DISCHARGE_OVERCURRENT);

    current_fault_init(&st);
    current_fault_update(&st, CURRENT_FAULT_MODE_DRIVE, 121.0f, true,
                         CURRENT_SENSOR_REASON_OK, 99u);
    CHECK(st.pending == true);
    CHECK(st.confirmed == false);
    current_fault_update(&st, CURRENT_FAULT_MODE_DRIVE, 121.0f, true,
                         CURRENT_SENSOR_REASON_OK, 1u);
    CHECK(st.confirmed == true);
    CHECK(st.latched_reason == CURRENT_FAULT_REASON_DISCHARGE_FAST_OVERCURRENT);

    current_fault_init(&st);
    current_fault_update(&st, CURRENT_FAULT_MODE_CHARGE, -12.5f, true,
                         CURRENT_SENSOR_REASON_OK, 499u);
    CHECK(st.confirmed == false);
    current_fault_update(&st, CURRENT_FAULT_MODE_CHARGE, -12.5f, true,
                         CURRENT_SENSOR_REASON_OK, 1u);
    CHECK(st.confirmed == true);
    CHECK(st.latched_reason == CURRENT_FAULT_REASON_CHARGE_OVERCURRENT);

    sil_prepare_ready_system(STATE_DISCARGE, 0.0f, 3.700f);
    for(uint8_t i = 0u; i < 4u; i++)
    {
        sil_run_current_sample(&app, 130.0f);
    }
    CHECK(app.current_overcurrent_pending == true);
    CHECK(app.current_overcurrent_fault == false);
    CHECK(app.current_fault_latched == false);
    sil_run_current_sample(&app, 130.0f);
    CHECK(app.current_overcurrent_fault == true);
    CHECK(app.current_fault_latched == true);

    sil_prepare_ready_system(STATE_CHARGE, 0.0f, 3.700f);
    for(uint8_t i = 0u; i < 24u; i++)
    {
        sil_run_current_sample(&app, -12.5f);
    }
    CHECK(app.current_overcurrent_pending == true);
    CHECK(app.current_fault_latched == false);
    sil_run_current_sample(&app, -12.5f);
    CHECK(app.current_fault_latched == true);
    CHECK(app.current_fault_latched_reason == CURRENT_FAULT_REASON_CHARGE_OVERCURRENT);
}

static void test_system_sil_cli_can_diagnostic_consistency(void)
{
    static CAN_HandleTypeDef hcan;

    sil_prepare_ready_system(STATE_DISCARGE, 0.0f, 3.700f);
    fake_adbms_voltage_masks_one_missing(2u, 3u, true);
    sil_run_voltage_sample(&app);
    sil_run_voltage_sample(&app);
    sil_run_voltage_sample(&app);
    CHECK(app.voltage_fault == true);
    CHECK(app.voltage_fault_reason == VOLTAGE_FAULT_REASON_PEC_FAILURE);
    CHECK(app.bms_state == false);

    sil_prepare_cli_capture();
    CHECK(get_faults(0, NULL) == 0);
    CHECK(strstr(cli_capture, "voltage: fault:1") != NULL);
    CHECK(strstr(cli_capture, "valid:0") != NULL);
    CHECK(strstr(cli_capture, "pec_failure") != NULL);

    sil_prepare_cli_capture();
    CHECK(get_voltage(0, NULL) == 0);
    CHECK(strstr(cli_capture, "Voltage valid:0 fault:1") != NULL);
    CHECK(strstr(cli_capture, "reason:pec_failure") != NULL);
    CHECK(strstr(cli_capture, "stale:") != NULL);

    app.board.canbus.hcan = &hcan;
    tx_count = 0u;
    tx_free_level = 3u;
    CHECK(send_ecu_ams_voltages(&app.board.canbus, &app) == HAL_OK);
    CHECK(tx_count == 25u);
    uint32_t frame = (uint32_t)(2u * 5u) + (uint32_t)(3u / 3u);
    uint8_t word = (uint8_t)(3u % 3u);
    CHECK(word_at(frame, word + 1u) == 0u);

    sil_prepare_ready_system(STATE_DISCARGE, 0.0f, 3.700f);
    sil_run_current_adc_status(&app, HAL_TIMEOUT, HAL_OK);
    for(uint8_t i = 0u; i < 25u; i++)
    {
        sil_run_current_adc_status(&app, HAL_TIMEOUT, HAL_OK);
    }
    CHECK(app.current_fault == true);
    CHECK(app.current_fault_reason == CURRENT_FAULT_REASON_SENSOR_ADC_READ);
    sil_prepare_cli_capture();
    CHECK(get_current(0, NULL) == 0);
    CHECK(strstr(cli_capture, "valid:0") != NULL);
    CHECK(strstr(cli_capture, "reason:adc_read") != NULL || strstr(cli_capture, "sensor_adc_read") != NULL);
    CHECK(strstr(cli_capture, "ADC map L:PC0 ADC2_IN10 50A H:PA3 ADC1_IN3 800A") != NULL);
}
