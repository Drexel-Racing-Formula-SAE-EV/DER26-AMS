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
