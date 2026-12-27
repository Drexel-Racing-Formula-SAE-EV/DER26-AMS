/*
 * Author: Mahad Faisal* (2026)
 * AMS host tests: whole system: start-up garbage, seeded fuzz and concurrent faults.
 * Included by ams_host_test_runner.c, not compiled on its own.
 */

static void test_system_sil_contradictory_dhab_vs_2950_observable_non_gating(void)
{
    sil_prepare_ready_system(STATE_DISCARGE, 0.0f, 3.700f);
    app.acc.apm.current[0] = 425.0f;
    app.acc.apm.current[1] = -425.0f;
    app.acc.apm.spi_debug.enabled = true;
    app.acc.apm.spi_debug.last_status = HAL_OK;
    app.acc.apm.spi_debug.rx_count = 12u;

    sil_run_current_sample(&app, 0.0f);
    sil_run_voltage_sample(&app);
    CHECK(app.current_valid == true);
    CHECK(fabsf(app.current) < 0.05f);
    CHECK(fabsf(app.acc.apm.current[0] - app.current) > 400.0f);
    CHECK(app.acc.apm.spi_debug.rx_count == 12u);
    CHECK(app.current_fault == false);
    CHECK(app.voltage_fault == false);
    CHECK(app.bms_state == true);
    sil_assert_safety_invariants(&app, "2950_contradiction_debug_only");
}

static void test_system_sil_startup_garbage_never_enables_bms(void)
{
    uint32_t rng = 0xBADC0DEu;

    for(uint16_t iter = 0u; iter < 256u; iter++)
    {
        init_fake_app();
        fake_tick = 0u;
        bms_pin_state = GPIO_PIN_RESET;
        app.state = (iter & 1u) ? STATE_CHARGE : STATE_DISCARGE;
        sil_attach_current_adcs(&app);
        sil_clear_voltage_history(&app);

        for(uint8_t ic = 0u; ic < NSMBS; ic++)
        {
            for(uint8_t cell = 0u; cell < NCELLS; cell++)
            {
                uint32_t r = sil_rng_next(&rng);
                switch(r & 7u)
                {
                    case 0u: app.acc.smb_ics[ic].cell.c_codes[cell] = 0; break;
                    case 1u: app.acc.smb_ics[ic].cell.c_codes[cell] = INT16_MIN; break;
                    case 2u: app.acc.smb_ics[ic].cell.c_codes[cell] = code_for_volts(4.300f); break;
                    case 3u: app.acc.smb_ics[ic].cell.c_codes[cell] = code_for_volts(2.200f); break;
                    default: app.acc.smb_ics[ic].cell.c_codes[cell] = code_for_volts(3.200f + ((float)(r & 0x3FFu) / 1023.0f)); break;
                }
            }
        }

        if((iter % 3u) == 0u)
        {
            fake_adbms_voltage_masks_all_missing((iter & 4u) != 0u);
        }
        else
        {
            fake_adbms_voltage_masks_one_missing((uint8_t)(iter % NSMBS),
                                                 (uint8_t)(iter % NCELLS),
                                                 true);
        }

        if((iter % 5u) == 0u)
        {
            sil_run_current_adc_status(&app, HAL_TIMEOUT, HAL_ERROR);
        }
        else
        {
            fake_adc_set_two_read_sequence((uint16_t)(sil_rng_next(&rng) & 0x0FFFu),
                                           (uint16_t)(sil_rng_next(&rng) & 0x0FFFu));
            run_one_current_task_iteration(&app);
        }
        sil_run_voltage_sample(&app);
        CHECK(app.acc.voltage_startup_scan_complete == false);
        CHECK(app.voltage_valid == false);
        CHECK(app.bms_state == false);
        CHECK(bms_pin_state == GPIO_PIN_RESET);
        sil_assert_diagnostics_not_generic(&app, "startup_garbage");
    }
}

static void test_system_sil_long_run_seeded_fuzz_invariants(void)
{
    static CAN_HandleTypeDef hcan;
    uint32_t rng = 0x5EED1234u;
    uint32_t bms_true_seen = 0u;
    uint32_t bms_false_seen = 0u;
    uint32_t current_fault_seen = 0u;
    uint32_t voltage_fault_seen = 0u;
    uint32_t invalid_current_seen = 0u;
    uint32_t pec_voltage_seen = 0u;
    uint32_t balance_inhibit_seen = 0u;

    sil_prepare_ready_system(STATE_DISCARGE, 0.0f, 3.700f);
    sil_attach_fans(&app);
    app.board.canbus.hcan = &hcan;
    charger_init(&app.board.charger, &app.board.canbus);
    app.board.charger.last_rx_tick = fake_tick;

    for(uint32_t cycle = 0u; cycle < AMS_HOST_LONG_FUZZ_CYCLES; cycle++)
    {
        if((cycle % 125u) == 0u)
        {
            sil_prepare_ready_system(STATE_DISCARGE, 0.0f, 3.700f);
            app.board.canbus.hcan = &hcan;
            charger_init(&app.board.charger, &app.board.canbus);
            app.board.charger.last_rx_tick = fake_tick;
        }

        uint32_t r = sil_rng_next(&rng);
        app.state = (r & 0x3u) == 0u ? STATE_CHARGE :
                    (r & 0x3u) == 1u ? STATE_DISCARGE :
                    (r & 0x3u) == 2u ? STATE_START : STATE_BALANCE;
        app.board.charger.last_rx_tick = fake_tick;
        app.fuse_fault = (((r >> 8) & 0x3Fu) == 0x11u) || (((r >> 16) & 0x7Fu) == 0x22u);
        app.charger_fault = false;
        app.hard_fault = false;
        app.balance_inhibit = (((r >> 28) & 0x7u) == 0x3u);
        if(app.balance_inhibit)
        {
            app.acc.smb_ics[(r >> 1) % NSMBS].tx_cfgb.dcc = (uint16_t)(1u << ((r >> 4) % 15u));
            app.acc.smb_ics[(r >> 6) % NSMBS].PwmA.pwma[(r >> 9) % PWMA] = BALANCE_PWM_DUTY;
            app.acc.smb_ics[(r >> 11) % NSMBS].PwmB.pwmb[(r >> 14) % PWMB] = BALANCE_PWM_DUTY;
        }

        sil_write_all_cells(&app, 3.700f);
        switch((r >> 20) % 12u)
        {
            case 0u: sil_set_cell_voltage(&app, (uint8_t)(r % NSMBS), (uint8_t)((r >> 4) % NCELLS), 4.250f); break;
            case 1u: sil_set_cell_voltage(&app, (uint8_t)(r % NSMBS), (uint8_t)((r >> 4) % NCELLS), 4.200f); break;
            case 2u: sil_set_cell_voltage(&app, (uint8_t)(r % NSMBS), (uint8_t)((r >> 4) % NCELLS), 4.180f); break;
            case 3u: sil_set_cell_voltage(&app, (uint8_t)(r % NSMBS), (uint8_t)((r >> 4) % NCELLS), 2.300f); break;
            case 4u: sil_set_cell_voltage(&app, (uint8_t)(r % NSMBS), (uint8_t)((r >> 4) % NCELLS), 2.500f); break;
            case 5u: sil_set_cell_voltage(&app, (uint8_t)(r % NSMBS), (uint8_t)((r >> 4) % NCELLS), 2.800f); break;
            default: break;
        }

        if((r & 0x1Fu) == 0u)
        {
            fake_adbms_voltage_masks_all_missing(true);
        }
        else if((r & 0x0Fu) == 0u)
        {
            fake_adbms_voltage_masks_one_missing((uint8_t)(r % NSMBS),
                                                 (uint8_t)((r >> 4) % NCELLS),
                                                 true);
        }
        else
        {
            fake_adbms_voltage_masks_full_update();
        }

        uint32_t csel = (r >> 5) % 16u;
        float current_a = 0.0f;
        bool inject_adc_fail = false;
        switch(csel)
        {
            case 0u: current_a = 0.0f; break;
            case 1u: current_a = 75.0f; break;
            case 2u: current_a = 86.0f; break;
            case 3u: current_a = 130.0f; break;
            case 4u: current_a = 260.0f; break;
            case 5u: current_a = -6.0f; break;
            case 6u: current_a = -12.5f; break;
            case 7u: current_a = -16.0f; break;
            case 8u: current_a = -31.0f; break;
            case 9u: current_a = -55.0f; break;
            case 10u: current_a = 0.9f; break;
            case 11u: current_a = 2.1f; break;
            case 12u: inject_adc_fail = true; break;
            default: current_a = 0.0f; break;
        }

        uint8_t order = (uint8_t)((r >> 12) % 6u);
        for(uint8_t step = 0u; step < 4u; step++)
        {
            uint8_t op;
            static const uint8_t perms[6][4] = {
                {0u, 1u, 2u, 3u}, {0u, 2u, 1u, 3u}, {1u, 0u, 2u, 3u},
                {1u, 2u, 0u, 3u}, {2u, 0u, 1u, 3u}, {2u, 1u, 0u, 3u}
            };
            op = perms[order][step];
            if(op == 0u)
            {
                if(inject_adc_fail)
                {
                    sil_run_current_adc_status(&app, HAL_TIMEOUT, HAL_OK);
                }
                else
                {
                    sil_run_current_sample(&app, current_a);
                }
            }
            else if(op == 1u)
            {
                sil_run_voltage_sample(&app);
            }
            else if(op == 2u)
            {
                sil_run_can_charge_iteration(&app, &hcan);
            }
            else
            {
                run_one_error_task_iteration(&app);
            }
        }

        sil_assert_safety_invariants(&app, "long_run_seeded_fuzz");
        bms_true_seen += app.bms_state ? 1u : 0u;
        bms_false_seen += app.bms_state ? 0u : 1u;
        current_fault_seen += app.current_fault ? 1u : 0u;
        voltage_fault_seen += app.voltage_fault ? 1u : 0u;
        invalid_current_seen += app.current_valid ? 0u : 1u;
        pec_voltage_seen += (app.voltage_fault_reason == VOLTAGE_FAULT_REASON_PEC_FAILURE) ? 1u : 0u;
        balance_inhibit_seen += app.balance_inhibit ? 1u : 0u;
    }

    CHECK(bms_true_seen > 0u);
    CHECK(bms_false_seen > 0u);
    CHECK(current_fault_seen > 0u);
    CHECK(voltage_fault_seen > 0u);
    CHECK(invalid_current_seen > 0u);
    CHECK(pec_voltage_seen > 0u);
    CHECK(balance_inhibit_seen > 0u);
}
