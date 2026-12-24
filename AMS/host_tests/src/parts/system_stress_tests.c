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

static void test_system_sil_concurrent_heartbeat_starvation_and_recovery(void)
{
    sil_prepare_ready_system(STATE_DISCARGE, 0.0f, 3.700f);

    for(uint16_t i = 0u; i < 180u; i++)
    {
        sil_run_current_sample(&app, 0.0f);
    }
    CHECK(app.current_valid == true);
    CHECK(app.bms_state == true);

    run_one_error_task_iteration(&app);
    CHECK(app.task_heartbeat_fault == true);
    CHECK((app.heartbeat_stale_mask & AMS_HEARTBEAT_BIT(AMS_HEARTBEAT_ADBMS)) != 0u);
    CHECK((app.heartbeat_stale_mask & AMS_HEARTBEAT_BIT(AMS_HEARTBEAT_TEMP)) != 0u);
    CHECK((app.heartbeat_stale_mask & AMS_HEARTBEAT_BIT(AMS_HEARTBEAT_CAN)) != 0u);
    CHECK((app.heartbeat_stale_mask & AMS_HEARTBEAT_BIT(AMS_HEARTBEAT_CURRENT)) == 0u);
    CHECK(app.bms_state == false);
    sil_assert_safety_invariants(&app, "heartbeat_starved_current_only");

    fake_adbms_voltage_masks_full_update();
    sil_run_voltage_sample(&app);
    CHECK(app.task_heartbeat_fault == false);
    CHECK(app.voltage_valid == true);
    CHECK(app.temp_valid == true);
    /* The safety supervisor now owns assertion and is evaluated after this
     * simulated ADBMS publish, so readiness recovers in one supervisor pass. */
    CHECK(app.bms_state == true);

    run_one_error_task_iteration(&app);
    CHECK(app.hard_fault == false);
    CHECK(app.task_heartbeat_fault == false);
    CHECK(app.bms_state == true);

    sil_run_voltage_sample(&app);
    CHECK(app.bms_state == true);
    sil_assert_safety_invariants(&app, "heartbeat_recovered_after_adbms");

    sil_mark_all_heartbeats_alive(&app);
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
    CHECK(app.hard_fault == false);
    CHECK(app.bms_state == true);
    sil_assert_safety_invariants(&app, "logger_heartbeat_starved_only");
}

static void sil_transition_out_of_charge_after_charger_commit(void)
{
    taskENTER_CRITICAL();
    set_bms(false);
    CHECK(ams_state_transition_begin(&app,
                                     STATE_DISCARGE,
                                     AMS_STATE_TRANSITION_SERVICE_COMMAND,
                                     fake_tick) == AMS_STATE_TRANSITION_APPLIED);
    ams_state_transition_finish(&app);
    taskEXIT_CRITICAL();
}

static void test_system_sil_charger_enable_revalidated_at_hw_load(void)
{
    static CAN_HandleTypeDef hcan;

    init_fake_app();
    charger_init(&app.board.charger, &app.board.canbus);
    app.board.canbus.hcan = &hcan;
    app.state = STATE_CHARGE;
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    tx_count = 0u;
    tx_free_level = 3u;

    /* Reproduce a higher-priority supervisor transition after the charger
     * generation is committed but before canbus_tx_kick() loads it into bxCAN.
     * A stale CHARGE decision must be converted into a zero-demand disable at
     * the actual hardware-load boundary. */
    critical_exit_hook = sil_transition_out_of_charge_after_charger_commit;
    CHECK(canbus_publish_charger_command(
              &app.board.canbus, 0u, CANBUS_TX_TAG_CHARGER_NORMAL,
              (uint16_t)(CHARGE_MAX_VOLTAGE * 10.0f),
              (uint16_t)(CHARGE_MAX_CURRENT * 10.0f), false) == HAL_OK);

    CHECK(app.state == STATE_DISCARGE);
    CHECK(app.board.charger.shutdown_pending == true);
    CHECK(tx_count >= 1u);
    CHECK(tx_log[0].extid == CCS_CANBUS_ID);
    CHECK(word_at(0u, 0u) == 0u);
    CHECK(word_at(0u, 1u) == 0u);
    CHECK(tx_log[0].data[4] == CHARGER_CMD_DISABLE);
    CHECK(app.bms_state == false);
}

static void test_system_sil_concurrent_charger_tx_recovery_ordering(void)
{
    static CAN_HandleTypeDef hcan;

    sil_prepare_ready_system(STATE_CHARGE, 0.0f, 3.700f);
    app.board.canbus.hcan = &hcan;
    charger_init(&app.board.charger, &app.board.canbus);
    app.board.charger.last_rx_tick = fake_tick;

    fake_can_add_tx_status = HAL_ERROR;
    sil_run_can_charge_iteration(&app, &hcan);
    CHECK(app.board.charger.tx_fail == true);
    CHECK(app.board.charger.last_tx_status == HAL_ERROR);
    CHECK(app.board.charger.tx_fail_count == 1u);
    CHECK(app.canbus_fault == true);
    CHECK(app.charger_fault == true);
    CHECK(app.bms_state == false);
    sil_assert_safety_invariants(&app, "charger_tx_fail_drops_bms");

    fake_can_add_tx_status = HAL_OK;
    sil_run_voltage_sample(&app);
    CHECK(app.bms_state == false);
    CHECK(app.charger_fault == true);

    sil_run_can_charge_iteration(&app, &hcan);
    CHECK(app.board.charger.tx_fail == false);
    CHECK(app.board.charger.last_tx_status == HAL_OK);
    CHECK(app.charger_fault == true);
    CHECK(app.bms_state == false);
    CHECK(tx_log[HOST_CHARGER_FRAME_INDEX].data[4] == CHARGER_CMD_DISABLE);
    sil_assert_safety_invariants(&app, "charger_tx_first_success_still_conservative");

    sil_run_voltage_sample(&app);
    CHECK(app.bms_state == false);
    sil_run_can_charge_iteration(&app, &hcan);
    CHECK(app.charger_fault == false);
    CHECK(app.bms_state == false);
    CHECK(tx_log[HOST_CHARGER_FRAME_INDEX].data[4] == CHARGER_CMD_DISABLE);

    sil_run_voltage_sample(&app);
    CHECK(app.bms_state == true);
    sil_assert_safety_invariants(&app, "charger_tx_recovered_after_fault_clear");

    /* CAN soft-fault recovery is time-based and must not accidentally depend
     * on the selected ADBMS scan profile. */
    fake_tick = app.can_last_error_tick + AMS_CAN_ERROR_SOFT_HOLD_MS + 1u;
    app.board.charger.last_rx_tick = fake_tick;
    sil_run_can_charge_iteration(&app, &hcan);
    CHECK(app.charger_fault == false);
    CHECK(app.canbus_fault == false);
    CHECK(tx_log[HOST_CHARGER_FRAME_INDEX].data[4] == CHARGER_CMD_ENABLE);
    CHECK(app.bms_state == true);
    sil_assert_safety_invariants(&app, "charger_tx_enable_after_recovery");
}

static void test_system_sil_concurrent_seeded_scheduler_abuse(void)
{
    static CAN_HandleTypeDef hcan;
    uint32_t rng = 0xC0A11E57u;
    uint32_t bms_true_seen = 0u;
    uint32_t bms_false_seen = 0u;
    uint32_t heartbeat_fault_seen = 0u;
    uint32_t canbus_fault_seen = 0u;
    uint32_t temp_fault_seen = 0u;
    uint32_t fan_max_seen = 0u;
    uint32_t charger_tx_fail_seen = 0u;

    sil_prepare_ready_system(STATE_DISCARGE, 0.0f, 3.700f);
    app.board.canbus.hcan = &hcan;
    charger_init(&app.board.charger, &app.board.canbus);
    app.board.charger.last_rx_tick = fake_tick;

    for(uint32_t cycle = 0u; cycle < AMS_HOST_CONCURRENT_FUZZ_CYCLES; cycle++)
    {
        if((cycle % 125u) == 0u)
        {
            sil_prepare_ready_system((cycle & 0x80u) ? STATE_CHARGE : STATE_DISCARGE, 0.0f, 3.700f);
            sil_attach_fans(&app);
            app.board.canbus.hcan = &hcan;
            charger_init(&app.board.charger, &app.board.canbus);
            app.board.charger.last_rx_tick = fake_tick;
            fake_can_add_tx_status = HAL_OK;
            tx_free_level = 3u;
        }

        uint32_t r = sil_rng_next(&rng);
        if((r & 0x1Fu) == 0u)
        {
            sil_force_state_for_scheduler_abuse(&app, STATE_CHARGE);
        }
        else if((r & 0x1Fu) == 1u)
        {
            sil_force_state_for_scheduler_abuse(&app, STATE_DISCARGE);
        }
        else if((r & 0x3Fu) == 2u)
        {
            sil_force_state_for_scheduler_abuse(&app, STATE_BALANCE);
        }

        if((r & 0x7Fu) == 0x24u)
        {
            app.board.charger.last_rx_tick = fake_tick - (CHARGER_RX_TIMEOUT_MS + 1u);
        }
        else if(app.state == STATE_CHARGE)
        {
            app.board.charger.last_rx_tick = fake_tick;
        }

        if((r & 0xFFu) == 0x5Au)
        {
            app.fuse_fault = true;
        }
        else if((cycle % 125u) == 1u)
        {
            app.fuse_fault = false;
        }

        switch((r >> 8) % 8u)
        {
            case 0u: sil_set_all_temps(&app, 25.0f, (1UL << NTEMPS) - 1UL); break;
            case 1u: sil_set_all_temps(&app, 50.0f, (1UL << NTEMPS) - 1UL); break;
            case 2u: sil_set_all_temps(&app, 61.0f, (1UL << NTEMPS) - 1UL); break;
            case 3u: sil_set_all_temps(&app, 25.0f, 0u); break;
            default: break;
        }
        if((app.state == STATE_CHARGE) &&
           (app.temp_charge_stop || app.temp_fault || !app.temp_valid))
        {
            set_bms(false);
        }

        sil_write_all_cells(&app, 3.700f);
        switch((r >> 12) % 10u)
        {
            case 0u: sil_set_cell_voltage(&app, (uint8_t)(r % NSMBS), (uint8_t)((r >> 4) % NCELLS), 4.200f); break;
            case 1u: sil_set_cell_voltage(&app, (uint8_t)(r % NSMBS), (uint8_t)((r >> 4) % NCELLS), 2.500f); break;
            case 2u: sil_set_cell_voltage(&app, (uint8_t)(r % NSMBS), (uint8_t)((r >> 4) % NCELLS), 4.180f); break;
            default: break;
        }

        if((r & 0x3Fu) == 0x11u)
        {
            fake_adbms_voltage_masks_all_missing(true);
        }
        else if((r & 0x1Fu) == 0x0Cu)
        {
            fake_adbms_voltage_masks_one_missing((uint8_t)(r % NSMBS),
                                                 (uint8_t)((r >> 4) % NCELLS),
                                                 true);
        }
        else
        {
            fake_adbms_voltage_masks_full_update();
        }

        uint8_t op = (uint8_t)((r >> 20) % 8u);
        if(op == 0u)
        {
            float current_a;
            switch((r >> 24) % 8u)
            {
                case 0u: current_a = 0.0f; break;
                case 1u: current_a = 75.0f; break;
                case 2u: current_a = 130.0f; break;
                case 3u: current_a = 260.0f; break;
                case 4u: current_a = -6.0f; break;
                case 5u: current_a = -12.5f; break;
                case 6u: current_a = -31.0f; break;
                default: current_a = -55.0f; break;
            }
            sil_run_current_sample(&app, current_a);
        }
        else if(op == 1u)
        {
            sil_run_current_adc_status(&app,
                                       ((r >> 3) & 1u) ? HAL_TIMEOUT : HAL_OK,
                                       ((r >> 4) & 1u) ? HAL_ERROR : HAL_OK);
        }
        else if(op == 2u)
        {
            sil_run_voltage_sample(&app);
        }
        else if(op == 3u)
        {
            fake_can_add_tx_status = ((r >> 5) & 1u) ? HAL_ERROR : HAL_OK;
            tx_free_level = ((r >> 6) & 1u) ? 0u : 3u;
            sil_run_can_charge_iteration(&app, &hcan);
            if(fake_can_add_tx_status != HAL_OK || tx_free_level == 0u)
            {
                charger_tx_fail_seen += (app.state == STATE_CHARGE) ? 1u : 0u;
            }
            fake_can_add_tx_status = HAL_OK;
            tx_free_level = 3u;
        }
        else if(op == 4u)
        {
            run_one_error_task_iteration(&app);
        }
        else if(op == 5u)
        {
            run_one_fan_task_iteration(&app);
        }
        else if(op == 6u)
        {
            fake_tick += (r & 1u) ? (AMS_HEARTBEAT_CURRENT_TIMEOUT_MS + 1u) :
                                    (AMS_HEARTBEAT_CAN_TIMEOUT_MS + 1u);
            run_one_error_task_iteration(&app);
        }
        else
        {
            sil_run_voltage_sample(&app);
            run_one_error_task_iteration(&app);
        }

        sil_assert_safety_invariants(&app, "concurrent_seeded_scheduler_abuse");
        bms_true_seen += app.bms_state ? 1u : 0u;
        bms_false_seen += app.bms_state ? 0u : 1u;
        heartbeat_fault_seen += app.task_heartbeat_fault ? 1u : 0u;
        canbus_fault_seen += app.canbus_fault ? 1u : 0u;
        temp_fault_seen += app.temp_fault ? 1u : 0u;
        fan_max_seen += (app.fan_state && (app.board.fans[0].duty_cycle >= 99.9f)) ? 1u : 0u;
    }

    fake_can_add_tx_status = HAL_OK;
    tx_free_level = 3u;

    CHECK(bms_true_seen > 0u);
    CHECK(bms_false_seen > 0u);
    CHECK(heartbeat_fault_seen > 0u);
    CHECK(canbus_fault_seen > 0u);
    CHECK(temp_fault_seen > 0u);
    CHECK(fan_max_seen > 0u);
    CHECK(charger_tx_fail_seen > 0u);
}
