/*
 * Author: Mahad Faisal* (2026)
 * AMS host tests: fault matrix and voltage fault limits.
 * Included by ams_host_test_runner.c, not compiled on its own.
 */

static void test_fault_matrix_extra(void){
    static CAN_HandleTypeDef hcan;
    static ADC_HandleTypeDef adc1;

    // 1) Overvoltage must hard-disable BMS and clear balancing.
    init_fake_app(); fill_nominal_pack(&app, 3.700f); app.state=STATE_CHARGE; app.current_valid=true; app.bms_state=true; bms_pin_state=GPIO_PIN_SET; app.acc.smb_ics[1].cell.c_codes[4]=code_for_volts(4.250f);
    run_one_adbms_task_iteration(&app);
    CHECK(app.voltage_fault == true); CHECK(app.bms_state == false); CHECK(bms_pin_state == GPIO_PIN_RESET);
    sil_expect_balancing_clear(&app);

    // 1b) Failure to clear an actually-active balance plan before voltage
    // measurement must fail closed. A durable-zero idle state intentionally
    // performs no redundant clear on every scan in v0.5.0.
    init_fake_app(); fill_nominal_pack(&app, 3.700f); app.state=STATE_CHARGE; app.current_valid=true; app.bms_state=true; bms_pin_state=GPIO_PIN_SET; app.adbms_balance_active=true; app.acc.smb_ics[0].tx_cfgb.dcc=0x0001u; app.acc.last_balance_durable_zero_verified=false; app.adbms_balance_durable_zero_verified=false; fake_adbms_wrcfgb_status = CELL_ERROR;
    run_one_adbms_task_iteration(&app);
    CHECK(app.adbms_diag_fault == true); CHECK(app.bms_state == false); CHECK(bms_pin_state == GPIO_PIN_RESET);
    fake_adbms_wrcfgb_status = CELL_OK;

    // 2) All invalid cell readings must fail safe. A pack with no valid cell data cannot be considered safe.
    init_fake_app(); app.acc.smb.num_ics=NSMBS; app.acc.smb.ics=app.acc.smb_ics; app.state=STATE_CHARGE; app.current_valid=true; app.bms_state=true; bms_pin_state=GPIO_PIN_SET;
    for(int ic=0; ic<NSMBS; ic++) for(int c=0;c<NCELLS;c++) app.acc.smb_ics[ic].cell.c_codes[c] = 0;
    run_one_adbms_task_iteration(&app);
    CHECK(app.voltage_fault == true); CHECK(app.bms_state == false); CHECK(bms_pin_state == GPIO_PIN_RESET);

    // 3) High temperature must hard-disable BMS and prevent balancing. Drive
    // the policy with the real production scan period; this test must not
    // accidentally rely on the 1 Hz hardware-bring-up profile.
    init_fake_app(); fill_nominal_pack(&app, 3.700f); sil_set_all_temps(&app, 66.0f, (1UL << NTEMPS) - 1UL); app.state=STATE_CHARGE; app.current_valid=true; app.bms_state=true; bms_pin_state=GPIO_PIN_SET;
    for(uint32_t guard = 0u;
        !app.temp_fault &&
        (guard <= ((TEMP_HOT_HARD_CONFIRM_MS / AMS_ADBMS_TASK_PERIOD_MS) + 1u));
        guard++)
    {
        temperature_fault_update_with_period(&app.temp_fault_state,
                                             &app.acc,
                                             AMS_ADBMS_TASK_PERIOD_MS);
        sil_copy_temp_state(&app);
    }
    run_one_adbms_task_iteration(&app);
    CHECK(app.temp_fault == true); CHECK(app.bms_state == false); CHECK(bms_pin_state == GPIO_PIN_RESET);
    sil_expect_balancing_clear(&app);

    // 4) Charger-reported faults must command disable in charge state.
    init_fake_app(); fill_nominal_pack(&app, 3.700f); app.board.canbus.hcan=&hcan; app.state=STATE_CHARGE; app.current_valid=true; app.bms_state=true; app.board.charger.last_rx_tick=1000; fake_tick=1000;
    app.board.charger.hardware_fail=true; app.board.charger.overtemp_fail=false; app.board.charger.input_volt_fail=false; app.board.charger.voltage_sense_fail=false; tx_count=0; tx_free_level=3; bms_pin_state=GPIO_PIN_SET;
    run_one_canbus_task_iteration(&app);
    CHECK(app.charger_fault == true); CHECK(app.bms_state == false); CHECK(tx_count == HOST_CHARGE_CAN_FRAME_COUNT); CHECK(tx_log[HOST_CHARGER_FRAME_INDEX].data[4] == 1u);

    // 5) Pre-existing hard fault must command charger disable even without charger self-fault.
    init_fake_app(); fill_nominal_pack(&app, 3.700f); app.board.canbus.hcan=&hcan; app.state=STATE_CHARGE; app.current_valid=true; app.bms_state=true; app.hard_fault=true; app.board.charger.last_rx_tick=1000; fake_tick=1000; tx_count=0; tx_free_level=3;
    run_one_canbus_task_iteration(&app);
    CHECK(tx_count == HOST_CHARGE_CAN_FRAME_COUNT); CHECK(tx_log[HOST_CHARGER_FRAME_INDEX].data[4] == 1u); CHECK(app.bms_state == false);

    // 6) Temporary mailbox occupancy is NOT a CAN fault in V4. Protected
    // authority remains pending in fixed RAM until a TX-complete kick/free slot.
    init_fake_app(); fill_nominal_pack(&app, 3.700f); app.board.canbus.hcan=&hcan; app.state=STATE_DISCARGE; tx_count=0; tx_free_level=0; fake_tick=0;
    run_one_canbus_task_iteration(&app);
    CHECK(app.canbus_fault == false);
    CHECK(ams_can_tx_pending_count(&app.board.canbus.tx_scheduler,
                                   AMS_CAN_TX_CLASS_PROTECTED_REQUIRED) > 0u);

    // 7) Fan driver failure must set fan soft fault, then error task should mark soft fault only.
    init_fake_app(); sil_make_measurement_gates_ready(&app); app.state=STATE_DISCARGE; app.current_fault_mode=CURRENT_FAULT_MODE_DRIVE; app.temp_usable_sensor_count = AMS_EXPECTED_TEMP_SENSOR_COUNT; app.max_temp = TEMP_FAN_MAX_C + 5.0f; app.bms_state=true; bms_pin_state=GPIO_PIN_SET;
    // Leave fan CCR pointers NULL, so set_fan_percent() fails.
    run_one_fan_task_iteration(&app);
    CHECK(app.fan_fault == true);
    run_one_error_task_iteration(&app);
    CHECK(app.soft_fault == true); CHECK(app.hard_fault == false); CHECK(app.bms_state == true);

    // 8) Current ADC missing is allowed one transient sample, then becomes a soft sensor fault after confirmation.
    init_fake_app(); app.temp_valid=true; app.temp_fault=false; app.temp_read_fault=false; app.board.current_sensor.hadc_high=&adc1; app.board.current_sensor.hadc_low=NULL; app.bms_state=true; bms_pin_state=GPIO_PIN_SET;
    run_one_current_task_iteration(&app);
    CHECK(app.current_fault == false);
    for(int i = 0; i < 25; i++)
    {
        run_one_current_task_iteration(&app);
    }
    CHECK(app.current_sensor_fault == true);
    CHECK(app.current_fault == true);
    run_one_error_task_iteration(&app);
    CHECK(app.soft_fault == true); CHECK(app.hard_fault == false); CHECK(app.bms_state == false);

    // 9) Error task hard-fault aggregation must drop BMS for each hard fault source.
    init_fake_app(); app.temp_fault=true; app.bms_state=true; bms_pin_state=GPIO_PIN_SET; run_one_error_task_iteration(&app); CHECK(app.hard_fault==true && app.bms_state==false);
    init_fake_app(); app.voltage_fault=true; app.bms_state=true; bms_pin_state=GPIO_PIN_SET; run_one_error_task_iteration(&app); CHECK(app.hard_fault==true && app.bms_state==false);
    init_fake_app(); app.charger_fault=true; app.bms_state=true; bms_pin_state=GPIO_PIN_SET; run_one_error_task_iteration(&app); CHECK(app.hard_fault==true && app.bms_state==false);
    init_fake_app(); app.fuse_fault=true; app.bms_state=true; bms_pin_state=GPIO_PIN_SET; run_one_error_task_iteration(&app); CHECK(app.hard_fault==true && app.bms_state==false);
}


static void test_voltage_stats_boundaries_and_fuzz(void){
    CHECK(isfinite(convert_adc_to_volt(INT_MAX)));
    CHECK(isfinite(convert_adc_to_volt(INT_MIN)));

    init_fake_app();
    app.acc.smb.num_ics = 0;
    accumulator_update_voltage_stats(&app.acc);
    CHECK(app.acc.valid_voltage_count == 0u);
    CHECK(app.acc.max_volt == 0.0f && app.acc.min_volt == 0.0f && app.acc.total_volt == 0.0f);
    CHECK(accumulator_set_balance(&app.acc) == -1);

    init_fake_app();
    app.acc.smb.num_ics = NSMBS;
    for(int ic=0; ic<NSMBS; ic++){
        for(int c=0; c<NCELLS; c++){
            int selector = (ic * NCELLS + c) % 5;
            if(selector == 0) app.acc.smb_ics[ic].cell.c_codes[c] = 0;
            else if(selector == 1) app.acc.smb_ics[ic].cell.c_codes[c] = INT16_MIN;
            else if(selector == 2) app.acc.smb_ics[ic].cell.c_codes[c] = code_for_volts(0.49f);
            else if(selector == 3) app.acc.smb_ics[ic].cell.c_codes[c] = code_for_volts(5.01f);
            else app.acc.smb_ics[ic].cell.c_codes[c] = code_for_volts(3.50f + 0.001f * (float)c);
        }
    }
    host_mark_updated_cells(&app);
    accumulator_update_voltage_stats(&app.acc);
    CHECK(app.acc.valid_voltage_count == (uint16_t)(NSMBS * 6u));
    CHECK(fabsf(app.acc.min_volt - 1.500f) < 0.002f);
    CHECK(app.acc.max_volt > 3.49f && app.acc.max_volt < 3.52f);

    init_fake_app();
    app.acc.smb.num_ics = NSMBS;
    app.acc.smb.ics = app.acc.smb_ics;
    float expected_min = 99.0f, expected_max = -99.0f, expected_total = 0.0f;
    unsigned expected_valid = 0u;
    uint32_t lcg = 0x12345678u;
    for(int ic=0; ic<NSMBS; ic++){
        for(int c=0; c<NCELLS; c++){
            lcg = 1664525u * lcg + 1013904223u;
            int16_t code;
            switch((lcg >> 29) & 7u){
                case 0: code = 0; break;
                case 1: code = INT16_MIN; break;
                case 2: code = code_for_volts(0.1f); break;
                case 3: code = code_for_volts(6.0f); break;
                default: {
                    float v = 2.8f + (float)(lcg & 0x3ffu) / 1023.0f * 1.3f;
                    code = code_for_volts(v);
                    break;
                }
            }
            app.acc.smb_ics[ic].cell.c_codes[c] = code;
            float v = convert_adc_to_volt(code);
            if(code != INT16_MIN && v >= 0.5f && v <= 5.0f){
                if(v < expected_min) expected_min = v;
                if(v > expected_max) expected_max = v;
                expected_total += v;
                expected_valid++;
            }
        }
    }
    host_mark_updated_cells(&app);
    accumulator_update_voltage_stats(&app.acc);
    CHECK(app.acc.valid_voltage_count == expected_valid);
    CHECK(fabsf(app.acc.min_volt - expected_min) < 0.002f);
    CHECK(fabsf(app.acc.max_volt - expected_max) < 0.002f);
    CHECK(fabsf(app.acc.total_volt - expected_total) < 0.050f);

    app.acc.smb.num_ics = 255;
    accumulator_update_voltage_stats(&app.acc);
    CHECK(app.acc.valid_voltage_count == 0u);
    CHECK(app.acc.voltage_full_usable == false);
}


static void test_voltage_fault_policy_and_strict_scan_freshness(void){
    init_fake_app();
    fake_tick = 0u;
    fill_nominal_pack(&app, 3.700f);
    voltage_fault_update(&app.voltage_fault_state, &app.acc);
    CHECK(app.voltage_fault_state.voltage_valid == true);
    CHECK(app.voltage_fault_state.read_fault == false);
    CHECK(app.voltage_fault_state.reason == VOLTAGE_FAULT_REASON_NONE);

    /* ADBMS code zero is 1.500 V. It is a valid, severe-UV measurement,
     * not stale/reset data, and must enter the latched voltage-fault path. */
    init_fake_app(); fill_nominal_pack(&app, 3.700f);
    app.acc.smb_ics[0].cell.c_codes[0] = 0;
    host_mark_updated_cells(&app);
    accumulator_update_voltage_stats_at(&app.acc, 0u);
    voltage_fault_update(&app.voltage_fault_state, &app.acc);
    CHECK(app.acc.cell_voltage_mv[0][0] == 1500u);
    CHECK(app.acc.voltage_full_updated == true);
    CHECK(app.acc.voltage_full_usable == true);
    CHECK(app.voltage_fault_state.voltage_valid == true);
    CHECK(app.voltage_fault_state.undervoltage_fault == true);
    CHECK(app.voltage_fault_state.latched == true);
    CHECK(app.voltage_fault_state.reason == VOLTAGE_FAULT_REASON_UV_SEVERE);

    /* One noisy/PEC-failed group immediately revokes measurement authority
     * but is pending rather than a shutdown fault after a known-good scan. */
    init_fake_app(); fill_nominal_pack(&app, 3.700f);
    voltage_fault_update(&app.voltage_fault_state, &app.acc);
    fake_tick = 1000u;
    host_mark_updated_cells(&app);
    app.acc.smb.last_cell_updated_mask[0] &= (uint16_t)~0x0001u;
    app.acc.smb.last_cell_pec_mask[0] = 0x0001u;
    accumulator_update_voltage_stats_at(&app.acc, fake_tick);
    voltage_fault_update(&app.voltage_fault_state, &app.acc);
    CHECK(app.acc.usable_voltage_count == AMS_EXPECTED_CELL_COUNT);
    CHECK(app.acc.updated_voltage_count == (AMS_EXPECTED_CELL_COUNT - 1u));
    CHECK(app.voltage_fault_state.voltage_valid == true);
    CHECK(app.voltage_fault_state.read_fault == true);
    CHECK(app.voltage_fault_state.read_fault_pending == true);
    CHECK(app.voltage_fault_state.read_fault_streak == 1u);
    CHECK(app.voltage_fault_state.warning == true);
    CHECK(app.voltage_fault_state.charge_stop == true);
    CHECK(app.voltage_fault_state.confirmed == false);
    CHECK(app.voltage_fault_state.reason == VOLTAGE_FAULT_REASON_PEC_FAILURE);

    /* Persistent missing data confirms on the third consecutive failed scan. */
    for(fake_tick = 2000u; fake_tick <= 3000u; fake_tick += 1000u)
    {
        host_mark_updated_cells(&app);
        app.acc.smb.last_cell_updated_mask[0] &= (uint16_t)~0x0001u;
        app.acc.smb.last_cell_pec_mask[0] = 0x0001u;
        accumulator_update_voltage_stats_at(&app.acc, fake_tick);
        voltage_fault_update(&app.voltage_fault_state, &app.acc);
    }
    CHECK(app.acc.usable_voltage_count == (AMS_EXPECTED_CELL_COUNT - 1u));
    CHECK(app.voltage_fault_state.voltage_valid == false);
    CHECK(app.voltage_fault_state.read_fault == true);
    CHECK(app.voltage_fault_state.read_fault_pending == false);
    CHECK(app.voltage_fault_state.read_fault_streak == VOLTAGE_READ_FAULT_CONFIRM_SCANS);
    CHECK(app.voltage_fault_state.confirmed == true);
    CHECK(app.voltage_fault_state.reason == VOLTAGE_FAULT_REASON_PEC_FAILURE);

    init_fake_app(); fill_nominal_pack(&app, 3.700f);
    app.acc.smb_ics[0].cell.c_codes[0] = code_for_volts(4.180f);
    host_mark_updated_cells(&app);
    accumulator_update_voltage_stats_at(&app.acc, 0u);
    voltage_fault_update(&app.voltage_fault_state, &app.acc);
    CHECK(app.voltage_fault_state.charge_stop == true);
    CHECK(app.voltage_fault_state.overvoltage_fault == false);
    CHECK(app.voltage_fault_state.latched == false);

    init_fake_app(); fill_nominal_pack(&app, 3.700f);
    app.acc.smb_ics[(NSMBS > 1u) ? 1u : 0u].cell.c_codes[4] = code_for_volts(4.200f);
    host_mark_updated_cells(&app);
    accumulator_update_voltage_stats_at(&app.acc, 0u);
    voltage_fault_update(&app.voltage_fault_state, &app.acc);
    CHECK(app.voltage_fault_state.overvoltage_fault == true);
    CHECK(app.voltage_fault_state.latched == true);
    CHECK(app.voltage_fault_state.latched_reason == VOLTAGE_FAULT_REASON_OV_HARD);

    init_fake_app(); fill_nominal_pack(&app, 3.700f);
    app.acc.smb_ics[(NSMBS > 2u) ? 2u : 0u].cell.c_codes[5] = code_for_volts(2.500f);
    host_mark_updated_cells(&app);
    accumulator_update_voltage_stats_at(&app.acc, 0u);
    voltage_fault_update(&app.voltage_fault_state, &app.acc);
    CHECK(app.voltage_fault_state.undervoltage_fault == true);
    CHECK(app.voltage_fault_state.latched == true);
    CHECK(app.voltage_fault_state.latched_reason == VOLTAGE_FAULT_REASON_UV_HARD);
}
