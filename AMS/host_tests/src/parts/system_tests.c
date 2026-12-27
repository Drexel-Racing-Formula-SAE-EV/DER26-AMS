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
    test_cell_spi(&hspi);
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
