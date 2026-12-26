/*
 * Author: Mahad Faisal* (2026)
 * AMS host tests: cell monitor authority, transport, injection, resets and open wire.
 * Included by ams_host_test_runner.c, not compiled on its own.
 */

#if AMS_HOST_ONLY_ADBMS_RESILIENCE_TEST
static void host_prepare_single_smb_adbms_authority(void)
{
    const uint16_t full_cell_mask = (uint16_t)((1u << NCELLS) - 1u);

    init_fake_app();
    fake_tick = 1000u;

    app.acc.smb.monitored_cell_count = NCELLS;
    app.acc.smb.last_cell_updated_mask[0] = full_cell_mask;
    app.acc.smb.last_cell_pec_mask[0] = 0u;
    app.acc.smb.last_scell_updated_mask[0] = full_cell_mask;
    app.acc.smb.last_scell_pec_mask[0] = 0u;
    app.acc.smb.health.last_pec_fail_mask = 0u;
    app.acc.smb.health.last_cmd_counter_mismatch_mask = 0u;
    app.acc.smb.health.sid_valid_ic_mask = 0x0001u;
    app.acc.smb.health.sid_identity_mismatch_ic_mask = 0u;
    app.acc.smb.health.reference_invalid_ic_mask = 0u;
    app.acc.smb.health.reference_fault_ic_mask = 0u;
    app.acc.smb.health.config_mismatch_mask = 0u;

    for(uint8_t cell = 0u; cell < NCELLS; cell++)
    {
        app.acc.cell_voltage_mv[0][cell] = 3700u;
    }
    app.acc.usable_voltage_mask[0] = full_cell_mask;
    app.acc.updated_voltage_mask[0] = full_cell_mask;
    app.acc.voltage_full_updated = true;
    app.acc.voltage_full_usable = true;
    app.acc.min_voltage_mv = 3700u;
    app.acc.max_voltage_mv = 3700u;

    app.adbms_voltage_scan_attempted = true;
    app.adbms_last_voltage_scan_ok = true;
    app.voltage_pec_fail_cell_count = 0u;
    app.voltage_updated_cell_count = NCELLS;
    app.voltage_usable_cell_count = NCELLS;
    app.voltage_stale_cell_count = 0u;
    app.voltage_jump_cell_count = 0u;
    app.voltage_read_fault = false;
    app.voltage_valid = true;

    app.adbms_config_fault = false;
    app.adbms_config_expected_fingerprint = 0x13579BDFu;
    app.adbms_config_readback_fingerprint = 0x13579BDFu;
    app.adbms_config_last_valid_tick = fake_tick;
    app.adbms_status_last_valid_tick = fake_tick;
    app.adbms_identity_last_valid_tick = fake_tick;
}

static void test_adbms_resilience_s_validity_masks(void)
{
    host_prepare_single_smb_adbms_authority();
    CHECK(adbms_task_all_s_samples_valid(&app.acc.smb) == true);

    app.acc.smb.last_scell_pec_mask[0] = (uint16_t)(1u << 7u);
    CHECK(adbms_task_all_s_samples_valid(&app.acc.smb) == false);

    app.acc.smb.last_scell_pec_mask[0] = 0u;
    app.acc.smb.last_scell_updated_mask[0] &= (uint16_t)~(1u << 7u);
    CHECK(adbms_task_all_s_samples_valid(&app.acc.smb) == false);
}

static void test_adbms_resilience_authority_lifecycle_and_ages(void)
{
    uint16_t authority;

    host_prepare_single_smb_adbms_authority();
    CHECK(accumulator_final_ring_topology_valid(&app.acc) == true);

    authority = adbms_task_compute_c_authority(&app);
    CHECK((authority & AMS_ADBMS_C_AUTH_REQUIRED_MASK) ==
          AMS_ADBMS_C_AUTH_REQUIRED_MASK);

    /* Reproduce the known SMB hardware condition: primary C data remains
     * authoritative while the independent S comparison is faulted. */
    app.acc.smb.health.cs_fault_ic_mask = 0x0001u;
    adbms_task_update_fault_classification(&app);
    CHECK((app.adbms_fault_active_mask & AMS_ADBMS_FAULT_S_REDUNDANCY) != 0u);
    CHECK(app.adbms_c_authority_valid == true);
#if AMS_VOLTAGE_MODE == AMS_VOLTAGE_MODE_C_ONLY_MVP
    CHECK(app.adbms_lifecycle_state == AMS_ADBMS_STATE_READY_C_ONLY_DEGRADED);
    CHECK((app.adbms_fault_active_mask &
           AMS_ADBMS_FAULT_VOLTAGE_DEGRADED) != 0u);
#else
    CHECK(app.adbms_lifecycle_state == AMS_ADBMS_STATE_FAULTED);
#endif

    /* Age and per-channel freshness are independent authority gates. */
    app.voltage_stale_cell_count = 1u;
    app.acc.voltage_full_usable = false;
    authority = adbms_task_compute_c_authority(&app);
    CHECK((authority & AMS_ADBMS_C_AUTH_FRESH) == 0u);
    adbms_task_update_fault_classification(&app);
    CHECK(app.adbms_c_authority_valid == false);
    CHECK((app.adbms_fault_active_mask &
           AMS_ADBMS_FAULT_CELL_DATA_STALE) != 0u);
    CHECK(app.adbms_lifecycle_state == AMS_ADBMS_STATE_FAULTED);
}

static void test_adbms_resilience_transport_only_scan_bookkeeping(void)
{
    init_fake_app();
    fill_nominal_pack(&app, 3.700f);
    fake_tick = 1000u;

    /* Reproduce the bench condition: transport, identity, references and C-ADC
     * are healthy, while CSxFLT prevents strict redundant safety readiness. */
    app.acc.smb_transport_ready = true;
    app.acc.smb_ready = false;
    app.acc.smb.health.sid_valid_ic_mask = 0x0001u;
    app.acc.smb.health.sid_identity_mismatch_ic_mask = 0u;
    app.acc.smb.health.cs_fault_ic_mask = 0x0001u;
    app.acc.smb.health.status_invalid_ic_mask = 0u;
    app.acc.smb.health.reference_invalid_ic_mask = 0u;
    app.acc.smb.health.reference_fault_ic_mask = 0u;
    app.adbms_config_expected_fingerprint = 0x2468ACE0u;
    app.adbms_config_readback_fingerprint = 0x2468ACE0u;
    app.adbms_config_last_valid_tick = fake_tick;
    app.adbms_scan_count = ADBMS_STATUS_DIAG_PERIOD_CYCLES - 1u;
    app.adbms_diag_schedule_initialized = true;
    app.adbms_status_next_due_tick = fake_tick;
    app.adbms_config_next_due_tick = fake_tick + ADBMS_CONFIG_DIAG_PERIOD_MS;
    app.adbms_open_wire_next_due_tick = fake_tick + ADBMS_OPEN_WIRE_DIAG_PERIOD_MS;
    fake_adbms_diag_status = CELL_ERROR; /* CS policy result, not xfer failure. */

    run_one_adbms_task_iteration(&app);

    CHECK(app.adbms_last_voltage_scan_ok == true);
    CHECK(app.adbms_c_last_valid_tick != 0u);
    CHECK(app.adbms_status_last_valid_tick != 0u);
    CHECK(app.adbms_identity_last_valid_tick != 0u);
    CHECK(app.adbms_status_fault == false);
    CHECK(app.adbms_balance_write_fault == false);
    CHECK(app.adbms_balance_write_fail_count == 0u);
    CHECK(app.adbms_balance_recovery_count == 0u);
#if AMS_VOLTAGE_MODE == AMS_VOLTAGE_MODE_REDUNDANT_CS
    CHECK(app.adbms_diag_fault == true);
#else
    CHECK(app.adbms_diag_fault == false);
#endif

    fake_adbms_diag_status = CELL_OK;
}

static void test_adbms_resilience_balance_shadow_is_pure(void)
{
    cfb6830_ cfgb_before;
    pwma_ pwma_before;
    pwmb_ pwmb_before;
    uint16_t plan[NSMBS] = {0u};
    const uint16_t full_cell_mask = (uint16_t)((1u << NCELLS) - 1u);

    init_fake_app();
    app.acc.smb.monitored_cell_count = NCELLS;
    app.acc.voltage_full_usable = true;
    app.acc.min_voltage_mv = BALANCE_START_MV;
    app.acc.usable_voltage_mask[0] = full_cell_mask;
    for(uint8_t cell = 0u; cell < NCELLS; cell++)
    {
        app.acc.cell_voltage_mv[0][cell] = BALANCE_START_MV;
    }
    app.acc.cell_voltage_mv[0][0] = (uint16_t)(BALANCE_START_MV + 100u);

    cfgb_before = app.acc.smb_ics[0].tx_cfgb;
    pwma_before = app.acc.smb_ics[0].PwmA;
    pwmb_before = app.acc.smb_ics[0].PwmB;

    CHECK(accumulator_plan_balance(&app.acc, plan) == true);
    CHECK((plan[0] & 0x0001u) != 0u);
    CHECK(memcmp(&cfgb_before, &app.acc.smb_ics[0].tx_cfgb,
                 sizeof(cfgb_before)) == 0);
    CHECK(memcmp(&pwma_before, &app.acc.smb_ics[0].PwmA,
                 sizeof(pwma_before)) == 0);
    CHECK(memcmp(&pwmb_before, &app.acc.smb_ics[0].PwmB,
                 sizeof(pwmb_before)) == 0);
}

static void test_adbms_resilience_software_injection(void)
{
#if AMS_ENABLE_ADBMS_FAULT_INJECTION
    char *inject_pec[] = {"spi", "inject", "pec", NULL};
    char *inject_clear[] = {"spi", "inject", "clear", NULL};

    host_prepare_single_smb_adbms_authority();
    bms_pin_state = GPIO_PIN_SET;
    app.bms_state = true;
    sil_prepare_cli_capture();

    CHECK(get_spi_debug(3, inject_pec) == 0);
    CHECK(app.adbms_fault_injection_mask == AMS_ADBMS_FAULT_PEC);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);
    CHECK(strstr(cli_capture, "bus traffic is unmodified") != NULL);

    adbms_task_update_fault_classification(&app);
    CHECK((app.adbms_fault_active_mask & AMS_ADBMS_FAULT_PEC) != 0u);
    CHECK(app.adbms_lifecycle_state == AMS_ADBMS_STATE_FAULTED);

    sil_prepare_cli_capture();
    CHECK(get_spi_debug(3, inject_clear) == 0);
    CHECK(app.adbms_fault_injection_mask == 0u);
    CHECK(strstr(cli_capture, "normal recovery still requires") != NULL);
#else
    init_fake_app();
    CHECK(app.adbms_fault_injection_mask == 0u);
#endif
}

static void test_adbms_resilience_unexpected_reset_classification(void)
{
    host_prepare_single_smb_adbms_authority();
    app.acc.smb.health.unexpected_counter_reset_mask = 0x0001u;
    app.acc.smb.health.sticky_unexpected_counter_reset_mask = 0x0001u;
    app.acc.smb.health.unexpected_counter_reset_count[0] = 1u;

    adbms_task_update_fault_classification(&app);
    CHECK((app.adbms_fault_active_mask & AMS_ADBMS_FAULT_DEVICE_RESET) != 0u);
    CHECK(app.adbms_device_reset_count == 1u);
    CHECK(app.adbms_last_device_reset_mask == 0x0001u);
    CHECK(app.adbms_lifecycle_state == AMS_ADBMS_STATE_FAULTED);

    /* A service diagnostic clear must not make the application-level reset
     * history run backward or hide the first new reset afterward. */
    app.acc.smb.health.unexpected_counter_reset_mask = 0u;
    app.acc.smb.health.sticky_unexpected_counter_reset_mask = 0u;
    app.acc.smb.health.unexpected_counter_reset_count[0] = 0u;
    adbms_task_update_fault_classification(&app);
    CHECK(app.adbms_device_reset_count == 1u);
    CHECK(app.adbms_device_reset_driver_count_seen == 0u);

    app.acc.smb.health.unexpected_counter_reset_mask = 0x0001u;
    app.acc.smb.health.sticky_unexpected_counter_reset_mask = 0x0001u;
    app.acc.smb.health.unexpected_counter_reset_count[0] = 1u;
    adbms_task_update_fault_classification(&app);
    CHECK(app.adbms_device_reset_count == 2u);
}

static void test_adbms_resilience_temperature_emulator_primitives(void)
{
    adbms6830_temp_route_t route;
    uint8_t packet[RX_DATA] = {0};
    char *tempemu[] = {"spi", "tempemu", NULL};

    for(uint8_t sensor = 0u; sensor < ADBMS6830_TEMP_SENSOR_COUNT; sensor++)
    {
        CHECK(adbms6830_temp_sensor_route(sensor, &route) == true);
        CHECK(route.sensor_num == sensor);
        CHECK(route.mux_idx == (uint8_t)(sensor / 8u));
        CHECK(route.mux_address == (uint8_t)(0x4Cu + (sensor / 8u)));
        CHECK(route.switch_index == (uint8_t)(sensor % 8u));
        CHECK(route.switch_mask == (uint8_t)(1u << (sensor % 8u)));
        CHECK(route.gpio_channel == (uint8_t)(sensor / 8u));
    }
    CHECK(adbms6830_temp_sensor_route(ADBMS6830_TEMP_SENSOR_COUNT,
                                      &route) == false);
    CHECK(adbms6830_temp_sensor_route(0u, NULL) == false);

    packet[0] = 0x67u;
    packet[2] = 0x77u; /* actual ADG728 readback: blank/SDA high + ACK */
    CHECK(adbms6830_comm_address_acknowledged(packet) == true);
    CHECK(adbms6830_comm_data_acknowledged(packet) == true);
    CHECK(adbms6830_comm_write_acknowledged(packet) == true);
    packet[2] = 0x07u; /* blank/SDA low + ACK is also valid per Table 35 */
    CHECK(adbms6830_comm_data_acknowledged(packet) == true);
    CHECK(adbms6830_comm_write_acknowledged(packet) == true);
    packet[0] = 0x6Fu;
    CHECK(adbms6830_comm_address_acknowledged(packet) == false);
    CHECK(adbms6830_comm_write_acknowledged(packet) == false);
    packet[0] = 0x67u;
    packet[2] = 0x7Fu;
    CHECK(adbms6830_comm_data_acknowledged(packet) == false);
    CHECK(adbms6830_comm_write_acknowledged(packet) == false);
    packet[2] = 0x67u; /* invalid non-blank ICOMM1 readback */
    CHECK(adbms6830_comm_data_acknowledged(packet) == false);
    CHECK(adbms6830_comm_write_acknowledged(packet) == false);
    CHECK(adbms6830_comm_address_acknowledged(NULL) == false);
    CHECK(adbms6830_comm_data_acknowledged(NULL) == false);
    CHECK(adbms6830_comm_write_acknowledged(NULL) == false);

    init_fake_app();
    sil_prepare_cli_capture();
    CHECK(get_spi_debug(2, tempemu) == 0);
    CHECK(strstr(cli_capture,
                 "TEMP_EMU_ACK,ack_high,PASS,ack_low,PASS,address_nack_rejected,PASS,data_nack_rejected,PASS") != NULL);
    CHECK(strstr(cli_capture, "route_failures,0") != NULL);
    CHECK(strstr(cli_capture, "does not drive WRCOMM/STCOMM") != NULL);
}


static void test_adbms_temp_bus_address_scan_cli(void)
{
    char *scan_cmd[] = {"tempbus", "scan", NULL};
    char *bad_cmd[] = {"tempbus", "bogus", NULL};

    init_fake_app();
    app.acc.smb.num_ics = 1;
    app.acc.smb.physical_chain_count = 1u;
    app.acc.smb.ics_capacity = ADBMS6830_MAX_TRACKED_ICS;

    sil_prepare_cli_capture();
    CHECK(get_temp_bus_debug(2, scan_cmd) == 0);
    CHECK(strstr(cli_capture,
                 "TEMPBUS scan active:1 range:0x4C-0x4F data:0x00") != NULL);
    CHECK(strstr(cli_capture,
                 "any_address_ack_bitmap:0x07 full_write_ack_bitmap:0x07") != NULL);
    CHECK(strstr(cli_capture,
                 "TEMPBUS addr:0x4C transport:OK probe:OK") != NULL);
    CHECK(strstr(cli_capture,
                 "TEMPBUS addr:0x4E transport:OK probe:OK") != NULL);
    CHECK(strstr(cli_capture,
                 "TEMPBUS addr:0x4F transport:OK probe:ERROR") != NULL);
    CHECK(strstr(cli_capture,
                 "TEMPBUS addr:0x4F masks") != NULL);
    CHECK(strstr(cli_capture,
                 "result:ADDRESS_NACK") != NULL);
    CHECK(strstr(cli_capture,
                 "opens all mux switches, publishes no temperature") != NULL);

    sil_prepare_cli_capture();
    CHECK(get_temp_bus_debug(2, bad_cmd) == 0);
    CHECK(strstr(cli_capture, "Usage: tempbus [idle|scan]") != NULL);
}

static void test_adbms_resilience_auto_c_open_wire_policy(void)
{
    host_prepare_single_smb_adbms_authority();
    app.current = 0.0f;
    app.current_valid = true;
    app.current_fault = false;
    app.voltage_fault = false;
    app.hard_fault = false;
    app.adbms_balance_active = false;
    app.state = STATE_START;

#if AMS_ENABLE_AUTO_C_OPEN_WIRE
    CHECK(adbms_open_wire_auto_allowed(&app) == true);

    app.state = STATE_CHARGE;
    CHECK(adbms_open_wire_auto_allowed(&app) == true);

    app.state = STATE_DISCARGE;
    CHECK(adbms_open_wire_auto_allowed(&app) == false);
    app.state = STATE_BALANCE;
    CHECK(adbms_open_wire_auto_allowed(&app) == false);

    app.state = STATE_CHARGE;
    app.current = 2.01f;
    CHECK(adbms_open_wire_auto_allowed(&app) == false);
    app.current = -2.01f;
    CHECK(adbms_open_wire_auto_allowed(&app) == false);
    app.current = 0.0f;

    app.adbms_balance_active = true;
    CHECK(adbms_open_wire_auto_allowed(&app) == false);
    app.adbms_balance_active = false;

    app.voltage_valid = false;
    CHECK(adbms_open_wire_auto_allowed(&app) == false);
    app.voltage_valid = true;

    app.current_valid = false;
    CHECK(adbms_open_wire_auto_allowed(&app) == false);
    app.current_valid = true;

    app.hard_fault = true;
    CHECK(adbms_open_wire_auto_allowed(&app) == false);
    app.hard_fault = false;

    /* Exercise the actual periodic dispatcher, not only its predicate. */
    app.adbms_scan_count = ADBMS_OPEN_WIRE_DIAG_PERIOD_CYCLES;
    app.adbms_diag_schedule_initialized = true;
    app.adbms_status_next_due_tick = fake_tick + ADBMS_STATUS_DIAG_PERIOD_MS;
    app.adbms_config_next_due_tick = fake_tick + ADBMS_CONFIG_DIAG_PERIOD_MS;
    app.adbms_open_wire_next_due_tick = fake_tick;
    adbms_task_run_periodic_diagnostics(&app);
    CHECK(app.adbms_open_wire_diag_count == 1u);
    CHECK(app.acc.smb.health.open_wire_c_full_count == 1u);
    CHECK(app.adbms_open_wire_last_path == ADBMS6830_OPEN_WIRE_PATH_C);
    CHECK(app.adbms_open_wire_restore_fault == false);
#else
    CHECK(adbms_open_wire_auto_allowed(&app) == false);
    app.state = STATE_CHARGE;
    CHECK(adbms_open_wire_auto_allowed(&app) == false);

    app.adbms_scan_count = ADBMS_OPEN_WIRE_DIAG_PERIOD_CYCLES;
    app.adbms_diag_schedule_initialized = true;
    app.adbms_status_next_due_tick = fake_tick + ADBMS_STATUS_DIAG_PERIOD_MS;
    app.adbms_config_next_due_tick = fake_tick + ADBMS_CONFIG_DIAG_PERIOD_MS;
    app.adbms_open_wire_next_due_tick = fake_tick;
    adbms_task_run_periodic_diagnostics(&app);
    CHECK(app.adbms_open_wire_diag_count == 0u);
#endif
}

static void test_adbms_resilience_c_open_wire_restore_failure_invalidates(void)
{
    adbms6830_open_wire_result_t result = {0};

    init_fake_app();
    fill_nominal_pack(&app, 3.700f);
    CHECK(app.acc.voltage_full_updated == true);
    CHECK(app.acc.voltage_full_usable == true);
    CHECK(app.acc.usable_voltage_mask[0] == 0x7FFFu);

    fake_adbms_diag_status = CELL_OK;
    fake_adbms_read_cell_status = CELL_TIMEOUT;
    CHECK(accumulator_run_c_open_wire_diagnostic(&app.acc, &result) == -1);
    CHECK(result.path == ADBMS6830_OPEN_WIRE_PATH_C);
    CHECK(result.diagnostic_status == CELL_OK);
    CHECK(result.restore_status == CELL_ERROR);
    CHECK(result.restored_normal_c_image == false);
    CHECK(app.acc.voltage_full_updated == false);
    CHECK(app.acc.voltage_full_usable == false);
    CHECK(app.acc.updated_voltage_count == 0u);
    CHECK(app.acc.usable_voltage_count == 0u);
    CHECK(app.acc.stale_voltage_count == NCELLS);
    CHECK(app.acc.updated_voltage_mask[0] == 0u);
    CHECK(app.acc.usable_voltage_mask[0] == 0u);
    CHECK(app.acc.stale_voltage_mask[0] == 0x7FFFu);
    CHECK(app.acc.smb.last_cell_updated_mask[0] == 0u);
    CHECK(app.acc.smb.health.open_wire_restore_fail_count == 1u);
}
#endif
