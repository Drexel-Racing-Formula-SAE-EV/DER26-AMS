/*
 * Author: Mahad Faisal* (2026)
 * AMS host tests: task iteration helpers and system set-up.
 * Included by ams_host_test_runner.c, not compiled on its own.
 */

static void run_one_canbus_task_iteration(app_data_t *d){
    if(setjmp(task_exit_jmp) == 0){ task_exit_after_delay_until = 1; canbus_task_fn(d); }
}
static void run_one_adbms_task_iteration(app_data_t *d){
    fake_adbms_iteration_exit_on_yield = true;
    if(setjmp(task_exit_jmp) == 0){ task_exit_after_delay_until = 1; adbms_task_fn(d); }
    fake_adbms_iteration_exit_on_yield = false;
}
static void run_one_error_task_iteration(app_data_t *d){
    if(setjmp(task_exit_jmp) == 0){ task_exit_after_delay_until = 1; error_task_fn(d); }
}
static void run_one_fan_task_iteration(app_data_t *d){
    if(setjmp(task_exit_jmp) == 0){ task_exit_after_delay_until = 1; fan_task_fn(d); }
}
static void run_one_current_task_iteration(app_data_t *d){
    if(setjmp(task_exit_jmp) == 0){ task_exit_after_delay_until = 1; current_task_fn(d); }
}
static void run_one_estimator_task_iteration(app_data_t *d){
    if(setjmp(task_exit_jmp) == 0){ task_exit_after_delay_until = 1; estimator_task_fn(d); }
}

static void fill_nominal_pack(app_data_t *d, float base_v){
    d->acc.smb.num_ics = NSMBS; d->acc.smb.ics = d->acc.smb_ics;
    for(int ic=0; ic<NSMBS; ic++){
        for(int c=0;c<NCELLS;c++) d->acc.smb_ics[ic].cell.c_codes[c] = code_for_volts(base_v);
        d->acc.smb.last_cell_updated_mask[ic] = 0x7FFFu;
        d->acc.smb.last_cell_pec_mask[ic] = 0u;
    }
    for(int ic=0; ic<NSMBS; ic++) for(int s=0;s<NTEMPS;s++) d->acc.smb_ics[ic].temp.raw[s] = raw_for_ntc_voltage(2.5f);
    accumulator_update_voltage_stats_at(&d->acc, fake_tick);
    voltage_fault_update(&d->voltage_fault_state, &d->acc);
    d->voltage_valid = d->voltage_fault_state.voltage_valid;
    d->voltage_fault = d->voltage_fault_state.read_fault || d->voltage_fault_state.overvoltage_fault || d->voltage_fault_state.undervoltage_fault || d->voltage_fault_state.latched;
    host_mark_updated_temps(d, (1UL << NTEMPS) - 1UL);
    accumulator_update_temp_stats_at(&d->acc, fake_tick);
    d->max_temp = d->acc.max_temp;
    d->avg_temp = d->acc.avg_temp;
    sil_publish_temp_state(d);
}

static uint32_t host_publish_measurement_snapshot(app_data_t *d,
                                                  uint32_t voltage_tick,
                                                  float current_A,
                                                  uint32_t validity_flags)
{
    CHECK(d != NULL);

    ams_measurement_snapshot_t previous;
    bool have_previous =
        ams_measurement_store_copy_latest(&d->measurement_store, &previous);
    uint32_t interval_ms = have_previous ?
        (uint32_t)(voltage_tick - previous.voltage_complete_tick) : 100u;

    ams_current_window_t current = {0};
    current.start_tick = voltage_tick - interval_ms;
    current.end_tick = voltage_tick;
    current.latest_sample_tick = voltage_tick;
    current.sample_count =
        ((validity_flags & AMS_MEAS_VALID_CURRENT) != 0u) ? 5u : 0u;
    current.invalid_sample_count =
        ((validity_flags & AMS_MEAS_VALID_CURRENT) != 0u) ? 0u : 1u;
    current.latest_A = current_A;
    current.filtered_A = current_A;
    current.average_A = current_A;
    current.rms_A = fabsf(current_A);
    current.min_A = current_A;
    current.max_A = current_A;
    current.charge_As =
        ((validity_flags & AMS_MEAS_VALID_CURRENT) != 0u) ?
        ((double)current_A * ((double)interval_ms / 1000.0)) : 0.0;
    current.absolute_charge_As = fabs(current.charge_As);
    current.total_charge_As =
        (have_previous ? previous.current.total_charge_As : 0.0) +
        current.charge_As;
    current.total_absolute_charge_As =
        (have_previous ? previous.current.total_absolute_charge_As : 0.0) +
        current.absolute_charge_As;
    current.total_invalid_sample_count =
        (have_previous ? previous.current.total_invalid_sample_count : 0u) +
        current.invalid_sample_count;
    current.valid = ((validity_flags & AMS_MEAS_VALID_CURRENT) != 0u);

    uint16_t balance_masks[NSMBS] = {0};
    ams_measurement_snapshot_t *snapshot =
        ams_measurement_store_begin_write(&d->measurement_store);
    CHECK(snapshot != NULL);
    ams_measurement_snapshot_prepare(snapshot,
                                     &d->acc,
                                     &current,
                                     voltage_tick - interval_ms,
                                     voltage_tick,
                                     voltage_tick,
                                     balance_masks,
                                     0u,
                                     validity_flags);
    if((validity_flags & AMS_MEAS_VALID_VOLTAGE) != 0u)
    {
        /* This fixture supplies a new voltage image for each valid epoch. */
        memset(snapshot->cell_age_ms, 0, sizeof(snapshot->cell_age_ms));
    }
    uint32_t sequence =
        ams_measurement_store_publish(&d->measurement_store, snapshot);
    CHECK(sequence != 0u);
    return sequence;
}

static ADC_HandleTypeDef sil_adc_high;
static ADC_HandleTypeDef sil_adc_low;
static TIM_HandleTypeDef sil_fan_htim;
static uint32_t sil_fan_ccr[NFANS];

static void sil_attach_current_adcs(app_data_t *d)
{
    CHECK(d != NULL);
    d->board.current_sensor.hadc_high = &sil_adc_high;
    d->board.current_sensor.hadc_low = &sil_adc_low;
}

static void sil_attach_fans(app_data_t *d)
{
    CHECK(d != NULL);
    for(uint8_t i = 0u; i < NFANS; i++)
    {
        d->board.fans[i].CCR = &sil_fan_ccr[i];
        d->board.fans[i].max_timer_val = 1000u;
        d->board.fans[i].htim = &sil_fan_htim;
		d->board.fans[i].initialized = true;
		d->board.fans[i].init_status = HAL_OK;
    }
}

static void sil_set_cell_voltage(app_data_t *d, uint8_t seg, uint8_t cell, float volts)
{
    CHECK(d != NULL);
    CHECK(seg < NSMBS);
    CHECK(cell < NCELLS);
    d->acc.smb_ics[seg].cell.c_codes[cell] = code_for_volts(volts);
}

static void sil_clear_voltage_history(app_data_t *d)
{
    CHECK(d != NULL);
    d->acc.valid_voltage_count = 0u;
    d->acc.updated_voltage_count = 0u;
    d->acc.usable_voltage_count = 0u;
    d->acc.stale_voltage_count = 0u;
    d->acc.pec_fail_cell_count = 0u;
    d->acc.voltage_full_updated = false;
    d->acc.voltage_full_usable = false;
    d->acc.voltage_startup_scan_complete = false;
    memset(d->acc.cell_voltage_mv, 0, sizeof(d->acc.cell_voltage_mv));
    memset(d->acc.cell_voltage_valid, 0, sizeof(d->acc.cell_voltage_valid));
    memset(d->acc.cell_voltage_last_update_ms, 0, sizeof(d->acc.cell_voltage_last_update_ms));
    memset(d->acc.cell_voltage_consecutive_misses, 0, sizeof(d->acc.cell_voltage_consecutive_misses));
    memset(d->acc.updated_voltage_mask, 0, sizeof(d->acc.updated_voltage_mask));
    memset(d->acc.usable_voltage_mask, 0, sizeof(d->acc.usable_voltage_mask));
    memset(d->acc.pec_fail_voltage_mask, 0, sizeof(d->acc.pec_fail_voltage_mask));
    memset(d->acc.stale_voltage_mask, 0, sizeof(d->acc.stale_voltage_mask));
}

static void sil_expect_balancing_clear(const app_data_t *d)
{
    CHECK(d != NULL);
    for(uint8_t ic = 0u; ic < NSMBS; ic++)
    {
        CHECK(d->acc.smb_ics[ic].tx_cfgb.dcc == 0u);
        for(uint8_t cell = 0u; cell < PWMA; cell++)
        {
            CHECK(d->acc.smb_ics[ic].PwmA.pwma[cell] == 0u);
        }
        for(uint8_t cell = 0u; cell < PWMB; cell++)
        {
            CHECK(d->acc.smb_ics[ic].PwmB.pwmb[cell] == 0u);
        }
    }
}

static uint8_t sil_balance_pwm_duty(const app_data_t *d, uint8_t ic, uint8_t cell)
{
    CHECK(d != NULL);
    CHECK(ic < NSMBS);
    CHECK(cell < CELL);

    if(cell < PWMA)
    {
        return d->acc.smb_ics[ic].PwmA.pwma[cell];
    }
    return d->acc.smb_ics[ic].PwmB.pwmb[cell - PWMA];
}

static void sil_run_current_sample(app_data_t *d, float current_a)
{
    CHECK(d != NULL);
    fake_adc_set_current_a(current_a);
    run_one_current_task_iteration(d);
}

static void sil_run_current_adc_status(app_data_t *d, HAL_StatusTypeDef high_status, HAL_StatusTypeDef low_status)
{
    CHECK(d != NULL);
    fake_adc_set_status_sequence(high_status, low_status);
    run_one_current_task_iteration(d);
}

static void sil_run_voltage_sample(app_data_t *d)
{
    CHECK(d != NULL);
    run_one_adbms_task_iteration(d);
    sil_mark_all_heartbeats_alive(d);
    error_task_update(d, fake_tick);
}

static void sil_copy_temp_state(app_data_t *d)
{
    CHECK(d != NULL);
    d->max_temp = d->acc.max_temp;
    d->avg_temp = d->acc.avg_temp;
    d->temp_valid = d->temp_fault_state.temp_valid;
    d->temp_read_fault = d->temp_fault_state.read_fault;
    d->temp_warning = d->temp_fault_state.warning;
    d->temp_fan_max = d->temp_fault_state.fan_max;
    d->temp_charge_stop = d->temp_fault_state.charge_stop;
    d->temp_overtemp_pending = d->temp_fault_state.pending;
    d->overtemp_fault = d->temp_fault_state.overtemp_fault;
    d->severe_overtemp_fault = d->temp_fault_state.severe_overtemp_fault;
    d->temp_fault_latched = d->temp_fault_state.latched;
    d->temp_fault_reason = d->temp_fault_state.reason;
    d->temp_fault_pending_reason = d->temp_fault_state.pending_reason;
    d->temp_fault_latched_reason = d->temp_fault_state.latched_reason;
    d->temp_fault_pending_ms = d->temp_fault_state.pending_ms;
    d->temp_usable_sensor_count = d->temp_fault_state.usable_sensor_count;
    d->temp_updated_sensor_count = d->temp_fault_state.updated_sensor_count;
    d->temp_stale_sensor_count = d->temp_fault_state.stale_sensor_count;
    d->temp_invalid_sensor_count = d->temp_fault_state.invalid_sensor_count;
    d->temp_open_sensor_count = d->temp_fault_state.open_sensor_count;
    d->temp_short_sensor_count = d->temp_fault_state.short_sensor_count;
    d->temp_jump_sensor_count = d->temp_fault_state.jump_sensor_count;
    d->temp_rate_rise_sensor_count = d->temp_fault_state.rate_rise_sensor_count;
    d->temp_filtered_max = (float)d->temp_fault_state.filtered_max_temp_deci_c / 10.0f;
    d->temp_filtered_avg = (float)d->temp_fault_state.filtered_avg_temp_deci_c / 10.0f;
    d->temp_max_rate_c_per_s = (float)d->temp_fault_state.max_rate_deci_c_per_s / 10.0f;
    d->temp_max_rate_seg = d->temp_fault_state.max_rate_segment;
    d->temp_max_rate_sensor = d->temp_fault_state.max_rate_sensor;
    d->max_temp_seg = d->temp_fault_state.max_temp_segment;
    d->max_temp_sensor = d->temp_fault_state.max_temp_sensor;
    d->min_temp_seg = d->temp_fault_state.min_temp_segment;
    d->min_temp_sensor = d->temp_fault_state.min_temp_sensor;
    d->temp_fault = d->temp_read_fault || d->overtemp_fault || d->temp_fault_latched;
}

static void sil_publish_temp_state(app_data_t *d)
{
    CHECK(d != NULL);
    temperature_fault_update(&d->temp_fault_state, &d->acc);
    sil_copy_temp_state(d);
}

static void sil_set_all_temps(app_data_t *d, float temp_c, uint32_t updated_mask)
{
    CHECK(d != NULL);
    int16_t raw = raw_for_temp_c(temp_c);
    for(uint8_t ic = 0u; ic < NSMBS; ic++)
    {
        for(uint8_t s = 0u; s < NTEMPS; s++)
        {
            d->acc.smb_ics[ic].temp.raw[s] = raw;
        }
    }
    host_mark_updated_temps(d, updated_mask);
    accumulator_update_temp_stats_at(&d->acc, fake_tick);
    d->max_temp = d->acc.max_temp;
    d->avg_temp = d->acc.avg_temp;
    sil_publish_temp_state(d);
}

static void sil_clear_temp_history(app_data_t *d)
{
    CHECK(d != NULL);
    d->acc.valid_temp_count = 0u;
    d->acc.updated_temp_count = 0u;
    d->acc.usable_temp_count = 0u;
    d->acc.stale_temp_count = 0u;
    d->acc.invalid_temp_count = 0u;
    d->acc.temp_full_updated = false;
    d->acc.temp_full_usable = false;
    d->acc.temp_startup_scan_complete = false;
    memset(d->acc.temp_deci_c, 0, sizeof(d->acc.temp_deci_c));
    memset(d->acc.temp_sensor_valid, 0, sizeof(d->acc.temp_sensor_valid));
    memset(d->acc.temp_last_update_ms, 0, sizeof(d->acc.temp_last_update_ms));
    memset(d->acc.temp_consecutive_misses, 0, sizeof(d->acc.temp_consecutive_misses));
    memset(d->acc.updated_temp_mask, 0, sizeof(d->acc.updated_temp_mask));
    memset(d->acc.usable_temp_mask, 0, sizeof(d->acc.usable_temp_mask));
    memset(d->acc.stale_temp_mask, 0, sizeof(d->acc.stale_temp_mask));
    memset(d->acc.invalid_temp_mask, 0, sizeof(d->acc.invalid_temp_mask));
    memset(d->acc.smb.last_temp_updated_mask, 0, sizeof(d->acc.smb.last_temp_updated_mask));
    temperature_fault_init(&d->temp_fault_state);
    sil_publish_temp_state(d);
}

static void sil_mark_all_heartbeats_alive(app_data_t *d)
{
    CHECK(d != NULL);
    for(uint8_t i = 0u; i < (uint8_t)AMS_HEARTBEAT_COUNT; i++)
    {
        ams_heartbeat_kick(d, (ams_heartbeat_id_t)i, fake_tick);
    }
    (void)ams_heartbeat_update(d, fake_tick);
}

static void sil_prepare_ready_system(state_t state, float current_a, float cell_v)
{
    init_fake_app();
    fake_tick = 0u;
    bms_pin_state = GPIO_PIN_RESET;
    app.state = state;
    sil_attach_current_adcs(&app);
    fill_nominal_pack(&app, cell_v);
    sil_set_all_temps(&app, 25.0f, (1UL << NTEMPS) - 1UL);
    fake_adbms_voltage_masks_full_update();
    sil_run_current_sample(&app, current_a);
    CHECK(app.current_valid == true);
    CHECK(app.current_fault == false);
    sil_run_voltage_sample(&app);
    CHECK(app.voltage_valid == true);
    CHECK(app.voltage_fault == false);
    CHECK(app.temp_fault == false);
    sil_mark_all_heartbeats_alive(&app);
    CHECK(app.bms_state == true);
    CHECK(bms_pin_state == GPIO_PIN_SET);
}
