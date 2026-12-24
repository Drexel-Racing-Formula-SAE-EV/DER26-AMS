/*
 * Author: Mahad Faisal* (2026)
 * AMS host tests: task iterations, current sensor and current limits.
 * Included by ams_host_test_runner.c, not compiled on its own.
 */

static void test_task_iterations_with_injected_signals(void){
    static CAN_HandleTypeDef hcan;
    init_fake_app(); fill_nominal_pack(&app, 3.700f); app.board.canbus.hcan = &hcan; app.state = STATE_DISCARGE;
    tx_count=0; tx_free_level=3; fake_tick=0;
    run_one_canbus_task_iteration(&app);
    CHECK(tx_count == HOST_NONCHARGE_CAN_FRAME_COUNT); CHECK(app.canbus_fault == false); CHECK(app.board.charger.target_voltage == 0.0f);

    init_fake_app(); fill_nominal_pack(&app, 3.700f); app.board.canbus.hcan = &hcan; app.state = STATE_CHARGE; app.current_valid=true; app.bms_state=true; app.board.charger.last_rx_tick=1000; fake_tick=1000; tx_count=0; tx_free_level=3;
    run_one_canbus_task_iteration(&app);
    CHECK(tx_count == HOST_CHARGE_CAN_FRAME_COUNT); CHECK(tx_log[HOST_CHARGER_FRAME_INDEX].ide == CAN_ID_EXT); CHECK(tx_log[HOST_CHARGER_FRAME_INDEX].extid == CCS_CANBUS_ID); CHECK(tx_log[HOST_CHARGER_FRAME_INDEX].data[4] == 0u); CHECK(app.canbus_fault == false); CHECK(app.charger_fault == false);

    init_fake_app(); fill_nominal_pack(&app, 3.700f); app.board.canbus.hcan = &hcan; app.state = STATE_CHARGE; app.bms_state=true; app.board.charger.last_rx_tick=1; fake_tick=6005; tx_count=0; tx_free_level=3; bms_pin_state = GPIO_PIN_SET;
    run_one_canbus_task_iteration(&app);
    CHECK(tx_count == HOST_CHARGE_CAN_FRAME_COUNT); CHECK(tx_log[HOST_CHARGER_FRAME_INDEX].data[4] == 1u); CHECK(app.board.charger.communication_fail == true); CHECK(app.charger_fault == true); CHECK(app.bms_state == false); CHECK(bms_pin_state == GPIO_PIN_RESET);

    init_fake_app(); fill_nominal_pack(&app, 3.700f); app.state = STATE_CHARGE; app.current_valid=true; app.bms_state=true; app.balance_inhibit=false; app.acc.smb_ics[0].cell.c_codes[0] = code_for_volts(4.100f); app.acc.smb_ics[0].cell.c_codes[1] = code_for_volts(4.140f); fake_tick=0;
    run_one_adbms_task_iteration(&app);
    CHECK(app.voltage_fault == false); CHECK(app.temp_fault == false); CHECK(app.max_voltage > 4.13f); CHECK(app.min_voltage > 3.69f); CHECK(app.acc.smb_ics[0].tx_cfgb.dcc == 0u); CHECK(sil_balance_pwm_duty(&app, 0u, 1u) == BALANCE_PWM_DUTY);

    init_fake_app(); fill_nominal_pack(&app, 3.700f); app.state = STATE_DISCARGE; sil_attach_current_adcs(&app); sil_run_current_sample(&app, 0.0f); app.bms_state=false; bms_pin_state=GPIO_PIN_RESET; fake_tick=0;
    run_one_adbms_task_iteration(&app);
    sil_mark_all_heartbeats_alive(&app);
    error_task_update(&app, fake_tick);
    CHECK(app.voltage_fault == false); CHECK(app.temp_fault == false); CHECK(app.bms_state == true); CHECK(bms_pin_state == GPIO_PIN_SET);

    init_fake_app(); fill_nominal_pack(&app, 3.700f); app.state = STATE_DISCARGE; app.current_fault=true; app.bms_state=false; bms_pin_state=GPIO_PIN_RESET; fake_tick=0;
    run_one_adbms_task_iteration(&app);
    CHECK(app.voltage_fault == false); CHECK(app.temp_fault == false); CHECK(app.bms_state == false); CHECK(bms_pin_state == GPIO_PIN_RESET);

    init_fake_app(); fill_nominal_pack(&app, 3.700f); app.state = STATE_CHARGE; app.bms_state=true; app.acc.smb_ics[2].cell.c_codes[3] = code_for_volts(2.400f); fake_tick=0; bms_pin_state=GPIO_PIN_SET;
    run_one_adbms_task_iteration(&app);
    CHECK(app.voltage_fault == true); CHECK(app.bms_state == false); CHECK(bms_pin_state == GPIO_PIN_RESET); sil_expect_balancing_clear(&app);

    init_fake_app(); app.fuse_fault = true; app.temp_fault=false; app.voltage_fault=false; app.charger_fault=false; app.bms_state=true; bms_pin_state=GPIO_PIN_SET;
    run_one_error_task_iteration(&app);
    CHECK(app.hard_fault == true); CHECK(app.bms_state == false);

    init_fake_app(); for(int i=0;i<NFANS;i++){ static TIM_HandleTypeDef ht; static uint32_t ccrs[NFANS]; app.board.fans[i].CCR=&ccrs[i]; app.board.fans[i].max_timer_val=1000; app.board.fans[i].htim=&ht; app.board.fans[i].initialized=true; app.board.fans[i].init_status=HAL_OK; }
    app.max_temp = 0.0f; app.temp_valid = false; app.temp_usable_sensor_count = 0u; run_one_fan_task_iteration(&app); CHECK(app.fan_state == true); CHECK((app.heartbeat.seen_mask & AMS_HEARTBEAT_BIT(AMS_HEARTBEAT_FAN)) != 0u); for(int i=0;i<NFANS;i++) CHECK(app.board.fans[i].duty_cycle == 100.0f);
    app.temp_valid = true; app.temp_read_fault = false; app.temp_fault = false; app.temp_fan_max = true; app.temp_usable_sensor_count = AMS_EXPECTED_TEMP_SENSOR_COUNT;
    app.max_temp = TEMP_FAN_MAX_C + 1.0f; run_one_fan_task_iteration(&app); CHECK(app.fan_state == true); for(int i=0;i<NFANS;i++) CHECK(app.board.fans[i].duty_cycle == 100.0f);
    app.temp_fan_max = false; app.max_temp = TEMP_FAN_RAMP_START_C - 1.0f; run_one_fan_task_iteration(&app); CHECK(app.fan_state == false); for(int i=0;i<NFANS;i++) CHECK(app.board.fans[i].duty_cycle == 0.0f);

    static ADC_HandleTypeDef adc1, adc2; init_fake_app(); app.board.current_sensor.hadc_high=&adc1; app.board.current_sensor.hadc_low=&adc2; fake_adc_set_two_read_sequence(adc_count_for_sensor_voltage(2.5f), adc_count_for_sensor_voltage(2.5f)); run_one_current_task_iteration(&app); CHECK(app.current_fault == false); CHECK(app.current_valid == true);
    init_fake_app(); app.board.current_sensor.hadc_high=NULL; app.board.current_sensor.hadc_low=&adc2; app.current = 12.3f; app.board.current_sensor.current = 45.6f; run_one_current_task_iteration(&app); CHECK(app.current_fault == false); CHECK(app.current_sensor_fault == false); CHECK(fabsf(app.current - 12.3f) < 0.001f);
}

static uint16_t adc_count_for_mcu_voltage(float v)
{
    return (uint16_t)((v * 4095.0f / 3.3f) + 0.5f);
}

static uint16_t adc_count_for_sensor_voltage(float v)
{
    return adc_count_for_mcu_voltage(v * 0.6f);
}

static void fake_adc_set_two_read_sequence(uint16_t high_count, uint16_t low_count)
{
    fake_adc_read_counts[0] = high_count;
    fake_adc_read_counts[1] = low_count;
    fake_adc_read_statuses[0] = HAL_OK;
    fake_adc_read_statuses[1] = HAL_OK;
    fake_adc_read_index = 0u;
}

static void fake_adc_set_status_sequence(HAL_StatusTypeDef high_status, HAL_StatusTypeDef low_status)
{
    fake_adc_read_statuses[0] = high_status;
    fake_adc_read_statuses[1] = low_status;
    fake_adc_read_counts[0] = 0u;
    fake_adc_read_counts[1] = 0u;
    fake_adc_read_index = 0u;
}

static void fake_adbms_voltage_masks_full_update(void)
{
    fake_adbms_use_custom_voltage_masks = false;
    for(uint8_t ic = 0u; ic < ADBMS6830_MAX_TRACKED_ICS; ic++)
    {
        fake_adbms_updated_masks[ic] = 0x7FFFu;
        fake_adbms_pec_masks[ic] = 0u;
    }
}

static void fake_adbms_voltage_masks_all_missing(bool pec_fail)
{
    fake_adbms_use_custom_voltage_masks = true;
    for(uint8_t ic = 0u; ic < ADBMS6830_MAX_TRACKED_ICS; ic++)
    {
        fake_adbms_updated_masks[ic] = 0u;
        fake_adbms_pec_masks[ic] = pec_fail ? 0x7FFFu : 0u;
    }
}

static void fake_adbms_voltage_masks_one_missing(uint8_t seg, uint8_t cell, bool pec_fail)
{
    fake_adbms_use_custom_voltage_masks = true;
    for(uint8_t ic = 0u; ic < ADBMS6830_MAX_TRACKED_ICS; ic++)
    {
        fake_adbms_updated_masks[ic] = 0x7FFFu;
        fake_adbms_pec_masks[ic] = 0u;
    }

    if((seg < ADBMS6830_MAX_TRACKED_ICS) && (cell < NCELLS))
    {
        uint16_t bit = (uint16_t)(1u << cell);
        fake_adbms_updated_masks[seg] = (uint16_t)(fake_adbms_updated_masks[seg] & (uint16_t)~bit);
        if(pec_fail)
        {
            fake_adbms_pec_masks[seg] = (uint16_t)(fake_adbms_pec_masks[seg] | bit);
        }
    }
}

static void fake_adc_set_current_a(float current_a)
{
    float sensor_high = 2.5f + (current_a * 0.0025f);
    float sensor_low = 2.5f + (current_a * 0.040f);

    if(sensor_low > 4.75f)
    {
        sensor_low = 4.75f;
    }
    else if(sensor_low < 0.25f)
    {
        sensor_low = 0.25f;
    }

    fake_adc_set_two_read_sequence(adc_count_for_sensor_voltage(sensor_high),
                                   adc_count_for_sensor_voltage(sensor_low));
}

static void host_current_sensor_mark_fresh(current_sensor_t *sensor)
{
    sensor->last_read_ok = true;
    sensor->count_high_fresh = true;
    sensor->count_low_fresh = true;
}

static void test_current_sensor_measurement_model(void)
{
    current_sensor_t cs = {0};
    float current;

    cs.count_high = adc_count_for_sensor_voltage(2.5f);
    cs.count_low = adc_count_for_sensor_voltage(2.5f);
    host_current_sensor_mark_fresh(&cs);
    current = current_sensor_convert(&cs);
    CHECK(cs.current_valid == true);
    CHECK(cs.reason == CURRENT_SENSOR_REASON_OK);
    CHECK(cs.selected_range == CURRENT_SENSOR_RANGE_50A);
    CHECK(fabsf(current) < 0.05f);
    CHECK(fabsf(cs.sensor_voltage_high - 2.5f) < 0.01f);
    CHECK(fabsf(cs.sensor_voltage_low - 2.5f) < 0.01f);

    cs = (current_sensor_t){0};
    cs.count_high = adc_count_for_sensor_voltage(2.55f);  /* +20 A on 2.5 mV/A / C_SENSE_H */
    cs.count_low = adc_count_for_sensor_voltage(3.3f);    /* +20 A on 40 mV/A / C_SENSE_L */
    host_current_sensor_mark_fresh(&cs);
    current = current_sensor_convert(&cs);
    CHECK(cs.current_valid == true);
    CHECK(cs.selected_range == CURRENT_SENSOR_RANGE_50A);
    CHECK(fabsf(current - 20.0f) < 0.25f);
    CHECK(fabsf(cs.current_50a - 20.0f) < 0.25f);
    CHECK(fabsf(cs.current_800a - 20.0f) < 1.0f);

    cs = (current_sensor_t){0};
    cs.count_high = adc_count_for_sensor_voltage(2.65f);  /* +60 A on 800 A / C_SENSE_H */
    cs.count_low = adc_count_for_sensor_voltage(4.75f);   /* 50 A channel at clamp / C_SENSE_L */
    host_current_sensor_mark_fresh(&cs);
    current = current_sensor_convert(&cs);
    CHECK(cs.current_valid == true);
    CHECK(cs.selected_range == CURRENT_SENSOR_RANGE_800A);
    CHECK(fabsf(current - 60.0f) < 1.0f);

    cs = (current_sensor_t){0};
    cs.count_high = adc_count_for_sensor_voltage(4.75f);
    cs.count_low = adc_count_for_sensor_voltage(4.75f);
    host_current_sensor_mark_fresh(&cs);
    (void)current_sensor_convert(&cs);
    CHECK(cs.current_valid == false);
    CHECK(cs.reason == CURRENT_SENSOR_REASON_SENSOR_SATURATION);

    cs = (current_sensor_t){0};
    cs.count_high = adc_count_for_sensor_voltage(2.5f);   /* 0 A on 800 A / C_SENSE_H */
    cs.count_low = adc_count_for_sensor_voltage(3.3f);    /* +20 A on 50 A / C_SENSE_L */
    host_current_sensor_mark_fresh(&cs);
    (void)current_sensor_convert(&cs);
    CHECK(cs.current_valid == false);
    CHECK(cs.reason == CURRENT_SENSOR_REASON_CHANNEL_MISMATCH);

    cs = (current_sensor_t){0};
    cs.count_high = 3900u;
    cs.count_low = adc_count_for_sensor_voltage(2.5f);
    host_current_sensor_mark_fresh(&cs);
    (void)current_sensor_convert(&cs);
    CHECK(cs.current_valid == false);
    CHECK(cs.reason == CURRENT_SENSOR_REASON_ADC_IMPLAUSIBLE);

    cs = (current_sensor_t){0};
    cs.count_high = adc_count_for_sensor_voltage(2.5f);
    cs.count_low = adc_count_for_sensor_voltage(2.5f);
    cs.last_read_ok = false;
    cs.count_high_fresh = true;
    cs.count_low_fresh = false;
    (void)current_sensor_convert(&cs);
    CHECK(cs.current_valid == false);
    CHECK(cs.reason == CURRENT_SENSOR_REASON_ADC_READ);

    CHECK(strcmp(current_sensor_reason_str(CURRENT_SENSOR_REASON_SENSOR_SATURATION), "sensor_saturation") == 0);
    CHECK(strcmp(current_sensor_range_str(CURRENT_SENSOR_RANGE_800A), "800A") == 0);
}

static void test_current_task_measurement_state(void)
{
    static ADC_HandleTypeDef adc1, adc2;

    init_fake_app();
    app.board.current_sensor.hadc_high = &adc1;
    app.board.current_sensor.hadc_low = &adc2;
    app.current = 99.0f;
    fake_adc_set_two_read_sequence(adc_count_for_sensor_voltage(2.5f),
                                   adc_count_for_sensor_voltage(2.5f));
    run_one_current_task_iteration(&app);
    CHECK(app.current_valid == true);
    CHECK(app.current_fault == false);
    CHECK(app.current_meas_reason == CURRENT_SENSOR_REASON_OK);
    CHECK(app.current_selected_range == CURRENT_SENSOR_RANGE_50A);
    CHECK(fabsf(app.current) < 0.05f);

    init_fake_app();
    app.board.current_sensor.hadc_high = &adc1;
    app.board.current_sensor.hadc_low = &adc2;
    app.current = 12.3f;
    fake_adc_set_status_sequence(HAL_TIMEOUT, HAL_OK);
    run_one_current_task_iteration(&app);
    CHECK(app.current_valid == false);
    CHECK(app.current_fault == false);
    CHECK(app.current_sensor_fault == false);
    CHECK(app.current_meas_reason == CURRENT_SENSOR_REASON_ADC_READ);
    CHECK(fabsf(app.current - 12.3f) < 0.001f);

    for(int i = 0; i < 25; i++)
    {
        fake_adc_set_status_sequence(HAL_TIMEOUT, HAL_OK);
        run_one_current_task_iteration(&app);
    }
    CHECK(app.current_sensor_fault == true);
    CHECK(app.current_fault == true);
    CHECK(app.current_fault_reason == CURRENT_FAULT_REASON_SENSOR_ADC_READ);
}


static void test_current_task_threshold_faults(void)
{
    static ADC_HandleTypeDef adc1, adc2;

    init_fake_app();
    app.state = STATE_DISCARGE;
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    app.board.current_sensor.hadc_high = &adc1;
    app.board.current_sensor.hadc_low = &adc2;

    for(int i = 0; i < 25; i++)
    {
        fake_adc_set_two_read_sequence(adc_count_for_sensor_voltage(2.725f),  /* +90 A on 800 A / C_SENSE_H */
                                       adc_count_for_sensor_voltage(4.75f));   /* 50 A channel clamped / C_SENSE_L */
        run_one_current_task_iteration(&app);
    }

    CHECK(app.current_valid == true);
    CHECK(app.current_selected_range == CURRENT_SENSOR_RANGE_800A);
    CHECK(fabsf(app.current - 90.0f) < 1.0f);
    CHECK(app.current_overcurrent_fault == true);
    CHECK(app.current_fault_latched == true);
    CHECK(app.current_fault == true);
    CHECK(app.current_fault_latched_reason == CURRENT_FAULT_REASON_DISCHARGE_OVERCURRENT);
    CHECK(app.bms_state == false);
    CHECK(bms_pin_state == GPIO_PIN_RESET);

    /* The second half verifies a valid cold reading, so restore a working mux. */
    fake_mux_write_enable = 1;
    init_fake_app();
    app.state = STATE_START;
    app.bms_state = true;
    bms_pin_state = GPIO_PIN_SET;
    app.board.current_sensor.hadc_high = &adc1;
    app.board.current_sensor.hadc_low = &adc2;

    for(int i = 0; i < 2; i++)
    {
        fake_adc_set_two_read_sequence(adc_count_for_sensor_voltage(2.50625f), /* +2.5 A on 800 A / C_SENSE_H */
                                       adc_count_for_sensor_voltage(2.6f));     /* +2.5 A on 50 A / C_SENSE_L */
        run_one_current_task_iteration(&app);
    }

    CHECK(app.current_valid == true);
    CHECK(fabsf(app.current - 2.5f) < 0.2f);
    CHECK(app.current_overcurrent_fault == true);
    CHECK(app.current_fault_latched == true);
    CHECK(app.current_fault_latched_reason == CURRENT_FAULT_REASON_PRECHARGE_FAST_OVERCURRENT);
    CHECK(app.bms_state == false);
}
