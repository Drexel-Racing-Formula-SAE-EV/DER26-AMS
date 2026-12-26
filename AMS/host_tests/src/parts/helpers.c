/*
 * Author: Mahad Faisal* (2026)
 * AMS host tests: helpers used by all tests.
 * Included by ams_host_test_runner.c, not compiled on its own.
 */

static void host_can_rx_isr_only(CAN_HandleTypeDef *hcan)
{
    HAL_CAN_RxFifo0MsgPendingCallback(hcan);
}

static uint32_t host_receive_can_frame(CAN_HandleTypeDef *hcan)
{
    host_can_rx_isr_only(hcan);
    return canbus_process_rx_queue(&app.board.canbus, &app, CANBUS_RX_QUEUE_DEPTH);
}

static uint16_t word_at(uint32_t frame, uint8_t word_index){ return ((uint16_t)tx_log[frame].data[word_index*2] << 8) | tx_log[frame].data[word_index*2+1]; }
static int16_t code_for_volts(float v){ return (int16_t)((v / 0.000150f) - 10000.0f); }
static int16_t raw_for_ntc_voltage(float v){ return (int16_t)((v / 0.000150f) - 10000.0f); }
static int16_t raw_for_temp_c(float temp_c)
{
    int16_t raw = 0;
    return thermistor_adbms_raw_from_temperature_c(
               temp_c, THERMISTOR_NOMINAL_VREG_V, &raw) ?
           raw : THERMISTOR_ADBMS_RESET_CODE;
}
#if defined(DER26_STM32_SIL)
#define CHECK(cond) assert(cond)
#else
#define CHECK(cond) do{ if(!(cond)){ fprintf(stderr,"FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); exit(1);} }while(0)
#endif
#define HOST_LOGGER_FRAME_COUNT \
    (21u + (20u * NSMBS) + (AMS_ENABLE_APM_2950 ? 3u : 0u))
#define HOST_ECU_FRAME_COUNT 72u
#define HOST_ECU_COMPACT_FRAME_COUNT 5u
#define HOST_POWER_FRAME_COUNT 6u
#define HOST_ECU_FAST_BUNDLE_FRAME_COUNT \
    (HOST_ECU_COMPACT_FRAME_COUNT + HOST_POWER_FRAME_COUNT)
#define HOST_ECU_PHASE0_FRAME_COUNT 20u
#define HOST_LOGGER_PHASE0_FRAME_COUNT 45u
#define HOST_LEGACY_ECU_FRAME_OFFSET HOST_ECU_COMPACT_FRAME_COUNT
#define HOST_NONCHARGE_CAN_FRAME_COUNT HOST_ECU_FAST_BUNDLE_FRAME_COUNT
#define HOST_CHARGE_CAN_FRAME_COUNT (HOST_ECU_FAST_BUNDLE_FRAME_COUNT + 1u)
#define HOST_CHARGER_FRAME_INDEX 0u

static void sil_mark_all_heartbeats_alive(app_data_t *d);
static uint32_t host_publish_measurement_snapshot(app_data_t *d,
                                                  uint32_t voltage_tick,
                                                  float current_A,
                                                  uint32_t validity_flags);

/* The SPI that the CLI reports about the cell chips. */
static __attribute__((unused)) void test_cell_spi(SPI_HandleTypeDef *spi)
{
    app.acc.smb.port = &cell_board_port;
    app.acc.smb.board = &app.acc.smb_board;
    app.acc.smb_board.end[STRING_A].handle = app.acc.smb_board.end[STRING_B].handle = spi;
}

static void sil_bind_final_ring_topology(accumulator_t *acc)
{
    if(acc == NULL) return;
    cell_board_set(&acc->smb_board, &fake_topology_spi, &dummy_gpio, 0x0002u,
                   &dummy_gpio, 0x0004u, &fake_topology_timer);
    acc->smb.port = &cell_board_port;
    acc->smb.board = &acc->smb_board;
    acc->smb.write_string = ACCUMULATOR_SMB_STRING;
    acc->apm.hspi = &fake_topology_spi;
    acc->apm.htim = &fake_topology_timer;
    acc->apm.cs_port[STRING_A] = &dummy_gpio;
    acc->apm.cs_port[STRING_B] = &dummy_gpio;
    acc->apm.cs_pin[STRING_A] = 0x0002u;
    acc->apm.cs_pin[STRING_B] = 0x0004u;
    acc->apm.write_string = STRING_B;
}

static void init_fake_app(void){ delay_test_hook = NULL; fake_balance_verify_cooperative_wait = false; critical_exit_hook = NULL; fake_tick = 0u; memset(&app,0,sizeof(app)); ams_can_tx_scheduler_init(&app.board.canbus.tx_scheduler); ams_safety_host_reset_state(); ams_rtos_host_reset_state(); ams_rtos_diag_init(&app); app.state = STATE_START; app.can_authority_ready = true; app.acc.smb.num_ics = NSMBS; app.acc.smb.physical_chain_count = (uint8_t)ACCUMULATOR_PHYSICAL_CHAIN_COUNT; app.acc.smb.ics_capacity = NSMBS; app.acc.smb.ics = app.acc.smb_ics; app.acc.smb.string = ACCUMULATOR_SMB_STRING; app.acc.smb.monitored_cell_count = NCELLS; app.acc.smb.health.startup_baseline_passed = true; app.acc.smb.health.sid_valid_ic_mask = (uint16_t)((1u << NSMBS) - 1u); app.acc.delay_timer_ready = true; app.acc.delay_timer_status = HAL_OK; app.acc.smb_transport_ready = true; app.acc.smb_ready = true; app.acc.smb_init_status = CELL_OK; app.acc.apm.num_ics = NAPMS; app.acc.apm.ics_capacity = NAPMS; app.acc.apm.ics = app.acc.apm_ics; app.acc.apm.string = STRING_B; app.acc.apm_ready = true; app.acc.apm_init_status = HAL_OK; app.acc.apm.health.initialized = true; app.acc.apm.health.i1_calibrated = true; app.acc.apm.health.i1_continuous_ready = true; app.acc.apm.health.sid_valid = true; app.acc.apm.health.config_valid = true; app.acc.apm.health.device_id = ADBMS2950B_DEVICE_ID; app.acc.apm.health.sid[5] = (uint8_t)(ADBMS2950B_DEVICE_ID << 1u); sil_bind_final_ring_topology(&app.acc); current_fault_init(&app.current_fault_state); voltage_fault_init(&app.voltage_fault_state); temperature_fault_init(&app.temp_fault_state); ams_heartbeat_init(&app, fake_tick); ams_safety_watchdog_boot_arm(&app); app.current_meas_reason = CURRENT_SENSOR_REASON_ADC_READ; app.current_fault_reason = CURRENT_FAULT_REASON_SENSOR_NOT_READY; app.voltage_fault_reason = VOLTAGE_FAULT_REASON_NOT_READY; app.temp_fault = true; app.temp_read_fault = true; app.temp_fan_max = true; app.temp_fault_reason = TEMPERATURE_FAULT_REASON_NOT_READY; app.imd_valid = true; app.imd_ok = true; app.imd_fault = false; app.imd_status = IMD_NORMAL; app.balance_inhibit = (AMS_HW_BRINGUP_BALANCE_INHIBIT_DEFAULT != 0); app.acc.last_balance_mute_ok = true; app.acc.last_balance_durable_zero_verified = true; app.acc.last_balance_inhibit_reason = ACCUMULATOR_BALANCE_INHIBIT_SHUTDOWN; app.adbms_mute_asserted = true; app.adbms_balance_durable_zero_verified = true; app.adbms_balance_inhibit_reason = ACCUMULATOR_BALANCE_INHIBIT_SHUTDOWN; fake_adbms_voltage_masks_full_update(); fake_adc_read_index = 0u; fake_adbms_init_status = CELL_OK; fake_adbms_start_conversion_status = CELL_OK; fake_adbms_read_cell_status = CELL_OK; fake_apm_init_status = HAL_OK; fake_apm_sample_status = HAL_OK; fake_apm_probe_status = HAL_OK; fake_apm_i1_raw = 1234; fake_apm_vb1_raw = 18000; fake_apm_init_string = STRING_A; fake_apm_init_requested_reset = true; fake_apm_init_enabled_dividers = true; fake_adbms_wrcfgb_status = CELL_OK; fake_adbms_wrpwm_status = CELL_OK; fake_adbms_balance_verify_status = CELL_OK; fake_adbms_wrpwm_fail_after_ok = -1; fake_adbms_diag_status = CELL_OK; fake_adbms_config_mismatch_mask = 0u; fake_adbms_delay_advances_tick = false; fake_can_add_tx_status = HAL_OK; fake_can_add_tx_call_count = 0u; fake_can_fail_on_call = 0u; fake_can_advance_tick_per_tx_ms = 0u; fake_can_mutate_after_tx_count = 0u; fake_can_error = HAL_CAN_ERROR_NONE; fake_can_recover_status = HAL_OK; fake_can_notification_status = HAL_OK; fake_can_filter_status = HAL_OK; fake_can_filter_count = 0u; memset(fake_can_filter_log, 0, sizeof(fake_can_filter_log)); fake_rx_status = HAL_OK; fake_tim_base_start_status = HAL_OK; fake_tim_pwm_start_status = HAL_OK; fake_tim_ic_start_it_status = HAL_OK; fake_tim_ic_start_status = HAL_OK; fake_tim_total_capture = 1000u; fake_tim_high_capture = 500u; memset(&fake_rx_hdr, 0, sizeof(fake_rx_hdr)); memset(fake_rx_data, 0, sizeof(fake_rx_data)); bms_pin_state = GPIO_PIN_RESET; }

static void host_mark_updated_cells(app_data_t *d)
{
    if(d == NULL) return;
    for(uint8_t ic = 0u; ic < NSMBS; ic++)
    {
        d->acc.smb.last_cell_updated_mask[ic] = (ic < (uint8_t)d->acc.smb.num_ics) ? 0x7FFFu : 0u;
        d->acc.smb.last_cell_pec_mask[ic] = 0u;
    }
}

static void host_mark_updated_temps(app_data_t *d, uint32_t mask)
{
    if(d == NULL) return;
    for(uint8_t ic = 0u; ic < NSMBS; ic++)
    {
        d->acc.smb.last_temp_updated_mask[ic] = (ic < (uint8_t)d->acc.smb.num_ics) ? (mask & ((1UL << NTEMPS) - 1UL)) : 0u;
        /* A reading counts only with its capture time and a new sample number. */
        d->acc.smb.temp_capture_tick_valid_mask[ic] |= d->acc.smb.last_temp_updated_mask[ic];
        for(uint8_t sensor = 0u; sensor < NTEMPS; sensor++)
        {
            if((d->acc.smb.last_temp_updated_mask[ic] & (1UL << sensor)) == 0u) continue;
            d->acc.smb.temp_capture_tick_ms[ic][sensor] = fake_tick;
            d->acc.smb.temp_sample_generation[ic][sensor]++;
        }
    }
}

static void host_send_hil_cell_triplet(uint8_t seg,
                                       uint8_t first_cell,
                                       uint16_t mv0,
                                       uint16_t mv1,
                                       uint16_t mv2)
{
    memset(&fake_rx_hdr, 0, sizeof(fake_rx_hdr));
    fake_rx_hdr.IDE = CAN_ID_STD;
    fake_rx_hdr.StdId = AMS_HIL_CAN_ID_CELL_SAMPLE;
    fake_rx_hdr.DLC = 8u;
    fake_rx_data[0] = seg;
    fake_rx_data[1] = first_cell;
    fake_rx_data[2] = (uint8_t)(mv0 >> 8);
    fake_rx_data[3] = (uint8_t)(mv0 & 0xFFu);
    fake_rx_data[4] = (uint8_t)(mv1 >> 8);
    fake_rx_data[5] = (uint8_t)(mv1 & 0xFFu);
    fake_rx_data[6] = (uint8_t)(mv2 >> 8);
    fake_rx_data[7] = (uint8_t)(mv2 & 0xFFu);
    app.board.canbus.hcan = &hil_fake_hcan;
    (void)host_receive_can_frame(&hil_fake_hcan);
}

static void host_send_hil_temp_triplet(uint8_t seg,
                                       uint8_t first_sensor,
                                       int16_t t0_deci_c,
                                       int16_t t1_deci_c,
                                       int16_t t2_deci_c)
{
    memset(&fake_rx_hdr, 0, sizeof(fake_rx_hdr));
    fake_rx_hdr.IDE = CAN_ID_STD;
    fake_rx_hdr.StdId = AMS_HIL_CAN_ID_TEMP_SAMPLE;
    fake_rx_hdr.DLC = 8u;
    fake_rx_data[0] = seg;
    fake_rx_data[1] = first_sensor;
    fake_rx_data[2] = (uint8_t)((uint16_t)t0_deci_c >> 8);
    fake_rx_data[3] = (uint8_t)((uint16_t)t0_deci_c & 0xFFu);
    fake_rx_data[4] = (uint8_t)((uint16_t)t1_deci_c >> 8);
    fake_rx_data[5] = (uint8_t)((uint16_t)t1_deci_c & 0xFFu);
    fake_rx_data[6] = (uint8_t)((uint16_t)t2_deci_c >> 8);
    fake_rx_data[7] = (uint8_t)((uint16_t)t2_deci_c & 0xFFu);
    app.board.canbus.hcan = &hil_fake_hcan;
    (void)host_receive_can_frame(&hil_fake_hcan);
}
