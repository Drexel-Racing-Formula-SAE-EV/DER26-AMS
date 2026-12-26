/*
 * Author: Mahad Faisal* (2026)
 * AMS host tests: fake ADBMS6830 driver.
 * Included by ams_host_test_runner.c, not compiled on its own.
 */

static int fake_adbms_wrpwm_fail_after_ok = -1;
/* The commands to the chips are fakes here; cell_monitor.c above them is the real one. */
static bool fake_port_lock(void *board, uint32_t wait_ms) { (void)board; (void)wait_ms; adbms_spi_lock(); return true; }
static void fake_port_unlock(void *board) { (void)board; adbms_spi_unlock(); }
static uint32_t fake_port_now_ms(void *board) { (void)board; return HAL_GetTick(); }
static uint32_t fake_port_stamp_ms(void *board) { (void)board; return osKernelGetTickCount(); }
const cell_port_t cell_board_port = {
    .lock = fake_port_lock, .unlock = fake_port_unlock,
    .now_ms = fake_port_now_ms, .stamp_ms = fake_port_stamp_ms
};
#include "drivers/cell_monitor/cell_monitor.c"
bool adbms6830_topology_valid(const adbms6830_driver_t *dev) { return (dev != NULL) && (dev->port != NULL) && (dev->ics != NULL) && (dev->num_ics > 0); }
uint32_t adbms6830_runtime_time_us(const adbms6830_driver_t *dev) { return (dev->time_us_fn != NULL) ? dev->time_us_fn(dev->runtime_hook_ctx) : HAL_GetTick() * 1000u; }
cell_result_t adBms6830_init(adbms6830_driver_t* dev, const cell_config_t *config, adbms6830_asic* ics, uint8_t ics_capacity, const cell_port_t *port, void *board){ const uint8_t num_ics = config->chips, physical_chain_count = config->chain_length; const adbms_string selected_string = config->end; if((dev == NULL) || (num_ics == 0u) || (num_ics > ics_capacity) || (num_ics > ADBMS6830_MAX_TRACKED_ICS) || (physical_chain_count < num_ics) || (physical_chain_count > ADBMS6830_MAX_PHYSICAL_DEVICES) || (ics == NULL)){ return CELL_ERROR; } dev->num_ics=num_ics; dev->physical_chain_count=physical_chain_count; dev->ics_capacity=ics_capacity; dev->ics=ics; dev->port=port; dev->board=board; dev->config=*config; dev->string=selected_string; dev->write_string=selected_string; dev->monitored_cell_count=config->cells_per_chip; memset(&dev->spi_debug, 0, sizeof(dev->spi_debug)); memset(&dev->health, 0, sizeof(dev->health)); memset(&dev->diag, 0, sizeof(dev->diag)); dev->spi_debug.last_status=CELL_OK; dev->spi_debug.last_tx_status=CELL_OK; dev->spi_debug.last_rx_status=CELL_OK; dev->spi_debug.last_xfer_status=CELL_OK; dev->health.last_status=CELL_OK; dev->health.sid_valid_ic_mask=(uint16_t)((1u << num_ics) - 1u); for(uint8_t ic=0; ic<ADBMS6830_MAX_TRACKED_ICS; ic++){ dev->last_cell_updated_mask[ic]=0u; dev->last_cell_pec_mask[ic]=0u; dev->last_temp_updated_mask[ic]=0u; if(ic<num_ics){ dev->diag[ic].sid_valid=true; dev->diag[ic].device_id=ADBMS6830B_DEVICE_ID; dev->diag[ic].sid[1]=(uint8_t)(ADBMS6830B_DEVICE_ID<<1u); } } return fake_adbms_init_status; }
bool adbms6830_set_monitored_cell_count(adbms6830_driver_t *dev, uint8_t cell_count)
{
    if((dev == NULL) || (dev->ics == NULL) || (dev->num_ics == 0u) ||
       (cell_count == 0u) || (cell_count > CELL))
    {
        return false;
    }
    dev->monitored_cell_count = cell_count;
    return true;
}
static cell_result_t fake_adbms_wrpwm_next_status(void)
{
    if(fake_adbms_wrpwm_fail_after_ok == 0)
    {
        return CELL_ERROR;
    }
    if(fake_adbms_wrpwm_fail_after_ok > 0)
    {
        fake_adbms_wrpwm_fail_after_ok--;
    }
    return fake_adbms_wrpwm_status;
}
void adbms6830_reset_cfg(adbms6830_driver_t *dev){(void)dev;}
void adbms6830_srst(adbms6830_driver_t *dev){(void)dev;}
void adbms6830_wrcfga(adbms6830_driver_t *dev){(void)dev;}
void adbms6830_wrcfgb(adbms6830_driver_t *dev){(void)adbms6830_wrcfgb_checked(dev);}
cell_result_t adbms6830_wrcfgb_checked(adbms6830_driver_t *dev)
{
    (void)dev;
    return fake_adbms_wrcfgb_status;
}
cell_result_t adbms6830_wrcfgb_checked_reason(
    adbms6830_driver_t *dev,
    adbms6830_cfgb_write_reason_t reason)
{
    (void)reason;
    return adbms6830_wrcfgb_checked(dev);
}
void adbms6830_disable_discharge_timer_shadow(adbms6830_driver_t *dev)
{
    if((dev == NULL) || (dev->ics == NULL) || (dev->num_ics <= 0))
    {
        return;
    }
    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
    {
        dev->ics[ic].tx_cfgb.dtmen = 0u;
        dev->ics[ic].tx_cfgb.dtrng = 0u;
        dev->ics[ic].tx_cfgb.dcto = 0u;
    }
}
const char *adbms6830_cfgb_write_reason_str(adbms6830_cfgb_write_reason_t reason)
{
    switch(reason)
    {
    case ADBMS6830_CFGB_WRITE_UNSPECIFIED: return "unspecified";
    case ADBMS6830_CFGB_WRITE_INITIALIZATION: return "initialization";
    case ADBMS6830_CFGB_WRITE_BALANCE_APPLY: return "balance_apply";
    case ADBMS6830_CFGB_WRITE_BALANCE_CLEAR: return "balance_clear";
    case ADBMS6830_CFGB_WRITE_BALANCE_RECOVERY: return "balance_recovery";
    case ADBMS6830_CFGB_WRITE_CONFIG_STRESS: return "config_stress";
    case ADBMS6830_CFGB_WRITE_DISCHARGE_TIMER_CONFIG: return "timer_config";
    default: return "unknown";
    }
}
cell_result_t adbms6830_wrpwma_checked(adbms6830_driver_t *dev){(void)dev; return fake_adbms_wrpwm_next_status();}
cell_result_t adbms6830_wrpwmb_checked(adbms6830_driver_t *dev){(void)dev; return fake_adbms_wrpwm_next_status();}
cell_result_t adbms6830_write_pwm_checked(adbms6830_driver_t *dev){(void)dev; return fake_adbms_wrpwm_next_status();}
void adbms6830_rdcfga(adbms6830_driver_t *dev){(void)dev;}
void adbms6830_rdcfgb(adbms6830_driver_t *dev){(void)dev;}
cell_result_t adbms6830_verify_balance_readback(adbms6830_driver_t *dev){
    if(fake_balance_verify_cooperative_wait){
        cell_result_t status = dev->cooperative_wait_fn(dev->runtime_hook_ctx, 3000u);
        if(status != CELL_OK) return status;
    }
    return fake_adbms_balance_verify_status;
}
void adbms6830_adcv(adbms6830_driver_t *dev, RD rd, CONT cont, DCP dcp, RSTF rstf, OW_C_S owcs){(void)dev;(void)rd;(void)cont;(void)dcp;(void)rstf;(void)owcs;}
void adbms6830_wakeup(adbms6830_driver_t* dev){(void)dev;}
cell_result_t adbms6830_wakeup_checked(adbms6830_driver_t* dev){return (dev != NULL) ? CELL_OK : CELL_ERROR;}
/* System fixtures stub silicon; real reference logic is covered by the production driver SIL. */
cell_result_t adbms6830_prepare_reference(adbms6830_driver_t* dev){return (dev != NULL) ? CELL_OK : CELL_ERROR;}
cell_result_t adbms6830_mute_checked(adbms6830_driver_t *dev){ if(dev){ dev->health.mute_count++; return CELL_OK; } return CELL_ERROR; }
cell_result_t adbms6830_transaction_session_begin(adbms6830_driver_t *dev, bool *owned){ if(!dev || !owned) return CELL_ERROR; *owned = !dev->session.active; dev->session.active = true; return CELL_OK; }
void adbms6830_transaction_session_end(adbms6830_driver_t *dev, bool owned){ if(dev && owned) dev->session.active = false; }
cell_result_t adbms6830_unmute_checked(adbms6830_driver_t *dev){ if(dev){ dev->health.unmute_count++; return CELL_OK; } return CELL_ERROR; }
cell_result_t adbms6830_run_startup_post(adbms6830_driver_t *dev){ if(dev){ dev->post.passed = true; dev->post.stage = ADBMS6830_POST_PASS; return CELL_OK; } return CELL_ERROR; }
cell_result_t adbms6830_run_aux2_redundancy(adbms6830_driver_t *dev, uint8_t sensor_num){ if(fake_phased_diag_timing) fake_tick+=20; if(!dev || sensor_num>=ADBMS6830_TEMP_SENSOR_COUNT) return CELL_ERROR; dev->aux2_health.sensor=sensor_num; dev->aux2_health.valid_mask=(dev->num_ics>=16)?UINT16_MAX:(uint16_t)((1u<<(uint8_t)dev->num_ics)-1u); dev->aux2_health.disagree_mask=0u; dev->aux2_health.count++; return CELL_OK; }
cell_result_t adbms6830_thermistor_open_wire_step(adbms6830_driver_t *dev, uint8_t sensor, bool *complete) {
 if(!complete || !dev) return CELL_ERROR;
 if(fake_phased_diag_timing) {
   fake_tick+=25;
   if(!dev->therm_phase.pending) { dev->therm_phase.pending=true; dev->therm_phase.started_ms=fake_tick; dev->therm_ow_health.valid_mask=0; *complete=false; return CELL_OK; }
   dev->therm_phase.pending=false;
 }
 *complete=true; fake_completing_diag_step=true;
 cell_result_t result=adbms6830_run_thermistor_open_wire(dev,sensor);
 fake_completing_diag_step=false; return result;
}
cell_result_t adbms6830_run_thermistor_open_wire(adbms6830_driver_t *dev, uint8_t sensor_num){ if(fake_phased_diag_timing && !fake_completing_diag_step) { fake_tick+=32; fake_compact_diag_calls++; } if(!dev || sensor_num>=ADBMS6830_TEMP_SENSOR_COUNT) return CELL_ERROR; dev->therm_ow_health.sensor=sensor_num; dev->therm_ow_health.valid_mask=(dev->num_ics>=16)?UINT16_MAX:(uint16_t)((1u<<(uint8_t)dev->num_ics)-1u); dev->therm_ow_health.suspect_mask=0u; dev->therm_ow_health.count++; return CELL_OK; }
cell_result_t adbms6830_run_s_periodic_diagnostic(adbms6830_driver_t *dev){ return dev ? CELL_OK : CELL_ERROR; }
cell_result_t adbms6830_wait_cooperative(adbms6830_driver_t *dev, uint32_t microseconds){ return (dev != NULL && microseconds <= UINT16_MAX) ? adbms6830_us_delay(dev, (uint16_t)microseconds) : CELL_ERROR; }
void adbms6830_bind_runtime_hooks(adbms6830_driver_t *dev, adbms6830_cooperative_wait_fn_t wait_fn, adbms6830_time_us_fn_t time_fn, void *ctx){ if(dev){ dev->cooperative_wait_fn=wait_fn; dev->time_us_fn=time_fn; dev->runtime_hook_ctx=ctx; } }
void adbms6830_session_begin_scan(adbms6830_driver_t *dev){ if(dev){ dev->session.wake_count_scan_start=dev->session.full_wake_count; } }
void adbms6830_session_end_scan(adbms6830_driver_t *dev){ if(dev){ dev->session.wake_count_last_scan=dev->session.full_wake_count-dev->session.wake_count_scan_start; } }
const adbms6830_session_health_t *adbms6830_session_health_get(const adbms6830_driver_t *dev){ return dev ? &dev->session : NULL; }
cell_result_t adbms6830_session_inject_gap_once(adbms6830_driver_t *dev, uint32_t gap_us, bool bypass_guard)
{
    if((dev == NULL) || (gap_us == 0u) || (gap_us > 100000u)) return CELL_ERROR;
    dev->session.inject_gap_us_once = gap_us;
    dev->session.inject_bypass_guard_once = bypass_guard;
    return CELL_OK;
}
cell_result_t adbms6830_us_delay(adbms6830_driver_t* dev, uint16_t microseconds)
{
    if(dev == NULL)
    {
        return CELL_ERROR;
    }
    if(fake_adbms_delay_calls < (sizeof(fake_adbms_delay_values_us) /
                                  sizeof(fake_adbms_delay_values_us[0])))
    {
        fake_adbms_delay_values_us[fake_adbms_delay_calls] = microseconds;
    }
    fake_adbms_delay_calls++;
    if(fake_adbms_delay_advances_tick)
    {
        fake_tick += ((uint32_t)microseconds + 999u) / 1000u;
    }
    return CELL_OK;
}
cell_result_t adbms6830_start_adc_cell_voltage_measurement(adbms6830_driver_t *dev){return (dev != NULL) ? fake_adbms_start_conversion_status : CELL_ERROR;}
void adbms6830_parse_cell(adbms6830_driver_t *dev, uint8_t *data, GRP grp){(void)dev;(void)data;(void)grp;}
void adbms6830_wakeup_cold(adbms6830_driver_t* dev){ if(dev){ dev->spi_debug.last_op = ADBMS6830_SPI_OP_COLD_WAKE; } }
cell_result_t adbms6830_read_cell_voltages(adbms6830_driver_t *dev){
    if(dev){
        for(uint8_t ic=0; ic<ADBMS6830_MAX_TRACKED_ICS; ic++){
            dev->last_cell_updated_mask[ic]=0u;
            dev->last_cell_pec_mask[ic]=0u;
        }
        if(fake_adbms_read_cell_status != CELL_OK){
            return fake_adbms_read_cell_status;
        }
        for(uint8_t ic=0; (dev->ics != NULL) && (ic < (uint8_t)dev->num_ics) && (ic < ADBMS6830_MAX_TRACKED_ICS); ic++){
            if(fake_adbms_use_custom_voltage_masks){
                dev->last_cell_updated_mask[ic]=(uint16_t)(fake_adbms_updated_masks[ic] & 0x7FFFu);
                dev->last_cell_pec_mask[ic]=(uint16_t)(fake_adbms_pec_masks[ic] & 0x7FFFu);
            }
            else{
                dev->last_cell_updated_mask[ic]=0x7FFFu;
                dev->last_cell_pec_mask[ic]=0u;
            }
        }
        return CELL_OK;
    }
    return CELL_ERROR;
}
cell_result_t adbms6830_read_cell_voltage_products(adbms6830_driver_t *dev,
                                                       bool read_avg8,
                                                       bool read_filtered)
{
    cell_result_t status = adbms6830_read_cell_voltages(dev);
    if((status != CELL_OK) || (dev == NULL) || (dev->ics == NULL))
    {
        return status;
    }
    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
    {
        dev->last_acell_updated_mask[ic] = read_avg8 ? dev->last_cell_updated_mask[ic] : 0u;
        dev->last_acell_pec_mask[ic] = read_avg8 ? dev->last_cell_pec_mask[ic] : 0u;
        dev->last_fcell_updated_mask[ic] = read_filtered ? dev->last_cell_updated_mask[ic] : 0u;
        dev->last_fcell_pec_mask[ic] = read_filtered ? dev->last_cell_pec_mask[ic] : 0u;
        for(uint8_t cell = 0u; cell < CELL; cell++)
        {
            dev->ics[ic].acell.ac_codes[cell] = dev->ics[ic].cell.c_codes[cell];
            dev->ics[ic].fcell.fc_codes[cell] = dev->ics[ic].cell.c_codes[cell];
        }
    }
    if(read_filtered)
    {
        if(dev->filtered_successful_epoch_count < UINT8_MAX)
        {
            dev->filtered_successful_epoch_count++;
        }
        dev->filtered_voltage_ready = (dev->filtered_successful_epoch_count >= 2u);
    }
    return CELL_OK;
}
static uint16_t fake_adbms_expected_ic_mask(const adbms6830_driver_t *dev)
{
    if((dev == NULL) || (dev->num_ics <= 0)) return 0u;
    if(dev->num_ics >= 16) return UINT16_MAX;
    return (uint16_t)((1u << (uint8_t)dev->num_ics) - 1u);
}

cell_result_t adbms6830_capture_cs_comparison(adbms6830_driver_t *dev)
{
    if(dev == NULL) return CELL_ERROR;
    dev->spi_debug.last_op = ADBMS6830_SPI_OP_CS_COMPARE;
    dev->spi_debug.last_status = CELL_OK;
    return CELL_OK;
}

cell_result_t adbms6830_capture_s_adc(adbms6830_driver_t *dev)
{
    if(dev == NULL) return CELL_ERROR;
    memset(&dev->sadc_debug, 0, sizeof(dev->sadc_debug));
    dev->sadc_debug.valid = true;
    dev->sadc_debug.group_count = ADBMS6830_SADC_GROUP_COUNT;
    dev->sadc_debug.expected_ic_mask = fake_adbms_expected_ic_mask(dev);
    dev->sadc_debug.wake_status = CELL_OK;
    dev->sadc_debug.command_status = CELL_OK;
    dev->sadc_debug.delay_status = CELL_OK;
    dev->sadc_debug.overall_status = CELL_OK;
    for(uint8_t group = 0u; group < ADBMS6830_SADC_GROUP_COUNT; group++)
    {
        dev->sadc_debug.group_read_status[group] = CELL_OK;
        dev->sadc_debug.pec_pass_mask[group] = dev->sadc_debug.expected_ic_mask;
        dev->sadc_debug.transport_valid_mask[group] = dev->sadc_debug.expected_ic_mask;
    }
    for(uint8_t ic = 0u; ic < ADBMS6830_MAX_TRACKED_ICS; ic++)
    {
        dev->last_scell_updated_mask[ic] = (ic < (uint8_t)dev->num_ics) ? 0x7FFFu : 0u;
        dev->last_scell_pec_mask[ic] = 0u;
    }
    dev->spi_debug.last_op = ADBMS6830_SPI_OP_S_ADC_DUMP;
    dev->spi_debug.last_status = CELL_OK;
    return CELL_OK;
}

cell_result_t adbms6830_capture_c_adc(adbms6830_driver_t *dev)
{
    if(dev == NULL) return CELL_ERROR;
    memset(&dev->cadc_debug, 0, sizeof(dev->cadc_debug));
    dev->cadc_debug.valid = true;
    dev->cadc_debug.group_count = ADBMS6830_CADC_GROUP_COUNT;
    dev->cadc_debug.expected_ic_mask = fake_adbms_expected_ic_mask(dev);
    dev->cadc_debug.wake_status = CELL_OK;
    dev->cadc_debug.command_status = CELL_OK;
    dev->cadc_debug.poll_status = CELL_OK;
    dev->cadc_debug.poll_complete = true;
    dev->cadc_debug.conversion_time_us = 1000u;
    dev->cadc_debug.poll_clock_bytes = 4u;
    dev->cadc_debug.overall_status = CELL_OK;
    for(uint8_t group = 0u; group < ADBMS6830_CADC_GROUP_COUNT; group++)
    {
        dev->cadc_debug.group_read_status[group] = CELL_OK;
        dev->cadc_debug.pec_pass_mask[group] = dev->cadc_debug.expected_ic_mask;
        dev->cadc_debug.transport_valid_mask[group] = dev->cadc_debug.expected_ic_mask;
    }
    for(uint8_t ic = 0u; ic < ADBMS6830_MAX_TRACKED_ICS; ic++)
    {
        dev->last_cell_updated_mask[ic] = (ic < (uint8_t)dev->num_ics) ? 0x7FFFu : 0u;
        dev->last_cell_pec_mask[ic] = 0u;
    }
    dev->spi_debug.last_op = ADBMS6830_SPI_OP_C_ADC_DUMP;
    dev->spi_debug.last_status = CELL_OK;
    return CELL_OK;
}

cell_result_t adbms6830_profile_conversion_timing(
    adbms6830_driver_t *dev,
    adbms6830_timing_kind_t kind,
    adbms6830_timing_result_t *result)
{
    if((dev == NULL) || (result == NULL) || (kind > ADBMS6830_TIMING_AUX_ADC))
    {
        return CELL_ERROR;
    }
    memset(result, 0, sizeof(*result));
    result->kind = kind;
    result->wake_status = CELL_OK;
    result->command_status = CELL_OK;
    result->poll_status = CELL_OK;
    result->overall_status = CELL_OK;
    result->elapsed_us = 1000u + ((uint32_t)kind * 100u);
    result->poll_clock_bytes = 4u;
    result->complete = true;
    dev->spi_debug.last_op = ADBMS6830_SPI_OP_CONVERSION_TIMING;
    dev->spi_debug.last_status = CELL_OK;
    return CELL_OK;
}

const char *adbms6830_timing_kind_name(adbms6830_timing_kind_t kind)
{
    switch(kind)
    {
        case ADBMS6830_TIMING_C_ADC: return "C_ADC";
        case ADBMS6830_TIMING_S_ADC: return "S_ADC";
        case ADBMS6830_TIMING_AUX_ADC: return "AUX_ADC";
        default: return "UNKNOWN";
    }
}

cell_result_t adbms6830_config_write_readback_cycle(
    adbms6830_driver_t *dev,
    adbms6830_config_cycle_result_t *result)
{
    if((dev == NULL) || (result == NULL)) return CELL_ERROR;
    memset(result, 0, sizeof(*result));
    result->write_cfga_status = CELL_OK;
    result->write_cfgb_status = CELL_OK;
    result->readback_status = fake_adbms_diag_status;
    result->overall_status = fake_adbms_diag_status;
    result->cfga_mismatch_mask = 0u;
    result->cfgb_mismatch_mask = fake_adbms_config_mismatch_mask;
    dev->spi_debug.last_op = ADBMS6830_SPI_OP_CONFIG_STRESS;
    dev->spi_debug.last_status = result->overall_status;
    return result->overall_status;
}

cell_result_t adbms6830_recovery_check(adbms6830_driver_t *dev)
{
    if(dev == NULL) return CELL_ERROR;
    memset(&dev->recovery_debug, 0, sizeof(dev->recovery_debug));
    dev->recovery_debug.wake_status = CELL_OK;
    dev->recovery_debug.sid_status = CELL_OK;
    dev->recovery_debug.write_cfga_status = CELL_OK;
    dev->recovery_debug.write_cfgb_status = CELL_OK;
    dev->recovery_debug.config_status = fake_adbms_diag_status;
    dev->recovery_debug.diagnostic_status = fake_adbms_diag_status;
    dev->recovery_debug.cadc_status = CELL_OK;
    dev->recovery_debug.sid_valid_mask = fake_adbms_expected_ic_mask(dev);
    dev->recovery_debug.config_mismatch_mask = fake_adbms_config_mismatch_mask;
    dev->recovery_debug.reference_fault_mask = dev->health.reference_fault_ic_mask;
    dev->recovery_debug.status_fault_mask = dev->health.status_fault_ic_mask;
    dev->recovery_debug.cadc_valid_ic_mask = fake_adbms_expected_ic_mask(dev);
    dev->recovery_debug.overall_status = fake_adbms_diag_status;
    dev->spi_debug.last_op = ADBMS6830_SPI_OP_RECOVERY;
    dev->spi_debug.last_status = dev->recovery_debug.overall_status;
    return dev->recovery_debug.overall_status;
}

cell_result_t adbms6830_read_raw_register(adbms6830_driver_t *dev,
                                              adbms6830_raw_register_t reg,
                                              adbms6830_raw_read_t *result)
{
    if((dev == NULL) || (result == NULL) || (reg > ADBMS6830_RAW_PWMB))
    {
        return CELL_ERROR;
    }
    memset(result, 0, sizeof(*result));
    result->reg = reg;
    result->status = CELL_OK;
    result->pec_pass_mask = fake_adbms_expected_ic_mask(dev);
    dev->spi_debug.last_op = ADBMS6830_SPI_OP_RAW_DUMP;
    dev->spi_debug.last_status = CELL_OK;
    return CELL_OK;
}

const char *adbms6830_raw_register_name(adbms6830_raw_register_t reg)
{
    static const char *const names[] = {
        "CFGA", "CFGB", "CVA", "CVB", "CVC", "CVD", "CVE", "CVF",
        "SVA", "SVB", "SVC", "SVD", "SVE", "SVF",
        "AUXA", "AUXB", "AUXC", "AUXD",
        "STATA", "STATB", "STATC", "STATD", "STATE", "COMM", "PWMA", "PWMB"
    };
    return ((unsigned)reg < (sizeof(names) / sizeof(names[0]))) ? names[reg] : "UNKNOWN";
}

cell_result_t adbms6830_temp_debug_capture(adbms6830_driver_t *dev,
                                                uint8_t sensor_num,
                                                bool force_aux_capture)
{
    if((dev == NULL) || (sensor_num >= 24u)) return CELL_ERROR;
    memset(&dev->temp_debug, 0, sizeof(dev->temp_debug));
    dev->temp_debug.valid = true;
    dev->temp_debug.sensor_num = sensor_num;
    dev->temp_debug.forced_aux_capture = force_aux_capture;
    dev->temp_debug.expected_ic_mask = fake_adbms_expected_ic_mask(dev);
    dev->temp_debug.select_status = CELL_OK;
    dev->temp_debug.wrc_status = CELL_OK;
    dev->temp_debug.pre_rdcomm_status = CELL_OK;
    dev->temp_debug.stcomm_status = CELL_OK;
    dev->temp_debug.rdcomm_status = CELL_OK;
    dev->temp_debug.wake_status = CELL_OK;
    dev->temp_debug.adax_status = CELL_OK;
    dev->temp_debug.rdaux_status = CELL_OK;
    dev->temp_debug.overall_status = CELL_OK;
    return CELL_OK;
}

cell_result_t adbms6830_temp_bus_idle_capture(adbms6830_driver_t *dev)
{
    if(dev == NULL) return CELL_ERROR;
    memset(&dev->temp_bus_debug, 0, sizeof(dev->temp_bus_debug));
    dev->temp_bus_debug.valid = true;
    dev->temp_bus_debug.wake_status = CELL_OK;
    dev->temp_bus_debug.adax_status = CELL_OK;
    dev->temp_bus_debug.rdauxb_status = CELL_OK;
    dev->temp_bus_debug.overall_status = CELL_OK;
    dev->temp_bus_debug.expected_ic_mask = fake_adbms_expected_ic_mask(dev);
    dev->temp_bus_debug.pec_pass_mask = dev->temp_bus_debug.expected_ic_mask;
    dev->temp_bus_debug.transport_valid_mask = dev->temp_bus_debug.expected_ic_mask;
    dev->temp_bus_debug.gpio4_code_valid_mask = dev->temp_bus_debug.expected_ic_mask;
    dev->temp_bus_debug.gpio5_code_valid_mask = dev->temp_bus_debug.expected_ic_mask;
    for(uint8_t ic = 0u; ic < ADBMS6830_MAX_TRACKED_ICS; ic++)
    {
        dev->temp_bus_debug.gpio4_raw[ic] = 23333;
        dev->temp_bus_debug.gpio5_raw[ic] = 23333;
    }
    return CELL_OK;
}


cell_result_t adbms6830_temp_bus_scan_capture(adbms6830_driver_t *dev)
{
    adbms6830_temp_bus_scan_t *scan;
    uint16_t expected;

    if(dev == NULL) return CELL_ERROR;

    scan = &dev->temp_bus_scan;
    memset(scan, 0, sizeof(*scan));
    expected = fake_adbms_expected_ic_mask(dev);

    scan->valid = true;
    scan->first_address = ADBMS6830_TEMP_BUS_SCAN_FIRST_ADDR;
    scan->address_count = ADBMS6830_TEMP_BUS_SCAN_ADDRESS_COUNT;
    scan->data_byte = ADBMS6830_TEMP_BUS_SCAN_DATA_BYTE;
    scan->expected_ic_mask = expected;
    scan->overall_status = CELL_OK;
    scan->any_ack_address_bitmap = 0x07u;
    scan->full_ack_address_bitmap = 0x07u;

    for(uint8_t index = 0u;
        index < ADBMS6830_TEMP_BUS_SCAN_ADDRESS_COUNT;
        index++)
    {
        bool ack = index < 3u;

        scan->probe_status[index] = ack ? CELL_OK : CELL_ERROR;
        scan->transport_status[index] = CELL_OK;
        scan->wrc_status[index] = CELL_OK;
        scan->pre_rdcomm_status[index] = CELL_OK;
        scan->stcomm_status[index] = CELL_OK;
        scan->rdcomm_status[index] = CELL_OK;
        scan->pre_comm_match_mask[index] = expected;
        scan->comm_pec_pass_mask[index] = expected;
        scan->comm_transport_valid_mask[index] = expected;
        scan->address_ack_mask[index] = ack ? expected : 0u;
        scan->data_ack_mask[index] = ack ? expected : 0u;
        scan->acknowledged_mask[index] = ack ? expected : 0u;

        for(uint8_t ic = 0u; ic < ADBMS6830_MAX_TRACKED_ICS; ic++)
        {
            scan->rdcomm_packet[index][ic][0] = ack ? 0x67u : 0x6Fu;
            scan->rdcomm_packet[index][ic][2] = ack ? 0x77u : 0x7Fu;
        }
    }

    return CELL_OK;
}

void adbms6830_spi_debug_enable(adbms6830_driver_t *dev, bool enable){ if(dev) dev->spi_debug.enabled = enable; }
void adbms6830_spi_debug_clear(adbms6830_driver_t *dev){ if(dev){ bool en = dev->spi_debug.enabled; memset(&dev->spi_debug, 0, sizeof(dev->spi_debug)); dev->spi_debug.enabled = en; } }
const adbms6830_spi_debug_t *adbms6830_spi_debug_get(const adbms6830_driver_t *dev){ return dev ? &dev->spi_debug : NULL; }
const char *adbms6830_spi_op_str(adbms6830_spi_op_t op){
    switch(op){
        case ADBMS6830_SPI_OP_NONE: return "none";
        case ADBMS6830_SPI_OP_CMD: return "cmd";
        case ADBMS6830_SPI_OP_WR48: return "wr48";
        case ADBMS6830_SPI_OP_RD48: return "rd48";
        case ADBMS6830_SPI_OP_STCOMM: return "stcomm";
        case ADBMS6830_SPI_OP_PROBE: return "probe";
        case ADBMS6830_SPI_OP_WAKE: return "wake";
        case ADBMS6830_SPI_OP_COLD_WAKE: return "cold_wake";
        case ADBMS6830_SPI_OP_READ_SID: return "read_sid";
        case ADBMS6830_SPI_OP_READ_STATUS: return "read_status";
        case ADBMS6830_SPI_OP_DIAGNOSTIC_REFRESH: return "diagnostic_refresh";
        case ADBMS6830_SPI_OP_STARTUP_BASELINE: return "startup_baseline";
        case ADBMS6830_SPI_OP_CLEAR_FLAGS: return "clear_flags";
        case ADBMS6830_SPI_OP_CONFIG_CHECK: return "config_check";
        case ADBMS6830_SPI_OP_BALANCE_CHECK: return "balance_check";
        case ADBMS6830_SPI_OP_CELL_ADC_SELF_TEST: return "cell_adc_diag";
        case ADBMS6830_SPI_OP_OPEN_WIRE_BASELINE: return "open_wire_baseline";
        case ADBMS6830_SPI_OP_OPEN_WIRE_EVEN: return "open_wire_even";
        case ADBMS6830_SPI_OP_OPEN_WIRE_ODD: return "open_wire_odd";
        case ADBMS6830_SPI_OP_OPEN_WIRE_FULL: return "open_wire_full";
        case ADBMS6830_SPI_OP_AUX_GPIO_DIAG: return "aux_gpio_diag";
        case ADBMS6830_SPI_OP_SCOPE: return "scope";
        default: return "unknown";
    }
}
cell_result_t adbms6830_spi_probe_rdcfga(adbms6830_driver_t *dev){
    if(dev == NULL) return CELL_ERROR;
    dev->spi_debug.last_op = ADBMS6830_SPI_OP_PROBE;
    dev->spi_debug.last_status = CELL_OK;
    dev->spi_debug.rx_count++;
    return CELL_OK;
}
cell_result_t adbms6830_spi_probe_rdcfga_on_string(adbms6830_driver_t *dev, adbms_string string){
    if((dev == NULL) || (string > STRING_B)) return CELL_ERROR;
    adbms_string previous = dev->string;
    dev->string = string;
    cell_result_t status = adbms6830_spi_probe_rdcfga(dev);
    dev->spi_debug.last_string = string;
    dev->string = previous;
    return status;
}
cell_result_t adbms6830_scope_activity(adbms6830_driver_t *dev, adbms_string string, adbms6830_scope_mode_t mode, uint16_t repeat_count){
    if((dev == NULL) || (string > STRING_B) || (repeat_count == 0u)) return CELL_ERROR;
    adbms_string previous = dev->string;
    uint16_t repeat = (repeat_count > 100u) ? 100u : repeat_count;
    dev->string = string;
    dev->spi_debug.enabled = true;
    dev->spi_debug.last_op = ADBMS6830_SPI_OP_SCOPE;
    dev->spi_debug.last_string = string;
    dev->spi_debug.last_status = CELL_OK;
    dev->spi_debug.last_cmd[0] = 0x00u;
    dev->spi_debug.last_cmd[1] = 0x02u;
    if(mode == ADBMS6830_SCOPE_READ){
        dev->spi_debug.rx_count += repeat;
    }
    else{
        dev->spi_debug.tx_count += repeat;
    }
    dev->string = previous;
    return CELL_OK;
}
cell_result_t adbms6830_read_sid(adbms6830_driver_t *dev){
    if(dev == NULL) return CELL_ERROR;
    dev->health.sid_valid_ic_mask = 0u;
    dev->health.sid_identity_mismatch_ic_mask = 0u;
    for(uint8_t ic = 0u; (dev->ics != NULL) && (ic < (uint8_t)dev->num_ics) && (ic < ADBMS6830_MAX_TRACKED_ICS); ic++){
        for(uint8_t b = 0u; b < RSID; b++){
            dev->diag[ic].sid[b] = (uint8_t)(0x10u + (ic * 0x10u) + b);
            dev->ics[ic].sid.sid[b] = dev->diag[ic].sid[b];
        }
        dev->diag[ic].sid[1] = (uint8_t)(ADBMS6830B_DEVICE_ID << 1u);
        dev->ics[ic].sid.sid[1] = dev->diag[ic].sid[1];
        dev->diag[ic].device_id = ADBMS6830B_DEVICE_ID;
        dev->diag[ic].sid_valid = true;
        dev->health.sid_valid_ic_mask |= (uint16_t)(1u << ic);
    }
    dev->spi_debug.last_op = ADBMS6830_SPI_OP_READ_SID;
    dev->spi_debug.last_status = CELL_OK;
    dev->spi_debug.rx_count++;
    return CELL_OK;
}
cell_result_t adbms6830_read_status(adbms6830_driver_t *dev, bool inject_spiflt){
    if(dev == NULL) return CELL_ERROR;
    for(uint8_t ic = 0u; (ic < (uint8_t)dev->num_ics) && (ic < ADBMS6830_MAX_TRACKED_ICS); ic++){
        dev->diag[ic].statc_valid = true;
        dev->diag[ic].statd_valid = true;
        dev->diag[ic].state_valid = true;
        dev->diag[ic].spiflt = inject_spiflt ? 1u : 0u;
        dev->diag[ic].sleep = 0u;
        dev->diag[ic].thsd = 0u;
        dev->diag[ic].oscchk = 0u;
        dev->diag[ic].revision = 1u;
    }
    dev->spi_debug.last_op = ADBMS6830_SPI_OP_READ_STATUS;
    dev->spi_debug.last_status = CELL_OK;
    dev->spi_debug.rx_count += 3u;
    return CELL_OK;
}
cell_result_t adbms6830_start_status_conversion(adbms6830_driver_t *dev){
    return dev != NULL ? CELL_OK : CELL_ERROR;
}
cell_result_t adbms6830_complete_status_conversion(adbms6830_driver_t *dev){
    return adbms6830_refresh_diagnostics(dev);
}
cell_result_t adbms6830_refresh_diagnostics(adbms6830_driver_t *dev){
    if(dev == NULL) return CELL_ERROR;
    for(uint8_t ic = 0u; (ic < (uint8_t)dev->num_ics) && (ic < ADBMS6830_MAX_TRACKED_ICS); ic++){
        dev->diag[ic].stata_valid = true;
        dev->diag[ic].statb_valid = true;
        dev->diag[ic].reference_values_valid = true;
        dev->diag[ic].vref2_mv = 3000;
        dev->diag[ic].vd_mv = 3300;
        dev->diag[ic].va_mv = 5000;
        dev->diag[ic].vres_mv = 3000;
        dev->diag[ic].die_temp_deci_c = 250;
    }
    (void)adbms6830_read_status(dev, false);
    dev->health.diagnostic_refresh_count++;
    dev->health.status_invalid_ic_mask = 0u;
    dev->health.status_fault_ic_mask = 0u;
    dev->health.reference_invalid_ic_mask = 0u;
    dev->health.reference_fault_ic_mask = 0u;
    dev->health.last_op = ADBMS6830_SPI_OP_DIAGNOSTIC_REFRESH;
    dev->health.last_status = fake_adbms_diag_status;
    return fake_adbms_diag_status;
}
cell_result_t adbms6830_establish_diagnostic_baseline(adbms6830_driver_t *dev){
    cell_result_t status;
    if(dev == NULL) return CELL_ERROR;
    dev->health.startup_baseline_count++;
    status = adbms6830_refresh_diagnostics(dev);
    dev->health.startup_baseline_passed = (status == CELL_OK);
    dev->health.last_op = ADBMS6830_SPI_OP_STARTUP_BASELINE;
    dev->health.last_status = status;
    return status;
}
bool adbms6830_diagnostic_transport_ok(const adbms6830_driver_t *dev){
    uint16_t expected_mask;

    if((dev == NULL) || (dev->num_ics <= 0) ||
       ((uint32_t)dev->num_ics > ADBMS6830_MAX_TRACKED_ICS)){
        return false;
    }
    expected_mask = (uint16_t)((1u << (uint8_t)dev->num_ics) - 1u);
    return ((dev->health.sid_valid_ic_mask & expected_mask) == expected_mask) &&
           ((dev->health.sid_identity_mismatch_ic_mask & expected_mask) == 0u) &&
           ((dev->health.status_invalid_ic_mask & expected_mask) == 0u) &&
           ((dev->health.reference_invalid_ic_mask & expected_mask) == 0u);
}
bool adbms6830_non_cs_diagnostics_ok(const adbms6830_driver_t *dev){
    uint16_t non_cs_fault_mask;

    if(!adbms6830_diagnostic_transport_ok(dev)){
        return false;
    }
    non_cs_fault_mask =
        (uint16_t)(dev->health.supply_flag_fault_ic_mask |
                   dev->health.memory_fault_ic_mask |
                   dev->health.digital_fault_ic_mask |
                   dev->health.oscillator_counter_fault_ic_mask |
                   dev->health.cell_ovuv_fault_ic_mask |
                   dev->health.reference_fault_ic_mask);
    return non_cs_fault_mask == 0u;
}
bool adbms6830_safety_diagnostics_ok(const adbms6830_driver_t *dev){
    if(!adbms6830_non_cs_diagnostics_ok(dev)){
        return false;
    }

#if AMS_VOLTAGE_MODE == AMS_VOLTAGE_MODE_C_ONLY_MVP
    return dev->health.startup_baseline_passed;
#else
    return dev->health.startup_baseline_passed &&
           (dev->health.cs_fault_ic_mask == 0u);
#endif
}
void adbms6830_note_external_counter_increments(adbms6830_driver_t *dev,
                                                 uint8_t increment_count){
    if(dev == NULL) return;
    fake_external_counter_note_calls++;
    fake_external_counter_increment_total += increment_count;
    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics && ic < ADBMS6830_MAX_TRACKED_ICS; ic++){
        uint16_t bit = (uint16_t)(1u << ic);
        if((dev->spi_debug.cmd_counter_expected_mask & bit) == 0u) continue;
        for(uint8_t n = 0u; n < increment_count; n++){
            uint8_t current = (uint8_t)(dev->spi_debug.expected_cmd_counter[ic] & 0x3Fu);
            dev->spi_debug.expected_cmd_counter[ic] =
                ((current == 0u) || (current >= 63u)) ? 1u : (uint8_t)(current + 1u);
        }
    }
}
void adbms6830_resync_command_counter_tracking(adbms6830_driver_t *dev){
    if(dev == NULL) return;
    fake_counter_resync_calls++;
    dev->spi_debug.cmd_counter_expected_mask = 0u;
    dev->spi_debug.cmd_counter_mismatch_mask = 0u;
    dev->health.last_cmd_counter_mismatch_mask = 0u;
    memset(dev->spi_debug.expected_cmd_counter, 0,
           sizeof(dev->spi_debug.expected_cmd_counter));
}
cell_result_t adbms6830_clear_all_flags(adbms6830_driver_t *dev){
    if(dev == NULL) return CELL_ERROR;
    dev->spi_debug.last_op = ADBMS6830_SPI_OP_CLEAR_FLAGS;
    dev->spi_debug.last_status = CELL_OK;
    dev->spi_debug.tx_count++;
    return CELL_OK;
}
const adbms6830_diag_health_t *adbms6830_diag_health_get(const adbms6830_driver_t *dev){ return dev ? &dev->health : NULL; }
void adbms6830_diag_health_clear(adbms6830_driver_t *dev){ if(dev){ bool startup_ok = dev->health.startup_baseline_passed; uint16_t sid_valid = dev->health.sid_valid_ic_mask; uint16_t sid_mismatch = dev->health.sid_identity_mismatch_ic_mask; memset(&dev->health, 0, sizeof(dev->health)); dev->health.last_status = CELL_OK; dev->health.startup_baseline_passed = startup_ok; dev->health.sid_valid_ic_mask = sid_valid; dev->health.sid_identity_mismatch_ic_mask = sid_mismatch; } }
cell_result_t adbms6830_wrcfga_checked(adbms6830_driver_t *dev){ return dev ? CELL_OK : CELL_ERROR; }
/* A chip reset by itself is tested on the rig (host_tests/rig, r0 to r13). */
void adbms6830_link_forget(adbms6830_driver_t *dev) { (void)dev; }
cell_result_t adbms6830_clear_chip_flags(adbms6830_driver_t *dev, uint8_t ic) { (void)dev; (void)ic; return CELL_OK; }
uint16_t adbms6830_confirm_resets(adbms6830_driver_t *dev) { dev->health.suspect_reset_mask = 0u; return 0u; }
cell_result_t adbms6830_verify_config_readback(adbms6830_driver_t *dev){
    if(dev == NULL) return CELL_ERROR;
    dev->health.config_readback_count++;
    dev->health.last_op = ADBMS6830_SPI_OP_CONFIG_CHECK;
    dev->health.last_status = fake_adbms_diag_status;
    dev->spi_debug.last_op = ADBMS6830_SPI_OP_CONFIG_CHECK;
    dev->spi_debug.last_status = fake_adbms_diag_status;
    dev->health.configa_mismatch_mask = 0u;
    dev->health.configb_mismatch_mask = fake_adbms_config_mismatch_mask;
    dev->health.config_mismatch_mask = fake_adbms_config_mismatch_mask;
    for(uint8_t ic = 0u; ic < ADBMS6830_MAX_TRACKED_ICS; ic++){
        if((fake_adbms_config_mismatch_mask & (uint16_t)(1u << ic)) != 0u){
            dev->health.config_mismatch_count[ic]++;
        }
    }
    return fake_adbms_diag_status;
}

static uint32_t host_adbms_config_fingerprint(const adbms6830_driver_t *dev,
                                              bool readback)
{
    uint32_t hash = 2166136261u;
    if((dev == NULL) || (dev->ics == NULL) || (dev->num_ics <= 0)) return 0u;
    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
    {
        const uint8_t *cfga = readback ? dev->ics[ic].configa.rx_data :
                                         dev->ics[ic].configa.tx_data;
        const uint8_t *cfgb = readback ? dev->ics[ic].configb.rx_data :
                                         dev->ics[ic].configb.tx_data;
        hash ^= ic; hash *= 16777619u;
        for(uint8_t byte = 0u; byte < TX_DATA; byte++)
        {
            hash ^= cfga[byte]; hash *= 16777619u;
        }
        for(uint8_t byte = 0u; byte < TX_DATA; byte++)
        {
            hash ^= cfgb[byte]; hash *= 16777619u;
        }
    }
    return hash;
}

uint32_t adbms6830_config_expected_fingerprint(const adbms6830_driver_t *dev)
{
    return host_adbms_config_fingerprint(dev, false);
}

uint32_t adbms6830_config_readback_fingerprint(const adbms6830_driver_t *dev)
{
    return host_adbms_config_fingerprint(dev, true);
}

cell_result_t adbms6830_run_cell_adc_self_test(adbms6830_driver_t *dev){
    if(dev == NULL) return CELL_ERROR;
    dev->health.cell_adc_self_test_count++;
    dev->health.last_op = ADBMS6830_SPI_OP_CELL_ADC_SELF_TEST;
    dev->health.last_status = fake_adbms_diag_status;
    dev->spi_debug.last_op = ADBMS6830_SPI_OP_CELL_ADC_SELF_TEST;
    dev->spi_debug.last_status = fake_adbms_diag_status;
    return fake_adbms_diag_status;
}

static cell_result_t fake_adbms6830_open_wire_baseline(adbms6830_driver_t *dev)
{
    if(dev == NULL) return CELL_ERROR;
    dev->health.open_wire_baseline_count++;
    dev->health.open_wire_baseline_valid_ic_mask = 0u;
    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics && ic < ADBMS6830_MAX_TRACKED_ICS; ic++){
        uint16_t bit = (uint16_t)(1u << ic);
        dev->diag[ic].open_wire_baseline_valid = (fake_adbms_diag_status == CELL_OK);
        dev->diag[ic].open_wire_even_valid = false;
        dev->diag[ic].open_wire_odd_valid = false;
        dev->diag[ic].open_wire_even_fault_mask = 0u;
        dev->diag[ic].open_wire_odd_fault_mask = 0u;
        dev->diag[ic].open_wire_even_attenuation_fault_mask = 0u;
        dev->diag[ic].open_wire_odd_attenuation_fault_mask = 0u;
        dev->diag[ic].open_wire_fault_mask = 0u;
        if(dev->diag[ic].open_wire_baseline_valid){
            dev->health.open_wire_baseline_valid_ic_mask |= bit;
        }
    }
    dev->health.last_op = ADBMS6830_SPI_OP_OPEN_WIRE_BASELINE;
    dev->health.last_status = fake_adbms_diag_status;
    return fake_adbms_diag_status;
}

static cell_result_t fake_adbms6830_open_wire_phase(adbms6830_driver_t *dev, bool odd_channels){
    if(dev == NULL) return CELL_ERROR;
    dev->health.last_op = odd_channels ? ADBMS6830_SPI_OP_OPEN_WIRE_ODD : ADBMS6830_SPI_OP_OPEN_WIRE_EVEN;
    dev->health.last_status = fake_adbms_diag_status;
    dev->spi_debug.last_op = dev->health.last_op;
    dev->spi_debug.last_status = fake_adbms_diag_status;
    if(odd_channels) dev->health.open_wire_odd_count++; else dev->health.open_wire_even_count++;
    dev->health.open_wire_even_valid_ic_mask = 0u;
    dev->health.open_wire_odd_valid_ic_mask = 0u;
    dev->health.open_wire_incomplete_ic_mask = 0u;
    dev->health.open_wire_fault_ic_mask = 0u;
    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics && ic < ADBMS6830_MAX_TRACKED_ICS; ic++){
        uint16_t bit = (uint16_t)(1u << ic);
        if(odd_channels){
            dev->diag[ic].open_wire_odd_valid = (fake_adbms_diag_status == CELL_OK);
            dev->diag[ic].open_wire_odd_fault_mask = 0u;
        }
        else{
            dev->diag[ic].open_wire_even_valid = (fake_adbms_diag_status == CELL_OK);
            dev->diag[ic].open_wire_even_fault_mask = 0u;
        }
        dev->diag[ic].open_wire_fault_mask =
            (uint16_t)(dev->diag[ic].open_wire_even_fault_mask |
                       dev->diag[ic].open_wire_odd_fault_mask);
        dev->health.open_wire_cell_fault_mask[ic] = dev->diag[ic].open_wire_fault_mask;
        if(dev->diag[ic].open_wire_even_valid) dev->health.open_wire_even_valid_ic_mask |= bit;
        if(dev->diag[ic].open_wire_odd_valid) dev->health.open_wire_odd_valid_ic_mask |= bit;
        if((!dev->diag[ic].open_wire_baseline_valid) ||
           (!dev->diag[ic].open_wire_even_valid) ||
           (!dev->diag[ic].open_wire_odd_valid)){
            dev->health.open_wire_incomplete_ic_mask |= bit;
        }
    }
    return fake_adbms_diag_status;
}

cell_result_t adbms6830_run_open_wire_check(adbms6830_driver_t *dev, bool odd_channels)
{
    cell_result_t status = fake_adbms6830_open_wire_baseline(dev);
    if(status != CELL_OK) return status;
    return fake_adbms6830_open_wire_phase(dev, odd_channels);
}

cell_result_t adbms6830_run_open_wire_check_path(
    adbms6830_driver_t *dev,
    adbms6830_open_wire_path_t path,
    bool odd_channels)
{
    if(dev == NULL) return CELL_ERROR;
    dev->health.open_wire_last_path = path;
    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics && ic < ADBMS6830_MAX_TRACKED_ICS; ic++){
        dev->diag[ic].open_wire_path = path;
    }
    return adbms6830_run_open_wire_check(dev, odd_channels);
}

cell_result_t adbms6830_run_open_wire_diagnostic_path(
    adbms6830_driver_t *dev,
    adbms6830_open_wire_path_t path)
{
    cell_result_t baseline_status;
    cell_result_t even_status;
    cell_result_t odd_status;
    cell_result_t result;
    if(dev == NULL) return CELL_ERROR;
    dev->health.open_wire_last_path = path;
    dev->health.open_wire_full_count++;
    if(path == ADBMS6830_OPEN_WIRE_PATH_C) dev->health.open_wire_c_full_count++;
    else dev->health.open_wire_s_full_count++;
    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics && ic < ADBMS6830_MAX_TRACKED_ICS; ic++){
        dev->diag[ic].open_wire_path = path;
    }
    baseline_status = fake_adbms6830_open_wire_baseline(dev);
    even_status = (baseline_status == CELL_OK) ?
                  fake_adbms6830_open_wire_phase(dev, false) : baseline_status;
    odd_status = (baseline_status == CELL_OK) ?
                 fake_adbms6830_open_wire_phase(dev, true) : baseline_status;
    result = ((baseline_status == CELL_OK) &&
              (even_status == CELL_OK) && (odd_status == CELL_OK) &&
              (dev->health.open_wire_incomplete_ic_mask == 0u) &&
              (dev->health.open_wire_fault_ic_mask == 0u)) ? CELL_OK : CELL_ERROR;
    dev->health.last_op = ADBMS6830_SPI_OP_OPEN_WIRE_FULL;
    dev->health.last_status = result;
    dev->spi_debug.last_op = ADBMS6830_SPI_OP_OPEN_WIRE_FULL;
    dev->spi_debug.last_status = result;
    return result;
}

cell_result_t adbms6830_run_open_wire_diagnostic(adbms6830_driver_t *dev)
{
    cell_result_t baseline_status;
    cell_result_t even_status;
    cell_result_t odd_status;
    cell_result_t result;
    if(dev == NULL) return CELL_ERROR;
    dev->health.open_wire_full_count++;
    baseline_status = fake_adbms6830_open_wire_baseline(dev);
    even_status = (baseline_status == CELL_OK) ?
                  fake_adbms6830_open_wire_phase(dev, false) : baseline_status;
    odd_status = (baseline_status == CELL_OK) ?
                 fake_adbms6830_open_wire_phase(dev, true) : baseline_status;
    result = ((baseline_status == CELL_OK) &&
              (even_status == CELL_OK) && (odd_status == CELL_OK) &&
              (dev->health.open_wire_incomplete_ic_mask == 0u) &&
              (dev->health.open_wire_fault_ic_mask == 0u)) ? CELL_OK : CELL_ERROR;
    dev->health.last_op = ADBMS6830_SPI_OP_OPEN_WIRE_FULL;
    dev->health.last_status = result;
    dev->spi_debug.last_op = ADBMS6830_SPI_OP_OPEN_WIRE_FULL;
    dev->spi_debug.last_status = result;
    return result;
}
cell_result_t adbms6830_run_aux_gpio_diagnostic(adbms6830_driver_t *dev){
    if(dev == NULL) return CELL_ERROR;
    dev->health.aux_gpio_diag_count++;
    dev->health.last_op = ADBMS6830_SPI_OP_AUX_GPIO_DIAG;
    dev->health.last_status = fake_adbms_diag_status;
    dev->spi_debug.last_op = ADBMS6830_SPI_OP_AUX_GPIO_DIAG;
    dev->spi_debug.last_status = fake_adbms_diag_status;
    return fake_adbms_diag_status;
}

int mux_read_gpio_voltage(adbms6830_driver_t *dev, uint8_t sensor_num){
    if(fake_mux_write_enable && dev && dev->ics && dev->num_ics > 0 && sensor_num < 24){
        for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics && ic < ADBMS6830_MAX_TRACKED_ICS; ic++){
            dev->ics[ic].temp.raw[sensor_num] = (int16_t)((2.5f/0.000150f)-10000.0f);
            dev->last_temp_updated_mask[ic] |= (uint32_t)(1UL << sensor_num);
        }
    }
    else if(dev && sensor_num < 24){
        for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics && ic < ADBMS6830_MAX_TRACKED_ICS; ic++){
            dev->last_temp_updated_mask[ic] |= (uint32_t)(1UL << sensor_num);
        }
    }
    return (sensor_num < 24) ? 0 : -1;
}
int adbms6830_read_temp_raw(adbms6830_driver_t *dev, uint8_t ic_idx, uint8_t sensor_num, int16_t *out_raw){ (void)dev;(void)ic_idx;(void)sensor_num; if(out_raw) *out_raw=0; return 0; }
int mux_set_channel(adbms6830_driver_t *dev, uint8_t sensor_num){ (void)dev; return sensor_num < 24 ? 0 : -1; }
