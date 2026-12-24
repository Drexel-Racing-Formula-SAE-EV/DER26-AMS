/*
 * Author: Mahad Faisal* (2026)
 * AMS host tests: fake ADBMS2950 driver and ADC reads.
 * Included by ams_host_test_runner.c, not compiled on its own.
 */

void adbms2950_gpo_set(adbms2950_driver_t *dev, GPO gp, CFGA_GPO state){(void)dev;(void)gp;(void)state;} void adbms2950_wakeup(adbms2950_driver_t *dev){(void)dev;} void adbms2950_wrcfga(adbms2950_driver_t *dev){(void)dev;} void adbms2950_rdcfga(adbms2950_driver_t *dev){(void)dev;} void adbms2950_rdvb(adbms2950_driver_t *dev){(void)dev;} void adbms2950_rdi(adbms2950_driver_t *dev){(void)dev;} void adbms2950_adv(adbms2950_driver_t *dev, adv_ *adv){(void)dev;(void)adv;} void adbms2950_plv(adbms2950_driver_t *dev){(void)dev;} void adbms2950_rdv1d(adbms2950_driver_t *dev){(void)dev;}
HAL_StatusTypeDef adbms2950_init_mixed_chain(adbms2950_driver_t *dev,
                                              uint8_t num_asics,
                                              adbms2950_asic *ics,
                                              uint8_t ics_capacity,
                                              SPI_HandleTypeDef *hspi,
                                              GPIO_TypeDef *cs_a,
                                              GPIO_TypeDef *cs_b,
                                              uint16_t pin_a,
                                              uint16_t pin_b,
                                              TIM_HandleTypeDef *htim,
                                              adbms_string primary_string,
                                              bool issue_chain_reset,
                                              bool enable_hv_dividers)
{
    if((dev == NULL) || (ics == NULL) || (num_asics == 0u) ||
       (num_asics > ics_capacity) || (num_asics > ADBMS2950_MAX_TRACKED_ICS) ||
       (hspi == NULL) || (htim == NULL) || (cs_a == NULL) || (cs_b == NULL) ||
       (pin_a == 0u) || (pin_b == 0u) || (primary_string > STRING_B))
    {
        return HAL_ERROR;
    }
    memset(dev, 0, sizeof(*dev));
    memset(ics, 0, sizeof(*ics) * num_asics);
    dev->num_ics = num_asics;
    dev->ics_capacity = ics_capacity;
    dev->ics = ics;
    dev->hspi = hspi;
    dev->cs_port[STRING_A] = cs_a;
    dev->cs_port[STRING_B] = cs_b;
    dev->cs_pin[STRING_A] = pin_a;
    dev->cs_pin[STRING_B] = pin_b;
    dev->htim = htim;
    dev->string = primary_string;
    dev->write_string = primary_string;
	fake_apm_init_string = primary_string;
	fake_apm_init_requested_reset = issue_chain_reset;
	fake_apm_init_enabled_dividers = enable_hv_dividers;
    dev->spi_debug.enabled = true;
    dev->calibration.profile = ADBMS2950_CAL_PROFILE_DER_APM;
    dev->calibration.shunt_resistance_ohm = ADBMS2950_DER_SHUNT_RESISTANCE_OHM;
    dev->calibration.current_gain = ADBMS2950_DEFAULT_CURRENT_GAIN;
    dev->calibration.current_offset_uv = ADBMS2950_DEFAULT_CURRENT_OFFSET_UV;
    dev->calibration.current_polarity = ADBMS2950_DEFAULT_CURRENT_POLARITY;
    dev->calibration.vb1_divider_ratio = ADBMS2950_DER_VB1_DIVIDER_RATIO;
    dev->calibration.vb2_divider_ratio = ADBMS2950_DER_VB2_DIVIDER_RATIO;
    dev->health.hv_dividers_enabled = enable_hv_dividers;
    dev->health.last_status = fake_apm_init_status;
    if(fake_apm_init_status == HAL_OK)
    {
        dev->health.initialized = true;
        dev->health.sid_valid = true;
        dev->health.config_valid = true;
        dev->health.i1_calibrated = true;
        dev->health.i1_continuous_ready = true;
        dev->health.i1_conversion_count = 136u;
        dev->health.last_i1_conversion_count = 136u;
        dev->health.counter_seen = true;
        dev->health.counter_advanced = true;
        dev->health.device_id = ADBMS2950B_DEVICE_ID;
        dev->health.sid[5] = (uint8_t)(ADBMS2950B_DEVICE_ID << 1u);
    }
    return fake_apm_init_status;
}
HAL_StatusTypeDef adbms2950_wakeup_checked(adbms2950_driver_t *dev){ return dev ? HAL_OK : HAL_ERROR; }
HAL_StatusTypeDef adbms2950_us_delay(adbms2950_driver_t *dev, uint16_t us){ (void)us; return dev ? HAL_OK : HAL_ERROR; }
void adbms2950_spi_debug_enable(adbms2950_driver_t *dev, bool enable){ if(dev) dev->spi_debug.enabled = enable; }
void adbms2950_spi_debug_clear(adbms2950_driver_t *dev){ if(dev){ bool en = dev->spi_debug.enabled; memset(&dev->spi_debug, 0, sizeof(dev->spi_debug)); dev->spi_debug.enabled = en; } }
const adbms2950_spi_debug_t *adbms2950_spi_debug_get(const adbms2950_driver_t *dev){ return dev ? &dev->spi_debug : NULL; }
const adbms2950_health_t *adbms2950_health_get(const adbms2950_driver_t *dev){ return dev ? &dev->health : NULL; }
HAL_StatusTypeDef adbms2950_set_calibration_profile(adbms2950_driver_t *dev, adbms2950_calibration_profile_t profile){
    if(dev == NULL) return HAL_ERROR;
    if(profile == ADBMS2950_CAL_PROFILE_DER_APM){
        dev->calibration.profile=profile; dev->calibration.shunt_resistance_ohm=ADBMS2950_DER_SHUNT_RESISTANCE_OHM; dev->calibration.vb1_divider_ratio=ADBMS2950_DER_VB1_DIVIDER_RATIO; dev->calibration.vb2_divider_ratio=ADBMS2950_DER_VB2_DIVIDER_RATIO;
    } else if(profile == ADBMS2950_CAL_PROFILE_EVAL_BASIC){
        dev->calibration.profile=profile; dev->calibration.shunt_resistance_ohm=ADBMS2950_EVAL_SHUNT_RESISTANCE_OHM; dev->calibration.vb1_divider_ratio=ADBMS2950_EVAL_VB1_DIVIDER_RATIO; dev->calibration.vb2_divider_ratio=ADBMS2950_EVAL_VB2_DIVIDER_RATIO;
    } else return HAL_ERROR;
    dev->calibration.current_gain=ADBMS2950_DEFAULT_CURRENT_GAIN; dev->calibration.current_offset_uv=ADBMS2950_DEFAULT_CURRENT_OFFSET_UV; dev->calibration.current_polarity=ADBMS2950_DEFAULT_CURRENT_POLARITY;
    dev->health.sample_valid=false; dev->health.current_valid=false; dev->health.pack_voltage_valid=false; dev->redundant_sample.valid=false;
    return HAL_OK;
}
HAL_StatusTypeDef adbms2950_set_calibration(adbms2950_driver_t *dev, const adbms2950_calibration_t *cal){ if((dev==NULL)||(cal==NULL)||(cal->shunt_resistance_ohm<=0.0f)) return HAL_ERROR; dev->calibration=*cal; return HAL_OK; }
const adbms2950_calibration_t *adbms2950_calibration_get(const adbms2950_driver_t *dev){ return dev ? &dev->calibration : NULL; }
const char *adbms2950_calibration_profile_str(adbms2950_calibration_profile_t profile){ return (profile==ADBMS2950_CAL_PROFILE_DER_APM)?"DER_APM_100uR":((profile==ADBMS2950_CAL_PROFILE_EVAL_BASIC)?"EVAL_BASIC_50uR":((profile==ADBMS2950_CAL_PROFILE_CUSTOM)?"CUSTOM":"INVALID")); }
HAL_StatusTypeDef adbms2950_read_redundant_sample(adbms2950_driver_t *dev, uint32_t now_ms){
    if((dev==NULL)||!dev->health.initialized) return HAL_ERROR;
    memset(&dev->redundant_sample,0,sizeof(dev->redundant_sample)); dev->redundant_sample.last_status=fake_apm_sample_status;
    if(fake_apm_sample_status!=HAL_OK) return fake_apm_sample_status;
    dev->redundant_sample.valid=true; dev->redundant_sample.last_update_ms=now_ms; dev->redundant_sample.i1_raw=fake_apm_i1_raw; dev->redundant_sample.i2_raw=-fake_apm_i1_raw; dev->redundant_sample.vb1_raw=fake_apm_vb1_raw; dev->redundant_sample.vb2_raw=(int16_t)(-fake_apm_vb1_raw); dev->redundant_sample.current1_a=(float)fake_apm_i1_raw*0.01f; dev->redundant_sample.current2_a=dev->redundant_sample.current1_a; dev->redundant_sample.pack_voltage1_v=(float)fake_apm_vb1_raw*VBAT1_SCALE*dev->calibration.vb1_divider_ratio; dev->redundant_sample.pack_voltage2_v=dev->redundant_sample.pack_voltage1_v; return HAL_OK;
}
const adbms2950_redundant_sample_t *adbms2950_redundant_sample_get(const adbms2950_driver_t *dev){ return dev ? &dev->redundant_sample : NULL; }
HAL_StatusTypeDef adbms2950_i2c_write_probe(adbms2950_driver_t *dev, uint8_t address_7bit, uint8_t data_byte, adbms2950_i2c_probe_result_t *result){
    if((dev==NULL)||(result==NULL)||(address_7bit>0x7Fu)) return HAL_ERROR;
    memset(result,0,sizeof(*result)); result->transport_status=HAL_OK; result->address_7bit=address_7bit; result->write_data=data_byte; result->address_ack=(address_7bit==0x50u); result->data_ack=result->address_ack; result->pre_rdcomm[0]=0x68u; result->pre_rdcomm[1]=(uint8_t)(address_7bit<<1u); result->pre_rdcomm[2]=0x08u; result->pre_rdcomm[3]=data_byte; result->pre_rdcomm[4]=0x19u; result->pre_rdcomm[5]=0xFFu; memcpy(result->post_rdcomm,result->pre_rdcomm,TX_DATA); result->post_rdcomm[0]=result->address_ack?0x67u:0x6Fu; result->post_rdcomm[2]=result->data_ack?0x77u:0x7Fu; return (result->address_ack&&result->data_ack)?HAL_OK:HAL_ERROR;
}
void adbms2950_health_clear_counters(adbms2950_driver_t *dev){ if(dev){ dev->health.sample_count=0u; dev->health.sample_error_count=0u; dev->health.pec_error_count=0u; dev->health.counter_mismatch_count=0u; dev->health.counter_stall_count=0u; dev->health.unexpected_counter_reset_count=0u; dev->health.refup_failure_count=0u; dev->health.recovery_count=0u; dev->health.recovery_failure_count=0u; dev->spi_debug.cmd_counter_error_count=0u; dev->spi_debug.sticky_cmd_counter_mismatch_mask=0u; dev->spi_debug.sticky_unexpected_counter_reset_mask=0u; } }
const char *adbms2950_spi_op_str(adbms2950_spi_op_t op){
    switch(op){
        case ADBMS2950_SPI_OP_NONE: return "none";
        case ADBMS2950_SPI_OP_CMD: return "cmd";
        case ADBMS2950_SPI_OP_WR48: return "wr48";
        case ADBMS2950_SPI_OP_RD48: return "rd48";
        case ADBMS2950_SPI_OP_PROBE: return "probe";
        default: return "unknown";
    }
}
HAL_StatusTypeDef adbms2950_spi_probe_rdcfga(adbms2950_driver_t *dev){
    if(dev == NULL) return HAL_ERROR;
    dev->spi_debug.last_op = ADBMS2950_SPI_OP_PROBE;
    dev->spi_debug.last_status = HAL_OK;
    dev->spi_debug.rx_count++;
    return HAL_OK;
}
HAL_StatusTypeDef adbms2950_read_sid(adbms2950_driver_t *dev){
    if(dev == NULL) return HAL_ERROR;
    dev->health.last_status = fake_apm_probe_status;
    dev->health.sid_valid = (fake_apm_probe_status == HAL_OK);
    if(dev->health.sid_valid){ dev->health.device_id=ADBMS2950B_DEVICE_ID; dev->health.sid[5]=(uint8_t)(ADBMS2950B_DEVICE_ID<<1u); }
    return fake_apm_probe_status;
}
HAL_StatusTypeDef adbms2950_spi_probe_sid(adbms2950_driver_t *dev){
    HAL_StatusTypeDef s=adbms2950_read_sid(dev); if(dev){ dev->spi_debug.last_op=ADBMS2950_SPI_OP_PROBE; dev->spi_debug.last_status=s; dev->spi_debug.rx_count++; } return s;
}
HAL_StatusTypeDef adbms2950_read_status(adbms2950_driver_t *dev){ if(!dev) return HAL_ERROR; dev->health.i1_calibrated=(fake_apm_sample_status==HAL_OK); return fake_apm_sample_status; }
HAL_StatusTypeDef adbms2950_read_primary_sample(adbms2950_driver_t *dev, uint32_t now_ms){
    if((dev == NULL) || !dev->health.initialized) return HAL_ERROR;
    dev->health.last_status=fake_apm_sample_status;
    if(fake_apm_sample_status != HAL_OK){ dev->health.sample_valid=false; dev->health.current_valid=false; dev->health.pack_voltage_valid=false; if(dev->health.sample_error_count!=UINT32_MAX) dev->health.sample_error_count++; return fake_apm_sample_status; }
    dev->health.i1_calibrated=true; dev->health.i1_continuous_ready=true; dev->health.counter_seen=true; dev->health.counter_advanced=true; dev->health.i1_conversion_count++; dev->health.last_i1_conversion_count=dev->health.i1_conversion_count; dev->health.last_i1cntpha=(uint16_t)(dev->health.i1_conversion_count<<2u); dev->health.sample_valid=true; dev->health.current_valid=true; dev->health.pack_voltage_valid=dev->health.hv_dividers_enabled; dev->health.i1_raw=fake_apm_i1_raw; dev->health.vb1_raw=fake_apm_vb1_raw; dev->health.current_a=(float)fake_apm_i1_raw*0.01f; dev->health.pack_voltage_v=(float)fake_apm_vb1_raw*VBAT1_SCALE*dev->calibration.vb1_divider_ratio; dev->health.last_update_ms=now_ms; if(dev->health.sample_count!=UINT32_MAX) dev->health.sample_count++; return HAL_OK;
}
void adbms2950_note_compatible_adi1(adbms2950_driver_t *dev){ if(dev){ dev->health.counter_seen=false; dev->health.counter_advanced=false; dev->health.sample_valid=false; dev->health.current_valid=false; dev->health.pack_voltage_valid=false; } }
HAL_StatusTypeDef adbms2950_verify_config_readback(adbms2950_driver_t *dev){ return dev ? fake_apm_init_status : HAL_ERROR; }
HAL_StatusTypeDef adbms2950_verify_refup(adbms2950_driver_t *dev){
    if(dev == NULL) return HAL_ERROR;
    dev->health.refup_valid = (fake_apm_init_status == HAL_OK);
    dev->health.refup = dev->health.refup_valid;
    dev->health.last_status = fake_apm_init_status;
    return fake_apm_init_status;
}
HAL_StatusTypeDef adbms2950_read_flag(adbms2950_driver_t *dev){
    if(dev == NULL) return HAL_ERROR;
    dev->health.flag_valid = (fake_apm_sample_status == HAL_OK);
    dev->health.last_status = fake_apm_sample_status;
    return fake_apm_sample_status;
}
HAL_StatusTypeDef adbms2950_read_core_snapshot(adbms2950_driver_t *dev, adbms2950_core_snapshot_t *snapshot){
    if((dev == NULL) || (snapshot == NULL)) return HAL_ERROR;
    memset(snapshot, 0, sizeof(*snapshot));
    snapshot->valid = (fake_apm_sample_status == HAL_OK);
    snapshot->last_status = fake_apm_sample_status;
    memcpy(snapshot->sid, dev->health.sid, TX_DATA);
    snapshot->cfga_ccnt = snapshot->cfgb_ccnt = snapshot->status_ccnt =
        snapshot->flag_ccnt = snapshot->sid_ccnt = dev->health.last_cmd_counter;
    dev->core_snapshot = *snapshot;
    return fake_apm_sample_status;
}
HAL_StatusTypeDef adbms2950_recover(adbms2950_driver_t *dev, bool allow_chain_reset){
    (void)allow_chain_reset;
    if(dev == NULL) return HAL_ERROR;
    dev->health.initialized = (fake_apm_init_status == HAL_OK);
    dev->health.i1_continuous_ready = dev->health.initialized;
    dev->health.refup_valid = dev->health.initialized;
    dev->health.refup = dev->health.initialized;
    dev->health.last_status = fake_apm_init_status;
    if(fake_apm_init_status == HAL_OK) dev->health.recovery_count++;
    else dev->health.recovery_failure_count++;
    return fake_apm_init_status;
}
const char *adbms2950_stage_str(adbms2950_stage_t stage){
    switch(stage){
        case ADBMS2950_STAGE_IDLE: return "IDLE";
        case ADBMS2950_STAGE_REFUP: return "REFUP";
        case ADBMS2950_STAGE_SAMPLE: return "SAMPLE";
        case ADBMS2950_STAGE_RECOVERY: return "RECOVERY";
        default: return "OTHER";
    }
}
const char *adbms2950_reason_str(adbms2950_reason_t reason){
    switch(reason){
        case ADBMS2950_REASON_NONE: return "NONE";
        case ADBMS2950_REASON_PEC: return "PEC";
        case ADBMS2950_REASON_COMMAND_COUNTER: return "COMMAND_COUNTER";
        default: return "OTHER";
    }
}
void adbms2950_resync_command_counter_tracking(adbms2950_driver_t *dev){
    if(dev){ dev->spi_debug.cmd_counter_expected_mask = 0u; dev->spi_debug.cmd_counter_mismatch_mask = 0u; }
}
HAL_StatusTypeDef stm32f767z_adc_switch_channel(ADC_HandleTypeDef *hadc, uint32_t channel){ (void)channel; return hadc ? HAL_OK : HAL_ERROR; }
stm32f767z_adc_read_result_t stm32f767z_adc_read_checked(ADC_HandleTypeDef *hadc, uint32_t timeout_ms){
    (void)timeout_ms;
    stm32f767z_adc_read_result_t r = { HAL_ERROR, 0u };
    uint32_t idx;

    if(!hadc) return r;

    idx = fake_adc_read_index;
    if(idx > 1u) idx = 1u;

    r.status = fake_adc_read_statuses[idx];
    r.count = (r.status == HAL_OK) ? fake_adc_read_counts[idx] : 0u;
    fake_adc_read_index++;
    return r;
}
uint16_t stm32f767z_adc_read(ADC_HandleTypeDef *hadc){ return stm32f767z_adc_read_checked(hadc, 5u).count; }
