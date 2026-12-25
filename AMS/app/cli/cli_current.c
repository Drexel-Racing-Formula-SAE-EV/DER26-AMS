/**
* @file cli_current.c
* @author Mahad Faisal* (current implementation, 2026)
* @note First version by Cole Bardin (cab572@drexel.edu)
* @brief current, estimator and power commands
* @version 0.1
* @date 2023-10-24
*
* @copyright Copyright (c) 2023
*
*/

#include "app/cli/cli_internal.h"
#include <stdio.h>
#include <string.h>

int get_current(int argc, char *argv[])
{
    int ret = 0;
    int whole = 0;
    int decimal = 0;
    current_sensor_t *cs = &data->board.current_sensor;
    current_sensor_t cs_snapshot;

    if((argc >= 2) && (argv[1] != NULL) && !strcmp(argv[1], "zero"))
    {
        if((argc >= 3) && (argv[2] != NULL) && !strcmp(argv[2], "clear"))
        {
#if AMS_ENABLE_SERVICE_CLI
            if((!data->bms_output_inhibit) || data->bms_state ||
               (data->state == STATE_CHARGE) ||
               (data->state == STATE_DISCARGE))
            {
                return cli_printline(cli,
                    "current zero clear refused: require BMS_OK inhibited, BMS low, and non-charge/non-drive state");
            }
            ams_current_window_lock();
            if((!data->bms_output_inhibit) || data->bms_state ||
               (data->state == STATE_CHARGE) ||
               (data->state == STATE_DISCARGE))
            {
                ams_current_window_unlock();
                return cli_printline(cli,
                    "current zero clear refused: safety state changed before clear");
            }
            current_sensor_zero_clear(cs);
            uint32_t change_tick = osKernelGetTickCount();
            ams_current_window_update(&data->current_window,
                                      change_tick,
                                      cs->current,
                                      cs->current_filtered,
                                      false,
                                      false,
                                      0u);
            taskENTER_CRITICAL();
            data->current_valid = false;
            data->current_meas_reason =
                CURRENT_SENSOR_REASON_CALIBRATION_CHANGED;
            taskEXIT_CRITICAL();
            ams_current_window_unlock();
            ams_runtime_identity_refresh(data, true);
            ret |= cli_printline(cli, "current zero: cleared");
            return ret;
#else
            return cli_service_action_refused("current zero clear");
#endif
        }

        if((argc >= 3) && (argv[2] != NULL) && !strcmp(argv[2], "status"))
        {
            ams_current_window_lock();
            cs_snapshot = *cs;
            ams_current_window_unlock();
            cli_fixed1(cs_snapshot.zero_offset_50a, &whole, &decimal);
            snprintf(outline, CLI_LINESZ,
                     "current zero: calibrated:%d captures:%lu offset50:%d.%01d A",
                     cs_snapshot.zero_calibrated,
                     (unsigned long)cs_snapshot.zero_cal_count,
                     whole,
                     decimal);
            ret |= cli_printline(cli, outline);

            cli_fixed1(cs_snapshot.zero_offset_800a, &whole, &decimal);
            snprintf(outline, CLI_LINESZ, "current zero: offset800:%d.%01d A", whole, decimal);
            ret |= cli_printline(cli, outline);
            snprintf(outline, CLI_LINESZ,
                     "current calibration: restored:%d id:%lu record_confident:%d",
                     cs_snapshot.calibration_loaded_from_record,
                     (unsigned long)cs_snapshot.calibration_id,
                     current_sensor_calibration_confident(&cs_snapshot));
            ret |= cli_printline(cli, outline);
            return ret;
        }

        if(!AMS_ENABLE_SERVICE_CLI) return cli_service_action_refused("current zero calibration");

        if((!data->bms_output_inhibit) || data->bms_state ||
           (data->state == STATE_CHARGE) || (data->state == STATE_DISCARGE))
        {
            ret |= cli_printline(cli, "current zero refused: require BMS_OK inhibited, BMS low, and non-charge/non-drive state");
            return ret;
        }

        ams_current_window_lock();
        if((!data->bms_output_inhibit) || data->bms_state ||
           (data->state == STATE_CHARGE) || (data->state == STATE_DISCARGE))
        {
            ams_current_window_unlock();
            ret |= cli_printline(cli, "current zero refused: safety state changed before capture");
            return ret;
        }

        if(!current_sensor_read_adc(cs))
        {
            ams_current_window_unlock();
            ret |= cli_printline(cli, "current zero refused: ADC read failed");
            return ret;
        }

        (void)current_sensor_convert(cs);
        bool zero_captured = current_sensor_zero_calibrate(cs);
        if(zero_captured)
        {
            (void)current_sensor_convert(cs);
            uint32_t change_tick = osKernelGetTickCount();
            ams_current_window_update(&data->current_window,
                                      change_tick,
                                      cs->current,
                                      cs->current_filtered,
                                      false,
                                      false,
                                      0u);
            cs->current_valid = false;
            cs->selected_range = CURRENT_SENSOR_RANGE_UNKNOWN;
            cs->reason = CURRENT_SENSOR_REASON_CALIBRATION_CHANGED;
            taskENTER_CRITICAL();
            data->current_valid = false;
            data->current_meas_reason =
                CURRENT_SENSOR_REASON_CALIBRATION_CHANGED;
            taskEXIT_CRITICAL();
        }
        cs_snapshot = *cs;
        ams_current_window_unlock();

        if(zero_captured)
        {
            ams_runtime_identity_refresh(data, true);
        }

        if(zero_captured)
        {
            cli_fixed1(cs_snapshot.zero_offset_50a, &whole, &decimal);
            snprintf(outline, CLI_LINESZ, "current zero captured: offset50:%d.%01d A", whole, decimal);
            ret |= cli_printline(cli, outline);
            cli_fixed1(cs_snapshot.zero_offset_800a, &whole, &decimal);
            snprintf(outline, CLI_LINESZ, "current zero captured: offset800:%d.%01d A", whole, decimal);
            ret |= cli_printline(cli, outline);
        }
        else
        {
            snprintf(outline, CLI_LINESZ,
                     "current zero refused: raw50/800 not near zero or sensor invalid reason:%s",
                     current_sensor_reason_str(cs_snapshot.reason));
            ret |= cli_printline(cli, outline);
        }
        return ret;
    }

    ams_current_window_lock();
    cs_snapshot = *cs;
    ams_current_window_unlock();
    cs = &cs_snapshot;

    snprintf(outline, CLI_LINESZ, "Current valid:%d fault:%d sensor:%d oc:%d latch:%d",
             data->current_valid,
             data->current_fault,
             data->current_sensor_fault,
             data->current_overcurrent_fault,
             data->current_fault_latched);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ, "Meas:%s range:%s mode:%s fault:%s",
             current_sensor_reason_str(data->current_meas_reason),
             current_sensor_range_str(data->current_selected_range),
             current_fault_mode_str(data->current_fault_mode),
             current_fault_reason_str(data->current_fault_reason));
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ, "Current warn:%d pending:%d pend_ms:%lu latch_reason:%s",
             data->current_overcurrent_warning,
             data->current_overcurrent_pending,
             (unsigned long)data->current_fault_state.pending_ms,
             current_fault_reason_str(data->current_fault_latched_reason));
    ret |= cli_printline(cli, outline);

    ret |= cli_printline(cli, "ADC map L:PC0 ADC2_IN10 50A H:PA3 ADC1_IN3 800A");

    snprintf(outline, CLI_LINESZ, "ADC raw H:%u L:%u", cs->count_high, cs->count_low);
    ret |= cli_printline(cli, outline);

    cli_fixed3(cs->voltage_high, &whole, &decimal);
    snprintf(outline, CLI_LINESZ, "ADC H: %d.%03d V", whole, decimal);
    ret |= cli_printline(cli, outline);

    cli_fixed3(cs->voltage_low, &whole, &decimal);
    snprintf(outline, CLI_LINESZ, "ADC L: %d.%03d V", whole, decimal);
    ret |= cli_printline(cli, outline);

    cli_fixed3(cs->sensor_voltage_high, &whole, &decimal);
    snprintf(outline, CLI_LINESZ, "DHAB H: %d.%03d V", whole, decimal);
    ret |= cli_printline(cli, outline);

    cli_fixed3(cs->sensor_voltage_low, &whole, &decimal);
    snprintf(outline, CLI_LINESZ, "DHAB L: %d.%03d V", whole, decimal);
    ret |= cli_printline(cli, outline);

    cli_fixed1(cs->current_50a_raw, &whole, &decimal);
    snprintf(outline, CLI_LINESZ, "I_50A_raw: %d.%01d A", whole, decimal);
    ret |= cli_printline(cli, outline);

    cli_fixed1(cs->current_800a_raw, &whole, &decimal);
    snprintf(outline, CLI_LINESZ, "I_800A_raw: %d.%01d A", whole, decimal);
    ret |= cli_printline(cli, outline);

    cli_fixed1(cs->current_50a, &whole, &decimal);
    snprintf(outline, CLI_LINESZ, "I_50A: %d.%01d A", whole, decimal);
    ret |= cli_printline(cli, outline);

    cli_fixed1(cs->current_800a, &whole, &decimal);
    snprintf(outline, CLI_LINESZ, "I_800A: %d.%01d A", whole, decimal);
    ret |= cli_printline(cli, outline);

    cli_fixed1(cs->current, &whole, &decimal);
    snprintf(outline, CLI_LINESZ, "I_selected: %d.%01d A", whole, decimal);
    ret |= cli_printline(cli, outline);

    cli_fixed1(cs->current_filtered, &whole, &decimal);
    snprintf(outline, CLI_LINESZ, "I_filtered_telemetry: %d.%01d A", whole, decimal);
    ret |= cli_printline(cli, outline);

    cli_fixed1(cs->zero_offset_50a, &whole, &decimal);
    snprintf(outline, CLI_LINESZ,
             "Zero calibrated:%d captures:%lu offset50:%d.%01d A",
             cs->zero_calibrated,
             (unsigned long)cs->zero_cal_count,
             whole,
             decimal);
    ret |= cli_printline(cli, outline);

    cli_fixed1(cs->zero_offset_800a, &whole, &decimal);
    snprintf(outline, CLI_LINESZ, "Zero offset800:%d.%01d A", whole, decimal);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "Calibration restored:%d id:%lu restores:%lu record_confident:%d",
             cs->calibration_loaded_from_record,
             (unsigned long)cs->calibration_id,
             (unsigned long)cs->calibration_restore_count,
             current_sensor_calibration_confident(cs));
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "Calibration time:%lu temp_dC:%d uncertainty_mA:%u/%u",
             (unsigned long)cs->calibration_capture_time_s,
             (int)cs->calibration_temp_deci_c,
             (unsigned)cs->calibration_uncertainty_50a_mA,
             (unsigned)cs->calibration_uncertainty_800a_mA);
    ret |= cli_printline(cli, outline);

    cli_fixed3(cs->adc_vref_v, &whole, &decimal);
    snprintf(outline, CLI_LINESZ, "Ref adc:%d.%03d V", whole, decimal);
    ret |= cli_printline(cli, outline);

    cli_fixed3(cs->sensor_supply_v, &whole, &decimal);
    snprintf(outline, CLI_LINESZ, "Ref dhab_supply:%d.%03d V", whole, decimal);
    ret |= cli_printline(cli, outline);

    return ret;
}

int get_estimator_diag(int argc, char *argv[])
{
    (void)argc;
    (void)argv;

    if((data == NULL) || (data->estimator.enabled == 0u) ||
       (data->estimator.instance_count == 0u) ||
       (data->estimator.active_index >= data->estimator.instance_count) ||
       (data->estimator.active_index >= AMS_EKF_MAX_INSTANCES))
    {
        return cli_printline(cli, "Estimator unavailable or misconfigured");
    }

    int ret = 0;
    ret |= cli_printline(cli, "Thermal R11: SHADOW_ONLY uncalibrated boundary:assumed_25C; no control authority");
    for(uint8_t segment=0u;segment<AMS_THERMAL_SEGMENTS;segment++)
    {
        ams_thermal_observer_t thermal;
        taskENTER_CRITICAL();
        thermal=data->thermal_shadow[segment];
        taskEXIT_CRITICAL();
        snprintf(outline,CLI_LINESZ,
            "Thermal S%u avail:%u flags:0x%lX core_dC:%ld surf_dC:%ld upper_dC:%ld",
            (unsigned)segment,(unsigned)thermal.available,(unsigned long)thermal.flags,
            (long)(thermal.core_c*10.0f),(long)(thermal.surface_c*10.0f),
            (long)(thermal.core_upper_c*10.0f));
        ret |= cli_printline(cli,outline);
        snprintf(outline,CLI_LINESZ,
            "Thermal sensors:%u predict:%lu correct:%lu reject:%lu tick:%lu",
            (unsigned)thermal.usable_sensors,(unsigned long)thermal.predictions,
            (unsigned long)thermal.corrections,(unsigned long)thermal.rejected,
            (unsigned long)thermal.tick_ms);
        ret |= cli_printline(cli,outline);
    }
    uint8_t active = data->estimator.active_index;
    const ams_ekf_instance_t *inst = &data->estimator.inst[active];
    const ams_resistance_soh_t *soh =
        &data->estimator.resistance_soh[active];

    snprintf(outline, CLI_LINESZ,
             "Estimator source:%u active:%u/%u valid:%u flags:0x%08lX model:0x%02X",
             (unsigned)data->estimator.input_source,
             (unsigned)active,
             (unsigned)data->estimator.instance_count,
             (unsigned)inst->valid,
             (unsigned long)data->estimator.fault_flags,
             (unsigned)data->estimator.model_domain_flags);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "Epoch seq:%lu repeat:%lu missed:%lu timing_fault:%lu voltage_tick:%lu",
             (unsigned long)data->estimator.last_consumed_measurement_sequence,
             (unsigned long)data->estimator.repeated_measurement_count,
             (unsigned long)data->estimator.missed_measurement_count,
             (unsigned long)data->estimator.epoch_timing_fault_count,
             (unsigned long)data->estimator.last_voltage_tick);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "Measurement publication drops:%lu",
             (unsigned long)data->measurement_store.publication_drop_count);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "SoC:%.4f cell_R0:%.5f ohm pack_R0:%.5f ohm innovation:%.4f V p_R0:%.7f",
             (double)data->estimator.pack_soc,
             (double)data->estimator.representative_cell_r0_ohm,
             (double)data->estimator.estimated_pack_r0_ohm,
             (double)data->estimator.pack_innovation_V,
             (double)inst->p_r0);
    ret |= cli_printline(cli, outline);

    if(AMS_ENABLE_BENCH_PASSIVE_RING_ESTIMATOR)
    {
        snprintf(outline, CLI_LINESZ,
                 "Passive ring current:%s temperature:%s; advisory SoC only",
                 data->current_valid ? "DHAB" : "assumed_zero",
                 data->temp_valid ? "measured" : "fixed_25C");
        ret |= cli_printline(cli, outline);
    }

    for(uint8_t segment = 0u;
        (segment < data->estimator.instance_count) &&
        (segment < AMS_EKF_MAX_INSTANCES);
        segment++)
    {
        const ams_ekf_instance_t *segment_inst =
            &data->estimator.inst[segment];
        snprintf(outline, CLI_LINESZ,
                 "Segment %u SoC:%.4f valid:%u acq:%u reason:%u samples:%u",
                 (unsigned)segment,
                 (double)segment_inst->soc,
                 (unsigned)segment_inst->valid,
                 (unsigned)segment_inst->acquisition.state,
                 (unsigned)segment_inst->acquisition.reason,
                 (unsigned)segment_inst->acquisition.sample_count);
        ret |= cli_printline(cli, outline);
    }

    {
        const uint16_t compare_bit = (uint16_t)(1u << active);
        const bool raw_ok =
            (data->estimator.voltage_raw_valid_mask & compare_bit) != 0u;
        const bool avg_ok =
            (data->estimator.voltage_avg8_valid_mask & compare_bit) != 0u;
        const bool iir_ok =
            (data->estimator.voltage_iir_valid_mask & compare_bit) != 0u;
        const double raw_v = (double)data->estimator.voltage_raw_V[active];
        const double avg_v = (double)data->estimator.voltage_avg8_V[active];
        const double iir_v = (double)data->estimator.voltage_iir_V[active];

        snprintf(outline, CLI_LINESZ,
                 "Vcmp seq:%lu src:%u valid R/A/F:%u/%u/%u counts:%u/%u/%u",
                 (unsigned long)data->estimator.voltage_compare_sequence,
                 (unsigned)AMS_ESTIMATOR_VOLTAGE_SOURCE,
                 (unsigned)raw_ok, (unsigned)avg_ok, (unsigned)iir_ok,
                 (unsigned)data->estimator.voltage_raw_valid_count[active],
                 (unsigned)data->estimator.voltage_avg8_valid_count[active],
                 (unsigned)data->estimator.voltage_iir_valid_count[active]);
        ret |= cli_printline(cli, outline);

        snprintf(outline, CLI_LINESZ,
                 "Vcmp R/A/F:%.4f/%.4f/%.4f V dA-R:%.1f dF-R:%.1f mV",
                 raw_v, avg_v, iir_v,
                 (avg_ok && raw_ok) ? (avg_v - raw_v) * 1000.0 : 0.0,
                 (iir_ok && raw_ok) ? (iir_v - raw_v) * 1000.0 : 0.0);
        ret |= cli_printline(cli, outline);
    }

    snprintf(outline, CLI_LINESZ,
             "EKF reject innovation:%lu dt_clamp:%lu CC_dt_clamp:%lu CC_last_clamped:%u",
             (unsigned long)inst->innovation_reject_count,
             (unsigned long)inst->dt_clamp_count,
             (unsigned long)data->estimator.cc_dt_clamp_count,
             (unsigned)data->estimator.cc_last_dt_clamped);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "R0-SoH ADVISORY status:0x%02X confidence:%u%% persisted:%u last_reject:0x%03lX",
             (unsigned)soh->status_flags,
             (unsigned)soh->observation_confidence_pct,
             (unsigned)soh->persistence_valid,
             (unsigned long)soh->last_reject_flags);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "R0 est:%.6f ref:%.6f ohm growth:%.4f accepted:%lu rejected:%lu",
             (double)soh->estimated_cell_r0_ohm,
             (double)soh->reference_cell_r0_ohm,
             (double)soh->resistance_growth_ratio,
             (unsigned long)soh->accepted_count,
             (unsigned long)soh->rejected_count);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "Reject epoch:%lu calibration:%lu lowI:%lu step:%lu recovery:%lu domain:%lu",
             (unsigned long)soh->reject_epoch_count,
             (unsigned long)soh->reject_current_calibration_count,
             (unsigned long)soh->reject_low_current_count,
             (unsigned long)soh->reject_low_current_step_count,
             (unsigned long)soh->reject_balance_recovery_count,
             (unsigned long)soh->reject_model_domain_count);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "Reject innovation:%lu clamp:%lu numeric:%lu estimator:%lu last_accept_age:%lums",
             (unsigned long)soh->reject_innovation_count,
             (unsigned long)soh->reject_r0_clamp_count,
             (unsigned long)soh->reject_numeric_count,
             (unsigned long)soh->reject_estimator_count,
             (unsigned long)((soh->accepted_count != 0u) ?
                 (osKernelGetTickCount() - soh->last_accept_tick) : UINT32_MAX));
    ret |= cli_printline(cli, outline);

    ret |= cli_printline(cli,
        "R0 observations feed SoP only through a confidence-bounded upper resistance; missing confidence selects the conservative prior");
    return ret;
}

int get_power_diag(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    if(data == NULL)
    {
        return cli_printline(cli, "Power estimator unavailable");
    }

    ams_power_can_snapshot_t snapshot;
    ams_soh_result_t soh;
    uint32_t updates;
    uint32_t valid_count;
    uint32_t invalid_count;
    uint32_t numeric_count;
    uint32_t hold_count;
    uint32_t solver_status;
    bool power_limit_fault;
    ams_mission_request_state_t mission_request;
    ams_fuse_heat_t fuse_heat;
    float fuse_limit_a[AMS_SOP_HORIZONS];
    taskENTER_CRITICAL();
    snapshot = data->power_can_snapshot;
    soh = data->power_state.soh.result;
    updates = data->power_state.update_count;
    valid_count = data->power_state.valid_count;
    invalid_count = data->power_state.invalid_count;
    numeric_count = data->power_state.numeric_failure_count;
    hold_count = data->power_state.hold_count;
    solver_status = data->power_state.last_solver_status;
    power_limit_fault = data->power_limit_fault;
    mission_request = data->mission_request;
    fuse_heat = data->power_state.fuse_heat;
    memcpy(fuse_limit_a, data->power_state.fuse_result.discharge_current_cap_a,
           sizeof(fuse_limit_a));
    taskEXIT_CRITICAL();

    int ret = 0;
    const uint32_t now = osKernelGetTickCount();
    snprintf(outline, CLI_LINESZ,
             "SoP valid:%u authority:%u fault:%u status:%lu generation:%lu seq:%lu",
             (unsigned)snapshot.valid,
             (unsigned)snapshot.authority_valid,
             (unsigned)power_limit_fault,
             (unsigned long)solver_status,
             (unsigned long)snapshot.generation,
             (unsigned long)snapshot.measurement_sequence);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "Measurement age:%lums solve age:%lums",
             (unsigned long)(now - snapshot.measurement_timestamp_ms),
             (unsigned long)(now - snapshot.solve_timestamp_ms));
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "Mission:%u horizon:%u limp:%u request_fresh:%u strategy:0x%04X",
             (unsigned)snapshot.mission_profile,
             (unsigned)snapshot.mission_horizon_index,
             (unsigned)snapshot.limp_latched,
             (unsigned)ams_mission_request_fresh(&mission_request, now),
             (unsigned)snapshot.strategy_reason_flags);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "Fuse utilization:%.2f authority:%u thermal core min:%.1fC target energy:%.1fWh ready:%u R0 bootstrap:%u%%",
             (double)snapshot.fuse_utilization,
             (unsigned)snapshot.fuse_authority_valid,
             (double)snapshot.minimum_core_temp_c,
             (double)snapshot.thermal_energy_to_target_wh,
             (unsigned)snapshot.thermal_ready,
             (unsigned)snapshot.r0_bootstrap_progress_pct);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "Fuse limits now (0.1/1/10/30s): %.0f/%.0f/%.0f/%.0fA",
             (double)fuse_limit_a[0], (double)fuse_limit_a[1],
             (double)fuse_limit_a[2], (double)fuse_limit_a[3]);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "New fuse model (not used): %.0f/%.0f/%.0f/%.0fA lowest %.0f/%.0f/%.0f/%.0fA valid:%u",
             (double)fuse_heat.discharge_limit_a[0],
             (double)fuse_heat.discharge_limit_a[1],
             (double)fuse_heat.discharge_limit_a[2],
             (double)fuse_heat.discharge_limit_a[3],
             (double)fuse_heat.lowest_discharge_limit_a[0],
             (double)fuse_heat.lowest_discharge_limit_a[1],
             (double)fuse_heat.lowest_discharge_limit_a[2],
             (double)fuse_heat.lowest_discharge_limit_a[3],
             (unsigned)fuse_heat.valid);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "New fuse heat:%.0f%% peak:%.0f%% stages:%.1f/%.1f/%.1f/%.1f%% restarts:%lu",
             (double)(fuse_heat.heat * 100.0f),
             (double)(fuse_heat.peak_heat * 100.0f),
             (double)(ams_fuse_heat_stage_share(&fuse_heat, 0u) * 100.0f),
             (double)(ams_fuse_heat_stage_share(&fuse_heat, 1u) * 100.0f),
             (double)(ams_fuse_heat_stage_share(&fuse_heat, 2u) * 100.0f),
             (double)(ams_fuse_heat_stage_share(&fuse_heat, 3u) * 100.0f),
             (unsigned long)fuse_heat.restart_count);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "Reasons:0x%08lX updates:%lu valid:%lu invalid:%lu numeric:%lu held:%lu",
             (unsigned long)snapshot.reason_flags,
             (unsigned long)updates,
             (unsigned long)valid_count,
             (unsigned long)invalid_count,
             (unsigned long)numeric_count,
             (unsigned long)hold_count);
    ret |= cli_printline(cli, outline);

    for(uint8_t h = 0u; h < AMS_SOP_HORIZONS; h++)
    {
        snprintf(outline, CLI_LINESZ,
                 "H%.1fs DCL:%.1fA CCL:%.1fA",
                 (double)data->power_state.sop_config.horizons_s[h],
                 (double)snapshot.discharge_current_a[h],
                 (double)snapshot.charge_current_a[h]);
        ret |= cli_printline(cli, outline);
    }

    snprintf(outline, CLI_LINESZ,
             "1s DPL:%.0fW CPL:%.0fW bind:%s/s%u %s/s%u",
             (double)snapshot.discharge_power_w_1s,
             (double)snapshot.charge_power_w_1s,
             ams_sop_binding_name((ams_sop_binding_t)
                                  snapshot.discharge_binding[1]),
             (unsigned)snapshot.discharge_limiting_segment[1],
             ams_sop_binding_name((ams_sop_binding_t)
                                  snapshot.charge_binding[1]),
             (unsigned)snapshot.charge_limiting_segment[1]);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "Capacity SoH:%.3f lower:%.3f sigma:%.2fAh confidence:%u%% valid:%u windows:%lu/%lu",
             (double)soh.capacity_soh,
             (double)soh.capacity_soh_lower,
             (double)soh.capacity_sigma_ah,
             (unsigned)soh.capacity_confidence_pct,
             (unsigned)soh.capacity_valid,
             (unsigned long)soh.accepted_capacity_windows,
             (unsigned long)soh.rejected_capacity_windows);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "Resistance growth upper:%.3f confidence:%u%% valid:%u combined SoH:%.3f persist:%u",
             (double)soh.resistance_growth_upper,
             (unsigned)soh.resistance_confidence_pct,
             (unsigned)soh.resistance_valid,
             (double)soh.combined_soh,
             (unsigned)soh.persistence_valid);
    ret |= cli_printline(cli, outline);
    return ret;
}
