/*
 * estimator_sim.h
 * Author: Mahad Faisal* (2026)
 *
 * Battery simulator (AMS_ENABLE_HIL_CAN): the estimator runs on pack voltage, current
 * and temperature from CAN. In no build of ci/stm32/. Included once, by
 * estimator_task.c, whose functions it uses.
 */
#ifndef ESTIMATOR_SIM_H_
#define ESTIMATOR_SIM_H_

#define ESTIMATOR_HIL_TIMEOUT_TICKS 500U

static bool hil_meas_fresh(const ams_hil_meas_t *measurement, uint32_t now)
{
    if(measurement == NULL)
    {
        return false;
    }

    return ((measurement->fresh != 0U) &&
            ((now - measurement->last_rx_tick) <= ESTIMATOR_HIL_TIMEOUT_TICKS) &&
            isfinite(measurement->v_pack_V) &&
            isfinite(measurement->i_pack_A) &&
            isfinite(measurement->t_surf_C));
}

static bool estimator_sim_update(app_data_t *data, const ams_hil_meas_t hil_measurement,
                                 uint32_t now, float cc_dt_s)
{
    /* Pack-only HIL frames lack segment thermal provenance. */
    estimator_update_thermal_shadow(data, NULL, now);
    data->estimator.voltage_compare_sequence = 0u;
    data->estimator.voltage_raw_valid_mask = 0u;
    data->estimator.voltage_avg8_valid_mask = 0u;
    data->estimator.voltage_iir_valid_mask = 0u;
    bool new_hil_epoch = (data->estimator.hil_counter_seen == 0u) ||
                         (hil_measurement.counter !=
                          data->estimator.last_hil_counter) ||
                         (hil_measurement.last_rx_tick !=
                          data->estimator.last_hil_tick);
    if(!new_hil_epoch)
    {
        estimator_saturating_add(
            &data->estimator.repeated_measurement_count, 1u);
        if((uint32_t)(now - data->power_can_snapshot.measurement_timestamp_ms) >
           (uint32_t)data->power_state.sop_config.max_measurement_age_ms)
        {
            estimator_invalidate_power(data, now,
                AMS_SOP_REASON_MEASUREMENT_STALE |
                AMS_SOP_REASON_INCOMPLETE_TOPOLOGY);
        }
        return !data->estimator_fault;
    }

    float dt_s = cc_dt_s;
    bool dt_valid = true;
    if(data->estimator.hil_counter_seen != 0u)
    {
        dt_valid = estimator_dt_from_ticks(hil_measurement.last_rx_tick,
                                           data->estimator.last_hil_tick,
                                           &dt_s);
    }
    else
    {
        if(!isfinite(dt_s) || (dt_s < 0.001f) || (dt_s > 1.0f))
        {
            dt_s = AMS_EKF_DEFAULT_DT_S;
        }
    }

    data->estimator.hil_counter_seen = 1u;
    data->estimator.last_hil_counter = hil_measurement.counter;
    data->estimator.last_hil_tick = hil_measurement.last_rx_tick;

    if(!dt_valid)
    {
        estimator_saturating_add(
            &data->estimator.epoch_timing_fault_count, 1u);
        estimator_mark_instances_fault(&data->estimator,
                                       AMS_EKF_FAULT_EPOCH_TIMING);
        for(uint8_t i = 0u;
            (i < data->estimator.instance_count) &&
            (i < AMS_EKF_MAX_INSTANCES);
            i++)
        {
            if(data->estimator.inst[i].cfg.enabled != 0u)
            {
                estimator_record_unusable_soh_epoch(
                    &data->estimator,
                    i,
                    hil_measurement.i_pack_A,
                    (uint32_t)hil_measurement.counter,
                    hil_measurement.last_rx_tick,
                    true,
                    true);
            }
        }
    }
    else
    {
        (void)ams_estimator_cc_step(&data->estimator,
                                    hil_measurement.i_pack_A,
                                    dt_s);
        for(uint8_t i = 0u;
            (i < data->estimator.instance_count) &&
            (i < AMS_EKF_MAX_INSTANCES);
            i++)
        {
            ams_ekf_instance_t *inst = &data->estimator.inst[i];
            if(inst->cfg.enabled == 0u)
            {
                continue;
            }

            if((inst->cfg.first_series_group == 0u) &&
               (inst->cfg.series_group_count == AMS_EKF_PACK_SERIES_GROUPS))
            {
                (void)estimator_step_with_soh(
                    &data->estimator,
                    i,
                    hil_measurement.i_pack_A,
                    hil_measurement.i_pack_A,
                    hil_measurement.v_pack_V,
                    hil_measurement.t_surf_C,
                    dt_s,
                    (uint32_t)hil_measurement.counter,
                    hil_measurement.last_rx_tick,
                    true,
                    true,
                    true,
                    true,
                    0.0f);
                inst->last_measurement_sequence =
                    (uint32_t)hil_measurement.counter;
                inst->last_voltage_tick = hil_measurement.last_rx_tick;
            }
            else
            {
                inst->valid = 0u;
                inst->fault_flags = AMS_EKF_FAULT_STALE_INPUT;
                estimator_record_unusable_soh_epoch(
                    &data->estimator,
                    i,
                    hil_measurement.i_pack_A,
                    (uint32_t)hil_measurement.counter,
                    hil_measurement.last_rx_tick,
                    true,
                    true);
            }
        }
        ams_estimator_acquisition_resolve(&data->estimator);
    }

    ams_estimator_refresh_summary(&data->estimator,
                                  AMS_ESTIMATOR_INPUT_HIL_CAN,
                                  now);
    data->estimator_fault =
        (data->estimator.fault_flags != AMS_EKF_FAULT_NONE);
    /* The current HIL contract has one pack estimator frame. Keep the
     * authority output fail-zero until segment-state HIL frames exist. */
    estimator_invalidate_power(data, now,
        AMS_SOP_REASON_INCOMPLETE_TOPOLOGY);
    return !data->estimator_fault;
}

#endif
