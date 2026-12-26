/**
 * @file can_log_estimator.c
 * @author Mahad Faisal* (current implementation, 2026)
 * @note First version by Cole Bardin (cab572@drexel.edu)
 * @brief messages of the charge estimate, and the tuning messages
 */

#include "app/can/can_frames_internal.h"
#include "drivers/can/ams_can_logger.h"
#include "logic/estimator/ams_soc_ekf.h"

#include <math.h>
#include <string.h>

static uint16_t sat_u16_from_float(float x)
{
    if(!isfinite(x) || x <= 0.0f)
    {
        return 0u;
    }
    if(x >= 65535.0f)
    {
        return 65535u;
    }
    return (uint16_t)(x + 0.5f);
}

static int16_t sat_i16_from_float(float x)
{
    if(!isfinite(x))
    {
        return 0;
    }
    if(x >= 32767.0f)
    {
        return INT16_MAX;
    }
    if(x <= -32768.0f)
    {
        return INT16_MIN;
    }
    return (int16_t)((x >= 0.0f) ? (x + 0.5f) : (x - 0.5f));
}

HAL_StatusTypeDef send_estimator_status(canbus_device_t *canbus, const app_data_t *data)
{
    if((data == NULL) ||
       (data->estimator.enabled == 0u) ||
       (data->estimator.instance_count == 0u) ||
       (data->estimator.active_index >= data->estimator.instance_count) ||
       (data->estimator.active_index >= AMS_EKF_MAX_INSTANCES))
    {
        return HAL_OK;
    }

    const ams_ekf_instance_t *inst = &data->estimator.inst[data->estimator.active_index];
    if((inst->valid == 0u) && (data->estimator.cc_valid == 0u))
    {
        return HAL_OK;
    }

    uint8_t payload[8] = {0};
    float soc = (inst->valid != 0u) ? inst->soc : data->estimator.cc_soc;
    uint16_t soc_centi_pct = sat_u16_from_float(soc * 10000.0f);
    int16_t innov_mV = sat_i16_from_float(inst->innovation_V * 1000.0f);
    uint16_t r0_0p01_mohm = sat_u16_from_float(inst->r0_ohm * 100000.0f);

    payload[0] = data->estimator.active_index;
    payload[1] = ams_estimator_status_flags(&data->estimator);
    payload[2] = TO_MSB16(soc_centi_pct);
    payload[3] = TO_LSB16(soc_centi_pct);
    payload[4] = TO_MSB16((uint16_t)innov_mV);
    payload[5] = TO_LSB16((uint16_t)innov_mV);
    payload[6] = TO_MSB16(r0_0p01_mohm);
    payload[7] = TO_LSB16(r0_0p01_mohm);

    return canbus_send(canbus, CAN_ID_STD, AMS_ESTIMATOR_STATUS_CAN_ID, payload);
}

HAL_StatusTypeDef send_estimator_voltage_compare(
    canbus_device_t *canbus, const app_data_t *data)
{
    if((canbus == NULL) || (data == NULL) ||
       (data->estimator.enabled == 0u) ||
       (data->estimator.instance_count == 0u) ||
       (data->estimator.active_index >= data->estimator.instance_count) ||
       (data->estimator.active_index >= AMS_EKF_MAX_INSTANCES))
    {
        return HAL_OK;
    }

    const uint8_t active = data->estimator.active_index;
    const uint16_t bit = (uint16_t)(1u << active);
    const bool raw_valid = (data->estimator.voltage_raw_valid_mask & bit) != 0u;
    const bool avg_valid = (data->estimator.voltage_avg8_valid_mask & bit) != 0u;
    const bool iir_valid = (data->estimator.voltage_iir_valid_mask & bit) != 0u;
    const int16_t avg_minus_raw_mV =
        (raw_valid && avg_valid) ?
        sat_i16_from_float((data->estimator.voltage_avg8_V[active] -
                            data->estimator.voltage_raw_V[active]) * 1000.0f) : 0;
    const int16_t iir_minus_raw_mV =
        (raw_valid && iir_valid) ?
        sat_i16_from_float((data->estimator.voltage_iir_V[active] -
                            data->estimator.voltage_raw_V[active]) * 1000.0f) : 0;

    uint8_t payload[8] = {0};
    payload[0] = active;
    payload[1] = (uint8_t)((raw_valid ? 0x01u : 0u) |
                           (avg_valid ? 0x02u : 0u) |
                           (iir_valid ? 0x04u : 0u) |
                           ((AMS_ESTIMATOR_VOLTAGE_SOURCE & 0x03u) << 4u));
    payload[2] = TO_MSB16((uint16_t)avg_minus_raw_mV);
    payload[3] = TO_LSB16((uint16_t)avg_minus_raw_mV);
    payload[4] = TO_MSB16((uint16_t)iir_minus_raw_mV);
    payload[5] = TO_LSB16((uint16_t)iir_minus_raw_mV);
    payload[6] = TO_MSB16((uint16_t)data->estimator.voltage_compare_sequence);
    payload[7] = TO_LSB16((uint16_t)data->estimator.voltage_compare_sequence);

    return canbus_send(canbus, CAN_ID_STD,
                       AMS_LOGGER_CAN_ID_ESTIMATOR_VOLTAGE_COMPARE, payload);
}

#if AMS_ENABLE_TUNING_CAN
bool canbus_copy_tuning_snapshot(app_data_t *data,
                                 ams_tuning_snapshot_t *out)
{
    if((data == NULL) || (out == NULL))
    {
        return false;
    }

    ams_tuning_store_t *store = &data->tuning_store;
    uint8_t index;
    taskENTER_CRITICAL();
    if(!store->published)
    {
        taskEXIT_CRITICAL();
        return false;
    }
    index = store->published_index;
    store->reader_count[index]++;
    taskEXIT_CRITICAL();

    memcpy(out, &store->buffer[index], sizeof(*out));

    taskENTER_CRITICAL();
    if(store->reader_count[index] > 0u)
    {
        store->reader_count[index]--;
    }
    taskEXIT_CRITICAL();
    return true;
}

static uint16_t tuning_u16_scaled(float value, float scale)
{
    if(!isfinite(value))
    {
        return UINT16_MAX;
    }
    return sat_u16_from_float(value * scale);
}

/* Signed tuning quantities reserve INT16_MIN as an invalid sentinel so a
 * non-finite covariance cannot silently decode as a physically meaningful
 * zero correlation. */
static int16_t tuning_i16_scaled(float value, float scale)
{
    if(!isfinite(value))
    {
        return INT16_MIN;
    }

    const float scaled = value * scale;
    if(scaled >= 32767.0f)
    {
        return INT16_MAX;
    }
    if(scaled <= -32767.0f)
    {
        return -32767;
    }
    return (int16_t)((scaled >= 0.0f) ? (scaled + 0.5f) :
                                             (scaled - 0.5f));
}

static HAL_StatusTypeDef send_tuning_ekf_fast(
    canbus_device_t *canbus,
    const ams_tuning_snapshot_t *snapshot)
{
    HAL_StatusTypeDef status = HAL_OK;
    const uint8_t sequence = (uint8_t)snapshot->snapshot_sequence;
    for(uint8_t i = 0u; i < snapshot->instance_count; i++)
    {
        const ams_tuning_segment_t *seg = &snapshot->segment[i];
        uint8_t payload[8] = {0};
        payload[0] = i;
        payload[1] = sequence;
        logger_put_u16(payload, 2u, tuning_u16_scaled(seg->soc, 10000.0f));
        logger_put_i16(payload, 4u, sat_i16_from_float(seg->vp1_v * 1000.0f));
        logger_put_i16(payload, 6u, sat_i16_from_float(seg->vp2_v * 1000.0f));
        status |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_EKF_STATE,
                                    payload);

        memset(payload, 0, sizeof(payload));
        payload[0] = i;
        payload[1] = sequence;
        logger_put_u16(payload, 2u,
                       tuning_u16_scaled(seg->measured_v, 1000.0f));
        logger_put_u16(payload, 4u,
                       tuning_u16_scaled(seg->v_pred_v, 1000.0f));
        logger_put_i16(payload, 6u,
                       sat_i16_from_float(seg->innovation_v * 1000.0f));
        status |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_EKF_MODEL,
                                    payload);
    }
    return status;
}

HAL_StatusTypeDef send_tuning_ekf_slow(
    canbus_device_t *canbus,
    const ams_tuning_snapshot_t *snapshot)
{
    HAL_StatusTypeDef status = HAL_OK;
    const uint8_t sequence = (uint8_t)(snapshot->snapshot_sequence & 0x3Fu);
    for(uint8_t i = 0u; i < snapshot->instance_count; i++)
    {
        const ams_tuning_segment_t *seg = &snapshot->segment[i];
        uint8_t payload[8] = {0};
        payload[0] = i;
        payload[1] = sequence;
        logger_put_u16(payload, 2u,
                       tuning_u16_scaled(seg->p_soc, 1000000000.0f));
        logger_put_u16(payload, 4u,
                       tuning_u16_scaled(seg->p_vp1, 1000000000.0f));
        logger_put_u16(payload, 6u,
                       tuning_u16_scaled(seg->p_vp2, 1000000000.0f));
        status |= send_logger_frame(canbus,
                                    AMS_LOGGER_CAN_ID_EKF_COVARIANCE,
                                    payload);

        memset(payload, 0, sizeof(payload));
        payload[0] = i;
        payload[1] = (uint8_t)(0x40u | sequence);
        logger_put_u16(payload, 2u,
                       tuning_u16_scaled(seg->p_r0, 1000000000000.0f));
        logger_put_u16(payload, 4u,
                       tuning_u16_scaled(seg->r_meas_v2, 1000000000.0f));
        logger_put_u16(payload, 6u, (uint16_t)seg->dt_clamp_count);
        status |= send_logger_frame(canbus,
                                    AMS_LOGGER_CAN_ID_EKF_COVARIANCE,
                                    payload);

        memset(payload, 0, sizeof(payload));
        payload[0] = i;
        payload[1] = (uint8_t)(0x80u | sequence);
        logger_put_u16(payload, 2u,
                       (uint16_t)seg->innovation_reject_count);
        logger_put_u16(payload, 4u, (uint16_t)seg->fault_flags);
        logger_put_u16(payload, 6u,
                       tuning_u16_scaled(
                           sqrtf(fmaxf(0.0f, seg->innovation_variance_v2)),
                           1000.0f));
        status |= send_logger_frame(canbus,
                                    AMS_LOGGER_CAN_ID_EKF_COVARIANCE,
                                    payload);

        /* Covariance page 3: signed full-covariance cross terms. Scale 1e7
         * gives 1e-7 native-unit resolution and +/-3.2767e-3 range, which
         * comfortably covers the qualified startup and normal covariance
         * envelopes while preserving useful offline NEES precision. */
        memset(payload, 0, sizeof(payload));
        payload[0] = i;
        payload[1] = (uint8_t)(0xC0u | sequence);
        logger_put_i16(payload, 2u,
                       tuning_i16_scaled(seg->p_soc_vp1, 10000000.0f));
        logger_put_i16(payload, 4u,
                       tuning_i16_scaled(seg->p_soc_vp2, 10000000.0f));
        logger_put_i16(payload, 6u,
                       tuning_i16_scaled(seg->p_vp1_vp2, 10000000.0f));
        status |= send_logger_frame(canbus,
                                    AMS_LOGGER_CAN_ID_EKF_COVARIANCE,
                                    payload);

        memset(payload, 0, sizeof(payload));
        payload[0] = i;
        payload[1] = sequence;
        logger_put_u16(payload, 2u,
                       tuning_u16_scaled(seg->r0_ohm, 1000000.0f));
        logger_put_u16(payload, 4u,
                       tuning_u16_scaled(seg->resistance_growth_ratio,
                                         10000.0f));
        payload[6] = seg->soh_confidence_pct;
        payload[7] = (uint8_t)((seg->valid ? 0x01u : 0u) |
                               ((seg->soh_status_flags & 0x0Fu) << 1u) |
                               ((seg->soh_reject_flags != 0u) ? 0x20u : 0u));
        status |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_EKF_SOH,
                                    payload);

        memset(payload, 0, sizeof(payload));
        payload[0] = i;
        payload[1] = (uint8_t)(0x80u | sequence);
        logger_put_u16(payload, 2u,
                       tuning_u16_scaled(seg->reference_r0_ohm, 1000000.0f));
        logger_put_u16(payload, 4u,
                       tuning_u16_scaled(seg->r0_variance_ohm2,
                                         1000000000000.0f));
        logger_put_u16(payload, 6u, (uint16_t)seg->soh_reject_flags);
        status |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_EKF_SOH,
                                    payload);

        /* Context page 0: synchronized RAW/AVG8/IIR segment-voltage products. */
        memset(payload, 0, sizeof(payload));
        payload[0] = i;
        payload[1] = sequence;
        logger_put_u16(payload, 2u,
            (seg->voltage_valid_flags & 0x01u) ?
            tuning_u16_scaled(seg->voltage_raw_v, 1000.0f) : UINT16_MAX);
        logger_put_u16(payload, 4u,
            (seg->voltage_valid_flags & 0x02u) ?
            tuning_u16_scaled(seg->voltage_avg8_v, 1000.0f) : UINT16_MAX);
        logger_put_u16(payload, 6u,
            (seg->voltage_valid_flags & 0x04u) ?
            tuning_u16_scaled(seg->voltage_iir_v, 1000.0f) : UINT16_MAX);
        status |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_EKF_CONTEXT,
                                    payload);

        /* Context page 1: current and feed-forward surface/core temperature. */
        memset(payload, 0, sizeof(payload));
        payload[0] = i;
        payload[1] = (uint8_t)(0x40u | sequence);
        logger_put_i16(payload, 2u,
                       sat_i16_from_float(seg->current_a * 10.0f));
        logger_put_i16(payload, 4u,
                       sat_i16_from_float(seg->surface_temp_c * 10.0f));
        logger_put_i16(payload, 6u,
                       sat_i16_from_float(seg->t_core_c * 10.0f));
        status |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_EKF_CONTEXT,
                                    payload);

        /* Context page 2: acquisition keys and age (10-ms units). */
        memset(payload, 0, sizeof(payload));
        payload[0] = i;
        payload[1] = (uint8_t)(0x80u | sequence);
        logger_put_u16(payload, 2u, (uint16_t)seg->measurement_sequence);
        logger_put_u16(payload, 4u, (uint16_t)seg->current_sequence);
        payload[6] = sat_u8_u32(seg->measurement_age_ms / 10u);
        payload[7] = sat_u8_u32(seg->current_age_ms / 10u);
        status |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_EKF_CONTEXT,
                                    payload);

        /* Context page 3: health/counter detail. The global full estimator
         * step is already carried by 0x6BF, so the previous duplicate low16
         * segment step is replaced with the covariance-repair counter. */
        memset(payload, 0, sizeof(payload));
        payload[0] = i;
        payload[1] = (uint8_t)(0xC0u | sequence);
        payload[2] = (uint8_t)((seg->fresh_temp_count > 255u) ?
                               255u : seg->fresh_temp_count);
        payload[3] = seg->model_domain_flags;
        logger_put_u16(payload, 4u,
                       (uint16_t)seg->covariance_repair_count);
        payload[6] = seg->soh_accepted_count;
        payload[7] = seg->soh_rejected_count;
        status |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_EKF_CONTEXT,
                                    payload);
    }
    return status;
}

static HAL_StatusTypeDef send_tuning_meta(
    canbus_device_t *canbus,
    const ams_tuning_snapshot_t *snapshot)
{
    HAL_StatusTypeDef status = HAL_OK;
    uint8_t payload[8] = {0};
    const uint8_t sequence = (uint8_t)snapshot->snapshot_sequence;

    payload[0] = 0u;
    payload[1] = sequence;
    payload[2] = snapshot->instance_count;
    payload[3] = (uint8_t)((snapshot->power_valid ? 0x01u : 0u) |
                           (snapshot->power_authority_valid ? 0x02u : 0u));
    logger_put_u32(payload, 4u, snapshot->estimator_step);
    status |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_TUNING_META, payload);

    memset(payload, 0, sizeof(payload));
    payload[0] = 1u;
    payload[1] = sequence;
    logger_put_u32(payload, 2u, snapshot->source_tick_ms);
    logger_put_u16(payload, 6u, (uint16_t)snapshot->measurement_sequence);
    status |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_TUNING_META, payload);
    return status;
}

static HAL_StatusTypeDef send_tuning_acquisition_meta(
    canbus_device_t *canbus,
    const ams_tuning_snapshot_t *snapshot)
{
    if((canbus == NULL) || (snapshot == NULL))
    {
        return HAL_ERROR;
    }

    HAL_StatusTypeDef status = HAL_OK;
    const uint8_t sequence = (uint8_t)snapshot->snapshot_sequence;
    for(uint8_t i = 0u; i < snapshot->instance_count; i++)
    {
        const ams_tuning_segment_t *seg = &snapshot->segment[i];
        uint8_t payload[8] = {0};
        /* 0x6BF acquisition page: byte0 bit7 distinguishes per-segment
         * acquisition telemetry from global metadata pages 0/1. */
        payload[0] = (uint8_t)(0x80u | (i & 0x0Fu));
        payload[1] = sequence;
        payload[2] = seg->acquisition_state;
        payload[3] = seg->acquisition_reason;
        payload[4] = seg->acquisition_sample_count;
        payload[5] = seg->acquisition_reject_count;
        logger_put_u16(payload, 6u,
                       tuning_u16_scaled(seg->acquisition_candidate_soc,
                                         10000.0f));
        status |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_TUNING_META,
                                    payload);
    }
    return status;
}

static HAL_StatusTypeDef send_tuning_sop_fuse(
    canbus_device_t *canbus,
    const ams_tuning_snapshot_t *snapshot)
{
    HAL_StatusTypeDef status = HAL_OK;
    const uint8_t sequence = (uint8_t)snapshot->snapshot_sequence;
    for(uint8_t h = 0u; h < AMS_SOP_HORIZONS; h++)
    {
        const ams_tuning_sop_horizon_t *sop = &snapshot->horizon[h];
        uint8_t payload[8] = {h, sequence, 0u, 0u, 0u, 0u, 0u, 0u};
        logger_put_i16(payload, 2u,
                       sat_i16_from_float(sop->raw_model_discharge_a * 10.0f));
        logger_put_i16(payload, 4u,
                       sat_i16_from_float(sop->strategy_discharge_a * 10.0f));
        logger_put_i16(payload, 6u,
                       sat_i16_from_float(sop->final_discharge_a * 10.0f));
        status |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_SOP_DISCHARGE,
                                    payload);

        payload[0] = h;
        payload[1] = sequence;
        logger_put_i16(payload, 2u,
                       sat_i16_from_float(sop->raw_model_charge_a * 10.0f));
        logger_put_i16(payload, 4u,
                       sat_i16_from_float(sop->strategy_charge_a * 10.0f));
        logger_put_i16(payload, 6u,
                       sat_i16_from_float(sop->final_charge_a * 10.0f));
        status |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_SOP_CHARGE,
                                    payload);

        memset(payload, 0, sizeof(payload));
        payload[0] = h;
        payload[1] = sequence;
        payload[2] = sop->discharge_binding;
        payload[3] = sop->discharge_segment;
        payload[4] = sop->discharge_cell;
        payload[5] = sop->charge_binding;
        payload[6] = sop->charge_segment;
        payload[7] = sop->charge_cell;
        status |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_SOP_BINDING,
                                    payload);

        memset(payload, 0, sizeof(payload));
        payload[0] = (uint8_t)(0x10u | h);
        payload[1] = sequence;
        logger_put_u16(payload, 2u,
                       tuning_u16_scaled(sop->discharge_min_cell_v, 1000.0f));
        logger_put_u16(payload, 4u,
                       tuning_u16_scaled(sop->charge_max_cell_v, 1000.0f));
        logger_put_i16(payload, 6u,
                       sat_i16_from_float(sop->discharge_power_w / 100.0f));
        status |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_SOP_BINDING,
                                    payload);

        /* v3 closes the charge-power/full-reason reconstruction gap. */
        memset(payload, 0, sizeof(payload));
        payload[0] = h;
        payload[1] = sequence;
        logger_put_i16(payload, 2u,
                       sat_i16_from_float(sop->charge_power_w / 100.0f));
        logger_put_u32(payload, 4u, snapshot->reason_flags);
        status |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_SOP_META, payload);

        memset(payload, 0, sizeof(payload));
        payload[0] = h;
        payload[1] = (uint8_t)((snapshot->fuse_valid ? 0x01u : 0u) |
                               (snapshot->fuse_authority_valid ? 0x02u : 0u) |
                               (snapshot->fuse_budget_exhausted ? 0x04u : 0u));
        logger_put_u16(payload, 2u,
                       tuning_u16_scaled(snapshot->fuse_cap_a[h], 10.0f));
        logger_put_u16(payload, 4u,
                       tuning_u16_scaled(snapshot->hardware_discharge_cap_a[h],
                                         10.0f));
        logger_put_u16(payload, 6u, (uint16_t)snapshot->reason_flags);
        status |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_FUSE_LIMIT,
                                    payload);
    }

    uint8_t payload[8] = {0};
    payload[0] = 0u;
    payload[1] = (uint8_t)((snapshot->fuse_valid ? 0x01u : 0u) |
                           (snapshot->fuse_authority_valid ? 0x02u : 0u) |
                           (snapshot->fuse_budget_exhausted ? 0x04u : 0u));
    logger_put_u16(payload, 2u,
                   tuning_u16_scaled(snapshot->fuse_utilization, 10000.0f));
    logger_put_i16(payload, 4u,
                   sat_i16_from_float(snapshot->fuse_temperature_c * 10.0f));
    logger_put_u16(payload, 6u,
                   tuning_u16_scaled(snapshot->fuse_derating, 10000.0f));
    status |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_FUSE_STATE, payload);

    memset(payload, 0, sizeof(payload));
    payload[0] = 1u;
    payload[1] = (uint8_t)snapshot->fuse_reason_flags;
    logger_put_i16(payload, 2u,
                   sat_i16_from_float(snapshot->fuse_effective_current_a * 10.0f));
    logger_put_i16(payload, 4u,
                   sat_i16_from_float(snapshot->fuse_equivalent_current_a * 10.0f));
    logger_put_u16(payload, 6u,
                   tuning_u16_scaled(snapshot->fuse_usable_melt_time_s, 10.0f));
    status |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_FUSE_STATE, payload);

    memset(payload, 0, sizeof(payload));
    payload[0] = 2u;
    payload[1] = sequence;
    logger_put_u16(payload, 2u, snapshot->fuse_reason_flags);
    logger_put_u16(payload, 4u,
                   tuning_u16_scaled(snapshot->fuse_typical_melt_time_s, 10.0f));
    logger_put_u16(payload, 6u,
                   tuning_u16_scaled(snapshot->fuse_usable_melt_time_s, 10.0f));
    status |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_FUSE_STATE, payload);
    return status;
}
#endif

#if AMS_ENABLE_TUNING_CAN
HAL_StatusTypeDef canbus_publish_tuning_fast(
    canbus_device_t *canbus,
    const ams_tuning_snapshot_t *tuning,
    bool include_sop,
    bool include_acquisition,
    uint32_t publish_tick)
{
    if((canbus == NULL) || (tuning == NULL))
    {
        return HAL_ERROR;
    }

    HAL_StatusTypeDef status = canbus_tx_build_begin(
        canbus, CANBUS_TX_BUILD_TUNING,
        canbus_tx_next_generation(canbus), publish_tick, CANBUS_TX_TAG_NONE);
    if(status != HAL_OK)
    {
        return status;
    }
    status = send_tuning_ekf_fast(canbus, tuning);
    status |= send_tuning_meta(canbus, tuning);
    if(include_acquisition)
    {
        status |= send_tuning_acquisition_meta(canbus, tuning);
    }
    if(include_sop)
    {
        status |= send_tuning_sop_fuse(canbus, tuning);
    }
    if(status == HAL_OK)
    {
        status = canbus_tx_build_commit(canbus, 0u);
    }
    else
    {
        canbus_tx_build_cancel(canbus);
    }
    return status;
}

void canbus_tuning_health_guard(app_data_t *data,
                                const canbus_device_t *canbus)
{
    if((data == NULL) || (canbus == NULL) || data->can_tuning_suppressed)
    {
        return;
    }

    uint32_t reasons = 0u;
    if(canbus->tx_scheduler.protected_deadline_miss != 0u)
    {
        reasons |= AMS_TUNING_SUPPRESS_PROTECTED_DEADLINE;
    }
    if(canbus->tx_scheduler.protected_required_latency_over_50ms != 0u)
    {
        reasons |= AMS_TUNING_SUPPRESS_PROTECTED_LATENCY;
    }
    if(canbus->tx_hal_load_error_protected_count != 0u)
    {
        reasons |= AMS_TUNING_SUPPRESS_PROTECTED_HAL;
    }
    if(data->can_task_deadline_miss_count != 0u)
    {
        reasons |= AMS_TUNING_SUPPRESS_CAN_TASK_DEADLINE;
    }
    if(data->can_busoff_fault || data->can_recover_pending ||
       canbus->tx_latched_inhibit)
    {
        reasons |= AMS_TUNING_SUPPRESS_BUS_HEALTH;
    }
    if((canbus->tx_build_overflow_count != 0u) ||
       (canbus->tx_build_class_reject_count != 0u) ||
       (canbus->tx_build_commit_reject_count != 0u))
    {
        reasons |= AMS_TUNING_SUPPRESS_BUILD_INTEGRITY;
    }
    if(reasons != 0u)
    {
        data->can_tuning_suppressed = true;
        data->can_tuning_suppression_reason_mask |= reasons;
        canbus_saturating_increment(&data->can_tuning_suppression_count);
    }
}
#endif
