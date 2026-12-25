/**
 * @file can_ecu_frames.c
 * @author Mahad Faisal* (current implementation, 2026)
 * @note First version by Cole Bardin (cab572@drexel.edu)
 * @brief measurement view and the messages for the ECU
 * @version 0.1
 * @date 2024-03-25
 *
 * @copyright Copyright (c) 2023
 *
 */

#include "app/can/can_frames_internal.h"
#include "logic/power_limit/ams_power_can.h"

#include <math.h>
#include <string.h>

#define ECU_SEG_CELLS 15u
/* Hardware and the production contract both expose all 24 thermistors/SMB. */
#define ECU_SEG_TEMPS NTEMPS
#define ECU_FANS      10u
#define ECU_TEMP_INVALID_DECI_C ((uint16_t)0x8000u)
#define CAN_ECU_COMPACT_PROTOCOL_VERSION 1u

typedef struct
{
    state_t state;
    bool bms_state;
    bool bms_output_inhibit;
    bool hard_fault;
    bool soft_fault;
    bool canbus_fault;
    bool voltage_valid;
    bool current_valid;
    bool temperature_valid;
    bool voltage_fault;
    bool temp_fault;
    bool current_fault;
    bool charger_fault;
    bool adbms_diag_fault;
    bool task_heartbeat_fault;
    bool logger_heartbeat_fault;
    bool temp_warning;
    bool temp_fan_max;
    bool temp_charge_stop;
    bool temp_overtemp_pending;
    bool overtemp_fault;
    bool severe_overtemp_fault;
    bool fan_fault;
    bool temp_read_fault;
    uint8_t voltage_fault_reason;
    uint8_t temp_fault_reason;
    uint8_t current_fault_reason;
    int16_t max_temp_deci_c;
    int16_t min_temp_deci_c;
    int16_t avg_temp_deci_c;
    uint8_t max_fan_percent;
} can_compact_state_snapshot_t;

void can_measurement_view_build(const app_data_t *data,
                                const ams_measurement_snapshot_t *snapshot,
                                can_measurement_view_t *view)
{
    if((data == NULL) || (view == NULL))
    {
        return;
    }

    memset(view, 0, sizeof(*view));
    view->snapshot = snapshot;
    if(snapshot == NULL)
    {
        view->voltage_valid = data->voltage_valid && !data->voltage_read_fault;
        taskENTER_CRITICAL();
        view->temperature_valid = ams_temperature_authority_fresh(data, osKernelGetTickCount());
        taskEXIT_CRITICAL();
        view->current_valid = data->current_valid && !data->current_sensor_fault &&
            ((uint32_t)(osKernelGetTickCount() - data->current_sample_tick) <=
             AMS_CURRENT_WINDOW_MAX_SAMPLE_AGE_MS);
        view->pack_voltage_V = (data->total_voltage > 0.0f) ?
                               data->total_voltage : data->acc.total_volt;
        view->current_A = data->current;
#if AMS_APM_STANDALONE_EVAL_BENCH && AMS_ENABLE_APM_2950
        /* Standalone ADBMS2950B evaluation image: expose the physically
         * measured 50 uOhm shunt current on the bench CAN contract. This is
         * diagnostic-only because the build remains output-inhibited. */
        if(data->acc.apm.health.sample_valid &&
           data->acc.apm.health.current_valid &&
           ((uint32_t)(osKernelGetTickCount() -
                       data->acc.apm.health.last_update_ms) <=
            ACCUMULATOR_APM_SAMPLE_STALE_TIMEOUT_MS))
        {
            view->current_valid = true;
            view->current_A = data->acc.apm.health.current_a;
            if(data->acc.apm.health.pack_voltage_valid)
            {
                view->pack_voltage_V = data->acc.apm.health.pack_voltage_v;
            }
        }
#endif
        view->min_cell_mv = data->acc.min_voltage_mv;
        view->max_cell_mv = data->acc.max_voltage_mv;
        view->min_temp_deci_c = data->acc.min_temp_deci_c;
        view->max_temp_deci_c = data->acc.max_temp_deci_c;
        view->avg_temp_deci_c = data->acc.filtered_avg_temp_deci_c;
        view->usable_cell_count = data->voltage_usable_cell_count;
        view->usable_temp_count = view->temperature_valid ? data->temp_usable_sensor_count : 0u;
        view->min_cell_seg = data->min_voltage_seg;
        view->min_cell_index = data->min_voltage_cell;
        view->max_cell_seg = data->max_voltage_seg;
        view->max_cell_index = data->max_voltage_cell;
        view->min_temp_seg = data->min_temp_seg;
        view->min_temp_index = data->min_temp_sensor;
        view->max_temp_seg = data->max_temp_seg;
        view->max_temp_index = data->max_temp_sensor;
        return;
    }

    view->measurement_sequence = snapshot->sequence;
    view->voltage_valid =
        ((snapshot->validity_flags & AMS_MEAS_VALID_VOLTAGE) != 0u) &&
        !data->adbms_chain_restart_needed;
    view->temperature_valid =
        ((snapshot->validity_flags & AMS_MEAS_VALID_TEMPERATURE) != 0u) &&
        !data->adbms_chain_restart_needed;
    view->current_valid =
        ((snapshot->validity_flags & AMS_MEAS_VALID_CURRENT) != 0u) &&
        snapshot->current.valid &&
        ((uint32_t)(osKernelGetTickCount() - snapshot->current.latest_sample_tick) <=
         AMS_CURRENT_WINDOW_MAX_SAMPLE_AGE_MS);
    view->current_A = snapshot->current.average_A;

    /* Stored ages are relative to acquisition/publication, not this CAN
     * cycle. Expire individual readings even while the enclosing snapshot
     * remains inside the 500 ms publication timeout. Subtract from the limit
     * after checking it to avoid age-addition overflow. */
    const uint32_t now = osKernelGetTickCount();
    const uint32_t voltage_elapsed = now - snapshot->voltage_complete_tick;
    const uint32_t temperature_elapsed = now - snapshot->publication_tick;
    uint32_t pack_mv = 0u;
    int64_t temp_sum = 0;
    bool have_cell = false;
    bool have_temp = false;
    for(uint8_t seg = 0u; seg < NSMBS; seg++)
    {
        for(uint8_t cell = 0u; cell < NCELLS; cell++)
        {
            if((snapshot->cell_usable_mask[seg] & (uint16_t)(1u << cell)) == 0u)
            {
                continue;
            }
            if((voltage_elapsed > ACCUMULATOR_CELL_STALE_TIMEOUT_MS) ||
               (snapshot->cell_age_ms[seg][cell] >
                ACCUMULATOR_CELL_STALE_TIMEOUT_MS - voltage_elapsed))
            {
                view->voltage_valid = false;
                continue;
            }
            view->cell_usable_mask[seg] |= (uint16_t)(1u << cell);
            uint16_t mv = snapshot->cell_mv[seg][cell];
            pack_mv += mv;
            if(!have_cell || (mv < view->min_cell_mv))
            {
                view->min_cell_mv = mv;
                view->min_cell_seg = seg;
                view->min_cell_index = cell;
            }
            if(!have_cell || (mv > view->max_cell_mv))
            {
                view->max_cell_mv = mv;
                view->max_cell_seg = seg;
                view->max_cell_index = cell;
            }
            have_cell = true;
            if(view->usable_cell_count != UINT16_MAX)
            {
                view->usable_cell_count++;
            }
        }

        for(uint8_t sensor = 0u; sensor < NTEMPS; sensor++)
        {
            if((snapshot->temp_usable_mask[seg] & (1UL << sensor)) == 0u)
            {
                continue;
            }
            if(!ams_temperature_age_fresh(snapshot->temp_age_ms[seg][sensor],
                                         temperature_elapsed))
            {
                view->temperature_valid = false;
                continue;
            }
            view->temp_usable_mask[seg] |= (1UL << sensor);
            int16_t temperature = snapshot->temp_deci_c[seg][sensor];
            if(!have_temp || (temperature < view->min_temp_deci_c))
            {
                view->min_temp_deci_c = temperature;
                view->min_temp_seg = seg;
                view->min_temp_index = sensor;
            }
            if(!have_temp || (temperature > view->max_temp_deci_c))
            {
                view->max_temp_deci_c = temperature;
                view->max_temp_seg = seg;
                view->max_temp_index = sensor;
            }
            temp_sum += (int64_t)temperature;
            have_temp = true;
            if(view->usable_temp_count != UINT16_MAX)
            {
                view->usable_temp_count++;
            }
        }
    }

    view->pack_voltage_V = (float)pack_mv / 1000.0f;
    if(view->usable_temp_count > 0u)
    {
        view->avg_temp_deci_c =
            (int16_t)(temp_sum / (int64_t)view->usable_temp_count);
    }
    view->voltage_valid = view->voltage_valid && have_cell;
    view->temperature_valid = view->temperature_valid && have_temp;
}

static HAL_StatusTypeDef send_ams_packet(canbus_device_t *canbus,
                                         uint16_t packet,
                                         uint16_t word0,
                                         uint16_t word1,
                                         uint16_t word2)
{
    uint8_t can_data[8] = {0};

    can_data[0] = TO_MSB16(packet);
    can_data[1] = TO_LSB16(packet);
    can_data[2] = TO_MSB16(word0);
    can_data[3] = TO_LSB16(word0);
    can_data[4] = TO_MSB16(word1);
    can_data[5] = TO_LSB16(word1);
    can_data[6] = TO_MSB16(word2);
    can_data[7] = TO_LSB16(word2);

    return canbus_send(canbus, CAN_ID_STD, AMS_LEGACY_TELEM_CAN_ID, can_data);
}

static uint16_t cell_mv_for_ecu(const app_data_t *data, uint8_t seg, uint8_t cell)
{
    if((data == NULL) ||
       (seg >= accumulator_configured_smb_count(&data->acc)) ||
       (cell >= NCELLS))
    {
        return 0u;
    }

    return accumulator_cell_voltage_mv(&data->acc, seg, cell);
}

static uint16_t cell_mv_for_view(const app_data_t *data,
                                 const can_measurement_view_t *view,
                                 uint8_t seg,
                                 uint8_t cell)
{
    if((view != NULL) && (view->snapshot != NULL))
    {
        if((seg >= NSMBS) || (cell >= NCELLS) ||
           ((view->cell_usable_mask[seg] &
             (uint16_t)(1u << cell)) == 0u))
        {
            return 0u;
        }
        return view->snapshot->cell_mv[seg][cell];
    }
    return cell_mv_for_ecu(data, seg, cell);
}

static uint16_t temp_deci_c_for_ecu(const app_data_t *data, uint8_t seg, uint8_t sensor)
{
    if(!can_temperature_fresh(data) ||
       (seg >= accumulator_configured_smb_count(&data->acc)) ||
       (sensor >= NTEMPS))
    {
        return ECU_TEMP_INVALID_DECI_C;
    }

    if(!accumulator_temp_sensor_usable(&data->acc, seg, sensor))
    {
        return ECU_TEMP_INVALID_DECI_C;
    }

    return (uint16_t)accumulator_temp_deci_c(&data->acc, seg, sensor);
}

static uint16_t temp_deci_c_for_view(const app_data_t *data,
                                     const can_measurement_view_t *view,
                                     uint8_t seg,
                                     uint8_t sensor)
{
    if((view != NULL) && (view->snapshot != NULL))
    {
        if((seg >= NSMBS) || (sensor >= NTEMPS) ||
           ((view->temp_usable_mask[seg] &
             (1UL << sensor)) == 0u))
        {
            return ECU_TEMP_INVALID_DECI_C;
        }
        return (uint16_t)view->snapshot->temp_deci_c[seg][sensor];
    }
    return temp_deci_c_for_ecu(data, seg, sensor);
}

static uint16_t fan_percent_for_ecu(const app_data_t *data, uint8_t fan)
{
    if((data == NULL) || (fan >= NFANS))
    {
        return 0u;
    }

    return sat_u16_scaled(data->board.fans[fan].duty_cycle, 10.0f);
}

static uint8_t ecu_bool_bit(bool value, uint8_t bit)
{
    return value ? (uint8_t)(1u << bit) : 0u;
}

static void ecu_put_u16(uint8_t payload[8], uint8_t offset, uint16_t value)
{
    payload[offset] = TO_MSB16(value);
    payload[(uint8_t)(offset + 1u)] = TO_LSB16(value);
}

static void ecu_put_i16(uint8_t payload[8], uint8_t offset, int16_t value)
{
    ecu_put_u16(payload, offset, (uint16_t)value);
}

static uint16_t ecu_pack_voltage_deci_v(const app_data_t *data)
{
    float pack_v = 0.0f;

    if(data == NULL)
    {
        return 0u;
    }

    pack_v = (data->total_voltage > 0.0f) ? data->total_voltage : data->acc.total_volt;
    return sat_u16_scaled(pack_v, 10.0f);
}

static uint8_t ecu_max_fan_percent(const app_data_t *data)
{
    float max_duty = 0.0f;

    if(data == NULL)
    {
        return 0u;
    }

    for(uint8_t fan = 0u; fan < NFANS; fan++)
    {
        if(isfinite(data->board.fans[fan].duty_cycle) &&
           (data->board.fans[fan].duty_cycle > max_duty))
        {
            max_duty = data->board.fans[fan].duty_cycle;
        }
    }

    if(max_duty >= 100.0f)
    {
        return 100u;
    }

    return (uint8_t)(max_duty + 0.5f);
}

/* Freeze every non-measurement field used by the compact ECU bundle.  Cell,
 * temperature, and current values already come from the immutable measurement
 * store; this short snapshot prevents supervisor or fan updates between the
 * four CAN frames from producing a contradictory bundle. */
static bool can_compact_state_snapshot_capture(
    const app_data_t *data,
    can_compact_state_snapshot_t *snapshot)
{
    if((data == NULL) || (snapshot == NULL))
    {
        return false;
    }

    taskENTER_CRITICAL();
    snapshot->state = data->state;
    snapshot->bms_state = data->bms_state;
    snapshot->bms_output_inhibit = data->bms_output_inhibit;
    snapshot->hard_fault = data->hard_fault;
    snapshot->soft_fault = data->soft_fault;
    snapshot->canbus_fault = data->canbus_fault;
    snapshot->voltage_valid = data->voltage_valid;
    snapshot->current_valid = data->current_valid;
    snapshot->temperature_valid = ams_temperature_authority_fresh(data, osKernelGetTickCount());
    snapshot->voltage_fault = data->voltage_fault;
    snapshot->temp_fault = data->temp_fault;
    snapshot->current_fault = data->current_fault;
    snapshot->charger_fault = data->charger_fault;
    snapshot->adbms_diag_fault = data->adbms_diag_fault;
    snapshot->task_heartbeat_fault = data->task_heartbeat_fault;
    snapshot->logger_heartbeat_fault = data->logger_heartbeat_fault;
    snapshot->temp_warning = data->temp_warning;
    snapshot->temp_fan_max = data->temp_fan_max;
    snapshot->temp_charge_stop = data->temp_charge_stop;
    snapshot->temp_overtemp_pending = data->temp_overtemp_pending;
    snapshot->overtemp_fault = data->overtemp_fault;
    snapshot->severe_overtemp_fault = data->severe_overtemp_fault;
    snapshot->fan_fault = data->fan_fault;
    snapshot->temp_read_fault = data->temp_read_fault;
    snapshot->voltage_fault_reason = (uint8_t)data->voltage_fault_reason;
    snapshot->temp_fault_reason = (uint8_t)data->temp_fault_reason;
    snapshot->current_fault_reason = (uint8_t)data->current_fault_reason;
    snapshot->max_temp_deci_c = data->acc.max_temp_deci_c;
    snapshot->min_temp_deci_c = data->acc.min_temp_deci_c;
    snapshot->avg_temp_deci_c = data->acc.filtered_avg_temp_deci_c;
    snapshot->max_fan_percent = ecu_max_fan_percent(data);
    taskEXIT_CRITICAL();

    return true;
}

static HAL_StatusTypeDef send_ecu_compact_status(canbus_device_t *canbus,
                                                  const can_compact_state_snapshot_t *state,
                                                  const can_measurement_view_t *view,
                                                  uint8_t sequence)
{
    if((canbus == NULL) || (state == NULL))
    {
        return HAL_ERROR;
    }

    uint8_t payload[8] = {0};
    payload[0] = CAN_ECU_COMPACT_PROTOCOL_VERSION;
    payload[1] = sequence;
    payload[2] = (uint8_t)state->state;
    payload[3] = ecu_bool_bit(state->bms_state, 0u) |
                 ecu_bool_bit(state->bms_output_inhibit, 1u) |
                 ecu_bool_bit(state->hard_fault, 2u) |
                 ecu_bool_bit(state->soft_fault, 3u) |
                 ecu_bool_bit((view != NULL) ? view->voltage_valid : state->voltage_valid, 4u) |
                 ecu_bool_bit((view != NULL) ? view->current_valid : state->current_valid, 5u) |
                 ecu_bool_bit((view != NULL) ? view->temperature_valid : state->temperature_valid, 6u) |
                 ecu_bool_bit(state->canbus_fault, 7u);
    payload[4] = ecu_bool_bit(state->voltage_fault, 0u) |
                 ecu_bool_bit(state->temp_fault, 1u) |
                 ecu_bool_bit(state->current_fault, 2u) |
                 /*
                  * Bit 3 is reserved until AMS firmware actually decodes the
                  * IMD input. During staged bench testing, IMD supervision is
                  * offloaded to the hardwired shutdown path, so do not report
                  * a firmware-validated IMD_OK bit to the ECU.
                  */
                 0u |
                 ecu_bool_bit(state->charger_fault, 4u) |
                 ecu_bool_bit(state->adbms_diag_fault, 5u) |
                 ecu_bool_bit(state->task_heartbeat_fault, 6u) |
                 ecu_bool_bit(state->logger_heartbeat_fault, 7u);
    payload[5] = state->voltage_fault_reason;
    payload[6] = state->temp_fault_reason;
    payload[7] = state->current_fault_reason;

    return canbus_send(canbus, CAN_ID_STD, AMS_ECU_CAN_ID_STATUS, payload);
}

static HAL_StatusTypeDef send_ecu_compact_electrical(canbus_device_t *canbus,
                                                      const app_data_t *data,
                                                      const can_measurement_view_t *view)
{
    if((canbus == NULL) || (data == NULL))
    {
        return HAL_ERROR;
    }

    uint8_t payload[8] = {0};
    ecu_put_u16(payload, 0u,
                (view != NULL) ? sat_u16_scaled(view->pack_voltage_V, 10.0f) :
                                 ecu_pack_voltage_deci_v(data));
    ecu_put_i16(payload, 2u,
                sat_i16_scaled((view != NULL) ? view->current_A : data->current,
                               10.0f));
    ecu_put_u16(payload, 4u,
                (view != NULL) ? view->min_cell_mv : data->acc.min_voltage_mv);
    ecu_put_u16(payload, 6u,
                (view != NULL) ? view->max_cell_mv : data->acc.max_voltage_mv);

    return canbus_send(canbus, CAN_ID_STD, AMS_ECU_CAN_ID_ELECTRICAL, payload);
}

static HAL_StatusTypeDef send_ecu_compact_thermal(canbus_device_t *canbus,
                                                   const can_compact_state_snapshot_t *state,
                                                   const can_measurement_view_t *view)
{
    if((canbus == NULL) || (state == NULL))
    {
        return HAL_ERROR;
    }

    uint8_t payload[8] = {0};
    bool temperature_valid = (view != NULL) ? view->temperature_valid : state->temperature_valid;
    ecu_put_i16(payload, 0u, temperature_valid ?
                ((view != NULL) ? view->max_temp_deci_c : state->max_temp_deci_c) :
                (int16_t)ECU_TEMP_INVALID_DECI_C);
    ecu_put_i16(payload, 2u, temperature_valid ?
                ((view != NULL) ? view->min_temp_deci_c : state->min_temp_deci_c) :
                (int16_t)ECU_TEMP_INVALID_DECI_C);
    ecu_put_i16(payload, 4u, temperature_valid ?
                ((view != NULL) ? view->avg_temp_deci_c : state->avg_temp_deci_c) :
                (int16_t)ECU_TEMP_INVALID_DECI_C);
    payload[6] = state->max_fan_percent;
    payload[7] = ecu_bool_bit(state->temp_warning, 0u) |
                 ecu_bool_bit(state->temp_fan_max, 1u) |
                 ecu_bool_bit(state->temp_charge_stop, 2u) |
                 ecu_bool_bit(state->temp_overtemp_pending, 3u) |
                 ecu_bool_bit(state->overtemp_fault, 4u) |
                 ecu_bool_bit(state->severe_overtemp_fault, 5u) |
                 ecu_bool_bit(state->fan_fault, 6u) |
                 ecu_bool_bit(!temperature_valid || state->temp_read_fault, 7u);

    return canbus_send(canbus, CAN_ID_STD, AMS_ECU_CAN_ID_THERMAL, payload);
}

static HAL_StatusTypeDef send_ecu_compact_health(canbus_device_t *canbus,
                                                  const app_data_t *data,
                                                  const can_measurement_view_t *view)
{
    if((canbus == NULL) || (data == NULL))
    {
        return HAL_ERROR;
    }

    uint8_t payload[8] = {0};
    payload[0] = (view != NULL) ? view->max_cell_seg : data->max_voltage_seg;
    payload[1] = (view != NULL) ? view->max_cell_index : data->max_voltage_cell;
    payload[2] = (view != NULL) ? view->min_cell_seg : data->min_voltage_seg;
    payload[3] = (view != NULL) ? view->min_cell_index : data->min_voltage_cell;
    payload[4] = (view != NULL) ? view->max_temp_seg : data->max_temp_seg;
    payload[5] = (view != NULL) ? view->max_temp_index : data->max_temp_sensor;
    payload[6] = sat_u8_u32((view != NULL) ? view->usable_cell_count :
                                             data->voltage_usable_cell_count);
    payload[7] = sat_u8_u32((view != NULL) ? view->usable_temp_count :
                                             data->temp_usable_sensor_count);

    return canbus_send(canbus, CAN_ID_STD, AMS_ECU_CAN_ID_HEALTH, payload);
}

static HAL_StatusTypeDef send_ecu_current_diag(canbus_device_t *canbus,
                                                   const app_data_t *data,
                                                   const can_measurement_view_t *view)
{
    if((canbus == NULL) || (data == NULL))
    {
        return HAL_ERROR;
    }

    uint8_t payload[8] = {0};
    const uint32_t now = osKernelGetTickCount();
    taskENTER_CRITICAL();
    uint32_t sample_tick = data->current_sample_tick;
    uint32_t sample_sequence = data->current_sample_sequence;
    bool valid = (view != NULL) ? view->current_valid : data->current_valid;
    taskEXIT_CRITICAL();
    bool calibrated = false;
    if((view != NULL) && (view->snapshot != NULL))
    {
        /* Quality, age and sequence must describe the immutable current
         * window used by the electrical frame, not a newer live ADC sample. */
        const ams_current_window_t *current = &view->snapshot->current;
        sample_tick = current->latest_sample_tick;
        sample_sequence = current->sequence;
        calibrated = current->calibration_record_confident &&
                     (current->calibration_id != 0u) &&
                     (current->uncertainty_mA != UINT16_MAX) &&
                     (current->uncertainty_mA > 0u);
    }
    valid = valid && ((uint32_t)(now - sample_tick) <=
                      AMS_CURRENT_WINDOW_MAX_SAMPLE_AGE_MS);
    uint8_t source = valid ? 1u : 0u;   /* 1 = DHAB, 2 = ADBMS2950 */
    uint8_t quality = valid ? (calibrated ? 2u : 1u) : 0u;

    if(AMS_APM_STANDALONE_EVAL_BENCH && AMS_ENABLE_APM_2950)
    {
        if(data->acc.apm.health.sample_valid &&
           data->acc.apm.health.current_valid)
        {
            source = 2u;
            sample_tick = data->acc.apm.health.last_update_ms;
            sample_sequence = data->acc.apm.health.sample_count;
            quality = data->acc.apm.redundant_sample.valid ? 3u : 2u;
            valid = ((uint32_t)(now - sample_tick) <=
                     ACCUMULATOR_APM_SAMPLE_STALE_TIMEOUT_MS);
        }
    }

    if(!valid)
    {
        source = 0u;
        quality = 0u;
        sample_tick = now;
        sample_sequence = 0u;
    }

    payload[0] = source;
    payload[1] = quality;
    payload[2] = valid ? 1u : 0u; /* physical/canonical boundary */
    payload[3] = 1u;              /* boot source epoch */
    ecu_put_u16(payload, 4u, (uint16_t)sample_sequence);
    ecu_put_u16(payload, 6u,
                sat_u16_scaled((float)(now - sample_tick),
                               1.0f));
    return canbus_send(canbus, CAN_ID_STD, AMS_ECU_CAN_ID_CURRENT_DIAG, payload);
}

HAL_StatusTypeDef send_ecu_compact_telemetry(canbus_device_t *canbus,
                                              const app_data_t *data,
                                              const can_measurement_view_t *view,
                                              uint8_t sequence)
{
    HAL_StatusTypeDef ret = HAL_OK;
    can_compact_state_snapshot_t state;

    if(!can_compact_state_snapshot_capture(data, &state))
    {
        return HAL_ERROR;
    }

    ret |= send_ecu_compact_status(canbus, &state, view, sequence);
    ret |= send_ecu_compact_electrical(canbus, data, view);
    ret |= send_ecu_compact_thermal(canbus, &state, view);
    ret |= send_ecu_compact_health(canbus, data, view);
    ret |= send_ecu_current_diag(canbus, data, view);

    return ret;
}

HAL_StatusTypeDef send_ecu_power_bundle(canbus_device_t *canbus,
                                        const app_data_t *data,
                                        uint8_t sequence,
                                        uint32_t now_ms)
{
    if((canbus == NULL) || (data == NULL))
    {
        return HAL_ERROR;
    }

    ams_power_can_snapshot_t snapshot;
    taskENTER_CRITICAL();
    snapshot = data->power_can_snapshot;
    taskEXIT_CRITICAL();

    uint8_t payload[8];
    HAL_StatusTypeDef status = HAL_OK;
    ams_power_can_encode_dcl(&snapshot, sequence, now_ms, payload);
    status |= canbus_send(canbus, CAN_ID_STD, AMS_POWER_CAN_DCL_ID, payload);
    ams_power_can_encode_ccl(&snapshot, sequence, now_ms, payload);
    status |= canbus_send(canbus, CAN_ID_STD, AMS_POWER_CAN_CCL_ID, payload);
    ams_power_can_encode_soh(&snapshot, sequence, now_ms, payload);
    status |= canbus_send(canbus, CAN_ID_STD, AMS_POWER_CAN_SOH_ID, payload);
    ams_power_can_encode_envelope(&snapshot, sequence, now_ms, payload);
    status |= canbus_send(canbus, CAN_ID_STD, AMS_POWER_CAN_ENVELOPE_ID,
                          payload);
    ams_power_can_encode_strategy(&snapshot, sequence, now_ms, payload);
    /* Strategy status is advisory. Its loss must not invalidate or reclassify
     * the atomic four-frame fail-zero power bundle. */
    (void)canbus_send(canbus, CAN_ID_STD, AMS_POWER_CAN_STRATEGY_ID, payload);
    ams_power_can_encode_bindings(&snapshot, sequence, now_ms, payload);
    /* Per-horizon binding metadata is also advisory.  The scalar DCL/CCL
     * frames remain the only torque-authority inputs. */
    (void)canbus_send(canbus, CAN_ID_STD, AMS_POWER_CAN_BINDINGS_ID, payload);
    return status;
}


static HAL_StatusTypeDef send_ecu_ams_status_view(
    canbus_device_t *canbus,
    const app_data_t *data,
    const can_measurement_view_t *view)
{
    HAL_StatusTypeDef ret = HAL_OK;

    if((canbus == NULL) || (data == NULL))
    {
        return HAL_ERROR;
    }

    ret |= send_ams_packet(canbus,
                           0u,
                           (uint16_t)data->state,
                           /* Legacy field: AIR_CONTROL_MCU control-net sense,
                            * not physical contactor auxiliary feedback. */
                           (uint16_t)data->air_state,
                           (uint16_t)sat_i16_scaled(
                               (view != NULL) ? view->current_A : data->current,
                               10.0f));

    ret |= send_ams_packet(canbus,
                           1u,
                           (uint16_t)data->imd_ok,
                           (uint16_t)data->imd_status,
                           (uint16_t)sat_i16_scaled(data->board.imd.duty, 10.0f));

    ret |= send_ams_packet(canbus,
                           2u,
                           ((view != NULL) ? view->temperature_valid :
                              (data->temp_valid && isfinite(data->max_temp))) ?
                               (uint16_t)((view != NULL) ?
                                   view->max_temp_deci_c :
                                   sat_i16_scaled(data->max_temp, 10.0f)) :
                               ECU_TEMP_INVALID_DECI_C,
                           (view != NULL) ? view->min_cell_mv :
                               sat_u16_scaled(data->min_voltage, 1000.0f),
                           (view != NULL) ? view->max_cell_mv :
                               sat_u16_scaled(data->max_voltage, 1000.0f));

    return ret;
}

/* Retain the legacy test/helper entry point. The production phased task calls
 * the view-aware function above with its immutable measurement epoch. */
static HAL_StatusTypeDef send_ecu_ams_status(canbus_device_t *canbus,
                                              const app_data_t *data)
{
    return send_ecu_ams_status_view(canbus, data, NULL);
}

static HAL_StatusTypeDef send_ecu_ams_voltages(canbus_device_t *canbus, const app_data_t *data)
{
    HAL_StatusTypeDef ret = HAL_OK;

    for(uint8_t seg = 0u; seg < NSMBS; seg++)
    {
        for(uint8_t packet = 0u; packet < 5u; packet++)
        {
            uint8_t cell = (uint8_t)(packet * 3u);
            ret |= send_ams_packet(canbus,
                                   (uint16_t)(3u + (seg * 5u) + packet),
                                   cell_mv_for_ecu(data, seg, cell),
                                   cell_mv_for_ecu(data, seg, (uint8_t)(cell + 1u)),
                                   (cell + 2u < ECU_SEG_CELLS) ? cell_mv_for_ecu(data, seg, (uint8_t)(cell + 2u)) : 0u);
        }
    }

    return ret;
}

static HAL_StatusTypeDef send_ecu_ams_temps(canbus_device_t *canbus, const app_data_t *data)
{
    HAL_StatusTypeDef ret = HAL_OK;

    for(uint8_t seg = 0u; seg < NSMBS; seg++)
    {
        for(uint8_t packet = 0u; packet < 8u; packet++)
        {
            uint8_t sensor = (uint8_t)(packet * 3u);
            ret |= send_ams_packet(canbus,
                                   (uint16_t)(28u + (seg * 8u) + packet),
                                   temp_deci_c_for_ecu(data, seg, sensor),
                                   temp_deci_c_for_ecu(data, seg, (uint8_t)(sensor + 1u)),
                                   (sensor + 2u < ECU_SEG_TEMPS) ? temp_deci_c_for_ecu(data, seg, (uint8_t)(sensor + 2u)) : 0u);
        }
    }

    return ret;
}

static HAL_StatusTypeDef send_ecu_ams_fans(canbus_device_t *canbus, const app_data_t *data)
{
    HAL_StatusTypeDef ret = HAL_OK;

    for(uint8_t packet = 0u; packet < 4u; packet++)
    {
        uint8_t fan = (uint8_t)(packet * 3u);
        ret |= send_ams_packet(canbus,
                               (uint16_t)(68u + packet),
                               fan_percent_for_ecu(data, fan),
                               fan_percent_for_ecu(data, (uint8_t)(fan + 1u)),
                               (fan + 2u < ECU_FANS) ? fan_percent_for_ecu(data, (uint8_t)(fan + 2u)) : 0u);
    }

    return ret;
}

HAL_StatusTypeDef send_ecu_ams_phase(canbus_device_t *canbus,
                                      const app_data_t *data,
                                      const can_measurement_view_t *view,
                                      uint8_t phase)
{
    if((canbus == NULL) || (data == NULL) || (phase >= NSMBS))
    {
        return HAL_ERROR;
    }

    HAL_StatusTypeDef ret = HAL_OK;
    if(phase == 0u)
    {
        ret |= send_ecu_ams_status_view(canbus, data, view);
        ret |= send_ecu_ams_fans(canbus, data);
    }

    for(uint8_t packet = 0u; packet < 5u; packet++)
    {
        uint8_t cell = (uint8_t)(packet * 3u);
        ret |= send_ams_packet(
            canbus,
            (uint16_t)(3u + (phase * 5u) + packet),
            cell_mv_for_view(data, view, phase, cell),
            cell_mv_for_view(data, view, phase, (uint8_t)(cell + 1u)),
            cell_mv_for_view(data, view, phase, (uint8_t)(cell + 2u)));
    }

    for(uint8_t packet = 0u; packet < 8u; packet++)
    {
        uint8_t sensor = (uint8_t)(packet * 3u);
        ret |= send_ams_packet(
            canbus,
            (uint16_t)(28u + (phase * 8u) + packet),
            temp_deci_c_for_view(data, view, phase, sensor),
            temp_deci_c_for_view(data, view, phase, (uint8_t)(sensor + 1u)),
            (sensor + 2u < ECU_SEG_TEMPS) ?
                temp_deci_c_for_view(data, view, phase, (uint8_t)(sensor + 2u)) :
                0u);
    }

    return ret;
}
