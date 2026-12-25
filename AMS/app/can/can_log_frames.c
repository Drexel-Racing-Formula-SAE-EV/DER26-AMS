/**
 * @file can_log_frames.c
 * @author Mahad Faisal* (current implementation, 2026)
 * @note First version by Cole Bardin (cab572@drexel.edu)
 * @brief logger, estimator, tuning and cell info messages
 * @version 0.1
 * @date 2024-03-25
 *
 * @copyright Copyright (c) 2023
 *
 */

#include "app/tasks/error_task.h"
#include "app/can/can_frames_internal.h"
#include "drivers/current_stream.h"
#include "drivers/can/ams_can_logger.h"
#include "drivers/chip_supply.h"
#include "drivers/fpu_flags.h"
#include "app/diagnostics/ams_perf.h"
#include "logic/faults/run_stats.h"
#include "drivers/interrupts_off.h"
#include "drivers/task_wait.h"
#include "drivers/timeline.h"
#include "logic/cells/ams_cell_info.h"
#include "logic/estimator/ams_soc_ekf.h"

#include <math.h>
#include <string.h>

/* Bench topology sends one detail phase per configured SMB.  The normal
 * vehicle image uses five phases; this temporary one-SMB image uses one. */
#define CAN_TELEMETRY_PHASE_COUNT NSMBS

static uint16_t sat_u16_u32(uint32_t x)
{
    return (x > 65535u) ? 65535u : (uint16_t)x;
}

static uint16_t logger_elapsed_deciseconds(uint32_t now, uint32_t then)
{
    if(then == 0u)
    {
        return 0xFFFFu;
    }

    return sat_u16_u32((now - then) / 100u);
}

static uint8_t logger_count_bits16(uint16_t x)
{
    uint8_t count = 0u;

    while(x != 0u)
    {
        count = (uint8_t)(count + (uint8_t)(x & 1u));
        x >>= 1u;
    }

    return count;
}

static uint8_t logger_count_bits32(uint32_t x)
{
    uint8_t count = 0u;

    while(x != 0u)
    {
        count = (uint8_t)(count + (uint8_t)(x & 1u));
        x >>= 1u;
    }

    return count;
}

static uint8_t logger_bool_bit(bool value, uint8_t bit)
{
    return value ? (uint8_t)(1u << bit) : 0u;
}

static void logger_put_u16(uint8_t payload[8], uint8_t offset, uint16_t value)
{
    payload[offset] = TO_MSB16(value);
    payload[(uint8_t)(offset + 1u)] = TO_LSB16(value);
}

static void logger_put_i16(uint8_t payload[8], uint8_t offset, int16_t value)
{
    logger_put_u16(payload, offset, (uint16_t)value);
}

static void logger_put_u24(uint8_t payload[8], uint8_t offset, uint32_t value)
{
    value &= 0x00FFFFFFu;
    payload[offset] = (uint8_t)((value >> 16u) & 0xFFu);
    payload[(uint8_t)(offset + 1u)] = (uint8_t)((value >> 8u) & 0xFFu);
    payload[(uint8_t)(offset + 2u)] = (uint8_t)(value & 0xFFu);
}

static void logger_put_u32(uint8_t payload[8], uint8_t offset, uint32_t value)
{
    payload[offset] = (uint8_t)((value >> 24u) & 0xFFu);
    payload[(uint8_t)(offset + 1u)] = (uint8_t)((value >> 16u) & 0xFFu);
    payload[(uint8_t)(offset + 2u)] = (uint8_t)((value >> 8u) & 0xFFu);
    payload[(uint8_t)(offset + 3u)] = (uint8_t)(value & 0xFFu);
}

static HAL_StatusTypeDef send_logger_frame(canbus_device_t *canbus, uint32_t id, const uint8_t payload[8])
{
    return canbus_send(canbus, CAN_ID_STD, id, payload);
}

static uint16_t temp_deci_c_for_logger(const app_data_t *data, uint8_t seg, uint8_t sensor)
{
    if(!can_temperature_fresh(data) ||
       (seg >= accumulator_configured_smb_count(&data->acc)) ||
       (sensor >= NTEMPS) ||
       !accumulator_temp_sensor_usable(&data->acc, seg, sensor))
    {
        return AMS_LOGGER_TEMP_INVALID_DECI_C;
    }

    return (uint16_t)accumulator_temp_deci_c(&data->acc, seg, sensor);
}

static uint16_t temp_deci_c_for_logger_view(const app_data_t *data,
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
            return AMS_LOGGER_TEMP_INVALID_DECI_C;
        }
        return (uint16_t)view->snapshot->temp_deci_c[seg][sensor];
    }
    return temp_deci_c_for_logger(data, seg, sensor);
}

static uint16_t cell_mv_for_logger(const app_data_t *data, uint8_t seg, uint8_t cell)
{
    if((data == NULL) ||
       (seg >= accumulator_configured_smb_count(&data->acc)) ||
       (cell >= NCELLS))
    {
        return 0u;
    }

    return accumulator_cell_voltage_mv(&data->acc, seg, cell);
}

static uint16_t cell_mv_for_logger_view(const app_data_t *data,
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
    return cell_mv_for_logger(data, seg, cell);
}

static uint8_t logger_max_fan_decipct(const app_data_t *data)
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

static bool logger_charger_hw_fault(const charger_t *ccs)
{
    if(ccs == NULL)
    {
        return true;
    }

    return charger_status_inhibit(ccs);
}

static HAL_StatusTypeDef send_logger_summaries(canbus_device_t *canbus,
                                               const app_data_t *data,
                                               const can_measurement_view_t *view,
                                               uint8_t sequence)
{
    if((canbus == NULL) || (data == NULL))
    {
        return HAL_ERROR;
    }

    HAL_StatusTypeDef ret = HAL_OK;
    const accumulator_t *acc = &data->acc;
    const charger_t *ccs = &data->board.charger;
    const bool charger_hw_fault = logger_charger_hw_fault(ccs);
    const bool disable_charge = logger_disable_charge(data, charger_hw_fault);
    const adbms6830_spi_debug_t *smb_dbg = adbms6830_spi_debug_get(&acc->smb);
    const adbms2950_spi_debug_t *apm_dbg = adbms2950_spi_debug_get(&acc->apm);

    uint8_t payload[8] = {0};
    payload[0] = AMS_LOGGER_PROTOCOL_VERSION;
    payload[1] = sequence;
    payload[2] = (uint8_t)data->state;
    payload[3] = logger_bool_bit(data->bms_state, AMS_LOGGER_HEARTBEAT_FLAG_BMS_OK) |
                 /* Legacy AIR_STATE means AIR_CONTROL_MCU control-net sense. */
                 logger_bool_bit(data->air_state, AMS_LOGGER_HEARTBEAT_FLAG_AIR_STATE) |
                 logger_bool_bit(data->imd_ok, AMS_LOGGER_HEARTBEAT_FLAG_IMD_OK) |
                 logger_bool_bit(data->hard_fault, AMS_LOGGER_HEARTBEAT_FLAG_HARD_FAULT) |
                 logger_bool_bit(data->soft_fault, AMS_LOGGER_HEARTBEAT_FLAG_SOFT_FAULT) |
                 logger_bool_bit(data->charger_fault, AMS_LOGGER_HEARTBEAT_FLAG_CHARGER_FAULT) |
                 logger_bool_bit(data->canbus_fault, AMS_LOGGER_HEARTBEAT_FLAG_CANBUS_FAULT) |
                 logger_bool_bit(data->bms_output_inhibit, AMS_LOGGER_HEARTBEAT_FLAG_BMS_OUTPUT_INHIBIT);
    payload[4] = logger_bool_bit((view != NULL) ? view->voltage_valid : data->voltage_valid, AMS_LOGGER_VALID_FLAG_VOLTAGE_VALID) |
                 logger_bool_bit((view != NULL) ? view->current_valid : data->current_valid, AMS_LOGGER_VALID_FLAG_CURRENT_VALID) |
                 logger_bool_bit((view != NULL) ? view->temperature_valid : data->temp_valid, AMS_LOGGER_VALID_FLAG_TEMP_VALID) |
                 logger_bool_bit(data->voltage_read_fault, AMS_LOGGER_VALID_FLAG_VOLTAGE_READ_FAULT) |
                 logger_bool_bit(data->temp_read_fault, AMS_LOGGER_VALID_FLAG_TEMP_READ_FAULT) |
                 logger_bool_bit(data->current_sensor_fault, AMS_LOGGER_VALID_FLAG_CURRENT_SENSOR_FAULT) |
                 logger_bool_bit(data->voltage_fault_latched, AMS_LOGGER_VALID_FLAG_VOLTAGE_LATCHED) |
                 logger_bool_bit(data->temp_fault_latched, AMS_LOGGER_VALID_FLAG_TEMP_LATCHED);
    payload[5] = logger_bool_bit(data->current_fault, AMS_LOGGER_CURRENT_FLAG_FAULT) |
                 logger_bool_bit(data->current_sensor_fault, AMS_LOGGER_CURRENT_FLAG_SENSOR_FAULT) |
                 logger_bool_bit(data->current_overcurrent_warning, AMS_LOGGER_CURRENT_FLAG_WARNING) |
                 logger_bool_bit(data->current_overcurrent_pending, AMS_LOGGER_CURRENT_FLAG_PENDING) |
                 logger_bool_bit(data->current_overcurrent_fault, AMS_LOGGER_CURRENT_FLAG_CONFIRMED) |
                 logger_bool_bit(data->current_fault_latched, AMS_LOGGER_CURRENT_FLAG_LATCHED) |
                 logger_bool_bit(data->fuse_fault, AMS_LOGGER_CURRENT_FLAG_FUSE_FAULT) |
                 logger_bool_bit(data->estimator_fault, AMS_LOGGER_CURRENT_FLAG_ESTIMATOR_FAULT);
    logger_put_u16(payload, 6u, sat_u16_u32(osKernelGetTickCount() / 1000u));
    ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_HEARTBEAT, payload);

    memset(payload, 0, sizeof(payload));
    payload[0] = (uint8_t)data->voltage_fault_reason;
    payload[1] = (uint8_t)data->voltage_fault_latched_reason;
    payload[2] = (uint8_t)data->temp_fault_reason;
    payload[3] = (uint8_t)data->temp_fault_pending_reason;
    payload[4] = (uint8_t)data->temp_fault_latched_reason;
    payload[5] = (uint8_t)data->current_fault_reason;
    payload[6] = (uint8_t)data->current_fault_latched_reason;
    payload[7] = (uint8_t)data->current_fault_mode;
    ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_FAULT_REASONS, payload);

    memset(payload, 0, sizeof(payload));
    logger_put_u16(payload, 0u,
                   sat_u16_scaled((view != NULL) ? view->pack_voltage_V :
                                  ((data->total_voltage > 0.0f) ?
                                   data->total_voltage : acc->total_volt),
                                  10.0f));
    logger_put_i16(payload, 2u,
                   sat_i16_scaled((view != NULL) ? view->current_A : data->current,
                                  10.0f));
    logger_put_u16(payload, 4u,
                   (view != NULL) ? view->min_cell_mv : acc->min_voltage_mv);
    logger_put_u16(payload, 6u,
                   (view != NULL) ? view->max_cell_mv : acc->max_voltage_mv);
    ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_PACK_ELECTRICAL, payload);

    memset(payload, 0, sizeof(payload));
    logger_put_i16(payload, 0u,
                   (view != NULL) ? view->max_temp_deci_c : acc->max_temp_deci_c);
    logger_put_i16(payload, 2u,
                   (view != NULL) ? view->min_temp_deci_c : acc->min_temp_deci_c);
    logger_put_i16(payload, 4u,
                   (view != NULL) ? view->avg_temp_deci_c :
                   sat_i16_scaled((data->avg_temp != 0.0f) ?
                                  data->avg_temp : acc->avg_temp,
                                  10.0f));
    payload[6] = logger_max_fan_decipct(data);
    payload[7] = logger_bool_bit(data->temp_warning, 0u) |
                 logger_bool_bit(data->temp_fan_max, 1u) |
                 logger_bool_bit(data->temp_charge_stop, 2u) |
                 logger_bool_bit(data->temp_overtemp_pending, 3u) |
                 logger_bool_bit(data->overtemp_fault, 4u) |
                 logger_bool_bit(data->severe_overtemp_fault, 5u);
    ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_TEMP_FAN, payload);

    memset(payload, 0, sizeof(payload));
    payload[0] = (view != NULL) ? view->max_cell_seg : data->max_voltage_seg;
    payload[1] = (view != NULL) ? view->max_cell_index : data->max_voltage_cell;
    payload[2] = (view != NULL) ? view->min_cell_seg : data->min_voltage_seg;
    payload[3] = (view != NULL) ? view->min_cell_index : data->min_voltage_cell;
    payload[4] = sat_u8_u32((view != NULL) ? view->usable_cell_count :
                                             data->voltage_usable_cell_count);
    payload[5] = sat_u8_u32(data->voltage_updated_cell_count);
    payload[6] = sat_u8_u32(data->voltage_stale_cell_count);
    payload[7] = sat_u8_u32(data->voltage_pec_fail_cell_count);
    ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_VOLTAGE_HEALTH, payload);

    memset(payload, 0, sizeof(payload));
    payload[0] = (view != NULL) ? view->max_temp_seg : data->max_temp_seg;
    payload[1] = (view != NULL) ? view->max_temp_index : data->max_temp_sensor;
    payload[2] = (view != NULL) ? view->min_temp_seg : data->min_temp_seg;
    payload[3] = (view != NULL) ? view->min_temp_index : data->min_temp_sensor;
    payload[4] = sat_u8_u32((view != NULL) ? view->usable_temp_count :
                                             data->temp_usable_sensor_count);
    payload[5] = sat_u8_u32(data->temp_updated_sensor_count);
    payload[6] = sat_u8_u32(data->temp_stale_sensor_count);
    payload[7] = sat_u8_u32(data->temp_invalid_sensor_count);
    ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_TEMP_HEALTH, payload);

    memset(payload, 0, sizeof(payload));
    logger_put_u16(payload, 0u, sat_u16_scaled(ccs->target_voltage, 10.0f));
    logger_put_u16(payload, 2u, sat_u16_scaled(ccs->target_current, 10.0f));
    logger_put_u16(payload, 4u, sat_u16_scaled(ccs->read_voltage, 10.0f));
    payload[6] = logger_bool_bit(ccs->hardware_fail, AMS_LOGGER_CHARGER_FLAG_HW_FAIL) |
                 logger_bool_bit(ccs->overtemp_fail, AMS_LOGGER_CHARGER_FLAG_OVERTEMP_FAIL) |
                 logger_bool_bit(ccs->input_volt_fail, AMS_LOGGER_CHARGER_FLAG_INPUT_VOLT_FAIL) |
                 logger_bool_bit(ccs->voltage_sense_fail, AMS_LOGGER_CHARGER_FLAG_VOLTAGE_SENSE_FAIL) |
                 logger_bool_bit(ccs->communication_fail || ccs->remote_communication_fail || ccs->tx_fail, AMS_LOGGER_CHARGER_FLAG_COMM_FAIL) |
                 logger_bool_bit(data->temp_charge_stop, AMS_LOGGER_CHARGER_FLAG_TEMP_CHARGE_STOP) |
                 logger_bool_bit(data->charge_voltage_stop, AMS_LOGGER_CHARGER_FLAG_VOLTAGE_CHARGE_STOP) |
                 logger_bool_bit(disable_charge, AMS_LOGGER_CHARGER_FLAG_DISABLE_CHARGE);
    payload[7] = ccs->flags;
    ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_CHARGER, payload);

    memset(payload, 0, sizeof(payload));
    logger_put_i16(payload, 0u,
                   sat_i16_scaled((view != NULL) ? view->current_A : data->current,
                                  10.0f));
    payload[2] = (uint8_t)data->current_selected_range;
    payload[3] = (uint8_t)data->current_meas_reason;
    payload[4] = (uint8_t)data->current_fault_reason;
    payload[5] = (uint8_t)data->current_fault_latched_reason;
    logger_put_u16(payload, 6u, sat_u16_u32(data->current_fault_state.pending_ms));
    ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_CURRENT_DETAIL, payload);

    memset(payload, 0, sizeof(payload));
    if(smb_dbg != NULL)
    {
        payload[0] = (uint8_t)smb_dbg->last_status;
        payload[1] = (uint8_t)smb_dbg->last_xfer_status;
        payload[2] = (uint8_t)smb_dbg->last_op;
        payload[3] = sat_u8_u32(smb_dbg->error_count);
        logger_put_u16(payload, 4u, smb_dbg->last_read_pec_fail_mask);
        logger_put_u16(payload, 6u, smb_dbg->cmd_counter_mismatch_mask);
    }
    ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_6830_LINK, payload);

    memset(payload, 0, sizeof(payload));
    if(smb_dbg != NULL)
    {
        logger_put_u16(payload, 0u, sat_u16_u32(smb_dbg->error_count));
        logger_put_u16(payload, 2u, sat_u16_u32(smb_dbg->cmd_counter_error_count));
        logger_put_u16(payload, 4u, smb_dbg->last_read_pec_pass_mask);
        payload[6] = smb_dbg->last_cmd[0];
        payload[7] = smb_dbg->last_cmd[1];
    }
    ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_6830_COUNTERS, payload);

    memset(payload, 0, sizeof(payload));
    if(apm_dbg != NULL)
    {
        payload[0] = (uint8_t)apm_dbg->last_status;
        payload[1] = (uint8_t)apm_dbg->last_xfer_status;
        payload[2] = (uint8_t)apm_dbg->last_op;
        payload[3] = sat_u8_u32(apm_dbg->error_count);
        logger_put_u16(payload, 4u, apm_dbg->last_read_pec_fail_mask);
        payload[6] = apm_dbg->enabled ? 1u : 0u;
        payload[7] = (uint8_t)acc->apm.num_ics;
    }
    ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_2950_LINK, payload);

    memset(payload, 0, sizeof(payload));
    logger_put_u16(payload, 0u, data->heartbeat.stale_mask);
    logger_put_u16(payload, 2u, data->heartbeat.seen_mask);
    logger_put_u16(payload, 4u, data->heartbeat.safety_stale_mask);
    payload[6] = (uint8_t)(logger_bool_bit(data->task_heartbeat_fault, 0u) |
                           logger_bool_bit(data->logger_heartbeat_fault, 1u));
    payload[7] = sat_u8_u32(data->heartbeat.count[AMS_HEARTBEAT_LOGGER]);
    ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_TASK_HEALTH, payload);

    memset(payload, 0, sizeof(payload));
    payload[0] = (uint8_t)((data->can_error_code >> 24u) & 0xFFu);
    payload[1] = (uint8_t)((data->can_error_code >> 16u) & 0xFFu);
    payload[2] = (uint8_t)((data->can_error_code >> 8u) & 0xFFu);
    payload[3] = (uint8_t)(data->can_error_code & 0xFFu);
    payload[4] = sat_u8_u32(data->can_busoff_count);
    payload[5] = sat_u8_u32(data->can_error_count);
    payload[6] = sat_u8_u32(data->can_recover_count);
    payload[7] = (uint8_t)(logger_bool_bit(data->can_busoff_fault, 0u) |
                           logger_bool_bit(data->can_recover_pending, 1u));
    ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_CAN_DIAG, payload);

    /* V4 transport diagnostics let the ECU/post-run logger distinguish
     * intentional source supersession from physical-bus/ECU-side loss.
     * This is observational detail only and never participates in authority. */
    memset(payload, 0, sizeof(payload));
    logger_put_u16(payload, 0u, sat_u16_u32(canbus->tx_scheduler.protected_deadline_miss));
    logger_put_u16(payload, 2u, sat_u16_u32(canbus->tx_scheduler.detail_superseded));
    logger_put_u16(payload, 4u, sat_u16_u32(canbus->tx_scheduler.detail_discarded_on_recovery));
    payload[6] = sat_u8_u32(canbus->tx_scheduler.protected_superseded);
    payload[7] = logger_bool_bit(canbus->tx_phase != CANBUS_TX_RUNNING, 0u) |
                 logger_bool_bit(canbus->tx_latched_inhibit, 1u) |
                 logger_bool_bit(data->can_busoff_fault, 2u) |
                 logger_bool_bit(data->can_recover_pending, 3u) |
                 logger_bool_bit(canbus->tx_build_detail_overflow_count != 0u, 4u) |
                 logger_bool_bit(canbus->tx_build_commit_reject_count != 0u, 5u);
    ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_TX_SCHED_DIAG, payload);

    memset(payload, 0, sizeof(payload));
    logger_put_u32(payload, 0u, data->reset_flags);
    payload[4] = sat_u8_u32(data->last_panic_reason);
    payload[5] = sat_u8_u32(data->safety_panic_count);
    payload[6] = sat_u8_u32(data->bms_output_block_count);
    payload[7] = logger_bool_bit(ams_safety_panic_active(), AMS_LOGGER_SAFETY_FLAG_PANIC_ACTIVE) |
                 logger_bool_bit(data->bms_output_inhibit, AMS_LOGGER_SAFETY_FLAG_BMS_OUTPUT_INHIBIT) |
                 logger_bool_bit(data->balance_inhibit, AMS_LOGGER_SAFETY_FLAG_BALANCE_INHIBIT) |
                 logger_bool_bit(data->bms_state, AMS_LOGGER_SAFETY_FLAG_BMS_STATE) |
                 logger_bool_bit(data->hard_fault, AMS_LOGGER_SAFETY_FLAG_HARD_FAULT) |
                 logger_bool_bit(data->task_heartbeat_fault, AMS_LOGGER_SAFETY_FLAG_TASK_HEARTBEAT_FAULT) |
                 logger_bool_bit(data->logger_heartbeat_fault, AMS_LOGGER_SAFETY_FLAG_LOGGER_HEARTBEAT_FAULT);
    ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_SAFETY_DIAG, payload);

    memset(payload, 0, sizeof(payload));
    uint32_t now = osKernelGetTickCount();
    payload[0] = logger_bool_bit(data->watchdog_runtime_enabled, AMS_LOGGER_WATCHDOG_FLAG_RUNTIME_ENABLED) |
                 logger_bool_bit(data->watchdog_hw_started, AMS_LOGGER_WATCHDOG_FLAG_HW_STARTED) |
                 logger_bool_bit(ams_safety_watchdog_ok(data), AMS_LOGGER_WATCHDOG_FLAG_FEED_GATE_OK);
    payload[1] = sat_u8_u32(data->watchdog_last_block_reason);
    logger_put_u16(payload, 2u, sat_u16_u32(data->watchdog_feed_count));
    logger_put_u16(payload, 4u, sat_u16_u32(data->watchdog_block_count));
    logger_put_u16(payload, 6u, logger_elapsed_deciseconds(now, data->watchdog_last_feed_tick));
    ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_WATCHDOG_DIAG, payload);

    memset(payload, 0, sizeof(payload));
    logger_put_u16(payload, 0u, sat_u16_u32(data->adbms_scan_count));
    payload[2] = sat_u8_u32(data->adbms_status_diag_count);
    payload[3] = sat_u8_u32(data->adbms_config_diag_count);
    payload[4] = sat_u8_u32(data->adbms_open_wire_diag_count);
    payload[5] = (uint8_t)data->adbms_last_diag_status;
    payload[6] = logger_bool_bit(data->adbms_diag_fault, AMS_LOGGER_ADBMS_DIAG_FLAG_DIAG_FAULT) |
                 logger_bool_bit(data->adbms_config_fault, AMS_LOGGER_ADBMS_DIAG_FLAG_CONFIG_FAULT) |
                 logger_bool_bit(data->adbms_status_fault, AMS_LOGGER_ADBMS_DIAG_FLAG_STATUS_FAULT) |
                 logger_bool_bit(data->adbms_open_wire_fault, AMS_LOGGER_ADBMS_DIAG_FLAG_OPEN_WIRE_FAULT) |
                 logger_bool_bit(data->adbms_scan_active, AMS_LOGGER_ADBMS_DIAG_FLAG_SCAN_ACTIVE) |
                 logger_bool_bit((AMS_HIL_REPLACE_ADBMS != 0), AMS_LOGGER_ADBMS_DIAG_FLAG_HIL_REPLACE) |
                 logger_bool_bit(data->adbms_balance_write_fault, AMS_LOGGER_ADBMS_DIAG_FLAG_BALANCE_WRITE_FAULT) |
                 logger_bool_bit(data->adbms_voltage_redundancy_degraded, AMS_LOGGER_ADBMS_DIAG_FLAG_VOLTAGE_DEGRADED);
    payload[7] = logger_bool_bit(data->hil.meas.fresh != 0u, AMS_LOGGER_HIL_FLAG_MEAS_FRESH) |
                 logger_bool_bit(data->hil.truth.fresh != 0u, AMS_LOGGER_HIL_FLAG_TRUTH_FRESH) |
                 logger_bool_bit(data->hil.summary.fresh != 0u, AMS_LOGGER_HIL_FLAG_SUMMARY_FRESH) |
                 logger_bool_bit(!data->temp_valid, AMS_LOGGER_ADBMS_STATE_FLAG_TEMP_UNAVAILABLE) |
                 logger_bool_bit(data->acc.smb_ready, AMS_LOGGER_ADBMS_STATE_FLAG_SMB_READY) |
                 logger_bool_bit(data->adbms_last_voltage_scan_ok, AMS_LOGGER_ADBMS_STATE_FLAG_LAST_VOLTAGE_SCAN_OK) |
                 logger_bool_bit(data->adbms_voltage_redundancy_degraded, AMS_LOGGER_ADBMS_STATE_FLAG_C_ONLY_MODE) |
                 logger_bool_bit((data->adbms_fault_active_mask & AMS_ADBMS_FAULT_S_REDUNDANCY) != 0u,
                                 AMS_LOGGER_ADBMS_STATE_FLAG_S_REDUNDANCY_FAULT);
    ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_ADBMS_DIAG, payload);

    current_sensor_t current_snapshot;
    ams_current_window_lock();
    current_snapshot = data->board.current_sensor;
    ams_current_window_unlock();
    const current_sensor_t *cur = &current_snapshot;
    memset(payload, 0, sizeof(payload));
    logger_put_u16(payload, 0u, cur->count_high);
    logger_put_u16(payload, 2u, cur->count_low);
    payload[4] = (uint8_t)data->current_selected_range;
    payload[5] = (uint8_t)data->current_meas_reason;
    payload[6] = logger_bool_bit(cur->count_high_fresh, AMS_LOGGER_CURRENT_ADC_FLAG_HIGH_FRESH) |
                 logger_bool_bit(cur->count_low_fresh, AMS_LOGGER_CURRENT_ADC_FLAG_LOW_FRESH) |
                 logger_bool_bit(cur->last_read_ok, AMS_LOGGER_CURRENT_ADC_FLAG_LAST_READ_OK) |
                 logger_bool_bit(cur->current_valid, AMS_LOGGER_CURRENT_ADC_FLAG_CURRENT_VALID) |
                 logger_bool_bit(data->current_sensor_fault, AMS_LOGGER_CURRENT_ADC_FLAG_SENSOR_FAULT) |
                 logger_bool_bit(cur->zero_calibrated, AMS_LOGGER_CURRENT_ADC_FLAG_ZERO_CALIBRATED);
    payload[7] = sat_u8_u32(cur->zero_cal_count);
    ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_CURRENT_ADC, payload);

    memset(payload, 0, sizeof(payload));
    logger_put_i16(payload, 0u, sat_i16_scaled(ccs->read_current, 10.0f));
    logger_put_u16(payload, 2u, ccs->disable_reason_mask);
    payload[4] = (uint8_t)ccs->last_tx_status;
    payload[5] = sat_u8_u32(ccs->tx_count);
    payload[6] = sat_u8_u32(ccs->rx_count);
    payload[7] = sat_u8_u32(ccs->tx_fail_count);
    ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_CHARGER_DETAIL, payload);

    memset(payload, 0, sizeof(payload));
    logger_put_u16(payload, 0u, sat_u16_u32(data->rtos_heap_free_bytes / 16u));
    logger_put_u16(payload, 2u, sat_u16_u32(data->rtos_heap_min_ever_free_bytes / 16u));
    logger_put_u16(payload, 4u, data->rtos_stack_warn_mask);
    payload[6] = sat_u8_u32(data->rtos_min_stack_high_water_words);
    payload[7] = logger_bool_bit(data->rtos_fault, AMS_LOGGER_RTOS_FLAG_FAULT) |
                 logger_bool_bit(data->rtos_stack_warning, AMS_LOGGER_RTOS_FLAG_STACK_WARN) |
                 logger_bool_bit(data->rtos_heap_warning, AMS_LOGGER_RTOS_FLAG_HEAP_WARN) |
                 logger_bool_bit((data->rtos_fault_flags & AMS_RTOS_FAULT_FLAG_STACK_OVERFLOW) != 0u, AMS_LOGGER_RTOS_FLAG_STACK_OVERFLOW) |
                 logger_bool_bit((data->rtos_fault_flags & AMS_RTOS_FAULT_FLAG_MALLOC_FAILED) != 0u, AMS_LOGGER_RTOS_FLAG_MALLOC_FAILED) |
                 logger_bool_bit((data->rtos_fault_flags & AMS_RTOS_FAULT_FLAG_ASSERT_FAILED) != 0u, AMS_LOGGER_RTOS_FLAG_ASSERT_FAILED) |
                 logger_bool_bit(data->rtos_stack_critical, AMS_LOGGER_RTOS_FLAG_STACK_CRITICAL);
    ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_RTOS_DIAG, payload);


    if(AMS_ENABLE_APM_2950)
    {
        {
            const adbms2950_health_t *apm = &acc->apm.health;
            const adbms2950_redundant_sample_t *red = &acc->apm.redundant_sample;
            uint32_t age_ms = (apm->last_update_ms != 0u) ?
                (uint32_t)(osKernelGetTickCount() - apm->last_update_ms) : UINT32_MAX;

            memset(payload, 0, sizeof(payload));
            logger_put_i16(payload, 0u,
                           apm->current_valid ? sat_i16_scaled(apm->current_a, 100.0f) : INT16_MIN);
            logger_put_i16(payload, 2u,
                           red->valid ? sat_i16_scaled(red->current2_a, 100.0f) : INT16_MIN);
            logger_put_u16(payload, 4u,
                           apm->pack_voltage_valid ? sat_u16_scaled(apm->pack_voltage_v, 10.0f) : UINT16_MAX);
            logger_put_u16(payload, 6u,
                           red->valid ? sat_u16_scaled(red->pack_voltage2_v, 10.0f) : UINT16_MAX);
            ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_APM_SAMPLE, payload);

            memset(payload, 0, sizeof(payload));
            payload[0] = logger_bool_bit(apm->initialized, 0u) |
                         logger_bool_bit(apm->sid_valid, 1u) |
                         logger_bool_bit(apm->config_valid, 2u) |
                         logger_bool_bit(apm->sample_valid, 3u) |
                         logger_bool_bit(apm->current_valid, 4u) |
                         logger_bool_bit(apm->pack_voltage_valid, 5u) |
                         logger_bool_bit(apm->refup, 6u) |
                         logger_bool_bit(apm->snapshot_active, 7u);
            payload[1] = (uint8_t)apm->last_stage;
            payload[2] = (uint8_t)apm->last_reason;
            payload[3] = apm->device_id;
            logger_put_u16(payload, 4u, apm->i1_conversion_count);
            logger_put_u16(payload, 6u, sat_u16_scaled((float)age_ms, 1.0f));
            ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_APM_HEALTH, payload);

            memset(payload, 0, sizeof(payload));
            payload[0] = (uint8_t)((uint32_t)apm->i1_raw >> 24u);
            payload[1] = (uint8_t)((uint32_t)apm->i1_raw >> 16u);
            payload[2] = (uint8_t)((uint32_t)apm->i1_raw >> 8u);
            payload[3] = (uint8_t)((uint32_t)apm->i1_raw);
            logger_put_i16(payload, 4u, apm->vb1_raw);
            payload[6] = apm->i1_conversion_phase;
            payload[7] = (uint8_t)acc->apm.calibration.profile;
            ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_APM_RAW, payload);
        }
    }

    return ret;
}

static HAL_StatusTypeDef send_logger_details(canbus_device_t *canbus, const app_data_t *data)
{
    if((canbus == NULL) || (data == NULL))
    {
        return HAL_ERROR;
    }

    HAL_StatusTypeDef ret = HAL_OK;
    const accumulator_t *acc = &data->acc;
    uint8_t payload[8] = {0};

    for(uint8_t seg = 0u; seg < NSMBS; seg++)
    {
        for(uint8_t cell = 0u; cell < NCELLS; cell = (uint8_t)(cell + 3u))
        {
            payload[0] = seg;
            payload[1] = cell;
            logger_put_u16(payload, 2u, cell_mv_for_logger(data, seg, cell));
            logger_put_u16(payload, 4u, cell_mv_for_logger(data, seg, (uint8_t)(cell + 1u)));
            logger_put_u16(payload, 6u, cell_mv_for_logger(data, seg, (uint8_t)(cell + 2u)));
            ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_CELL_DETAIL, payload);
        }
    }

    for(uint8_t seg = 0u; seg < NSMBS; seg++)
    {
        for(uint8_t sensor = 0u; sensor < NTEMPS; sensor = (uint8_t)(sensor + 3u))
        {
            payload[0] = seg;
            payload[1] = sensor;
            logger_put_u16(payload, 2u, temp_deci_c_for_logger(data, seg, sensor));
            logger_put_u16(payload, 4u, temp_deci_c_for_logger(data, seg, (uint8_t)(sensor + 1u)));
            logger_put_u16(payload, 6u, temp_deci_c_for_logger(data, seg, (uint8_t)(sensor + 2u)));
            ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_TEMP_DETAIL, payload);
        }
    }

    for(uint8_t seg = 0u; seg < NSMBS; seg++)
    {
        uint16_t updated = (seg < accumulator_configured_smb_count(acc)) ? acc->updated_voltage_mask[seg] : 0u;
        uint16_t usable = (seg < accumulator_configured_smb_count(acc)) ? acc->usable_voltage_mask[seg] : 0u;
        uint16_t stale = (seg < accumulator_configured_smb_count(acc)) ? acc->stale_voltage_mask[seg] : 0u;
        uint16_t pec = (seg < accumulator_configured_smb_count(acc)) ? acc->pec_fail_voltage_mask[seg] : 0u;

        payload[0] = seg;
        logger_put_u16(payload, 1u, updated);
        logger_put_u16(payload, 3u, usable);
        logger_put_u16(payload, 5u, stale);
        payload[7] = 0u;
        ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_VOLTAGE_MASKS, payload);

        memset(payload, 0, sizeof(payload));
        payload[0] = seg;
        logger_put_u16(payload, 1u, pec);
        payload[3] = logger_count_bits16(pec);
        ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_VOLTAGE_PEC, payload);

        uint32_t temp_updated = (seg < accumulator_configured_smb_count(acc)) ? acc->updated_temp_mask[seg] : 0u;
        uint32_t temp_usable = (seg < accumulator_configured_smb_count(acc)) ? acc->usable_temp_mask[seg] : 0u;
        uint32_t temp_stale = (seg < accumulator_configured_smb_count(acc)) ? acc->stale_temp_mask[seg] : 0u;
        uint32_t temp_invalid = (seg < accumulator_configured_smb_count(acc)) ? acc->invalid_temp_mask[seg] : 0u;

        payload[0] = seg;
        logger_put_u24(payload, 1u, temp_updated);
        logger_put_u24(payload, 4u, temp_usable);
        payload[7] = 0u;
        ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_TEMP_MASKS_A, payload);

        payload[0] = seg;
        logger_put_u24(payload, 1u, temp_stale);
        logger_put_u24(payload, 4u, temp_invalid);
        payload[7] = 0u;
        ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_TEMP_MASKS_B, payload);
    }

    memset(payload, 0, sizeof(payload));
    logger_put_i16(payload, 0u, sat_i16_scaled(data->temp_filtered_max, 10.0f));
    logger_put_i16(payload, 2u, sat_i16_scaled(data->temp_max_rate_c_per_s, 10.0f));
    payload[4] = logger_bool_bit(data->temp_open_sensor_count > 0u, AMS_LOGGER_TEMP_DIAG_FLAG_OPEN) |
                 logger_bool_bit(data->temp_short_sensor_count > 0u, AMS_LOGGER_TEMP_DIAG_FLAG_SHORT) |
                 logger_bool_bit(data->temp_jump_sensor_count > 0u, AMS_LOGGER_TEMP_DIAG_FLAG_JUMP) |
                 logger_bool_bit(data->temp_rate_rise_sensor_count > 0u, AMS_LOGGER_TEMP_DIAG_FLAG_RATE_RISE) |
                 logger_bool_bit(data->temp_usable_sensor_count > 0u, AMS_LOGGER_TEMP_DIAG_FLAG_FILTER_VALID);
    payload[5] = data->fan_control_reason;
    payload[6] = sat_u8_u32((uint32_t)((isfinite(data->fan_command_percent) && (data->fan_command_percent > 0.0f)) ?
                                      (data->fan_command_percent + 0.5f) : 0.0f));
    payload[7] = logger_bool_bit(data->fan_state, AMS_LOGGER_FAN_DIAG_FLAG_FAN_ON) |
                 logger_bool_bit(data->fan_fault, AMS_LOGGER_FAN_DIAG_FLAG_DRIVER_FAULT) |
                 logger_bool_bit(!data->temp_valid || data->temp_read_fault, AMS_LOGGER_FAN_DIAG_FLAG_TEMP_INVALID) |
                 logger_bool_bit(data->temp_fault, AMS_LOGGER_FAN_DIAG_FLAG_TEMP_FAULT) |
                 logger_bool_bit(data->temp_fan_max, AMS_LOGGER_FAN_DIAG_FLAG_TEMP_FAN_MAX);
    ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_TEMP_DIAG, payload);

    for(uint8_t seg = 0u; seg < NSMBS; seg++)
    {
        uint32_t temp_open = (seg < accumulator_configured_smb_count(acc)) ? acc->temp_open_mask[seg] : 0u;
        uint32_t temp_short = (seg < accumulator_configured_smb_count(acc)) ? acc->temp_short_mask[seg] : 0u;
        uint32_t temp_jump = (seg < accumulator_configured_smb_count(acc)) ? acc->temp_jump_mask[seg] : 0u;
        uint32_t temp_rate = (seg < accumulator_configured_smb_count(acc)) ? acc->temp_rate_rise_mask[seg] : 0u;
        uint16_t voltage_jump = (seg < accumulator_configured_smb_count(acc)) ? acc->voltage_jump_mask[seg] : 0u;
        uint16_t voltage_stuck = (seg < accumulator_configured_smb_count(acc)) ? acc->voltage_stuck_mask[seg] : 0u;

        memset(payload, 0, sizeof(payload));
        payload[0] = seg;
        logger_put_u24(payload, 1u, temp_open);
        logger_put_u24(payload, 4u, temp_short);
        payload[7] = (uint8_t)((logger_count_bits32(temp_open) & 0x0Fu) |
                               ((logger_count_bits32(temp_short) & 0x0Fu) << 4u));
        ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_TEMP_DIAG_A, payload);

        memset(payload, 0, sizeof(payload));
        payload[0] = seg;
        logger_put_u24(payload, 1u, temp_jump);
        logger_put_u24(payload, 4u, temp_rate);
        payload[7] = (uint8_t)((logger_count_bits32(temp_jump) & 0x0Fu) |
                               ((logger_count_bits32(temp_rate) & 0x0Fu) << 4u));
        ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_TEMP_DIAG_B, payload);

        memset(payload, 0, sizeof(payload));
        payload[0] = seg;
        logger_put_u16(payload, 1u, voltage_jump);
        logger_put_u16(payload, 3u, voltage_stuck);
        payload[5] = logger_count_bits16(voltage_jump);
        payload[6] = logger_count_bits16(voltage_stuck);
        payload[7] = logger_bool_bit(voltage_jump != 0u, AMS_LOGGER_VOLTAGE_DIAG_FLAG_JUMP) |
                     logger_bool_bit(voltage_stuck != 0u, AMS_LOGGER_VOLTAGE_DIAG_FLAG_STUCK);
        ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_VOLTAGE_DIAG, payload);
    }

    return ret;
}

static HAL_StatusTypeDef send_logger_detail_phase(
    canbus_device_t *canbus,
    const app_data_t *data,
    const can_measurement_view_t *view,
    uint8_t phase,
    uint8_t sequence)
{
    if((canbus == NULL) || (data == NULL) || (phase >= NSMBS))
    {
        return HAL_ERROR;
    }

    HAL_StatusTypeDef ret = HAL_OK;
    const accumulator_t *acc = &data->acc;
    uint8_t payload[8] = {0};

    for(uint8_t cell = 0u; cell < NCELLS; cell = (uint8_t)(cell + 3u))
    {
        memset(payload, 0, sizeof(payload));
        payload[0] = ams_logger_phase_tag(sequence, phase);
        payload[1] = cell;
        logger_put_u16(payload, 2u,
                       cell_mv_for_logger_view(data, view, phase, cell));
        logger_put_u16(payload, 4u,
                       cell_mv_for_logger_view(data,
                                               view,
                                               phase,
                                               (uint8_t)(cell + 1u)));
        logger_put_u16(payload, 6u,
                       cell_mv_for_logger_view(data,
                                               view,
                                               phase,
                                               (uint8_t)(cell + 2u)));
        ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_CELL_DETAIL, payload);
    }

    for(uint8_t sensor = 0u; sensor < NTEMPS; sensor = (uint8_t)(sensor + 3u))
    {
        memset(payload, 0, sizeof(payload));
        payload[0] = ams_logger_phase_tag(sequence, phase);
        payload[1] = sensor;
        logger_put_u16(payload, 2u,
                       temp_deci_c_for_logger_view(data, view, phase, sensor));
        logger_put_u16(payload, 4u,
                       temp_deci_c_for_logger_view(data,
                                                  view,
                                                  phase,
                                                  (uint8_t)(sensor + 1u)));
        logger_put_u16(payload, 6u,
                       temp_deci_c_for_logger_view(data,
                                                  view,
                                                  phase,
                                                  (uint8_t)(sensor + 2u)));
        ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_TEMP_DETAIL, payload);
    }

    uint16_t updated =
        (phase < accumulator_configured_smb_count(acc)) ?
        acc->updated_voltage_mask[phase] : 0u;
    uint16_t usable = (view != NULL) && (view->snapshot != NULL) ?
        view->cell_usable_mask[phase] :
        ((phase < accumulator_configured_smb_count(acc)) ?
         acc->usable_voltage_mask[phase] : 0u);
    uint16_t stale =
        (phase < accumulator_configured_smb_count(acc)) ?
        acc->stale_voltage_mask[phase] : 0u;
    uint16_t pec =
        (phase < accumulator_configured_smb_count(acc)) ?
        acc->pec_fail_voltage_mask[phase] : 0u;

    memset(payload, 0, sizeof(payload));
    payload[0] = ams_logger_phase_tag(sequence, phase);
    logger_put_u16(payload, 1u, updated);
    logger_put_u16(payload, 3u, usable);
    logger_put_u16(payload, 5u, stale);
    ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_VOLTAGE_MASKS, payload);

    memset(payload, 0, sizeof(payload));
    payload[0] = ams_logger_phase_tag(sequence, phase);
    logger_put_u16(payload, 1u, pec);
    payload[3] = logger_count_bits16(pec);
    ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_VOLTAGE_PEC, payload);

    uint32_t temp_updated =
        (phase < accumulator_configured_smb_count(acc)) ?
        acc->updated_temp_mask[phase] : 0u;
    uint32_t temp_usable = (view != NULL) && (view->snapshot != NULL) ?
        view->temp_usable_mask[phase] :
        ((phase < accumulator_configured_smb_count(acc)) ?
         acc->usable_temp_mask[phase] : 0u);
    uint32_t temp_stale =
        (phase < accumulator_configured_smb_count(acc)) ?
        acc->stale_temp_mask[phase] : 0u;
    uint32_t temp_invalid =
        (phase < accumulator_configured_smb_count(acc)) ?
        acc->invalid_temp_mask[phase] : 0u;

    memset(payload, 0, sizeof(payload));
    payload[0] = ams_logger_phase_tag(sequence, phase);
    logger_put_u24(payload, 1u, temp_updated);
    logger_put_u24(payload, 4u, temp_usable);
    ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_TEMP_MASKS_A, payload);

    memset(payload, 0, sizeof(payload));
    payload[0] = ams_logger_phase_tag(sequence, phase);
    logger_put_u24(payload, 1u, temp_stale);
    logger_put_u24(payload, 4u, temp_invalid);
    ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_TEMP_MASKS_B, payload);

    if(phase == 0u)
    {
        memset(payload, 0, sizeof(payload));
        logger_put_i16(payload, 0u,
                       sat_i16_scaled(data->temp_filtered_max, 10.0f));
        logger_put_i16(payload, 2u,
                       sat_i16_scaled(data->temp_max_rate_c_per_s, 10.0f));
        payload[4] =
            logger_bool_bit(data->temp_open_sensor_count > 0u,
                            AMS_LOGGER_TEMP_DIAG_FLAG_OPEN) |
            logger_bool_bit(data->temp_short_sensor_count > 0u,
                            AMS_LOGGER_TEMP_DIAG_FLAG_SHORT) |
            logger_bool_bit(data->temp_jump_sensor_count > 0u,
                            AMS_LOGGER_TEMP_DIAG_FLAG_JUMP) |
            logger_bool_bit(data->temp_rate_rise_sensor_count > 0u,
                            AMS_LOGGER_TEMP_DIAG_FLAG_RATE_RISE) |
            logger_bool_bit(data->temp_usable_sensor_count > 0u,
                            AMS_LOGGER_TEMP_DIAG_FLAG_FILTER_VALID);
        payload[5] = data->fan_control_reason;
        payload[6] = sat_u8_u32(
            (uint32_t)((isfinite(data->fan_command_percent) &&
                        (data->fan_command_percent > 0.0f)) ?
                       (data->fan_command_percent + 0.5f) : 0.0f));
        payload[7] =
            logger_bool_bit(data->fan_state,
                            AMS_LOGGER_FAN_DIAG_FLAG_FAN_ON) |
            logger_bool_bit(data->fan_fault,
                            AMS_LOGGER_FAN_DIAG_FLAG_DRIVER_FAULT) |
            logger_bool_bit(!data->temp_valid || data->temp_read_fault,
                            AMS_LOGGER_FAN_DIAG_FLAG_TEMP_INVALID) |
            logger_bool_bit(data->temp_fault,
                            AMS_LOGGER_FAN_DIAG_FLAG_TEMP_FAULT) |
            logger_bool_bit(data->temp_fan_max,
                            AMS_LOGGER_FAN_DIAG_FLAG_TEMP_FAN_MAX);
        ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_TEMP_DIAG, payload);
    }

    uint32_t temp_open =
        (phase < accumulator_configured_smb_count(acc)) ?
        acc->temp_open_mask[phase] : 0u;
    uint32_t temp_short =
        (phase < accumulator_configured_smb_count(acc)) ?
        acc->temp_short_mask[phase] : 0u;
    uint32_t temp_jump =
        (phase < accumulator_configured_smb_count(acc)) ?
        acc->temp_jump_mask[phase] : 0u;
    uint32_t temp_rate =
        (phase < accumulator_configured_smb_count(acc)) ?
        acc->temp_rate_rise_mask[phase] : 0u;
    uint16_t voltage_jump =
        (phase < accumulator_configured_smb_count(acc)) ?
        acc->voltage_jump_mask[phase] : 0u;
    uint16_t voltage_stuck =
        (phase < accumulator_configured_smb_count(acc)) ?
        acc->voltage_stuck_mask[phase] : 0u;

    memset(payload, 0, sizeof(payload));
    payload[0] = ams_logger_phase_tag(sequence, phase);
    logger_put_u24(payload, 1u, temp_open);
    logger_put_u24(payload, 4u, temp_short);
    payload[7] = (uint8_t)((logger_count_bits32(temp_open) & 0x0Fu) |
                           ((logger_count_bits32(temp_short) & 0x0Fu) << 4u));
    ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_TEMP_DIAG_A, payload);

    memset(payload, 0, sizeof(payload));
    payload[0] = ams_logger_phase_tag(sequence, phase);
    logger_put_u24(payload, 1u, temp_jump);
    logger_put_u24(payload, 4u, temp_rate);
    payload[7] = (uint8_t)((logger_count_bits32(temp_jump) & 0x0Fu) |
                           ((logger_count_bits32(temp_rate) & 0x0Fu) << 4u));
    ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_TEMP_DIAG_B, payload);

    memset(payload, 0, sizeof(payload));
    payload[0] = ams_logger_phase_tag(sequence, phase);
    logger_put_u16(payload, 1u, voltage_jump);
    logger_put_u16(payload, 3u, voltage_stuck);
    payload[5] = logger_count_bits16(voltage_jump);
    payload[6] = logger_count_bits16(voltage_stuck);
    payload[7] =
        logger_bool_bit(voltage_jump != 0u,
                        AMS_LOGGER_VOLTAGE_DIAG_FLAG_JUMP) |
        logger_bool_bit(voltage_stuck != 0u,
                        AMS_LOGGER_VOLTAGE_DIAG_FLAG_STUCK);
    ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_VOLTAGE_DIAG, payload);

    return ret;
}

static HAL_StatusTypeDef send_logger_phase(canbus_device_t *canbus,
                                            const app_data_t *data,
                                            const can_measurement_view_t *view,
                                            uint8_t phase,
                                            uint8_t sequence)
{
    if((canbus == NULL) || (data == NULL) ||
       (phase >= CAN_TELEMETRY_PHASE_COUNT))
    {
        return HAL_ERROR;
    }

    HAL_StatusTypeDef ret = HAL_OK;
    uint8_t payload[8] = {0};
    payload[0] = AMS_LOGGER_SNAPSHOT_VERSION;
    payload[1] = sequence;
    payload[2] = phase;
    payload[3] = CAN_TELEMETRY_PHASE_COUNT;
    logger_put_u32(payload,
                   4u,
                   (view != NULL) ? view->measurement_sequence : 0u);
    ret |= send_logger_frame(canbus, AMS_LOGGER_CAN_ID_SNAPSHOT_META, payload);

    if(phase == 0u)
    {
        ret |= send_logger_summaries(canbus, data, view, sequence);
    }
    ret |= send_logger_detail_phase(canbus, data, view, phase, sequence);
    return ret;
}

static HAL_StatusTypeDef send_logger_telemetry(canbus_device_t *canbus, const app_data_t *data)
{
    static uint8_t sequence = 0u;
    HAL_StatusTypeDef ret;

    can_measurement_view_t view;
    can_measurement_view_build(data, NULL, &view);

    ret = send_logger_summaries(canbus, data, &view, sequence);
    ret |= send_logger_details(canbus, data);
    sequence++;

    return ret;
}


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

static HAL_StatusTypeDef send_estimator_status(canbus_device_t *canbus, const app_data_t *data)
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

static HAL_StatusTypeDef send_estimator_voltage_compare(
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

static HAL_StatusTypeDef send_tuning_ekf_slow(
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

HAL_StatusTypeDef canbus_publish_detail_snapshot(
    canbus_device_t *canbus,
    const app_data_t *data,
    const can_measurement_view_t *view,
    uint8_t snapshot_sequence,
    uint32_t publish_tick
#if AMS_ENABLE_TUNING_CAN
    , const ams_tuning_snapshot_t *tuning
#endif
    )
{
#if AMS_CHARGER_ONLY_BUILD
    /* Battery observations remain available locally through the CLI. */
    return HAL_OK;
#else
    if((canbus == NULL) || (data == NULL))
    {
        return HAL_ERROR;
    }

    HAL_StatusTypeDef status = canbus_tx_build_begin(
        canbus, CANBUS_TX_BUILD_DETAIL,
        canbus_tx_next_generation(canbus), publish_tick, CANBUS_TX_TAG_NONE);
    if(status != HAL_OK)
    {
        return status;
    }

    for(uint8_t phase = 0u; phase < CAN_TELEMETRY_PHASE_COUNT; phase++)
    {
        status |= send_logger_phase(canbus, data, view, phase,
                                    snapshot_sequence);
    }
    status |= send_estimator_status(canbus, data);
    status |= send_estimator_voltage_compare(canbus, data);
#if AMS_ENABLE_TUNING_CAN
    if(tuning != NULL)
    {
        status |= send_tuning_ekf_slow(canbus, tuning);
    }
#endif
    if(AMS_ENABLE_LEGACY_CAN_TELEMETRY) status |= send_ecu_ams_phase(canbus, data, view, 0u);

    if(status == HAL_OK)
    {
        status = canbus_tx_build_commit(canbus, 0u);
    }
    else
    {
        canbus_tx_build_cancel(canbus);
    }
    return status;
#endif
}

#if !AMS_CHARGER_ONLY_BUILD
/* 0x6C1 goes out behind all other traffic. It is information only, so a frame
 * that finds no room is dropped and shows as a skipped sequence. */
void canbus_send_cell_info(canbus_device_t *canbus,
                           const app_data_t *data,
                           uint8_t sequence)
{
    ams_cell_info_t info;
    uint8_t payload[8];

    taskENTER_CRITICAL();
    info.weakest = data->weak_cell;
    info.reset_count = data->adbms_device_reset_count;
    info.chain_restart_count = data->adbms_chain_restart_count;
    info.reset_count_valid = (data->adbms_c_last_valid_tick != 0u);
    info.parallel_valid = data->parallel_connection_observer.advisory_valid;
    info.parallel_warning = data->parallel_connection_observer.suspect;
    memcpy(info.parallel_suspect_mask,
           data->parallel_connection_observer.suspect_mask,
           sizeof(info.parallel_suspect_mask));
    taskEXIT_CRITICAL();

    ams_cell_info_encode(&info, sequence, osKernelGetTickCount(), payload);
    (void)canbus_tx_aux(canbus, AMS_CELL_INFO_CAN_ID, payload);
}

/* 0x6C2, same rules. True when queued: an event is tried again until then. */
bool canbus_send_chip_reset(canbus_device_t *canbus,
                            const app_data_t *data,
                            uint8_t *sequence)
{
    ams_chip_reset_event_t event;
    uint8_t payload[8];

    taskENTER_CRITICAL();
    event = data->chip_recovery.event;
    taskEXIT_CRITICAL();
    ams_chip_reset_encode(&event, payload);
    if(!canbus_tx_aux(canbus, AMS_CHIP_RESET_CAN_ID, payload))
    {
        return false;
    }
    *sequence = event.sequence;
    return true;
}

#if AMS_VEHICLE_60S
/* Why the published limit is 0 A or lower than normal, and where. */
static void status_limit_reason(const ams_power_can_snapshot_t *power, uint32_t solver_reasons,
                                ams_status_reason_t *r)
{
    if((power->valid == 0u) ||
       ((r->flags & (AMS_STATUS_REASON_LIMIT_HELD | AMS_STATUS_REASON_LIMIT_BACKUP)) != 0u))
    {
        const uint32_t fatal = solver_reasons & ams_sop_fatal_reasons();
        r->limit_reason = AMS_LIMIT_REASON_FATAL_BIT;
        while((r->limit_reason < (AMS_LIMIT_REASON_FATAL_BIT + 31u)) &&
              ((fatal & (1uL << (r->limit_reason - AMS_LIMIT_REASON_FATAL_BIT))) == 0u))
        {
            r->limit_reason++;
        }
        return;
    }
    const uint8_t binding = power->discharge_binding[1];
    if((binding == AMS_SOP_BIND_NONE) || (binding == AMS_SOP_BIND_CURRENT_PATH) ||
       (binding == AMS_SOP_BIND_HORIZON_ENVELOPE) || (binding == AMS_SOP_BIND_MISSION_PROFILE))
    {
        return;
    }
    r->limit_reason = (uint8_t)(AMS_LIMIT_REASON_BINDING + binding);
    if((r->place == AMS_REASON_PLACE_NONE) &&
       (power->discharge_limiting_segment[1] < NSMBS))
    {
        r->place = AMS_REASON_PLACE_CHIP;
        r->segment = power->discharge_limiting_segment[1];
    }
}

/* 0x6C3, 0x6C5, 0x6C8 and 0x6CA share 20 frames a second, so that the log stays within
 * the bus load of tools/check_can_load_budget.py: the last two wait for the others. */
static uint32_t shared_ms;
static bool shared_free(uint32_t now) { return (uint32_t)(now - shared_ms) >= AMS_SHARED_LOG_PERIOD_MS; }

/* 0x6C3, same rules as 0x6C1. A reason that came and went since the last frame is
 * still in it. */
void canbus_send_status_reason(canbus_device_t *canbus, app_data_t *data, uint32_t now)
{
    static ams_status_reason_t sent;
    static uint32_t sent_tick;
    static uint8_t sequence;
    ams_status_reason_t r = {0};
    ams_power_can_snapshot_t power;
    uint8_t payload[8];

    taskENTER_CRITICAL();
    power = data->power_can_snapshot;
    r.blockers = data->bms_blockers_seen | data->bms_supervisor_blockers;
    r.flags = (uint8_t)((data->bms_state ? AMS_STATUS_REASON_BMS_OK : 0u) |
        ((data->power_state.limit_held != 0u) ? AMS_STATUS_REASON_LIMIT_HELD : 0u) |
        ((data->power_state.backup_active != 0u) ? AMS_STATUS_REASON_LIMIT_BACKUP : 0u) |
        (AMS_TEST_RELAXED ? AMS_STATUS_REASON_RELAXED : 0u));
    if((r.blockers & AMS_BMS_BLOCK_VOLTAGE) != 0u)
    {
        const bool low = data->undervoltage_fault;
#if AMS_TEST_RELAXED
        const bool high = data->overvoltage_fault || data->voltage_fault_state.ov_logged;
#else
        const bool high = data->overvoltage_fault;
#endif
        r.detail = (uint8_t)(data->voltage_fault_latched ? data->voltage_fault_latched_reason :
                                                          data->voltage_fault_reason);
        if(low || high || data->voltage_fault_latched)
        {
            r.place = AMS_REASON_PLACE_CELL;
            r.segment = low ? data->min_voltage_seg : data->max_voltage_seg;
            r.index = low ? data->min_voltage_cell : data->max_voltage_cell;
        }
        else
        {
            r.place = AMS_REASON_PLACE_CHIP;
            for(uint8_t ic = 0u; ic < NSMBS; ic++)
            {
                if(data->acc.updated_voltage_mask[ic] != ((1u << NCELLS) - 1u))
                {
                    r.segment = ic;
                    break;
                }
            }
        }
    }
    else if((r.blockers & AMS_BMS_BLOCK_TEMP) != 0u)
    {
        r.detail = (uint8_t)(data->temp_fault_latched ? data->temp_fault_latched_reason :
                                                       data->temp_fault_reason);
        r.place = AMS_REASON_PLACE_SENSOR;
        r.segment = data->max_temp_seg;
        r.index = data->max_temp_sensor;
        for(uint8_t ic = 0u; (ic < NSMBS) && !data->overtemp_fault && !data->temp_fault_latched; ic++)
        {
            const uint32_t missing = ((1UL << NTEMPS) - 1UL) & (~data->acc.usable_temp_mask[ic] |
                data->acc.temp_open_mask[ic] | data->acc.temp_short_mask[ic]);
            if(missing != 0u)
            {
                r.segment = ic;
                r.index = (uint8_t)__builtin_ctz(missing);
                break;
            }
        }
    }
    else if((r.blockers & AMS_BMS_BLOCK_CURRENT) != 0u)
    {
        r.detail = (uint8_t)(data->current_fault_latched ? data->current_fault_latched_reason :
                                                          data->current_fault_reason);
    }
    taskEXIT_CRITICAL();

    status_limit_reason(&power, data->power_state.raw_result.reason_flags, &r);
    if(!data->bms_state && (r.limit_reason == 0u))
    {
        r.limit_reason = AMS_LIMIT_REASON_BMS_OFF;
    }
    if((memcmp(&r, &sent, sizeof(r)) == 0) &&
       ((uint32_t)(now - sent_tick) < AMS_STATUS_REASON_PERIOD_MS))
    {
        return;
    }
    ams_status_reason_encode(&r, sequence, payload);
    if(canbus_tx_aux(canbus, AMS_STATUS_REASON_CAN_ID, payload))
    {
        shared_ms = now;
        sequence++;
        sent = r;
        sent_tick = now;
        taskENTER_CRITICAL();
        data->bms_blockers_seen = 0u;
        taskEXIT_CRITICAL();
    }
}

#if AMS_VEHICLE_60S
/* 0x6C6, same rules. Every 100 ms; one page goes out every 200 ms. */
void canbus_send_supply(canbus_device_t *canbus, const app_data_t *data, uint32_t now)
{
    static ams_supply_t chip[AMS_NOISE_CHIPS];
    static uint32_t seen[AMS_NOISE_CHIPS];
    static uint32_t sent;
    static uint8_t page;
    static uint8_t sequence;
    uint8_t payload[8];

    /* The values are not valid for a moment while the chip is being read. */
    taskENTER_CRITICAL();
    for(uint8_t ic = 0u; (ic < NSMBS) && (ic < AMS_NOISE_CHIPS); ic++)
    {
        const adbms6830_ic_diag_t *const d = &data->acc.smb.diag[ic];
        if(d->reference_values_valid)
        {
            chip[ic] = (ams_supply_t){ .valid = true, .supply_mv = d->va_mv,
                .digital_mv = d->vd_mv, .temp_deci_c = d->die_temp_deci_c };
            seen[ic] = now;
        }
        else if((uint32_t)(now - seen[ic]) > AMS_SUPPLY_OLD_MS)
        {
            chip[ic].valid = false;
        }
    }
    taskEXIT_CRITICAL();
    if((uint32_t)(now - sent) < AMS_SUPPLY_PAGE_PERIOD_MS) return;

    ams_supply_t cpu = {0};
    if(page >= AMS_NOISE_CHIPS)
    {
        const chip_supply_t own = chip_supply_get();
        cpu = (ams_supply_t){ .valid = own.valid, .supply_mv = (int16_t)own.supply_mv,
            .temp_deci_c = own.temp_deci_c,
            .dips = (uint8_t)((own.dips > 255u) ? 255u : own.dips),
            .reset_reason = (uint8_t)chip_reset_reason((uint8_t)(ams_safety_reset_flags() >> 24u)) };
    }
    ams_supply_encode((page < AMS_NOISE_CHIPS) ? &chip[page] : &cpu, page, sequence, payload);
#if AMS_CURRENT_STREAM
    /* The converter is busy since the start: so old are the voltage and temperature. */
    if((page >= AMS_NOISE_CHIPS) && current_stream_running()) payload[1] |= 2u;
#endif
    if(canbus_tx_aux(canbus, AMS_SUPPLY_CAN_ID, payload))
    {
        sent = now;
        page = (uint8_t)((page + 1u) % AMS_SUPPLY_PAGES);
        if(page == 0u) sequence++;
    }
}
#endif

/* Tools/logs/decode_can_log.py of the ECU has the same order, then idle and the
 * interrupts. */
#define AMS_TASK_IDLE 9u
#define AMS_TASK_INTERRUPTS 10u
#define AMS_TASK_NUMBERS 11u

static TaskHandle_t task_handle(const app_data_t *data, uint8_t number)
{
    const TaskHandle_t handle[AMS_TASK_IDLE] = {
        data->error_task, data->current_task, data->adbms_task, data->canbus_task, data->estimator_task,
        data->fan_task, data->imd_task, data->air_task, data->cli_task };
    return (number < AMS_TASK_IDLE) ? handle[number] : NULL;
}

static bool task_cycles(const app_data_t *data, uint8_t number, ams_perf_row_t *out)
{
    if(number == AMS_TASK_INTERRUPTS)
    {
        *out = (ams_perf_row_t){ .cycles = ams_perf_irq_cycles() };
        return true;
    }
    for(unsigned i = 0u; i < AMS_PERF_TASKS; i++)
    {
        if(ams_perf_get(i, out) && ((number == AMS_TASK_IDLE) ? (strcmp(out->name, "IDLE") == 0) :
                                    ((out->task != NULL) && (out->task == (const void *)task_handle(data, number)))))
        {
            return true;
        }
    }
    return false;
}

/* 0x6C8: one task every 100 ms, so each about once a second. 0x6C9: CAN errors, once a
 * second. Same rules. */
void canbus_send_run_stats(canbus_device_t *canbus, const app_data_t *data, uint32_t now)
{
    static uint64_t cycles[AMS_TASK_NUMBERS];
    static uint32_t read_ms[AMS_TASK_NUMBERS];
    static uint32_t task_ms, errors_ms;
    static uint8_t number, sequence;
    static can_errors_t errors, sent;
    uint8_t payload[8];

    /* The last error since the last call of this 100 Hz task: the interrupt for each
     * single error stays off. 7: none, only software writes it. */
    CAN_TypeDef *const can = canbus->hcan->Instance;
    const uint32_t esr = can->ESR;
    can_errors_note(&errors, (esr & CAN_ESR_LEC) >> CAN_ESR_LEC_Pos);
    can->ESR = CAN_ESR_LEC;
    if((uint32_t)(now - errors_ms) >= AMS_CAN_ERRORS_PERIOD_MS)
    {
        can_errors_encode(&errors, &sent, (uint8_t)((esr & CAN_ESR_TEC) >> CAN_ESR_TEC_Pos),
                          (uint8_t)((esr & CAN_ESR_REC) >> CAN_ESR_REC_Pos), sequence, payload);
        if(canbus_tx_aux(canbus, AMS_CAN_ERRORS_CAN_ID, payload))
        {
            sequence++;
            sent = errors;
            errors_ms = now;
        }
        return;
    }

    ams_perf_row_t row;
    if(((uint32_t)(now - task_ms) < AMS_TASK_PERIOD_MS) || !shared_free(now)) return;
    if(!task_cycles(data, number, &row))
    {
        number = (uint8_t)((number + 1u) % AMS_TASK_NUMBERS);   /* not in this build */
        return;
    }
    const uint32_t cycles_per_ms = SystemCoreClock / 1000u;
    const uint64_t window = (uint64_t)(now - read_ms[number]) * cycles_per_ms;
    const uint64_t load = (window != 0u) ? (((row.cycles - cycles[number]) * 1000u) / window) : 0u;
    const uint32_t longest = row.max_slice_cycles / (cycles_per_ms / 100u);
    const run_task_t t = {
        .task = number,
        .fpu = fpu_flags_take(row.task),
        .cpu_permille = (uint16_t)((load > 1000u) ? 1000u : load),
        .longest_10us = (uint16_t)((longest > UINT16_MAX) ? UINT16_MAX : longest),
        .stack_free = (row.task != NULL) ?
            (uint16_t)uxTaskGetStackHighWaterMark((TaskHandle_t)(uintptr_t)row.task) : 0u };
    run_stats_task_encode(&t, payload);
    if(canbus_tx_aux(canbus, AMS_TASK_CAN_ID, payload))
    {
        cycles[number] = row.cycles;
        read_ms[number] = now;
        task_ms = shared_ms = now;
        number = (uint8_t)((number + 1u) % AMS_TASK_NUMBERS);
    }
}

enum { CELL_CHIP_LOCK, CURRENT_WINDOW_LOCK, LOCKS };
enum { CAN_RECEIVE, CAN_SEND_LOG, CLI_LINES, CLI_OUTPUT, QUEUES };
#define RTOS_PAGES (AMS_TASK_IDLE + 1u + LOCKS + QUEUES + AMS_BENCH_INTERRUPTS_OFF)

static uint32_t in_10us(uint32_t cycles) { return cycles / (SystemCoreClock / 100000u); }

static uint32_t task_number(const app_data_t *data, TaskHandle_t task)
{
    for(uint8_t i = 0u; (task != NULL) && (i < AMS_TASK_IDLE); i++)
    {
        if(task_handle(data, i) == task) return i;
    }
    return RTOS_NOBODY;
}

/* False: not in this build. */
static bool rtos_page(const canbus_device_t *canbus, const app_data_t *data, uint8_t page, uint32_t now,
                      uint8_t payload[8])
{
    static timeline_irq_t last;
    static uint32_t last_ms;
    if(page < AMS_TASK_IDLE)
    {
        task_wait_t w;
        if(!task_wait_get(task_handle(data, page), &w)) return false;
        rtos_page_encode(RTOS_TASK, page, w.late, w.skipped, in_10us(w.longest_job), payload);
        return true;
    }
    page -= AMS_TASK_IDLE;
    if(page == 0u)
    {
        const timeline_irq_t irq = timeline_irq_time();
        const uint32_t ms = (now != last_ms) ? (now - last_ms) : 1u;
        rtos_page_encode(RTOS_INTERRUPTS, 0u,
                         (uint32_t)(((uint64_t)(uint32_t)(irq.cycles - last.cycles) * 1000u) /
                                    ((uint64_t)ms * (SystemCoreClock / 1000u))),
                         in_10us(irq.longest), ((irq.count - last.count) * 1000u) / ms, payload);
        last = irq;
        last_ms = now;
        return true;
    }
    page -= 1u;
    if(page < LOCKS)
    {
        const lock_wait_t w = lock_wait_read((page == (uint8_t)CELL_CHIP_LOCK) ? &data->adbms_spi_wait :
                                                                                 &data->current_window_wait);
        rtos_page_encode(RTOS_LOCK, page, in_10us(w.longest),
                         rtos_pair(task_number(data, w.waited), task_number(data, w.held)),
                         rtos_pair(w.waits, w.timeouts), payload);
        return true;
    }
    page -= LOCKS;
    if(page < QUEUES)
    {
        const cli_device_t *const cli = &data->board.cli;
        const rtos_queue_t q =
            (page == (uint8_t)CAN_RECEIVE) ? (rtos_queue_t){canbus->rx_queue_high_water,
                                                            CANBUS_RX_QUEUE_DEPTH - 1u, canbus->rx_queue_drop_count} :
            (page == (uint8_t)CAN_SEND_LOG) ? (rtos_queue_t){canbus->tx_aux_most,
                                                             AMS_CAN_TX_AUX_DEPTH - 1u, canbus->tx_aux_full_count} :
            (page == (uint8_t)CLI_LINES) ? (rtos_queue_t){cli->rx_most, CLI_RX_QUEUE_DEPTH, cli->rx_queue_overflow} :
                                           (rtos_queue_t){cli->tx_high_water, CLI_TX_QUEUE_BYTES, cli->tx_dropped};
        rtos_page_encode(RTOS_QUEUE, page, q.most, q.size, q.lost, payload);
        return true;
    }
    if(AMS_BENCH_INTERRUPTS_OFF)
    {
        uint32_t where;
        const uint32_t longest = interrupts_off_longest(&where);
        rtos_page_encode(RTOS_INTERRUPTS_OFF, 0u, longest / (SystemCoreClock / 1000000u),
                         where >> 16u, where & 0xFFFFu, payload);
        return true;
    }
    else
    {
        return false;
    }
}

/* 0x6CA, same rules: late cycles, interrupts, mutexes and queues. */
void canbus_send_rtos(canbus_device_t *canbus, const app_data_t *data, uint32_t now)
{
    static uint32_t sent_ms;
    static uint8_t page, payload[8];
    static bool waits;          /* made, but the queue was full */
    if(((uint32_t)(now - sent_ms) < AMS_RTOS_PAGE_PERIOD_MS) || !shared_free(now)) return;
    for(uint8_t i = 0u; !waits && (i < RTOS_PAGES); i++)
    {
        waits = rtos_page(canbus, data, page, now, payload);
        page = (uint8_t)((page + 1u) % RTOS_PAGES);
    }
    if(waits && canbus_tx_aux(canbus, AMS_RTOS_CAN_ID, payload))
    {
        waits = false;
        sent_ms = shared_ms = now;
    }
}

#if AMS_CURRENT_STREAM
/* 0x6C7, same rules: the four parts of every new spectrum, one per call. */
void canbus_send_spectrum(canbus_device_t *canbus, const app_data_t *data)
{
    static noise_spectrum_t s;
    static uint32_t runs;
    static uint8_t part = NOISE_FRAMES;
    uint8_t payload[8];
    if(part >= NOISE_FRAMES)
    {
        taskENTER_CRITICAL();
        const bool is_new = data->spectrum_runs != runs;
        if(is_new) s = data->spectrum;
        runs = data->spectrum_runs;
        taskEXIT_CRITICAL();
        if(!is_new) return;
        part = 0u;
    }
    const uint32_t starts = data->board.current_sensor.stream_starts;
    noise_spectrum_encode(&s, part, (uint8_t)runs, (uint8_t)((starts > 255u) ? 255u : starts), payload);
    if(canbus_tx_aux(canbus, AMS_SPECTRUM_CAN_ID, payload)) part++;
}
#endif

/* 0x6C4, same rules. Each frame covers the time since the last one sent. */
void canbus_send_noise(canbus_device_t *canbus, const app_data_t *data)
{
    static ams_noise_count_t last;
    static uint8_t sequence;
    ams_noise_count_t count = {0};
    uint8_t payload[8];

    taskENTER_CRITICAL();
    for(uint8_t ic = 0u; (ic < NSMBS) && (ic < AMS_NOISE_CHIPS); ic++)
    {
        count.bad_reply[ic] = data->acc.smb.health.pec_fail_count[ic];
    }
    count.spi_error = data->acc.smb.health.spi_error_count;
    count.rejected_current = data->board.current_sensor.rejected_sample_count;
    count.bus_off = data->can_busoff_count;
    count.reg_changed = data->reg_changed;
    count.brownout_code = data->brownout_code;
    taskEXIT_CRITICAL();

    ams_noise_encode(&count, &last, sequence, payload);
    if(canbus_tx_aux(canbus, AMS_NOISE_CAN_ID, payload))
    {
        sequence++;
        last = count;
    }
}

/* 0x6C5: the last crash, one frame per call and three times after every start.
 * now counts from the start of the CAN task. */
void canbus_send_crash(canbus_device_t *canbus, uint32_t now, uint32_t tick)
{
    static uint8_t copy;
    static uint8_t part;
    const crash_record_t *const crash = ams_safety_last_crash();
    uint8_t payload[8];
    if((crash == NULL) || (copy >= AMS_CRASH_COPIES) ||
       (now < (((copy + 1u) * AMS_CRASH_COPY_PERIOD_MS) + (part * AMS_CRASH_FRAME_PERIOD_MS))))
    {
        return;
    }
    /* The calls first: the record completes the message. */
    const crash_calls_t *const calls = ams_safety_last_calls();
    const uint8_t before = (calls != NULL) ? CRASH_CALLS_PARTS : 0u;
    if(part < before) crash_calls_encode(calls, part, copy, payload);
    else crash_frame_encode(crash, (uint8_t)(part - before), copy, payload);
    if(!canbus_tx_aux(canbus, AMS_CRASH_CAN_ID, payload)) return;
    shared_ms = tick;
    if(++part >= (before + CRASH_FRAME_PARTS))
    {
        part = 0u;
        copy++;
    }
}
#endif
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
