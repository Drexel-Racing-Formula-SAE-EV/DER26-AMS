/**
 * @file can_charger.c
 * @author Mahad Faisal* (current implementation, 2026)
 * @note First version by Cole Bardin (cab572@drexel.edu)
 * @brief charger command and the reasons to disable the charger
 * @version 0.1
 * @date 2024-03-25
 *
 * @copyright Copyright (c) 2023
 *
 */

#include "app/can/can_frames_internal.h"

static uint16_t charger_disable_reasons(const app_data_t *data, bool charger_hw_fault)
{
    if(data == NULL)
    {
        return CHARGER_DISABLE_REASON_HARD_FAULT;
    }

    uint16_t reasons = CHARGER_DISABLE_REASON_NONE;
    if(AMS_VEHICLE_ONLY_BUILD) reasons |= CHARGER_DISABLE_REASON_STATE_EXIT;

    if(!charger_rx_fresh(&data->board.charger, osKernelGetTickCount()))
        reasons |= CHARGER_DISABLE_REASON_HW_FAULT;
    if(AMS_BUILD_PROFILE == AMS_PROFILE_CHARGE_REVIEW)
    {
        if(!data->charger_output_enabled)
            reasons |= CHARGER_DISABLE_REASON_OPERATOR;
        if(!AMS_CHARGE_OWC_OK(data))
            reasons |= CHARGER_DISABLE_REASON_VOLTAGE_INVALID;
    }
    if(data->voltage_usable_cell_count != AMS_PACK_SERIES_CELLS)
        reasons |= CHARGER_DISABLE_REASON_VOLTAGE_INVALID;
    if(charger_hw_fault)          reasons |= CHARGER_DISABLE_REASON_HW_FAULT;
    if(data->hard_fault)          reasons |= CHARGER_DISABLE_REASON_HARD_FAULT;
    if(data->voltage_fault)       reasons |= CHARGER_DISABLE_REASON_VOLTAGE_FAULT;
    if(data->charge_voltage_stop) reasons |= CHARGER_DISABLE_REASON_VOLTAGE_CHARGE_STOP;
    if(!data->voltage_valid)      reasons |= CHARGER_DISABLE_REASON_VOLTAGE_INVALID;
    if(data->temp_charge_stop)    reasons |= CHARGER_DISABLE_REASON_TEMP_CHARGE_STOP;
    if(data->temp_fault)          reasons |= CHARGER_DISABLE_REASON_TEMP_FAULT;
    taskENTER_CRITICAL();
    uint32_t now = osKernelGetTickCount();
    bool temperature_fresh = ams_temperature_authority_fresh(data, now);
    if(AMS_BUILD_PROFILE == AMS_PROFILE_CHARGE_REVIEW)
    {
        if(!ams_charge_voltage_fresh(data, now))
            reasons |= CHARGER_DISABLE_REASON_VOLTAGE_INVALID;
        if(!ams_charge_current_fresh(data, now))
            reasons |= CHARGER_DISABLE_REASON_CURRENT_INVALID;
    }
    taskEXIT_CRITICAL();
    if(!temperature_fresh)        reasons |= CHARGER_DISABLE_REASON_TEMP_FAULT;
    if(data->current_fault)       reasons |= CHARGER_DISABLE_REASON_CURRENT_FAULT;
    if(!data->current_valid)      reasons |= CHARGER_DISABLE_REASON_CURRENT_INVALID;
    if(!data->bms_state)          reasons |= CHARGER_DISABLE_REASON_BMS_NOT_OK;
    if(data->board.charger.shutdown_pending)
                                  reasons |= CHARGER_DISABLE_REASON_STATE_EXIT;

    return reasons;
}

bool logger_disable_charge(const app_data_t *data, bool charger_hw_fault)
{
    return charger_disable_reasons(data, charger_hw_fault) != CHARGER_DISABLE_REASON_NONE;
}

static bool charger_disable_reasons_force_bms_low(uint16_t reasons)
{
    const uint16_t safety_mask = CHARGER_DISABLE_REASON_HW_FAULT |
                                 CHARGER_DISABLE_REASON_HARD_FAULT |
                                 CHARGER_DISABLE_REASON_VOLTAGE_FAULT |
                                 CHARGER_DISABLE_REASON_VOLTAGE_INVALID |
                                 CHARGER_DISABLE_REASON_TEMP_CHARGE_STOP |
                                 CHARGER_DISABLE_REASON_TEMP_FAULT |
                                 CHARGER_DISABLE_REASON_CURRENT_FAULT |
                                 CHARGER_DISABLE_REASON_CURRENT_INVALID |
                                 CHARGER_DISABLE_REASON_TX_FAIL |
                                 CHARGER_DISABLE_REASON_STATE_EXIT;

    return (reasons & safety_mask) != 0u;
}

static HAL_StatusTypeDef canbus_send_charger_command(canbus_device_t *canbus,
                                                     uint16_t voltage_deci_v,
                                                     uint16_t current_deci_a,
                                                     uint8_t command)
{
    uint8_t can_data[8] = {0};

    if(canbus == NULL)
    {
        return HAL_ERROR;
    }

    if(command != CHARGER_CMD_ENABLE || voltage_deci_v > CHARGE_MAX_VOLTAGE_DECIV ||
       current_deci_a > CHARGE_MAX_CURRENT_DECIA)
    {
        voltage_deci_v = 0u;
        current_deci_a = 0u;
        command = CHARGER_CMD_DISABLE;
    }
    can_data[0] = TO_MSB16(voltage_deci_v);
    can_data[1] = TO_LSB16(voltage_deci_v);
    can_data[2] = TO_MSB16(current_deci_a);
    can_data[3] = TO_LSB16(current_deci_a);
    can_data[4] = command;

    return canbus_send(canbus, CAN_ID_EXT, CCS_CANBUS_ID, can_data);
}

HAL_StatusTypeDef canbus_publish_charger_command(
    canbus_device_t *canbus,
    uint32_t request_id,
    uint16_t source_tag,
    uint16_t voltage10x,
    uint16_t current10x,
    bool disable)
{
    if(canbus == NULL)
    {
        return HAL_ERROR;
    }

    HAL_StatusTypeDef status = canbus_tx_build_begin(
        canbus, CANBUS_TX_BUILD_CRITICAL, canbus_tx_next_generation(canbus),
        osKernelGetTickCount(), source_tag);
    if(status != HAL_OK)
    {
        return status;
    }

    canbus->tx_builder.request_id = request_id;
    status = canbus_send_charger_command(canbus, voltage10x, current10x,
                                         disable ? CHARGER_CMD_DISABLE :
                                                   CHARGER_CMD_ENABLE);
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

HAL_StatusTypeDef canbus_run_periodic_charger_command(
    app_data_t *data,
    canbus_device_t *canbus,
    charger_t *ccs,
    uint16_t *charger_div,
    bool charger_shutdown_attempted,
    uint16_t voltage10x,
    uint16_t current10x)
{
    if((data == NULL) || (canbus == NULL) || (ccs == NULL) ||
       (charger_div == NULL))
    {
        return HAL_ERROR;
    }

    if(charger_shutdown_attempted)
    {
        ccs->target_voltage = 0.0f;
        ccs->target_current = 0.0f;
        *charger_div = 0u;
        return HAL_OK;
    }

    ccs->target_voltage = CHARGE_MAX_VOLTAGE;
    ccs->target_current = CHARGE_MAX_CURRENT;
    (*charger_div)++;
    if(*charger_div < CAN_CHARGER_DIV)
    {
        return HAL_OK;
    }
    *charger_div = 0u;

    if(!charger_rx_fresh(ccs, osKernelGetTickCount()))
    {
        ccs->communication_fail = true;
    }

    bool charger_hw_fault = charger_status_inhibit(ccs);
    uint16_t disable_reasons = charger_disable_reasons(data, charger_hw_fault);
    bool disable_charge = (disable_reasons != CHARGER_DISABLE_REASON_NONE);
    ccs->disable_reason_mask = disable_reasons;
    uint16_t air_disable_reasons = disable_reasons;
    if(AMS_BUILD_PROFILE == AMS_PROFILE_CHARGE_REVIEW)
    {
        data->charger_fault = charger_charge_air_inhibit(ccs, osKernelGetTickCount());
        if(!data->charger_fault)
        {
            air_disable_reasons &= (uint16_t)~CHARGER_DISABLE_REASON_HW_FAULT;
        }
    }
    else
    {
        data->charger_fault = charger_hw_fault;
    }
    if(charger_disable_reasons_force_bms_low(air_disable_reasons))
    {
        const bool was_high = data->bms_state;
        set_bms(false);
        if(was_high)
            ams_fault_log_event(AMS_FAULT_LOG_BMS_CHARGER_POLICY_DROP, air_disable_reasons, 0u, 0u);
    }

    if(AMS_BUILD_PROFILE == AMS_PROFILE_CHARGE_REVIEW)
    {
        /* A charger that has not started may also be unable to acknowledge CAN.
         * Hold zero demand and wait for status before normal periodic traffic.
         * The separate STOP/exit disable path remains active. */
        if(ccs->last_rx_tick == 0u)
        {
            ccs->target_voltage = 0.0f;
            ccs->target_current = 0.0f;
            return HAL_OK;
        }
    }

    HAL_StatusTypeDef status = canbus_publish_charger_command(
        canbus, 0u,
        CANBUS_TX_TAG_CHARGER_NORMAL, voltage10x, current10x, disable_charge);
    canbus_record_tx_class(&data->can_tx_critical_attempt_count,
                           &data->can_tx_critical_fail_count, status);
    if(status != HAL_OK)
    {
        ccs->tx_fail = true;
        ccs->last_tx_status = status;
        ccs->disable_reason_mask |= CHARGER_DISABLE_REASON_TX_FAIL;
        canbus_saturating_increment(&ccs->tx_fail_count);
        data->charger_fault = true;
        const bool was_high = data->bms_state;
        set_bms(false);
        if(was_high)
            ams_fault_log_event(AMS_FAULT_LOG_BMS_CHARGER_TX_DROP, (uint16_t)status,
                                ccs->disable_reason_mask, 0u);
    }
    /* Successful publication is not a wire ACK/completion. The mailbox
     * completion callback owns tx_count and clears tx_fail on actual success. */
    return status;
}
