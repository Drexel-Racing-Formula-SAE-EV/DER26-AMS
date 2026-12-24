/**
 * @file can_frames_common.c
 * @author Mahad Faisal* (current implementation, 2026)
 * @note First version by Cole Bardin (cab572@drexel.edu)
 * @brief helpers that two or more of the CAN frame files use
 * @version 0.1
 * @date 2024-03-25
 *
 * @copyright Copyright (c) 2023
 *
 */

#include "app/can/can_frames_internal.h"

#include <math.h>

bool can_temperature_fresh(const app_data_t *data)
{
    taskENTER_CRITICAL();
    bool fresh = ams_temperature_authority_fresh(data, osKernelGetTickCount());
    taskEXIT_CRITICAL();
    return fresh;
}

HAL_StatusTypeDef canbus_send(canbus_device_t *canbus,
                              uint32_t ide,
                              uint32_t id,
                              const uint8_t payload[8])
{
    if((canbus == NULL) || (payload == NULL))
    {
        return HAL_ERROR;
    }
    /* DER26-CAN-V4: encoding is task-side only. Physical bxCAN serialization
     * is owned by the asynchronous TX pump and mailbox-complete callbacks. */
#if AMS_HOST_TEST
    /* Legacy host tests exercise individual static packet encoders without a
     * scheduler build context. Keep that test-only escape hatch out of target
     * firmware so production code can never bypass the asynchronous service. */
    if(!canbus->tx_builder.active)
    {
        if(HAL_CAN_GetTxMailboxesFreeLevel(canbus->hcan) == 0u)
        {
            return HAL_TIMEOUT;
        }
        CAN_TxHeaderTypeDef header = {0};
        uint32_t mailbox = 0u;
        header.IDE = ide;
        header.RTR = CAN_RTR_DATA;
        header.DLC = DATALEN;
        header.TransmitGlobalTime = DISABLE;
        if(ide == CAN_ID_EXT) header.ExtId = id; else header.StdId = id;
        return HAL_CAN_AddTxMessage(canbus->hcan, &header, (uint8_t *)payload,
                                    &mailbox);
    }
#endif
    return canbus_tx_build_append(canbus, ide, id, payload);
}

void canbus_saturating_increment(uint32_t *value)
{
    if((value != NULL) && (*value != UINT32_MAX))
    {
        (*value)++;
    }
}

uint16_t sat_u16_scaled(float x, float scale)
{
    if(!isfinite(x) || x <= 0.0f)
    {
        return 0u;
    }

    x *= scale;
    if(x >= 65535.0f)
    {
        return 65535u;
    }

    return (uint16_t)(x + 0.5f);
}

int16_t sat_i16_scaled(float x, float scale)
{
    if(!isfinite(x))
    {
        return 0;
    }

    x *= scale;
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

uint8_t sat_u8_u32(uint32_t x)
{
    return (x > 255u) ? 255u : (uint8_t)x;
}

void canbus_record_tx_class(uint32_t *attempt_count,
                            uint32_t *failure_count,
                            HAL_StatusTypeDef status)
{
    canbus_saturating_increment(attempt_count);
    if(status != HAL_OK)
    {
        canbus_saturating_increment(failure_count);
    }
}
