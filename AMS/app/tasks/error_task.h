/**
 * @file error_task.h
 * @author Mahad Faisal* (current implementation, 2026)
 * @note First version by Ian Kennedy (ibk24@drexel.edu)
 * @brief
 * @version 0.1
 * @date 2026-06-08
 *
 * @copyright Copyright (c) 2026
 *
 */

#ifndef __ERROR_TASK_H_
#define __ERROR_TASK_H_

#include "app/app.h"

#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"

/* Stable bit assignments for bmsok why and the retained supervisor event. */
enum
{
    AMS_BMS_BLOCK_MODE           = 1u << 0,
    AMS_BMS_BLOCK_TRANSITION     = 1u << 1,
    AMS_BMS_BLOCK_CAN_RECOVERY   = 1u << 2,
    AMS_BMS_BLOCK_CURRENT_POLICY = 1u << 3,
    AMS_BMS_BLOCK_VOLTAGE        = 1u << 4,
    AMS_BMS_BLOCK_VOLTAGE_FRESH  = 1u << 5,
    AMS_BMS_BLOCK_CURRENT        = 1u << 6,
    AMS_BMS_BLOCK_CURRENT_FRESH  = 1u << 7,
    AMS_BMS_BLOCK_TEMP           = 1u << 8,
    AMS_BMS_BLOCK_ADBMS          = 1u << 9,
    AMS_BMS_BLOCK_BALANCE        = 1u << 10,
    AMS_BMS_BLOCK_HEARTBEAT      = 1u << 11,
    AMS_BMS_BLOCK_FUSE           = 1u << 12,
    AMS_BMS_BLOCK_CHARGER        = 1u << 13,
    AMS_BMS_BLOCK_AIR_FEEDBACK   = 1u << 14,
    AMS_BMS_BLOCK_IMD            = 1u << 15,
    AMS_BMS_BLOCK_HARD_FAULT     = 1u << 16,
    AMS_BMS_BLOCK_WATCHDOG       = 1u << 17,
    AMS_BMS_BLOCK_TEMP_STOP      = 1u << 18,
    AMS_BMS_BLOCK_VOLTAGE_STOP   = 1u << 19,
    AMS_BMS_BLOCK_CHARGE_DIAG    = 1u << 20,
};

/**
 * @brief Starts the ERROR task
 *
 * @param data App data structure pointer
 * @return TaskHandle_t Handle used for task
 */
TaskHandle_t error_task_start(app_data_t *data);

/* Executes one safety-supervisor evaluation without delaying.  The task loop
 * calls this every ERR_FREQ period; host/SIL tests use the same function so
 * BMS_OK ownership is tested without duplicating the decision logic. */
void error_task_update(app_data_t *data, uint32_t now);

#endif
