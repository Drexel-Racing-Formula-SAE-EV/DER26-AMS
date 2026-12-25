/*
 * adbms_task.h
 *
 *  Created on: June 3, 2025
 *      Author: Mahad Faisal* (2026 changes)
 *      First version by: Cole Bardin
 */

#ifndef __ADBMS_TASK_H_
#define __ADBMS_TASK_H_

#include "app/app.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"

TaskHandle_t adbms_task_start(app_data_t *data);
bool adbms_record_balance_write_result(app_data_t *data, int result);

#endif /* __ADBMS_TASK_H_ */
