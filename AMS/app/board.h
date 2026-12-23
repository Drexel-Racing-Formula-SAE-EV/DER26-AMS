/*
 * board.h
 *
 *  Created on: Jan 29, 2024
 *      Author: Mahad Faisal* (2026 changes)
 *      First version by: Cole Bardin
 */

#ifndef INC_BOARD_H_
#define INC_BOARD_H_

#include "drivers/fans.h"
#include "board/stm32f767z.h"
#include "drivers/imd.h"
#include "app/cli.h"
#include "drivers/can/canbus.h"
#include "drivers/current_sensor.h"
#include "logic/cells/accumulator.h"
#include "drivers/charger.h"

#define NFANS 6

typedef struct
{
	stm32f767z_t stm32f767z;
	// todo: change actual fan struct org. this is a demo
	fan_t fans[NFANS];
	imd_t imd;
	cli_device_t cli;
	canbus_device_t canbus;
	current_sensor_t current_sensor;
	charger_t charger;
} board_t;

void board_init(board_t *board);

#endif /* INC_BOARD_H_ */
