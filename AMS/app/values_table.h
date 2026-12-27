/*
 * values_table.h - the AMS values that a laptop can read over CAN: shared/values/values.h, `der list`.
 * Author: Mahad Faisal* (2026)
 *
 * Also the lists of events and the last crash. Read only, and the AMS sends nothing unless a laptop asks. Requests wait in the second receive
 * buffer of the chip (FIFO1, three messages), without an interrupt: when it is full, more are lost
 * and nothing else is. Replies go into the queue behind all other traffic, and only while it is
 * less than half full.
 */
#ifndef VALUES_TABLE_H
#define VALUES_TABLE_H
#include <stdint.h>

#include "app/app.h"
#include "shared/values/values.h"

/* What a bench build can hold at a value, der_held(). */
enum { AMS_HOLD_FAN, AMS_HOLDS };

extern der_values_t ams_values;

/* CAN task, last in its cycle: up to three replies every 100 ms. */
void ams_values_answer(canbus_device_t *canbus, uint32_t now_ms);
#endif
