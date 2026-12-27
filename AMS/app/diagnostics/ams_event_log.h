/*
 * ams_event_log.h - start and end of everything that keeps BMS_OK low or changes the current
 * limit, for a laptop that asks (`der events`, app/values_table.c).
 * Author: Mahad Faisal* (2026)
 *
 * Information only: the ERROR task looks at the flags after it has decided, and nothing reads the
 * log but the laptop. The rows are in RAM and gone after a reset. DER26-ECU has the same for the
 * ECU, app/logging/ecu_event_log.h, and writes the AMS's blockers to its SD card.
 */
#ifndef AMS_EVENT_LOG_H
#define AMS_EVENT_LOG_H
#include "app/app.h"
#include "logic/faults/ams_fault_table.h"
#include "shared/values/values.h"

/* The first ones are the reasons for BMS_OK low, in the order of their bits. */
#define AMS_EVENT_BLOCK(name, text, test) AMS_EVENT_##name,
enum
{
    AMS_BMS_BLOCK_TABLE(AMS_EVENT_BLOCK)
    AMS_EVENT_BMS_OK,           /* BMS_OK is high */
    AMS_EVENT_LIMIT_HELD,       /* the current limit is one from an earlier scan */
    AMS_EVENT_LIMIT_BACKUP,
    AMS_EVENT_CHIP_RESET,       /* value: how many since the start */
    AMS_EVENT_CAN_BUS_OFF,      /* the same */
    AMS_EVENT_COUNT
};
#define AMS_EVENT_ROWS 64u      /* power of two */

/* ERROR task, after BMS_OK is decided. */
void ams_event_log_sample(const app_data_t *data, uint32_t now_ms);
/* Any task. The numbers of the rows that are there, and one of them. */
void ams_event_log_range(uint32_t *first, uint32_t *next);
bool ams_event_log_read(uint32_t number, der_event_t *out);
const char *ams_event_name(uint32_t id);
#endif
