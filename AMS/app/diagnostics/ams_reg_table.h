/*
 * ams_reg_table.h - the AMS's setup registers for logic/faults/reg_check.h.
 * Author: Mahad Faisal* (2026)
 */
#ifndef AMS_REG_TABLE_H
#define AMS_REG_TABLE_H
#include "app/app.h"

/* From the cell chip task once per scan, while it owns SPI6: the bus is idle then. */
void ams_reg_check_poll(app_data_t *data, uint32_t now_ms);
#endif
