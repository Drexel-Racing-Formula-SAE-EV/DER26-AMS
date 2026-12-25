/*
 * adbms_sim.h
 * Author: Mahad Faisal* (2026)
 *
 * Battery simulator (AMS_HIL_REPLACE_ADBMS): cells and temperatures come over CAN
 * instead of from the cell chips. In no build of ci/stm32/. The car code asks
 * if(AMS_HIL_REPLACE_ADBMS) and has nothing of this in the image.
 */
#ifndef ADBMS_SIM_H_
#define ADBMS_SIM_H_

#include "app/app.h"

void adbms_sim_read_cells(app_data_t *data);
void adbms_sim_read_temps(app_data_t *data);
void adbms_sim_diagnostics(app_data_t *data);
uint16_t adbms_sim_authority_mask(const app_data_t *data, uint16_t expected_cell_count);
uint16_t adbms_sim_fault_mask(const app_data_t *data);

#endif
