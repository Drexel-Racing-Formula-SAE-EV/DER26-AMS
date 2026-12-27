/* Shared by the adbms_*.c files of this folder only. Author: Mahad Faisal* (2026) */
#ifndef ADBMS_TASK_INTERNAL_H_
#define ADBMS_TASK_INTERNAL_H_

#include "app/tasks/adbms_task.h"

/* adbms_task.c */
bool adbms_task_uv_load_present(const app_data_t *data);
bool adbms_tick_due(uint32_t now, uint32_t due);
uint16_t adbms_task_expected_ic_mask(const adbms6830_driver_t *smb);
void adbms_task_publish_voltage_state(app_data_t *data,
                                      const voltage_fault_state_t *fault,
                                      const accumulator_t *acc);

/* adbms_diagnostics.c */
uint32_t adbms_task_device_reset_total(const adbms6830_driver_t *smb,
                                       uint16_t *mask_out);
bool adbms_task_diag_fault_from_components(const app_data_t *data);
void adbms_task_run_periodic_diagnostics(app_data_t *data, bool after_acquisition);

/* adbms_faults.c */
uint16_t adbms_task_diag_reason_bits(const app_data_t *data);
void adbms_task_update_fault_classification(app_data_t *data);

/* adbms_recovery.c */
void adbms_task_check_chip_reset(app_data_t *data);
bool adbms_task_chip_recovery_step(app_data_t *data);
bool adbms_task_chip_recovery_pending(app_data_t *data);
void adbms_task_chain_restarted(app_data_t *data);

#endif
