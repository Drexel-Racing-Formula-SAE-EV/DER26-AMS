/*
 * adbms6830_functions.h
 *
 *  Created on: May 13, 2025
 *      Author: Mahad Faisal* (current implementation, 2026)
 *      First version by: Brendan Hoag
 */

#ifndef INC_EXT_DRIVERS_ADBMS6830_FUNCTIONS_H_
#define INC_EXT_DRIVERS_ADBMS6830_FUNCTIONS_H_

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>
#include "drivers/cell_monitor/adbms6830_data.h"
#include "drivers/cell_monitor/cell_debug.h"


/* Resets the chips, reads their identity and writes the settings. ics has room for ics_capacity chips. */
cell_result_t adBms6830_init(adbms6830_driver_t* dev,
                    const cell_config_t *config,
                    adbms6830_asic* ics,
                    uint8_t ics_capacity,
                    const cell_port_t *port,
                    void *board);

void adbms6830_reset_cfg(adbms6830_driver_t *dev);
void adbms6830_srst(adbms6830_driver_t *dev);
void adbms6830_wrcfga(adbms6830_driver_t *dev);
cell_result_t adbms6830_wrcfga_checked(adbms6830_driver_t *dev);
void adbms6830_wrcfgb(adbms6830_driver_t *dev);
cell_result_t adbms6830_wrcfgb_checked(adbms6830_driver_t *dev);
cell_result_t adbms6830_wrcfgb_checked_reason(
    adbms6830_driver_t *dev,
    adbms6830_cfgb_write_reason_t reason);
void adbms6830_disable_discharge_timer_shadow(adbms6830_driver_t *dev);
cell_result_t adbms6830_wrpwma_checked(adbms6830_driver_t *dev);
cell_result_t adbms6830_wrpwmb_checked(adbms6830_driver_t *dev);
cell_result_t adbms6830_write_pwm_checked(adbms6830_driver_t *dev);
void adbms6830_rdcfga(adbms6830_driver_t *dev);
void adbms6830_rdcfgb(adbms6830_driver_t *dev);
void adbms6830_adcv(adbms6830_driver_t *dev, RD rd, CONT cont, DCP dcp, RSTF rstf, OW_C_S owcs);

cell_result_t adbms6830_wakeup_checked(adbms6830_driver_t* dev);
cell_result_t adbms6830_prepare_reference(adbms6830_driver_t *dev);

cell_result_t adbms6830_wait_cooperative(adbms6830_driver_t *dev, uint32_t microseconds);
void adbms6830_bind_runtime_hooks(adbms6830_driver_t *dev,
                                  adbms6830_cooperative_wait_fn_t wait_fn,
                                  adbms6830_time_us_fn_t time_fn,
                                  void *ctx);
void adbms6830_session_begin_scan(adbms6830_driver_t *dev);
void adbms6830_session_end_scan(adbms6830_driver_t *dev);

cell_result_t adbms6830_start_adc_cell_voltage_measurement(adbms6830_driver_t *dev);
bool adbms6830_set_monitored_cell_count(adbms6830_driver_t *dev, uint8_t cell_count);
void adbms6830_parse_cell(adbms6830_driver_t *dev, uint8_t *data, GRP grp);
cell_result_t adbms6830_read_cell_voltages(adbms6830_driver_t *dev);
cell_result_t adbms6830_read_cell_voltage_products(adbms6830_driver_t *dev,
                                                       bool read_avg8,
                                                       bool read_filtered);
cell_result_t adbms6830_mute_checked(adbms6830_driver_t *dev);
/* Caller owns SPI for the complete session. Guarded activity reuse and verified warm wakes are transport-only. */
cell_result_t adbms6830_transaction_session_begin(adbms6830_driver_t *dev,
                                                     bool *owned);
void adbms6830_transaction_session_end(adbms6830_driver_t *dev, bool owned);
cell_result_t adbms6830_unmute_checked(adbms6830_driver_t *dev);
cell_result_t adbms6830_run_startup_post(adbms6830_driver_t *dev);
cell_result_t adbms6830_run_aux2_redundancy(adbms6830_driver_t *dev, uint8_t sensor_num);
cell_result_t adbms6830_thermistor_open_wire_step(adbms6830_driver_t *dev, uint8_t sensor, bool *complete);
cell_result_t adbms6830_run_thermistor_open_wire(adbms6830_driver_t *dev, uint8_t sensor_num);
cell_result_t adbms6830_run_s_periodic_diagnostic(adbms6830_driver_t *dev);


/* Owner must complete before another AUX conversion overwrites the result. */
cell_result_t adbms6830_start_status_conversion(adbms6830_driver_t *dev);
cell_result_t adbms6830_complete_status_conversion(adbms6830_driver_t *dev);
cell_result_t adbms6830_establish_diagnostic_baseline(adbms6830_driver_t *dev);
bool adbms6830_safety_diagnostics_ok(const adbms6830_driver_t *dev);
/* Status, OV and UV flags of one chip. The other chips keep theirs. */
cell_result_t adbms6830_clear_chip_flags(adbms6830_driver_t *dev, uint8_t ic);
/* Chips of suspect_reset_mask that are back at their power-up settings. Counts
 * them. A suspect that did not answer stays a suspect. */
uint16_t adbms6830_confirm_resets(adbms6830_driver_t *dev);
void adbms6830_link_forget(adbms6830_driver_t *dev);
cell_result_t adbms6830_verify_balance_readback(adbms6830_driver_t *dev);
/* Deterministic FNV-1a fingerprints over the per-IC CFGA/CFGB desired image
 * and the most recent readback image.  These are diagnostics, not cryptographic
 * integrity checks; byte-by-byte comparison remains the safety decision. */
uint32_t adbms6830_config_expected_fingerprint(const adbms6830_driver_t *dev);
uint32_t adbms6830_config_readback_fingerprint(const adbms6830_driver_t *dev);
/* Explicit open-wire path selection. The C path is used while the known SMB
 * S2N-S15N routing defect is under repair; callers must restore a normal C
 * conversion before publishing voltage authority. Legacy APIs remain S-path
 * wrappers for compatibility. */
cell_result_t adbms6830_run_open_wire_check_path(
    adbms6830_driver_t *dev,
    adbms6830_open_wire_path_t path,
    bool odd_channels);
cell_result_t adbms6830_run_open_wire_diagnostic_path(
    adbms6830_driver_t *dev,
    adbms6830_open_wire_path_t path);
cell_result_t adbms6830_run_open_wire_check(adbms6830_driver_t *dev, bool odd_channels);
cell_result_t adbms6830_run_open_wire_diagnostic(adbms6830_driver_t *dev);
/* Commands sent from the other end of a reversible mixed chain still advance
 * every compatible device's command counter. Record a known count, or discard
 * the prediction after an ambiguous transport failure. */
void adbms6830_note_external_counter_increments(adbms6830_driver_t *dev,
                                                 uint8_t increment_count);

int mux_read_gpio_voltage(adbms6830_driver_t *dev, uint8_t sensor_num);
int adbms6830_read_temp_raw(adbms6830_driver_t *dev,
                            uint8_t ic_idx,
                            uint8_t sensor_num,
                            int16_t *out_raw);
int mux_set_channel(adbms6830_driver_t *dev, uint8_t sensor_num);

#endif /* INC_EXT_DRIVERS_ADBMS6830_FUNCTIONS_H_ */
