/*
 * cell_monitor.h
 * Author: Mahad Faisal* (2026)
 *
 * The cell monitor library: a chain of ADBMS6830 chips, each with up to 16 cells and three
 * muxes with 8 thermistors. These are all the calls that the AMS uses. What only the
 * command line needs is in cell_debug.h.
 *
 * Every call returns a cell_result_t, and only CELL_OK is zero. A read that fails is a
 * failure: a cell counts as read only if its bit in last_cell_updated_mask[chip] is set, a
 * thermistor only if its bit in last_temp_updated_mask[chip] is set, with the time in
 * temp_capture_tick_ms[chip][sensor]. The masks are cleared when a reading starts.
 *
 * The library takes the bus itself. A caller that needs several calls in one go can hold
 * it around them.
 */
#ifndef CELL_MONITOR_H
#define CELL_MONITOR_H

#include "drivers/cell_monitor/adbms6830_data.h"

/* ---- Start ---- */

/* Long waits that give the CPU away, and a clock in microseconds. All may be NULL: then the
 * library waits with the short wait of the port and counts in milliseconds. */
typedef struct {
    adbms6830_cooperative_wait_fn_t wait_us;
    adbms6830_time_us_fn_t now_us;
    void *context;
} cell_waits_t;

/* Resets the chips, reads their identity, writes the settings, reads them back, checks the
 * status and runs the power-on self-test if it is switched on. chips has room for `room` chips.
 * *usable: the chain works, also if only the comparison of the two converters is bad. */
cell_result_t cell_start(adbms6830_driver_t *dev, const cell_config_t *config,
                         adbms6830_asic *chips, uint8_t room,
                         const cell_port_t *port, void *board, const cell_waits_t *waits,
                         bool *usable);
void cell_set_waits(adbms6830_driver_t *dev, const cell_waits_t *waits);
/* The short wait of the port, also for the end of a long one. */
cell_result_t cell_wait_us(adbms6830_driver_t *dev, uint16_t us);

/* ---- Read ---- */

/* Wakes the chain, starts a conversion, waits for it and reads every cell.
 * *started (may be NULL): the start command went out, whatever came after. */
cell_result_t cell_read_cells(adbms6830_driver_t *dev, bool *started);

/* Sets the three muxes to one position, 0 to 7. That gives three thermistors per chip:
 * position, position + 8 and position + 16. They need 3 ms to settle: read the cells
 * meanwhile. temp_scheduled_mask stays 0 if the chain did not wake up. */
cell_result_t cell_select_thermistors(adbms6830_driver_t *dev, uint8_t position);
/* Reads the three that were selected, after what is left of the 3 ms. */
cell_result_t cell_read_thermistors(adbms6830_driver_t *dev);

/* ---- Balancing ---- */

typedef struct {
    bool muted;           /* the fast switch of the chips is off */
    bool off_checked;     /* every cell switch is off, read back from the chips */
    bool on;              /* the wanted cells were read back, then released */
} cell_balance_t;

/* Balance the cells in cells[chip], one bit each, with this duty (0 to 15). It counts as on
 * only after the chips gave the settings back. On any failure everything is switched off. */
cell_result_t cell_set_balancing(adbms6830_driver_t *dev, const uint16_t cells[], uint8_t duty,
                                 cell_balance_t *state);
/* The fast switch first, then every cell switch off and read back. */
cell_result_t cell_stop_balancing(adbms6830_driver_t *dev, cell_balance_t *state);
/* Release the fast switch again, if the chips still hold exactly the settings written last. */
cell_result_t cell_resume_balancing(adbms6830_driver_t *dev, cell_balance_t *state);

/* ---- Checks ---- */

typedef enum {
    CELL_TEST_CELL_WIRES,           /* result in health.open_wire_*; read the cells again after it */
    CELL_TEST_AUX,                  /* thermistor `sensor` on both AUX converters: aux2_health */
    CELL_TEST_THERMISTOR_WIRE,      /* thermistor `sensor`, all in one go: therm_ow_health */
    CELL_TEST_SECOND_CONVERTER      /* S against C, only with measure_all_the_time */
} cell_test_t;

cell_result_t cell_self_test(adbms6830_driver_t *dev, cell_test_t test, uint8_t sensor);
/* CELL_TEST_THERMISTOR_WIRE in two shorter halves. *complete: that was the second one. */
cell_result_t cell_self_test_step(adbms6830_driver_t *dev, uint8_t sensor, bool *complete);

/* Status of the chips: start it after a reading, finish it at least 20 ms later. */
cell_result_t cell_start_status(adbms6830_driver_t *dev);
cell_result_t cell_finish_status(adbms6830_driver_t *dev);
/* Reads both settings registers back. The chips that differ: health.config_mismatch_mask. */
cell_result_t cell_check_settings(adbms6830_driver_t *dev);
/* Writes the first settings register again. */
cell_result_t cell_write_settings(adbms6830_driver_t *dev);
/* Writes the switched-off cell switches again, checked before and after. */
cell_result_t cell_refresh_off(adbms6830_driver_t *dev);

/* ---- After a chip reset ---- */

/* Which chips of health.suspect_reset_mask really are back at their power-up settings. */
uint16_t cell_find_resets(adbms6830_driver_t *dev);
/* All settings again, every cell switch off, and the power-up flags of this chip cleared. */
/* *state changes only once the switches are written. */
cell_result_t cell_restore_chip(adbms6830_driver_t *dev, uint8_t chip, cell_balance_t *state);

/* ---- Health ---- */

const adbms6830_diag_health_t *cell_health(const adbms6830_driver_t *dev);
/* The last status came from every chip without an error. */
bool cell_status_complete(const adbms6830_driver_t *dev);
/* Nothing in it is a fault, apart from the comparison of the two converters. */
bool cell_status_good(const adbms6830_driver_t *dev);
/* Checksums of the settings that were written and that were read back. */
uint32_t cell_settings_wanted(const adbms6830_driver_t *dev);
uint32_t cell_settings_found(const adbms6830_driver_t *dev);
/* Around one scan: how often the chain had to be woken. */
void cell_scan_begin(adbms6830_driver_t *dev);
void cell_scan_end(adbms6830_driver_t *dev);

/* ---- Another chip type in the same chain ---- */

/* Its driver sent commands that these chips count too. */
void cell_note_commands(adbms6830_driver_t *dev, uint8_t count);
/* Nobody knows how many: take the next counter as it comes. */
void cell_forget_counters(adbms6830_driver_t *dev);

#endif
