/*
 * cell_config.h
 * Author: Mahad Faisal* (2026)
 *
 * The settings that the cell monitor library gets at start. It has no build switches.
 */
#ifndef CELL_CONFIG_H
#define CELL_CONFIG_H

#include <stdbool.h>
#include <stdint.h>
#include "drivers/cell_monitor/adbms_shared.h"

/* From the data sheets, the same for every board. ADBMS6822 Rev B table 7 and ADBMS6830B Rev 0
 * tables 7/9: tREADY <=10 us; tWAKE <=500 us; tIDLE >=4300 us; tSLEEP >=1.8 s. */
#define CELL_LINK_GUARD_US 3000u         /* idle for longer: wake the link again (it sleeps at 4300) */
#define CELL_WARM_WAKE_EDGE_US 50u       /* covers both controller and chain propagation */
#define CELL_WAKE_EDGE_MAX_US 3000u
#define CELL_WARM_WAKE_MAX_AGE_MS 1000u  /* so long after a good reply the short wake is enough */
#define CELL_LONG_WAIT_MIN_US 1000u      /* a wait from here on gives the CPU away */

_Static_assert(CELL_LINK_GUARD_US < 4300u, "the link must be woken before it can fall asleep");

typedef struct {
    uint8_t chips;                /* chips of this library in the chain */
    uint8_t chain_length;         /* all chips in the chain, also other types behind them */
    uint8_t cells_per_chip;
    adbms_string end;             /* the end of the chain that writes go in at */
    uint8_t filter;               /* corner of the built-in filter, 0 to 7: 3 is 21 Hz, 0 is off */

    bool read_average;            /* also read the average of 8 conversions */
    bool read_filtered;           /* and the filtered value */
    uint8_t averages_every;       /* both only in every so many readings; 0 and 1: always */

    uint8_t mux_tries;            /* how often a mux is set and a thermistor read */
    uint8_t read_tries;           /* how often a register is read until every chip answered well */
    bool use_part_of_chain;       /* still an error, but the chips that did answer can be used */

    bool compare_converters;      /* the second converter judges the first one (S against C) */
    bool measure_all_the_time;    /* leave the first converter running, test on the second one */
    bool poll_aux;                /* ask if the AUX conversion is ready in place of a fixed wait */
    bool allow_discharge_timer;   /* off: a write that would start it is refused */
    bool check_mux_write;         /* read the mux command back before it is sent on */

    /* Which self-tests run. A test that is off returns CELL_OK and sends nothing. */
    bool power_on_test;
    bool aux_test;
    bool thermistor_wire_test;
    uint16_t aux_max_difference_mv;
    uint16_t thermistor_wire_min_mv;       /* a good sensor moves at least this much */
    uint16_t thermistor_wire_return_mv;    /* and comes back to within this */
} cell_config_t;

#endif
