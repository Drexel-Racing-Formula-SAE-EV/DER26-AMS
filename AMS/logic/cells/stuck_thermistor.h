/*
 * stuck_thermistor.h
 * Author: Mahad Faisal* (2026)
 *
 * Warning for a stuck thermistor selector. Each segment board reads 24
 * thermistors through three ADG728 8-way selectors: sensors 0-7, 8-15, 16-23.
 * A selector can acknowledge its channel write and still stay on one input.
 * All its sensors then read that one thermistor and a hot cell stays hidden.
 *
 * Warning only: it never changes a temperature, its validity, a limit, a
 * fault or BMS_OK.
 */

#ifndef LOGIC_CELLS_STUCK_THERMISTOR_H_
#define LOGIC_CELLS_STUCK_THERMISTOR_H_

#include <stdbool.h>
#include <stdint.h>

#include "logic/cells/accumulator.h"

#define AMS_STUCK_THERM_GROUPS          ADBMS6830_MUX_COUNT
#define AMS_STUCK_THERM_GROUP_SENSORS   (NTEMPS / AMS_STUCK_THERM_GROUPS)
#define AMS_STUCK_THERM_SWEEPS          10u
/* "Identical" is 12 ADC codes (1.8 mV, about 0.03 C). Exact equality would miss
 * a real stuck selector: the ADC alone has 50 uV rms of noise on a 150 uV code.
 * Healthy sensors stay apart because each has its own NTC and 5 % resistor, and
 * a 1 % difference between two of them is already about 80 codes. */
#define AMS_STUCK_THERM_SAME_CODES      12
/* 6 of 8 sensors must be readable (15 identical pairs). Fewer can match by
 * chance, and the missing ones already have their own fault. */
#define AMS_STUCK_THERM_MIN_SENSORS     6u

typedef struct
{
    uint32_t visit_generation;                      /* last mux visit used */
    uint32_t visited_mask;                          /* sensors visited this sweep */
    uint32_t good_mask[NSMBS];                      /* valid readings this sweep */
    uint8_t same_sweeps[NSMBS][AMS_STUCK_THERM_GROUPS];
    uint8_t stuck_groups[NSMBS];                    /* bit 0 = sensors 0-7 */
    bool warning;
} ams_stuck_thermistor_t;

void ams_stuck_thermistor_init(ams_stuck_thermistor_t *state);

/* Call after every accumulator_update_temp_stats_at(). A group is judged once
 * per full sweep of its eight channels, not once per scan. */
void ams_stuck_thermistor_step(ams_stuck_thermistor_t *state,
                               const accumulator_t *acc);

#endif /* LOGIC_CELLS_STUCK_THERMISTOR_H_ */
