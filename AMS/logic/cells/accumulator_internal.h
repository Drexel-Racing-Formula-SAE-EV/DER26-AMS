/* Shared by accumulator.c and accumulator_stats.c only. Author: Mahad Faisal* (2026) */
#ifndef ACCUMULATOR_INTERNAL_H_
#define ACCUMULATOR_INTERNAL_H_

#include "logic/cells/accumulator.h"

/* accumulator_stats.c */
void accumulator_invalidate_cell_voltage_authority(accumulator_t *dev);

#endif
