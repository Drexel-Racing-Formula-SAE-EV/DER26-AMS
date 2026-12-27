/* ams_cell_observation.h. Author: Mahad Faisal* (2026) */
#ifndef AMS_CELL_OBSERVATION_H
#define AMS_CELL_OBSERVATION_H
#include <stdint.h>
#include "config/ams_pack_config.h"
#define AMS_PHYSICAL_SERIES_CELLS AMS_PACK_SERIES_CELLS
#define AMS_MONITORED_SERIES_CELLS AMS_PACK_SERIES_CELLS
static inline uint16_t ams_observed_cell_mask(uint8_t seg)
{
    return seg < AMS_PACK_SEGMENTS ? AMS_PACK_REQUIRED_CELL_MASK : 0u;
}
static inline uint8_t ams_observed_segment_cell_count(uint8_t seg)
{
    return seg < AMS_PACK_SEGMENTS ? AMS_PACK_CELLS_PER_SEGMENT : 0u;
}
#endif
