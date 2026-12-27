/* ams_pack_config.h. Author: Mahad Faisal* (2026) */
#ifndef AMS_PACK_CONFIG_H
#define AMS_PACK_CONFIG_H
#define AMS_PACK_SEGMENTS 4
#define AMS_PACK_CELLS_PER_SEGMENT 15
#define AMS_PACK_TEMPS_PER_SEGMENT 24
#define AMS_PACK_SERIES_CELLS (AMS_PACK_SEGMENTS * AMS_PACK_CELLS_PER_SEGMENT)
#define AMS_PACK_REQUIRED_CELL_MASK 0x7FFFu
/* Molicel P42A, 6 in parallel. The capacity is a double on purpose: in float
 * arithmetic 4.2f * 6 is one bit below 25.2f, so round only the product. */
#define AMS_PACK_PARALLEL_CELLS 6
#define AMS_PACK_CELL_CAPACITY_AH 4.2
#define AMS_PACK_CAPACITY_AH ((float)(AMS_PACK_CELL_CAPACITY_AH * AMS_PACK_PARALLEL_CELLS))
#endif
