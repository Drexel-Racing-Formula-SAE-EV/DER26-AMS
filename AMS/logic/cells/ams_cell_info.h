/*
 * ams_cell_info.h
 * Author: Mahad Faisal* (2026)
 *
 * Weakest-cell charge and the 0x6C1 information frame. Display and logging
 * only: nothing on either board acts on these values.
 */
#ifndef INC_CELLS_AMS_CELL_INFO_H_
#define INC_CELLS_AMS_CELL_INFO_H_

#include <stdbool.h>
#include <stdint.h>

#include "logic/cells/ams_measurement.h"
#include "logic/estimator/ams_soc_ekf.h"

#ifdef __cplusplus
extern "C" {
#endif

#define AMS_CELL_INFO_CAN_ID     0x6C1u
#define AMS_CELL_INFO_PERIOD_MS  1000u

/* Byte 0 */
#define AMS_CELL_INFO_RESETS_VALID    (1u << 0u)
#define AMS_CELL_INFO_PARALLEL_VALID  (1u << 1u)
#define AMS_CELL_INFO_PARALLEL_WARN   (1u << 2u)
#define AMS_CELL_INFO_WEAKEST_VALID   (1u << 3u)
#define AMS_CELL_INFO_WEAKEST_HELD    (1u << 4u)

/* Near rest. At these limits and 25 C, a cell with 20% more resistance reads
 * about 1% low in charge. */
#define AMS_WEAK_CELL_REST_CURRENT_A       5.0f
#define AMS_WEAK_CELL_REST_POLARIZATION_V  0.020f
#define AMS_WEAK_CELL_MAX_AGE_MS           1000u

typedef struct
{
    /* Charge of the lowest cell minus its segment's, from the last rest. */
    float offset_soc[NSMBS];
    uint8_t lowest_cell[NSMBS];
    bool offsets_known;

    float soc;                  /* 0..1 */
    uint32_t tick;
    uint8_t segment;
    uint8_t cell;
    bool valid;
    bool held;                  /* Offset is from an earlier rest. */
} ams_weak_cell_t;

typedef struct
{
    /* The driver only recognises a chip reset when the next reply still shows
     * command counter 0. A missed one shows as a chain restart. */
    uint32_t reset_count;
    uint32_t chain_restart_count;
    ams_weak_cell_t weakest;
    uint16_t parallel_suspect_mask[NSMBS];
    bool reset_count_valid;
    bool parallel_valid;
    bool parallel_warning;
} ams_cell_info_t;

/* Call after each estimator step. Reads the estimator, never changes it. */
void ams_weak_cell_update(ams_weak_cell_t *weak,
                          const ams_measurement_snapshot_t *measurement,
                          const ams_estimator_t *estimator);

void ams_cell_info_encode(const ams_cell_info_t *info,
                          uint8_t sequence,
                          uint32_t now_ms,
                          uint8_t payload[8]);

#ifdef __cplusplus
}
#endif

#endif /* INC_CELLS_AMS_CELL_INFO_H_ */
