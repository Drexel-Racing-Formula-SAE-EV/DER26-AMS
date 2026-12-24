/*
 * voltage_fault.h
 * Author: Mahad Faisal* (2026)
 *
 * DER26 AMS cell-voltage fault policy.
 *
 * Cell-level checks are the safety source of truth. Pack/segment totals are
 * telemetry only: a single overvoltage cell can be hidden by normal total pack
 * voltage, so do not use pack-total thresholds as backup OV/UV protection.
 */

#ifndef INC_EXT_DRIVERS_VOLTAGE_FAULT_H_
#define INC_EXT_DRIVERS_VOLTAGE_FAULT_H_

#include <stdbool.h>
#include <stdint.h>
#include "logic/cells/accumulator.h"

/* This count describes readings, not physical series positions. */
#define AMS_EXPECTED_CELL_COUNT (NSMBS * NCELLS)
#define AMS_SERIES_CELLS                 AMS_PHYSICAL_SERIES_CELLS
#define AMS_SEGMENT_SERIES_CELLS         15u

#define CELL_OV_WARN_MV                  4150u
#define CELL_CHARGE_STOP_MV              4180u
#define CELL_OV_HARD_MV                  4200u
#define CELL_OV_SEVERE_MV                4250u

#define CELL_UV_WARN_MV                  3000u
#define CELL_UV_SOFT_MV                  2800u
#define CELL_UV_HARD_MV                  2500u
#define CELL_UV_SEVERE_MV                2300u

#define PACK_FULL_TARGET_MV              (CELL_OV_HARD_MV * AMS_SERIES_CELLS)
#define SEGMENT_FULL_TARGET_MV           (CELL_OV_HARD_MV * AMS_SEGMENT_SERIES_CELLS)

/* ADBMS UV at 3.0 V is intentionally treated as early warning/telemetry. */
#define ADBMS_UV_WARN_MV                 CELL_UV_WARN_MV
#define FW_UV_HARD_MV                    CELL_UV_HARD_MV
/* Status-D and the software C image are not captured atomically.  Around the
 * programmed comparator threshold, a legitimate crossing between those two
 * reads can otherwise look like a hardware/software disagreement.  Compare
 * only when the fresh C value is this far outside the threshold boundary. */
#define ADBMS_OVUV_COMPARE_MARGIN_MV      20u

/* Availability policy for transport/read faults only. A fresh electrical
 * SEVERE/HARD OV/UV follows its own confirmation below. After at least one clean scan, up to
 * three failed full scans revoke measurement/torque authority but keep BMS_OK
 * eligible; the fourth in a row, 0.4 s after the last good scan, confirms a
 * shutdown fault. Inspection expects 0.5 s, so do not raise this further. */
#define VOLTAGE_READ_FAULT_CONFIRM_SCANS   4u

/* Under-voltage trip policy (voltage_fault_update_at; the legacy
 * voltage_fault_update() keeps the old immediate single-scan latch for the
 * existing unit tests). The SoP already holds the predicted minimum cell at
 * cell_uv_operating_v (2.80 V), so the HARD trip is a backstop for model
 * error, not the operating limit:
 * - SEVERE (2.30 V): latch after CELL_UV_CONFIRM_SCANS consecutive complete
 *   scans (one-sample rejection only).
 * - HARD (2.50 V, data-sheet minimum) under discharge load (discharge
 *   current above CELL_UV_LOAD_CURRENT_A): IR-drop sag is ridden through; latch once the
 *   minimum cell has been at/below HARD for CELL_UV_HARD_PERSIST_MS.
 * - HARD with no load (terminal ~= OCV), charging/regen, or unknown current:
 *   latch after CELL_UV_CONFIRM_SCANS consecutive scans.
 * A bad scan resets the consecutive-scan counts.
 * The persistence timer keeps running through read-fault scans and resets
 * only after a scan with the minimum cell at/above CELL_UV_RECOVER_MV, so a
 * cell bouncing around 2.50 V under pulsed load still accumulates time.
 * Worst-case response ~= persist + one scan + one supervisor period. */
#define CELL_UV_HARD_PERSIST_MS          500u
#define CELL_UV_RECOVER_MV              2550u
#define CELL_UV_CONFIRM_SCANS              2u
/* Over-voltage: two scans in a row (0.1 s), so one bad contact on a sense wire
 * cannot latch the AMS. The limits are unchanged. */
#define CELL_OV_CONFIRM_SCANS              2u
#define CELL_UV_LOAD_CURRENT_A           5.0f
/* AMS_TEST_RELAXED while driving: over-voltage trips only above this current into
 * the pack. */
#define CELL_OV_CHARGE_CURRENT_A         5.0f

typedef enum
{
    VOLTAGE_FAULT_REASON_NONE = 0,
    VOLTAGE_FAULT_REASON_NOT_READY,
    VOLTAGE_FAULT_REASON_PARTIAL_SCAN,
    VOLTAGE_FAULT_REASON_STALE_SCAN,
    VOLTAGE_FAULT_REASON_PEC_FAILURE,
    VOLTAGE_FAULT_REASON_OPEN_WIRE_RESERVED,
    VOLTAGE_FAULT_REASON_IMPLAUSIBLE_CELL,

    VOLTAGE_FAULT_REASON_OV_WARNING,
    VOLTAGE_FAULT_REASON_CHARGE_STOP,
    VOLTAGE_FAULT_REASON_OV_HARD,
    VOLTAGE_FAULT_REASON_OV_SEVERE,

    VOLTAGE_FAULT_REASON_UV_WARNING,
    VOLTAGE_FAULT_REASON_UV_SOFT,
    VOLTAGE_FAULT_REASON_UV_HARD,
    VOLTAGE_FAULT_REASON_UV_SEVERE,
    VOLTAGE_FAULT_REASON_HW_STATUS_DISAGREEMENT,
    VOLTAGE_FAULT_REASON_HW_STATUS_WARNING,
    /* Appended: numeric reason values are published on CAN and in logs. */
    VOLTAGE_FAULT_REASON_UV_HARD_PENDING
} voltage_fault_reason_t;

/* AMS_TEST_RELAXED: a trip needs the same cell past its limit in consecutive
 * readings of it. */
typedef struct
{
    uint32_t uv_since_ms;
    uint8_t ov_streak;
    uint8_t uv_rest_streak;
    uint8_t uv_severe_streak;
    bool uv_timing;
} voltage_cell_track_t;

typedef struct
{
#if AMS_TEST_RELAXED
    voltage_cell_track_t cell[NSMBS][NCELLS];
    bool ov_log_only;           /* input: driving, no current into the pack */
    bool ov_logged;             /* it would have tripped */
    uint8_t ov_trip_scans;      /* in a row without ov_log_only */
#endif
    bool voltage_valid;
    bool read_fault;
    bool read_fault_pending;
    uint8_t read_fault_streak;
    bool warning;
    bool charge_stop;
    bool overvoltage_fault;
    bool undervoltage_fault;
    bool confirmed;
    bool latched;

    voltage_fault_reason_t reason;
    voltage_fault_reason_t latched_reason;

    uint16_t usable_cell_count;
    uint16_t updated_cell_count;
    uint16_t stale_cell_count;
    uint16_t pec_fail_cell_count;

    /* Software threshold masks use fresh C values. Hardware masks are the
     * ADBMS6830 Status-D OV/UV comparator result with unused channels masked.
     * A disagreement is diagnostic evidence; software C values remain the
     * safety source of truth. */
    uint16_t software_ov_mask[NSMBS];
    uint16_t software_uv_mask[NSMBS];
    uint16_t hardware_ov_mask[NSMBS];
    uint16_t hardware_uv_mask[NSMBS];
    uint16_t hardware_disagreement_mask[NSMBS];
    uint16_t hardware_status_valid_ic_mask;
    bool hardware_warning;
    bool hardware_disagreement;

    uint16_t max_cell_mv;
    uint16_t min_cell_mv;
    uint8_t max_cell_segment;
    uint8_t max_cell_index;
    uint8_t min_cell_segment;
    uint8_t min_cell_index;

    /* Under-voltage persistence (voltage_fault_update_at). Not cleared per
     * scan; reset by init, reset_latch, or recovery above CELL_UV_RECOVER_MV. */
    bool uv_hard_timing;
    uint8_t uv_hard_rest_streak;
    uint8_t uv_severe_streak;
    uint8_t ov_streak;
    uint32_t uv_hard_since_ms;
    uint32_t uv_hard_pending_ms;
} voltage_fault_state_t;

void voltage_fault_init(voltage_fault_state_t *state);
void voltage_fault_reset_latch(voltage_fault_state_t *state);
void voltage_fault_update(voltage_fault_state_t *state, const accumulator_t *acc);
/* Production entry: now_ms is the scan completion tick, load_present is true
 * while a valid, fresh discharge current exceeds CELL_UV_LOAD_CURRENT_A. */
void voltage_fault_update_at(voltage_fault_state_t *state,
                             const accumulator_t *acc,
                             uint32_t now_ms,
                             bool load_present);
const char *voltage_fault_reason_str(voltage_fault_reason_t reason);

#endif /* INC_EXT_DRIVERS_VOLTAGE_FAULT_H_ */
