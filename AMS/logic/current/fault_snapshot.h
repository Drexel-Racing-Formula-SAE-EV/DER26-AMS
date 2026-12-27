/*
 * fault_snapshot.h - the pack current around a fault, for the log only.
 * Author: Mahad Faisal* (2026)
 *
 * Needs the sample stream (drivers/current_stream.h). When BMS_OK drops, the current
 * limit is lost or an overcurrent warning starts, it keeps
 *   - the last 20 ms: every reading of both channels, 100,000 pairs a second,
 *   - the last second: 2,000 pairs a second, filtered, in 1/16 count.
 * Both go out as 0x6CB at 50 frames a second, about 40 s. Until then a new event is only
 * counted. docs/AMS_ECU_CAN_CONTRACT.md has the bytes, Tools/logs/fault_snapshot.py of
 * the ECU writes the CSV files.
 *
 * The filter has 400 steps: half of a 800 Hz ripple comes through, less than 0.3 % of
 * one above 1.3 kHz.
 */
#ifndef FAULT_SNAPSHOT_H
#define FAULT_SNAPSHOT_H
#include <stdbool.h>
#include <stdint.h>

#define FAULT_SNAPSHOT_CAN_ID       0x6CBu
#define FAULT_SNAPSHOT_FRAME_MS     20u
#define FAULT_SNAPSHOT_CATCH_UP     5u      /* frames in one cycle of the CAN task */

#define FAULT_SNAPSHOT_RAW          2000u   /* pairs, 20 ms */
#define FAULT_SNAPSHOT_WAVE         2000u   /* pairs, 1 s */
#define FAULT_SNAPSHOT_THIN         50u     /* 100 kHz -> 2 kHz */
#define FAULT_SNAPSHOT_TAPS         400u

/* Why, more than one is possible. */
#define FAULT_SNAPSHOT_BMS_OK       (1u << 0u)
#define FAULT_SNAPSHOT_LIMIT        (1u << 1u)
#define FAULT_SNAPSHOT_OVERCURRENT  (1u << 2u)

/* What turns readings into A: (zero - reading) x a_per_count, discharge is positive.
 * 0: the channel in the low half of a pair (800 A), 1: in the high half (50 A). */
typedef struct
{
    float zero[2];              /* counts */
    float a_per_count_50a;      /* the 800 A channel has 16 times as much */
} fault_snapshot_scale_t;

/* Current task, every 20 ms. `ring` has `size` pairs, a power of two, `end` is the place
 * after the newest; NULL: the stream does not run. `why` is 0 without a new event. */
void fault_snapshot_run(const volatile uint32_t *ring, uint32_t size, uint32_t end, uint32_t now_ms,
                        uint8_t why, const fault_snapshot_scale_t *scale);

/* CAN task. False: nothing to send. The same frame comes again until _sent(). */
bool fault_snapshot_frame(uint8_t payload[8]);
void fault_snapshot_sent(void);
#endif
