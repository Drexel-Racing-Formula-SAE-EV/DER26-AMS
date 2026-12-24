/*
 * ams_problem_log.h
 * Author: Mahad Faisal* (2026)
 *
 * Two log-only CAN frames: what blocks BMS_OK and why the current limit is low
 * (0x6C3), and how noisy the readings are (0x6C4). Nothing acts on them. docs/AMS_ECU_CAN_CONTRACT.md has the bytes.
 * 0x6C5 is the last crash, logic/faults/crash_log.h.
 */
#ifndef INC_AMS_PROBLEM_LOG_H_
#define INC_AMS_PROBLEM_LOG_H_

#include <stdbool.h>
#include <stdint.h>

#define AMS_STATUS_REASON_CAN_ID     0x6C3u
#define AMS_STATUS_REASON_PERIOD_MS  1000u  /* and at once on a change, at most 10 Hz */
#define AMS_NOISE_CAN_ID             0x6C4u
#define AMS_NOISE_PERIOD_MS          1000u
#define AMS_CRASH_CAN_ID             0x6C5u
#define AMS_CRASH_COPIES             3u     /* after every start, so the ECU logs it */
#define AMS_CRASH_COPY_PERIOD_MS     3000u
#define AMS_CRASH_FRAME_PERIOD_MS    50u
#define AMS_NOISE_CHIPS              4u

#define AMS_STATUS_REASON_BMS_OK        (1u << 0u)
#define AMS_STATUS_REASON_LIMIT_HELD    (1u << 1u)
#define AMS_STATUS_REASON_LIMIT_BACKUP  (1u << 2u)
#define AMS_STATUS_REASON_RELAXED       (1u << 3u)  /* AMS_TEST_RELAXED build */

/* Limit reason. 0: nothing lowers it. */
#define AMS_LIMIT_REASON_BMS_OFF        1u
#define AMS_LIMIT_REASON_BINDING        0x40u  /* + ams_sop_binding_t */
#define AMS_LIMIT_REASON_FATAL_BIT      0x80u  /* + bit number of AMS_SOP_REASON_* */

typedef enum
{
    AMS_REASON_PLACE_NONE = 0,
    AMS_REASON_PLACE_CELL,
    AMS_REASON_PLACE_SENSOR,
    AMS_REASON_PLACE_CHIP
} ams_reason_place_t;

typedef struct
{
    uint32_t blockers;          /* AMS_BMS_BLOCK_* since the last frame */
    uint8_t flags;
    uint8_t limit_reason;
    uint8_t place;              /* ams_reason_place_t */
    uint8_t segment;            /* 0.. */
    uint8_t index;              /* cell or sensor, 0.. */
    uint8_t detail;             /* voltage, temperature or current fault reason */
} ams_status_reason_t;

/* Counters that only grow; the frame has the difference over its second. */
typedef struct
{
    uint32_t bad_reply[AMS_NOISE_CHIPS];
    uint32_t spi_error;
    uint32_t rejected_current;
    uint32_t bus_off;
    uint8_t reg_changed;        /* not counters: sent as they are */
    uint8_t brownout_code;
} ams_noise_count_t;

void ams_status_reason_encode(const ams_status_reason_t *r, uint8_t sequence, uint8_t payload[8]);
void ams_noise_encode(const ams_noise_count_t *now, const ams_noise_count_t *last,
                      uint8_t sequence, uint8_t payload[8]);

#endif /* INC_AMS_PROBLEM_LOG_H_ */
