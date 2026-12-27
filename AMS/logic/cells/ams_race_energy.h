/*
 * ams_race_energy.h
 * Author: Mahad Faisal* (2026)
 *
 * Counts the energy and charge that left and entered the pack since the AMS
 * started, for pacing in the endurance race. Log and display only: nothing on
 * either board acts on it. The budget, the distance and the start of the race
 * are in Tools/race_budget. docs/ams/RACE_ENERGY.md explains both.
 */
#ifndef INC_CELLS_AMS_RACE_ENERGY_H_
#define INC_CELLS_AMS_RACE_ENERGY_H_

#include <stdbool.h>
#include <stdint.h>

#include "logic/cells/ams_measurement.h"

#define AMS_RACE_ENERGY_FRAME_MS     250u   /* 0x6CC and 0x6CD in turn, so both twice a second */
#define AMS_RACE_ENERGY_STALE_MS     1000u
#define AMS_RACE_ENERGY_MAX_STEP_MS  1000u  /* longer without all 60 cells counts as estimated */
/* Time with a missing reading is counted too high on purpose: at least
 * CURRENT_DISCHARGE_TRIP_A and a full pack. So short gaps from noise cost a little of the
 * budget and not the count. Only one gap as long as this breaks it. */
#define AMS_RACE_ENERGY_MAX_GAP_MS   10000u
#define AMS_RACE_ENERGY_FULL_CELL_V       4.2

typedef enum
{
    AMS_RACE_ENERGY_WAITING = 0,    /* no complete reading yet */
    AMS_RACE_ENERGY_COUNTING = 1,
    AMS_RACE_ENERGY_STALE = 2,      /* only on CAN: no new reading, can come back */
    AMS_RACE_ENERGY_BROKEN = 3      /* until the next start of the AMS */
} ams_race_energy_state_t;

typedef enum
{
    AMS_RACE_ENERGY_OK = 0,
    AMS_RACE_ENERGY_LATE_START = 1,     /* BMS_OK was high before the first complete reading */
    AMS_RACE_ENERGY_LONG_GAP = 2,
    AMS_RACE_ENERGY_CALIBRATION_CHANGED = 3,
    AMS_RACE_ENERGY_BAD_COUNT = 4       /* a total or a time stamp went backwards */
} ams_race_energy_reason_t;

typedef struct
{
    double discharged_Wh;
    double returned_Wh;
    double discharged_Ah;
    double returned_Ah;
    double last_pack_V;
    double last_charge_As;
    double last_absolute_As;
    uint32_t last_invalid_samples;
    uint32_t last_sequence;
    uint32_t last_tick;
    uint32_t start_tick;
    uint32_t estimated_ms;  /* in total */
    uint32_t gap_ms;        /* without a good reading in between */
    uint32_t calibration_id;
    ams_race_energy_state_t state;
    ams_race_energy_reason_t reason;
} ams_race_energy_t;

/* For each measurement. A repeated one changes nothing. bms_ok: BMS_OK is high,
 * so the relays may be closed. */
void ams_race_energy_update(ams_race_energy_t *race,
                            const ams_measurement_snapshot_t *m,
                            bool bms_ok);
/* 0x6CC with charge = false, 0x6CD with charge = true. */
void ams_race_energy_encode(const ams_race_energy_t *race, bool charge,
                            uint8_t sequence, uint32_t now, uint8_t payload[8]);

#endif /* INC_CELLS_AMS_RACE_ENERGY_H_ */
