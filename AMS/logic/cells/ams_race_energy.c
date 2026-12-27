/*
 * ams_race_energy.c - see ams_race_energy.h
 * Author: Mahad Faisal* (2026)
 */
#include "logic/cells/ams_race_energy.h"

#include <math.h>
#include <string.h>

#include "config/ams_settings.h"

/* Every cell read in this scan, and balancing did not disturb it. */
static bool pack_voltage(const ams_measurement_snapshot_t *m, double *pack_V)
{
    const uint32_t scan_ms = m->voltage_complete_tick - m->acquisition_start_tick;
    uint32_t sum_mv = 0u;
    if(((m->validity_flags & AMS_MEAS_BALANCE_RECOVERED) == 0u) ||
       ((m->validity_flags & AMS_MEAS_BALANCE_WAS_ACTIVE) != 0u))
    {
        return false;
    }
    for(uint32_t seg = 0u; seg < NSMBS; seg++)
    {
        for(uint32_t cell = 0u; cell < NCELLS; cell++)
        {
            const uint16_t mv = m->cell_mv[seg][cell];
            if(((m->cell_usable_mask[seg] & (1u << cell)) == 0u) ||
               (m->cell_age_ms[seg][cell] > scan_ms) || (mv < 500u) || (mv > 5000u))
            {
                return false;
            }
            sum_mv += mv;
        }
    }
    *pack_V = (double)sum_mv / 1000.0;
    return true;
}

static bool current_calibrated(const ams_current_window_t *w)
{
    return w->valid && w->calibration_record_confident && (w->calibration_id != 0u);
}

static void break_count(ams_race_energy_t *race, ams_race_energy_reason_t reason)
{
    race->state = AMS_RACE_ENERGY_BROKEN;
    race->reason = reason;
}

static void remember(ams_race_energy_t *race, const ams_measurement_snapshot_t *m, double pack_V)
{
    race->last_pack_V = pack_V;
    race->last_charge_As = m->current.total_charge_As;
    race->last_absolute_As = m->current.total_absolute_charge_As;
    race->last_invalid_samples = m->current.total_invalid_sample_count;
    race->last_tick = m->voltage_complete_tick;
}

void ams_race_energy_update(ams_race_energy_t *race,
                            const ams_measurement_snapshot_t *m,
                            bool bms_ok)
{
    if((race == NULL) || (m == NULL) || (race->state == AMS_RACE_ENERGY_BROKEN) ||
       (m->sequence == race->last_sequence))
    {
        return;
    }
    race->last_sequence = m->sequence;

    const ams_current_window_t *const w = &m->current;
    const bool calibrated = current_calibrated(w);
    double pack_V = 0.0;
    const bool complete = pack_voltage(m, &pack_V);

    if(race->state == AMS_RACE_ENERGY_WAITING)
    {
        if(bms_ok)
        {
            break_count(race, AMS_RACE_ENERGY_LATE_START);
        }
        else if(complete && calibrated)
        {
            remember(race, m, pack_V);
            race->start_tick = m->voltage_complete_tick;
            race->calibration_id = w->calibration_id;
            race->state = AMS_RACE_ENERGY_COUNTING;
        }
        return;
    }

    if(w->calibration_record_confident && (w->calibration_id != race->calibration_id))
    {
        break_count(race, AMS_RACE_ENERGY_CALIBRATION_CHANGED);
        return;
    }
    const uint32_t step_ms = m->voltage_complete_tick - race->last_tick;
    if(!complete && (step_ms <= AMS_RACE_ENERGY_MAX_GAP_MS))
    {
        /* The current keeps counting: the next complete scan covers this one too. A bad
         * calibration flag is only in this window, so hand it on as a bad sample. */
        if(!calibrated)
        {
            race->last_invalid_samples = w->total_invalid_sample_count - 1u;
        }
        return;
    }

    const double charge = w->total_charge_As - race->last_charge_As;
    const double absolute = w->total_absolute_charge_As - race->last_absolute_As;
    if((step_ms == 0u) || (step_ms > (uint32_t)INT32_MAX) || !isfinite(charge) || !isfinite(absolute) ||
       (absolute < (fabs(charge) - 1.0e-3)))
    {
        break_count(race, AMS_RACE_ENERGY_BAD_COUNT);
        return;
    }

    double discharged_As = 0.5 * (absolute + charge);
    double returned_As = 0.5 * (absolute - charge);
    if(discharged_As < 0.0) discharged_As = 0.0;
    if(returned_As < 0.0) returned_As = 0.0;
    double volts = 0.5 * (race->last_pack_V + pack_V);
    const bool lost_current = !calibrated || (w->total_invalid_sample_count != race->last_invalid_samples);
    if(lost_current)
    {
        const double most_As = (double)CURRENT_DISCHARGE_TRIP_A * (double)step_ms / 1000.0;
        if(discharged_As < most_As) discharged_As = most_As;
    }
    if(lost_current || (step_ms > AMS_RACE_ENERGY_MAX_STEP_MS))
    {
        volts = AMS_RACE_ENERGY_FULL_CELL_V * (double)(NSMBS * NCELLS);
        race->estimated_ms += step_ms;
        race->gap_ms += step_ms;
    }
    else
    {
        race->gap_ms = 0u;
    }
    race->discharged_Ah += discharged_As / 3600.0;
    race->returned_Ah += returned_As / 3600.0;
    race->discharged_Wh += discharged_As * volts / 3600.0;
    race->returned_Wh += returned_As * 0.5 * (race->last_pack_V + pack_V) / 3600.0;
    remember(race, m, pack_V);
    if(race->gap_ms > AMS_RACE_ENERGY_MAX_GAP_MS)
    {
        break_count(race, AMS_RACE_ENERGY_LONG_GAP);
    }
}

static uint32_t scaled(double value, double scale, uint32_t most)
{
    const double raw = value * scale;
    return !(raw > 0.0) ? 0u : (raw >= (double)most) ? most : (uint32_t)raw;
}

void ams_race_energy_encode(const ams_race_energy_t *race, bool charge,
                            uint8_t sequence, uint32_t now, uint8_t payload[8])
{
    memset(payload, 0, 8u);
    ams_race_energy_state_t state = race->state;
    if((state == AMS_RACE_ENERGY_COUNTING) &&
       ((uint32_t)(now - race->last_tick) > AMS_RACE_ENERGY_STALE_MS))
    {
        state = AMS_RACE_ENERGY_STALE;
    }
    uint32_t out;
    uint32_t in;
    if(charge)
    {
        payload[0] = (uint8_t)(race->reason | (sequence << 4u));
        payload[1] = (uint8_t)scaled((double)race->estimated_ms + 999.0, 0.001, 255u);
        payload[2] = (uint8_t)race->calibration_id;
        out = scaled(race->discharged_Ah, 10000.0, 0xFFFFFFu);
        in = scaled(race->returned_Ah, 1000.0, 0xFFFFu);
    }
    else
    {
        const uint32_t seconds = (state == AMS_RACE_ENERGY_WAITING) ? 0u :
                                 (uint32_t)(now - race->start_tick) / 1000u;
        const uint32_t shown = (seconds > 0xFFFFu) ? 0xFFFFu : seconds;
        payload[0] = (uint8_t)(state | (sequence << 4u));
        payload[1] = (uint8_t)(shown >> 8u);
        payload[2] = (uint8_t)shown;
        out = scaled(race->discharged_Wh, 100.0, 0xFFFFFFu);
        in = scaled(race->returned_Wh, 10.0, 0xFFFFu);
    }
    payload[3] = (uint8_t)(out >> 16u);
    payload[4] = (uint8_t)(out >> 8u);
    payload[5] = (uint8_t)out;
    payload[6] = (uint8_t)(in >> 8u);
    payload[7] = (uint8_t)in;
}
