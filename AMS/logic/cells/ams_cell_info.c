/*
 * ams_cell_info.c
 * Author: Mahad Faisal* (2026)
 */

#include "logic/cells/ams_cell_info.h"

#include "logic/estimator/ams_estimator_lut.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

/* Charge at which the cell table gives this voltage. */
static float soc_from_ocv(float ocv_v, float temp_c)
{
    float low = 0.0f;
    float high = 1.0f;
    for(uint8_t i = 0u; i < 14u; i++)
    {
        const float middle = 0.5f * (low + high);
        if(ams_p42a_ocv_v(middle, temp_c) < ocv_v)
        {
            low = middle;
        }
        else
        {
            high = middle;
        }
    }
    return 0.5f * (low + high);
}

static bool segments_usable(const ams_estimator_t *estimator)
{
    if(estimator->instance_count != NSMBS)
    {
        return false;
    }
    for(uint8_t seg = 0u; seg < NSMBS; seg++)
    {
        const ams_ekf_instance_t *inst = &estimator->inst[seg];
        /* Before acquisition completes the charge is only a starting guess. */
        if((inst->cfg.first_series_group != (uint16_t)(seg * NCELLS)) ||
           (inst->cfg.series_group_count != NCELLS) ||
           (inst->valid == 0u) || !ams_ekf_acquisition_complete(inst) ||
           !isfinite(inst->soc))
        {
            return false;
        }
    }
    return true;
}

static bool near_rest(const ams_measurement_snapshot_t *measurement,
                      const ams_estimator_t *estimator)
{
    const ams_current_window_t *current = &measurement->current;
    if(!current->valid ||
       !(fabsf(current->latest_A) <= AMS_WEAK_CELL_REST_CURRENT_A) ||
       !(current->rms_A <= AMS_WEAK_CELL_REST_CURRENT_A))
    {
        return false;
    }
    for(uint8_t seg = 0u; seg < NSMBS; seg++)
    {
        const ams_ekf_instance_t *inst = &estimator->inst[seg];
        if(!(fabsf(inst->vp1_V + inst->vp2_V) <=
             AMS_WEAK_CELL_REST_POLARIZATION_V))
        {
            return false;
        }
    }
    return true;
}

/* All cells of a segment carry the same current, so near rest the lowest cell
 * differs from the segment average only by its open-circuit voltage. */
static void capture_offsets(ams_weak_cell_t *weak,
                            const ams_measurement_snapshot_t *measurement,
                            const ams_estimator_t *estimator)
{
    for(uint8_t seg = 0u; seg < NSMBS; seg++)
    {
        const ams_ekf_instance_t *inst = &estimator->inst[seg];
        uint32_t sum_mv = 0u;
        uint8_t lowest = 0u;
        for(uint8_t cell = 0u; cell < NCELLS; cell++)
        {
            const uint16_t mv = measurement->cell_mv[seg][cell];
            sum_mv += mv;
            if(mv < measurement->cell_mv[seg][lowest])
            {
                lowest = cell;
            }
        }
        const float below_average_v =
            ((float)sum_mv / (float)NCELLS -
             (float)measurement->cell_mv[seg][lowest]) * 0.001f;
        const float ocv_v = ams_p42a_ocv_v(inst->soc, inst->t_core_C);
        weak->offset_soc[seg] =
            soc_from_ocv(ocv_v - below_average_v, inst->t_core_C) - inst->soc;
        weak->lowest_cell[seg] = lowest;
    }
    weak->offsets_known = true;
}

void ams_weak_cell_update(ams_weak_cell_t *weak,
                          const ams_measurement_snapshot_t *measurement,
                          const ams_estimator_t *estimator)
{
    /* After an unusable step the last result stays until it is too old. */
    if((weak == NULL) || (measurement == NULL) || (estimator == NULL) ||
       !segments_usable(estimator))
    {
        return;
    }

    weak->held = !near_rest(measurement, estimator);
    if(!weak->held)
    {
        capture_offsets(weak, measurement, estimator);
    }
    if(!weak->offsets_known)
    {
        return;
    }

    weak->soc = 2.0f;
    for(uint8_t seg = 0u; seg < NSMBS; seg++)
    {
        const float soc = estimator->inst[seg].soc + weak->offset_soc[seg];
        if(soc < weak->soc)
        {
            weak->soc = soc;
            weak->segment = seg;
            weak->cell = weak->lowest_cell[seg];
        }
    }
    if(weak->soc < 0.0f)
    {
        weak->soc = 0.0f;
    }
    if(weak->soc > 1.0f)
    {
        weak->soc = 1.0f;
    }
    weak->tick = measurement->voltage_complete_tick;
    weak->valid = true;
}

/* 0xFF means not known, so a count stops at 0xFE. */
static uint8_t count_u8(uint32_t count)
{
    return (count > 0xFEu) ? 0xFEu : (uint8_t)count;
}

static uint8_t cell_location(uint8_t segment, uint8_t cell)
{
    return (uint8_t)((segment << 4u) | (cell & 0x0Fu));
}

void ams_cell_info_encode(const ams_cell_info_t *info,
                          uint8_t sequence,
                          uint32_t now_ms,
                          uint8_t payload[8])
{
    if((info == NULL) || (payload == NULL))
    {
        return;
    }

    /* A value that is not valid is sent as all ones, never as zero. */
    memset(payload, 0xFF, 8u);
    payload[0] = 0u;
    payload[1] = sequence;

    if(info->reset_count_valid)
    {
        payload[0] |= AMS_CELL_INFO_RESETS_VALID;
        payload[2] = count_u8(info->reset_count);
        payload[3] = count_u8(info->chain_restart_count);
    }

    const ams_weak_cell_t *weak = &info->weakest;
    if(weak->valid &&
       ((uint32_t)(now_ms - weak->tick) <= AMS_WEAK_CELL_MAX_AGE_MS))
    {
        const uint16_t charge = (uint16_t)(weak->soc * 1000.0f + 0.5f);
        payload[0] |= AMS_CELL_INFO_WEAKEST_VALID;
        if(weak->held)
        {
            payload[0] |= AMS_CELL_INFO_WEAKEST_HELD;
        }
        payload[4] = (uint8_t)(charge >> 8u);
        payload[5] = (uint8_t)charge;
        payload[6] = cell_location(weak->segment, weak->cell);
    }

    if(info->parallel_valid)
    {
        payload[0] |= AMS_CELL_INFO_PARALLEL_VALID;
        if(info->parallel_warning)
        {
            payload[0] |= AMS_CELL_INFO_PARALLEL_WARN;
            for(uint8_t seg = 0u; (seg < NSMBS) && (payload[7] == 0xFFu); seg++)
            {
                for(uint8_t cell = 0u; cell < NCELLS; cell++)
                {
                    if((info->parallel_suspect_mask[seg] & (1u << cell)) != 0u)
                    {
                        payload[7] = cell_location(seg, cell);
                        break;
                    }
                }
            }
        }
    }
}

void ams_chip_reset_encode(const ams_chip_reset_event_t *event, uint8_t payload[8])
{
    if((event == NULL) || (payload == NULL))
    {
        return;
    }

    payload[0] = event->sequence;
    payload[1] = event->chip_mask;
    payload[2] = (uint8_t)((event->full ? AMS_CHIP_RESET_FULL : 0u) |
                           (event->bms_dropped ? AMS_CHIP_RESET_BMS_DROPPED : 0u) |
                           (((event->chip_mask != 0u) && (event->duration_ms != 0xFFFFu)) ?
                            AMS_CHIP_RESET_FINISHED : 0u));
    payload[3] = (uint8_t)(event->duration_ms >> 8u);
    payload[4] = (uint8_t)event->duration_ms;
    payload[5] = count_u8(event->quiet_count);
    payload[6] = count_u8(event->full_count);
    payload[7] = 0u;
}
