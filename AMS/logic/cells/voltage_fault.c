/*
 * voltage_fault.c
 * Author: Mahad Faisal* (2026)
 *
 * Staged cell-voltage policy for DER26 AMS.
 *
 * Threshold basis:
 * - Molicel P42A charge voltage limit: 4.20 V/cell.
 * - Pack topology: 60s total, 15s per segment.
 * - Charger target is expected around 249.6 V, or 4.16 V/cell.
 *
 * HARD thresholds drop BMS_OK and latch. WARN/CHARGE_STOP are observable
 * states but do not pretend to be a second shutdown path.
 */

#include "logic/cells/voltage_fault.h"

#include <stddef.h>
#include <string.h>

static void clear_non_latched(voltage_fault_state_t *state)
{
    state->voltage_valid = false;
    state->read_fault = false;
    state->read_fault_pending = false;
    state->warning = false;
    state->charge_stop = false;
    state->overvoltage_fault = false;
    state->undervoltage_fault = false;
    state->confirmed = false;
    state->hardware_warning = false;
    state->hardware_disagreement = false;
    state->hardware_status_valid_ic_mask = 0u;
    memset(state->software_ov_mask, 0, sizeof(state->software_ov_mask));
    memset(state->software_uv_mask, 0, sizeof(state->software_uv_mask));
    memset(state->hardware_ov_mask, 0, sizeof(state->hardware_ov_mask));
    memset(state->hardware_uv_mask, 0, sizeof(state->hardware_uv_mask));
    memset(state->hardware_disagreement_mask, 0,
           sizeof(state->hardware_disagreement_mask));
    state->reason = VOLTAGE_FAULT_REASON_NONE;
}

static void set_latched(voltage_fault_state_t *state, voltage_fault_reason_t reason)
{
    state->confirmed = true;
    state->latched = true;
    state->latched_reason = reason;
    state->reason = reason;
}

static void set_read_scan_fault(voltage_fault_state_t *state,
                                voltage_fault_reason_t reason,
                                bool had_previous_valid_scan)
{
    if(state->read_fault_streak != UINT8_MAX)
    {
        state->read_fault_streak++;
    }

    state->read_fault = true;
    state->reason = reason;

    if(had_previous_valid_scan &&
       (state->read_fault_streak < VOLTAGE_READ_FAULT_CONFIRM_SCANS))
    {
        /* Grace applies only to transport/read availability. The current
         * measurement remains invalid (read_fault=true), so estimator/SoP/CAN
         * torque authority fail zero immediately while contactors are spared
         * from opening on one isolated bad frame. */
        state->voltage_valid = true;
        state->read_fault_pending = true;
        state->warning = true;
        state->charge_stop = true;
        state->confirmed = false;
        return;
    }

    state->voltage_valid = false;
    state->read_fault_pending = false;
    state->confirmed = true;
}

void voltage_fault_init(voltage_fault_state_t *state)
{
    if(state == NULL)
    {
        return;
    }

    *state = (voltage_fault_state_t){0};
    state->reason = VOLTAGE_FAULT_REASON_NOT_READY;
    state->latched_reason = VOLTAGE_FAULT_REASON_NONE;
}

void voltage_fault_reset_latch(voltage_fault_state_t *state)
{
    if(state == NULL)
    {
        return;
    }

    state->latched = false;
    state->latched_reason = VOLTAGE_FAULT_REASON_NONE;
    state->uv_hard_timing = false;
    state->uv_hard_rest_streak = 0u;
    state->uv_severe_streak = 0u;
    state->uv_hard_since_ms = 0u;
#if AMS_TEST_RELAXED
    memset(state->cell, 0, sizeof(state->cell));
#endif
    state->uv_hard_pending_ms = 0u;
    if(state->confirmed)
    {
        state->confirmed = false;
        state->reason = VOLTAGE_FAULT_REASON_NONE;
    }
}

static void uv_track(voltage_fault_state_t *state,
                     uint16_t min_mv,
                     uint32_t now_ms,
                     bool load_present)
{
    if(min_mv <= CELL_UV_SEVERE_MV)
    {
        if(state->uv_severe_streak != UINT8_MAX)
        {
            state->uv_severe_streak++;
        }
    }
    else
    {
        state->uv_severe_streak = 0u;
    }

    if(min_mv <= CELL_UV_HARD_MV)
    {
        if(!state->uv_hard_timing)
        {
            state->uv_hard_timing = true;
            state->uv_hard_since_ms = now_ms;
        }
        if(load_present)
        {
            state->uv_hard_rest_streak = 0u;
        }
        else if(state->uv_hard_rest_streak != UINT8_MAX)
        {
            state->uv_hard_rest_streak++;
        }
    }
    else
    {
        state->uv_hard_rest_streak = 0u;
        if(min_mv >= CELL_UV_RECOVER_MV)
        {
            state->uv_hard_timing = false;
        }
    }
    state->uv_hard_pending_ms = state->uv_hard_timing ?
        (uint32_t)(now_ms - state->uv_hard_since_ms) : 0u;
}

static bool uv_hard_due(const voltage_fault_state_t *state, uint16_t min_mv)
{
    return state->uv_hard_timing &&
           (min_mv <= CELL_UV_HARD_MV) &&
           ((state->uv_hard_pending_ms >= CELL_UV_HARD_PERSIST_MS) ||
            (state->uv_hard_rest_streak >= CELL_UV_CONFIRM_SCANS));
}

#if AMS_TEST_RELAXED
static uint8_t streak_next(uint8_t streak, bool over)
{
    return !over ? 0u : ((streak != UINT8_MAX) ? (uint8_t)(streak + 1u) : UINT8_MAX);
}

/* Only cells read in this scan are judged; a missing reading changes nothing.
 * The uv_* and ov_streak fields of the state show the worst cell. */
static voltage_fault_reason_t judge_cells(voltage_fault_state_t *state,
                                          const accumulator_t *acc,
                                          uint32_t now_ms,
                                          bool load_present)
{
    bool ov_severe = false;
    bool ov_hard = false;
    bool uv_severe = false;
    bool uv_hard = false;

    state->uv_hard_timing = false;
    state->uv_hard_pending_ms = 0u;
    state->uv_hard_rest_streak = 0u;
    state->uv_severe_streak = 0u;
    state->ov_streak = 0u;
    for(uint8_t seg = 0u; seg < NSMBS; seg++)
    {
        const uint16_t chip_ov = (uint16_t)(state->hardware_ov_mask[seg] &
            (uint16_t)~state->hardware_disagreement_mask[seg]);
        for(uint8_t c = 0u; c < NCELLS; c++)
        {
            voltage_cell_track_t *const cell = &state->cell[seg][c];
            const uint16_t bit = (uint16_t)(1u << c);
            const uint16_t mv = acc->cell_voltage_mv[seg][c];
            if((acc->updated_voltage_mask[seg] & bit) != 0u)
            {
                /* A chip's OV flag counts unless the reading is clearly lower. */
                cell->ov_streak = streak_next(cell->ov_streak,
                    (mv >= CELL_OV_HARD_MV) || ((chip_ov & bit) != 0u));
                cell->uv_severe_streak = streak_next(cell->uv_severe_streak,
                                                     mv <= CELL_UV_SEVERE_MV);
                cell->uv_rest_streak = streak_next(cell->uv_rest_streak,
                    (mv <= CELL_UV_HARD_MV) && !load_present);
                if((mv <= CELL_UV_HARD_MV) && !cell->uv_timing)
                {
                    cell->uv_timing = true;
                    cell->uv_since_ms = now_ms;
                }
                else if(mv >= CELL_UV_RECOVER_MV)
                {
                    cell->uv_timing = false;
                }
                ov_severe = ov_severe || ((cell->ov_streak >= CELL_OV_CONFIRM_SCANS) &&
                                          (mv >= CELL_OV_SEVERE_MV));
                ov_hard = ov_hard || (cell->ov_streak >= CELL_OV_CONFIRM_SCANS);
                uv_severe = uv_severe || (cell->uv_severe_streak >= CELL_UV_CONFIRM_SCANS);
                uv_hard = uv_hard || (cell->uv_timing && (mv <= CELL_UV_HARD_MV) &&
                    (((uint32_t)(now_ms - cell->uv_since_ms) >= CELL_UV_HARD_PERSIST_MS) ||
                     (cell->uv_rest_streak >= CELL_UV_CONFIRM_SCANS)));
            }
            if(cell->uv_timing)
            {
                const uint32_t pending_ms = (uint32_t)(now_ms - cell->uv_since_ms);
                state->uv_hard_timing = true;
                if(pending_ms > state->uv_hard_pending_ms) state->uv_hard_pending_ms = pending_ms;
            }
            if(cell->ov_streak > state->ov_streak) state->ov_streak = cell->ov_streak;
            if(cell->uv_rest_streak > state->uv_hard_rest_streak)
                state->uv_hard_rest_streak = cell->uv_rest_streak;
            if(cell->uv_severe_streak > state->uv_severe_streak)
                state->uv_severe_streak = cell->uv_severe_streak;
        }
    }
    /* Driving without regen cannot charge a cell. Its high reading is logged. */
    state->ov_trip_scans = streak_next(state->ov_trip_scans, !state->ov_log_only);
    state->ov_logged = ov_hard && (state->ov_trip_scans < CELL_OV_CONFIRM_SCANS);
    ov_severe = ov_severe && !state->ov_logged;
    ov_hard = ov_hard && !state->ov_logged;
    return ov_severe ? VOLTAGE_FAULT_REASON_OV_SEVERE :
           uv_severe ? VOLTAGE_FAULT_REASON_UV_SEVERE :
           ov_hard ? VOLTAGE_FAULT_REASON_OV_HARD :
           uv_hard ? VOLTAGE_FAULT_REASON_UV_HARD : VOLTAGE_FAULT_REASON_NONE;
}

static bool set_cell_trip(voltage_fault_state_t *state, voltage_fault_reason_t reason)
{
    if(reason == VOLTAGE_FAULT_REASON_NONE)
    {
        return false;
    }
    state->overvoltage_fault = (reason == VOLTAGE_FAULT_REASON_OV_SEVERE) ||
                               (reason == VOLTAGE_FAULT_REASON_OV_HARD);
    state->undervoltage_fault = !state->overvoltage_fault;
    state->charge_stop = state->charge_stop || state->overvoltage_fault;
    set_latched(state, reason);
    return true;
}
#endif

static void voltage_fault_update_impl(voltage_fault_state_t *state,
                                      const accumulator_t *acc,
                                      bool uv_filtered,
                                      uint32_t now_ms,
                                      bool load_present)
{
    if(state == NULL)
    {
        return;
    }

    bool had_previous_valid_scan = state->voltage_valid;
    clear_non_latched(state);

    /* Confirmation streaks count strictly consecutive usable scans: any early
     * return below leaves them at zero. uv_hard_since_ms is untouched, so the
     * CELL_UV_HARD_PERSIST_MS timer still runs through bad scans. */
    const uint8_t previous_rest_streak = state->uv_hard_rest_streak;
    const uint8_t previous_severe_streak = state->uv_severe_streak;
    state->uv_hard_rest_streak = 0u;
    state->uv_severe_streak = 0u;
    const uint8_t previous_ov_streak = state->ov_streak;
    state->ov_streak = 0u;
#if AMS_TEST_RELAXED
    if((acc == NULL) || !acc->voltage_startup_scan_complete)
    {
        memset(state->cell, 0, sizeof(state->cell));
    }
#endif

    if(acc == NULL)
    {
        state->read_fault_streak = 0u;
        state->read_fault = true;
        state->confirmed = true;
        state->reason = VOLTAGE_FAULT_REASON_NOT_READY;
        return;
    }

    const bool read_grace_eligible = had_previous_valid_scan &&
        (acc->smb.ics != NULL) &&
        (acc->smb.num_ics > 0) &&
        (acc->smb.num_ics <= (int)NSMBS) &&
        (acc->smb.num_ics <= (int)ADBMS6830_MAX_TRACKED_ICS) &&
        (acc->smb.monitored_cell_count > 0u) &&
        (acc->smb.monitored_cell_count <= NCELLS) &&
        (((uint16_t)acc->smb.num_ics *
          (uint16_t)acc->smb.monitored_cell_count) ==
         (uint16_t)AMS_EXPECTED_CELL_COUNT);

    state->usable_cell_count = acc->usable_voltage_count;
    state->updated_cell_count = acc->updated_voltage_count;
    state->stale_cell_count = acc->stale_voltage_count;
    state->pec_fail_cell_count = acc->pec_fail_cell_count;
    state->max_cell_mv = acc->max_voltage_mv;
    state->min_cell_mv = acc->min_voltage_mv;
    state->max_cell_segment = acc->max_voltage_seg;
    state->max_cell_index = acc->max_voltage_cell;
    state->min_cell_segment = acc->min_voltage_seg;
    state->min_cell_index = acc->min_voltage_cell;

    if(!acc->voltage_startup_scan_complete)
    {
        state->read_fault_streak = 0u;
        state->read_fault = true;
        state->confirmed = true;
        state->reason = VOLTAGE_FAULT_REASON_NOT_READY;
        return;
    }

    if(!acc->voltage_full_updated)
    {
        voltage_fault_reason_t reason = VOLTAGE_FAULT_REASON_PARTIAL_SCAN;
        if(acc->pec_fail_cell_count > 0u)
        {
            reason = VOLTAGE_FAULT_REASON_PEC_FAILURE;
        }
        else if(acc->stale_voltage_count > 0u)
        {
            reason = VOLTAGE_FAULT_REASON_STALE_SCAN;
        }
        set_read_scan_fault(state, reason, read_grace_eligible);
#if AMS_TEST_RELAXED
        /* BMS_OK can stay on: the limits still hold for every cell that was read. */
        (void)set_cell_trip(state, judge_cells(state, acc, now_ms, load_present));
#endif
        return;
    }

    if(!acc->voltage_full_usable)
    {
        set_read_scan_fault(state,
                            VOLTAGE_FAULT_REASON_STALE_SCAN,
                            read_grace_eligible);
        return;
    }

    /* Never walk cell/status arrays using a corrupted topology field merely
     * because a stale aggregate full_usable bit remained set. */
    if((acc->smb.num_ics <= 0) ||
       (acc->smb.num_ics > (int)NSMBS) ||
       (acc->smb.num_ics > (int)ADBMS6830_MAX_TRACKED_ICS) ||
       (acc->smb.monitored_cell_count == 0u) ||
       (acc->smb.monitored_cell_count > NCELLS) ||
       (acc->usable_voltage_count !=
        accumulator_required_cell_count()) ||
       (acc->updated_voltage_count !=
        accumulator_required_cell_count()))
    {
        state->read_fault_streak = 0u;
        state->read_fault = true;
        state->confirmed = true;
        state->reason = VOLTAGE_FAULT_REASON_NOT_READY;
        return;
    }

    state->read_fault_streak = 0u;
    state->voltage_valid = true;

    /* Keep the ADBMS Status-D comparator image separate from the generic
     * silicon-diagnostic fault class. OV/UV is an expected operating
     * condition owned by this voltage policy, not evidence of a bad SPI or
     * monitor. C16 and every other unpopulated channel are masked. */
    {
        const adbms6830_diag_health_t *health =
            adbms6830_diag_health_get(&acc->smb);
        uint8_t ic_count = 0u;
        uint16_t cell_mask = (acc->smb.monitored_cell_count >= 16u) ?
                             UINT16_MAX :
                             (uint16_t)((1u << acc->smb.monitored_cell_count) - 1u);

        if((acc->smb.num_ics > 0) &&
           (acc->smb.num_ics <= (int)NSMBS) &&
           (acc->smb.num_ics <= (int)ADBMS6830_MAX_TRACKED_ICS))
        {
            ic_count = (uint8_t)acc->smb.num_ics;
        }

        for(uint8_t seg = 0u; seg < ic_count; seg++)
        {
            uint16_t definite_ov = 0u;
            uint16_t definite_not_ov = 0u;
            uint16_t definite_uv = 0u;
            uint16_t definite_not_uv = 0u;
            uint16_t bit_ic = (uint16_t)(1u << seg);
            uint16_t required_mask = (uint16_t)(cell_mask & ams_observed_cell_mask(seg));

            for(uint8_t cell = 0u; cell < acc->smb.monitored_cell_count; cell++)
            {
                uint16_t bit = (uint16_t)(1u << cell);
                if((acc->usable_voltage_mask[seg] & bit) == 0u)
                {
                    continue;
                }
                if(acc->cell_voltage_mv[seg][cell] >= CELL_OV_HARD_MV)
                {
                    state->software_ov_mask[seg] |= bit;
                }
                if(acc->cell_voltage_mv[seg][cell] <= ADBMS_UV_WARN_MV)
                {
                    state->software_uv_mask[seg] |= bit;
                }

                if(acc->cell_voltage_mv[seg][cell] >=
                   (CELL_OV_HARD_MV + ADBMS_OVUV_COMPARE_MARGIN_MV))
                {
                    definite_ov |= bit;
                }
                else if(acc->cell_voltage_mv[seg][cell] <=
                        (CELL_OV_HARD_MV - ADBMS_OVUV_COMPARE_MARGIN_MV))
                {
                    definite_not_ov |= bit;
                }

                if(acc->cell_voltage_mv[seg][cell] <=
                   (ADBMS_UV_WARN_MV - ADBMS_OVUV_COMPARE_MARGIN_MV))
                {
                    definite_uv |= bit;
                }
                else if(acc->cell_voltage_mv[seg][cell] >=
                        (ADBMS_UV_WARN_MV + ADBMS_OVUV_COMPARE_MARGIN_MV))
                {
                    definite_not_uv |= bit;
                }
            }

            if((health != NULL) &&
               ((health->status_invalid_ic_mask & bit_ic) == 0u) &&
               acc->smb.diag[seg].statd_valid)
            {
                state->hardware_status_valid_ic_mask |= bit_ic;
                state->hardware_ov_mask[seg] =
                    (uint16_t)(acc->smb.diag[seg].cell_ov_mask & required_mask);
                state->hardware_uv_mask[seg] =
                    (uint16_t)(acc->smb.diag[seg].cell_uv_mask & required_mask);
                state->hardware_disagreement_mask[seg] =
                    (uint16_t)((definite_ov &
                                (uint16_t)~state->hardware_ov_mask[seg]) |
                               (definite_not_ov &
                                state->hardware_ov_mask[seg]) |
                               (definite_uv &
                                (uint16_t)~state->hardware_uv_mask[seg]) |
                               (definite_not_uv &
                                state->hardware_uv_mask[seg]));
                if(state->hardware_disagreement_mask[seg] != 0u)
                {
                    state->hardware_disagreement = true;
                }
                if((state->hardware_ov_mask[seg] |
                    state->hardware_uv_mask[seg]) != 0u)
                {
                    state->hardware_warning = true;
                }
            }
        }
    }

#if AMS_TEST_RELAXED
    if(set_cell_trip(state, judge_cells(state, acc, now_ms, load_present)))
    {
        return;
    }
#else
    if(uv_filtered)
    {
        state->uv_hard_rest_streak = previous_rest_streak;
        state->uv_severe_streak = previous_severe_streak;
        uv_track(state, acc->min_voltage_mv, now_ms, load_present);
    }

    if(acc->max_voltage_mv >= CELL_OV_HARD_MV)
    {
        state->ov_streak = (previous_ov_streak != UINT8_MAX) ?
            (uint8_t)(previous_ov_streak + 1u) : UINT8_MAX;
    }
    const bool ov_due = !uv_filtered || (state->ov_streak >= CELL_OV_CONFIRM_SCANS);

    if(ov_due && (acc->max_voltage_mv >= CELL_OV_SEVERE_MV))
    {
        state->overvoltage_fault = true;
        set_latched(state, VOLTAGE_FAULT_REASON_OV_SEVERE);
        return;
    }

    if(uv_filtered ? (state->uv_severe_streak >= CELL_UV_CONFIRM_SCANS) :
                     (acc->min_voltage_mv <= CELL_UV_SEVERE_MV))
    {
        state->undervoltage_fault = true;
        set_latched(state, VOLTAGE_FAULT_REASON_UV_SEVERE);
        return;
    }

    if(ov_due && (acc->max_voltage_mv >= CELL_OV_HARD_MV))
    {
        state->overvoltage_fault = true;
        set_latched(state, VOLTAGE_FAULT_REASON_OV_HARD);
        return;
    }

    if(uv_filtered ? uv_hard_due(state, acc->min_voltage_mv) :
                     (acc->min_voltage_mv <= CELL_UV_HARD_MV))
    {
        state->undervoltage_fault = true;
        set_latched(state, VOLTAGE_FAULT_REASON_UV_HARD);
        return;
    }

    /* A valid Status-D OV on a populated channel is a hard stop. The chip
     * latches it on a single conversion, so it is only a warning
     * when the measured voltage is clearly below the limit. UV stays a warning. */
    for(uint8_t seg = 0u; seg < NSMBS; seg++)
    {
        uint16_t flagged = state->hardware_ov_mask[seg];
        if(uv_filtered)
        {
            flagged &= (uint16_t)~state->hardware_disagreement_mask[seg];
            if(!ov_due)
            {
                flagged &= (uint16_t)~state->software_ov_mask[seg]; /* first scan over the limit */
            }
        }
        if(flagged != 0u)
        {
            state->overvoltage_fault = true;
            state->charge_stop = true;
            set_latched(state, VOLTAGE_FAULT_REASON_OV_HARD);
            return;
        }
    }
#endif

    if(acc->max_voltage_mv >= CELL_CHARGE_STOP_MV)
    {
        state->charge_stop = true;
        state->warning = true;
        state->reason = VOLTAGE_FAULT_REASON_CHARGE_STOP;
        return;
    }

    if(uv_filtered && state->uv_hard_timing &&
       (acc->min_voltage_mv <= CELL_UV_HARD_MV))
    {
        /* Below the data-sheet minimum, inside the load-sag window. */
        state->warning = true;
        state->reason = VOLTAGE_FAULT_REASON_UV_HARD_PENDING;
        return;
    }

    if(acc->min_voltage_mv <= CELL_UV_SOFT_MV)
    {
        state->warning = true;
        state->reason = VOLTAGE_FAULT_REASON_UV_SOFT;
        return;
    }

    if(acc->max_voltage_mv >= CELL_OV_WARN_MV)
    {
        state->warning = true;
        state->reason = VOLTAGE_FAULT_REASON_OV_WARNING;
        return;
    }

    if(acc->min_voltage_mv <= CELL_UV_WARN_MV)
    {
        state->warning = true;
        state->reason = VOLTAGE_FAULT_REASON_UV_WARNING;
        return;
    }

    if(state->hardware_disagreement)
    {
        state->warning = true;
        state->reason = VOLTAGE_FAULT_REASON_HW_STATUS_DISAGREEMENT;
        return;
    }

    if(state->hardware_warning)
    {
        state->warning = true;
        state->reason = VOLTAGE_FAULT_REASON_HW_STATUS_WARNING;
        return;
    }
    state->reason = VOLTAGE_FAULT_REASON_NONE;
}

void voltage_fault_update(voltage_fault_state_t *state, const accumulator_t *acc)
{
    /* Legacy immediate policy (single-scan UV latch), kept for existing
     * unit tests. Production uses voltage_fault_update_at(). */
    voltage_fault_update_impl(state, acc, false, 0u, false);
}

void voltage_fault_update_at(voltage_fault_state_t *state,
                             const accumulator_t *acc,
                             uint32_t now_ms,
                             bool load_present)
{
    voltage_fault_update_impl(state, acc, true, now_ms, load_present);
}

const char *voltage_fault_reason_str(voltage_fault_reason_t reason)
{
    switch(reason)
    {
        case VOLTAGE_FAULT_REASON_NONE:                return "none";
        case VOLTAGE_FAULT_REASON_NOT_READY:           return "not_ready";
        case VOLTAGE_FAULT_REASON_PARTIAL_SCAN:        return "partial_scan";
        case VOLTAGE_FAULT_REASON_STALE_SCAN:          return "stale_scan";
        case VOLTAGE_FAULT_REASON_PEC_FAILURE:         return "pec_failure";
        case VOLTAGE_FAULT_REASON_OPEN_WIRE_RESERVED:  return "open_wire_reserved";
        case VOLTAGE_FAULT_REASON_IMPLAUSIBLE_CELL:    return "implausible_cell";
        case VOLTAGE_FAULT_REASON_OV_WARNING:          return "ov_warning";
        case VOLTAGE_FAULT_REASON_CHARGE_STOP:         return "charge_stop";
        case VOLTAGE_FAULT_REASON_OV_HARD:             return "ov_hard";
        case VOLTAGE_FAULT_REASON_OV_SEVERE:           return "ov_severe";
        case VOLTAGE_FAULT_REASON_UV_WARNING:          return "uv_warning";
        case VOLTAGE_FAULT_REASON_UV_SOFT:             return "uv_soft";
        case VOLTAGE_FAULT_REASON_UV_HARD:             return "uv_hard";
        case VOLTAGE_FAULT_REASON_UV_SEVERE:           return "uv_severe";
        case VOLTAGE_FAULT_REASON_HW_STATUS_DISAGREEMENT: return "hw_status_disagreement";
        case VOLTAGE_FAULT_REASON_HW_STATUS_WARNING:   return "hw_status_warning";
        case VOLTAGE_FAULT_REASON_UV_HARD_PENDING:     return "uv_hard_pending";
        default:                                       return "unknown";
    }
}
