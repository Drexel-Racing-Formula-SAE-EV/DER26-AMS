/*
 * adbms_recovery.c
 * Author: Mahad Faisal* (2026)
 *
 * A cell chip that resets by itself while driving. One chip gets its settings
 * back and is read again while BMS_OK stays up, for at most
 * AMS_CHIP_RECOVERY_MAX_MS from its last valid voltage. Everything else ends in
 * the full restart of the chain in adbms_task.c.
 */

#include "app/tasks/adbms_task_internal.h"

static void reset_event_finish(app_data_t *data, bool full, uint32_t now)
{
    ams_chip_recovery_t *const r = &data->chip_recovery;
    const uint32_t took = now - r->last_valid_tick;

    taskENTER_CRITICAL();
    r->event.sequence++;
    r->event.chip_mask = r->chip_mask;
    r->event.full = full;
    r->event.bms_dropped = r->bms_dropped || ((!full || r->started_high) && !data->bms_state);
    r->event.duration_ms = (took > 0xFFFEu) ? 0xFFFEu : (uint16_t)took;
    if(!full) r->event.quiet_count++;
    r->full_running = false;
    r->active = false;
    data->acc.recovering_chip_mask = 0u;
    taskEXIT_CRITICAL();
}

/* As before this file: BMS_OK low, then the complete start-up of the chain. */
static void full_restart(app_data_t *data)
{
    ams_chip_recovery_t *const r = &data->chip_recovery;

    taskENTER_CRITICAL();
    if(!r->full_running)
    {
        r->full_running = true;
        r->started_high = data->bms_state;
        r->bms_dropped = r->bms_dropped ||
            (data->bms_state && !ams_reading_loss_tolerated(data, osKernelGetTickCount()));
        /* Sent without a duration now, and again when the chain is back. */
        r->event.sequence++;
        r->event.full_count++;
        r->event.full = true;
        r->event.bms_dropped = r->bms_dropped;
        r->event.duration_ms = 0xFFFFu;
    }
    r->event.chip_mask = r->chip_mask;
    r->active = false;
    data->acc.recovering_chip_mask = 0u;
    if(!AMS_ENABLE_APM_2950 && !AMS_HIL_REPLACE_ADBMS) data->adbms_chain_restart_needed = true;
    data->adbms_diag_fault = true;
    if(!ams_adbms_fault_tolerated(data, osKernelGetTickCount()))
    {
        set_bms(false);
    }
    taskEXIT_CRITICAL();
}

/* These readings are gone until they are measured again. */
static void drop_chip_data(app_data_t *data, uint8_t ic)
{
    accumulator_invalidate_chip(&data->acc, ic);
    taskENTER_CRITICAL();
    data->adbms_last_voltage_scan_ok = false;
    data->voltage_read_fault = true;
    data->voltage_read_fault_pending = true;
    data->temp_read_fault = true;
    data->temp_authority_valid = false;
    taskEXIT_CRITICAL();
}

static void chip_reset_found(app_data_t *data, uint16_t mask)
{
    ams_chip_recovery_t *const r = &data->chip_recovery;
    const uint32_t now = osKernelGetTickCount();
    const bool one_chip = (mask & (uint16_t)(mask - 1u)) == 0u;
    bool repeated = false;

    for(uint8_t ic = 0u; ic < NSMBS; ic++)
    {
        if((mask & (1u << ic)) == 0u) continue;
        repeated = repeated || (r->reset_seen[ic] &&
            ((uint32_t)(now - r->reset_tick[ic]) < AMS_CHIP_RECOVERY_REPEAT_MS));
        r->reset_seen[ic] = true;
        r->reset_tick[ic] = now;
        r->temps_before[ic] = data->acc.usable_temp_mask[ic];
        drop_chip_data(data, ic);
    }

    const bool quiet = (AMS_VEHICLE_60S != 0) && data->bms_state &&
        (data->state == STATE_DISCARGE) && one_chip && !repeated && !r->active &&
        !r->full_running && !data->adbms_chain_restart_needed;
    if(!r->active && !r->full_running)
    {
        r->chip_mask = 0u;
        r->bms_dropped = false;
        r->last_valid_tick = (data->adbms_c_last_valid_tick != 0u) ?
                             data->adbms_c_last_valid_tick : now;
    }
    r->chip_mask |= (uint8_t)mask;
    if(!quiet)
    {
        full_restart(data);
        return;
    }
    taskENTER_CRITICAL();
    r->settings_ok = false;
    r->unclassified = true;
    data->acc.recovering_chip_mask = (uint8_t)mask;
    r->active = true;
    taskEXIT_CRITICAL();
}

void adbms_task_check_chip_reset(app_data_t *data)
{
    adbms6830_driver_t *const smb = &data->acc.smb;

    if((smb->health.suspect_reset_mask == 0u) || !data->acc.smb_transport_ready)
    {
        return;
    }
    /* With a dead link one question per scan is enough: the missing-reading
     * limit counts scans, and longer scans would stretch it. */
    uint16_t mask = 0u;
    if(!data->chip_recovery.no_answer ||
       (data->chip_recovery.no_answer_scan != data->adbms_scan_count))
    {
        mask = cell_find_resets(smb);
        data->chip_recovery.no_answer = smb->health.suspect_reset_mask != 0u;
        data->chip_recovery.no_answer_scan = data->adbms_scan_count;
    }
    if(mask != 0u)
    {
        chip_reset_found(data, mask);
    }
    /* No answer yet: do not use what these chips sent in this step. */
    for(uint8_t ic = 0u; ic < NSMBS; ic++)
    {
        if((smb->health.suspect_reset_mask & (1u << ic)) != 0u)
        {
            smb->last_cell_updated_mask[ic] = 0u;
            smb->last_temp_updated_mask[ic] = 0u;
        }
    }
}

/* Before a voltage reading. False: nothing was rewritten. */
bool adbms_task_chip_recovery_step(app_data_t *data)
{
    ams_chip_recovery_t *const r = &data->chip_recovery;
    adbms6830_driver_t *const smb = &data->acc.smb;

    if(!r->active) return false;
    if(!data->bms_state ||
       !ams_chip_recovery_holds(data, osKernelGetTickCount()))
    {
        r->bms_dropped = !AMS_TEST_RELAXED || !data->bms_state;
        full_restart(data);
        return false;
    }
    if(r->settings_ok) return false;
    /* The write reaches every chip and would hide the reset of another one. */
    smb->health.suspect_reset_mask |= (uint16_t)(adbms_task_expected_ic_mask(smb) &
                                                 (uint16_t)~r->chip_mask);
    adbms_task_check_chip_reset(data);
    if(!r->active || (smb->health.suspect_reset_mask != 0u)) return false;
    for(uint8_t ic = 0u; ic < NSMBS; ic++)
    {
        if((r->chip_mask & (1u << ic)) != 0u)
        {
            r->settings_ok = accumulator_rewrite_chip_settings(&data->acc, ic);
        }
    }
    const uint16_t others = smb->health.suspect_reset_mask & (uint16_t)~r->chip_mask;
    if(others != 0u)
    {
        /* Reset or missed command during the write: the settings no longer tell. */
        r->chip_mask |= (uint8_t)others;
        full_restart(data);
        return false;
    }
    return r->settings_ok;
}

/* A dead thermistor must not keep a chip that is back from being done, so only the ones
 * that worked before the reset are waited for. All of them: the hottest can be the last
 * one read again, and ending sooner would restart the time of an over-temperature. */
static bool thermistors_back(const accumulator_t *acc, const ams_chip_recovery_t *r)
{
    for(uint8_t seg = 0u; seg < NSMBS; seg++)
    {
        const uint32_t usable = acc->usable_temp_mask[seg];
        if(!ams_temperature_coverage_ok(usable) ||
           (((r->chip_mask & (1u << seg)) != 0u) && ((r->temps_before[seg] & ~usable) != 0u)))
        {
            return false;
        }
    }
    return true;
}

/* After the temperature statistics. True: the chip still needs a reading. */
bool adbms_task_chip_recovery_pending(app_data_t *data)
{
    ams_chip_recovery_t *const r = &data->chip_recovery;
    const accumulator_t *const acc = &data->acc;

    if(!r->active) return false;
    if(!r->settings_ok || !data->adbms_last_voltage_scan_ok || !acc->voltage_full_updated ||
       !thermistors_back(acc, r))
    {
        return true;
    }
    if(AMS_TEST_RELAXED)
    {
        /* Another chip can reset while the settings are written, which hides it. */
        data->acc.smb.health.suspect_reset_mask |= (uint16_t)(
            adbms_task_expected_ic_mask(&data->acc.smb) & (uint16_t)~r->chip_mask);
        adbms_task_check_chip_reset(data);
        if(!r->active || (data->acc.smb.health.suspect_reset_mask != 0u)) return true;
    }
    data->adbms_status_next_due_tick = osKernelGetTickCount();
    reset_event_finish(data, false, osKernelGetTickCount());
    return false;
}

void adbms_task_chain_restarted(app_data_t *data)
{
    if(data->chip_recovery.full_running)
    {
        reset_event_finish(data, true, osKernelGetTickCount());
    }
}
