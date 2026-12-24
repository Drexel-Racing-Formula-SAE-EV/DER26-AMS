/*
 * adbms_diagnostics.c
 *
 *  Created on: June 3, 2025
 *      Author: Mahad Faisal* (current implementation, 2026)
 *      First version by: Cole Bardin
 *
 * Device resets, diagnostic confirm, open-wire checks and the periodic diagnostics.
 */

#include "config/ams_diag_budget.h"
#include "app/tasks/adbms_task_internal.h"

#define ADBMS_STATUS_DIAG_PERIOD_MS            1000u
#define ADBMS_CONFIG_DIAG_PERIOD_MS            6000u
#define ADBMS_OPEN_WIRE_DIAG_PERIOD_MS        30000u
#define ADBMS_DIAG_CYCLES(period_ms) \
    ((((period_ms) * ADBMS_FREQ) + 999u) / 1000u)
#define ADBMS_STATUS_DIAG_PERIOD_CYCLES \
    ADBMS_DIAG_CYCLES(ADBMS_STATUS_DIAG_PERIOD_MS)
#define ADBMS_CONFIG_DIAG_PERIOD_CYCLES \
    ADBMS_DIAG_CYCLES(ADBMS_CONFIG_DIAG_PERIOD_MS)
#define ADBMS_OPEN_WIRE_DIAG_PERIOD_CYCLES \
    ADBMS_DIAG_CYCLES(ADBMS_OPEN_WIRE_DIAG_PERIOD_MS)

static uint32_t adbms_next_future_due(uint32_t now, uint32_t due,
                                      uint32_t period_ms)
{
    /* Service one due diagnostic, then skip any additional elapsed slots.
     * This preserves the long-term absolute cadence without replaying a
     * backlog after startup delay, transport loss, debugger stops, or other
     * long scheduling gaps. period_ms is compile-time gated nonzero. */
    uint32_t next_due = due + period_ms;
    if(adbms_tick_due(now, next_due))
    {
        const uint32_t overdue_ms = (uint32_t)(now - next_due);
        const uint32_t skipped_periods = (overdue_ms / period_ms) + 1u;
        next_due += skipped_periods * period_ms;
    }
    return next_due;
}


uint32_t adbms_task_device_reset_total(const adbms6830_driver_t *smb,
                                       uint16_t *mask_out)
{
    uint32_t total = 0u;
    uint16_t mask = 0u;
    const adbms6830_diag_health_t *health = adbms6830_diag_health_get(smb);

    if(health != NULL)
    {
        mask = health->sticky_unexpected_counter_reset_mask;
        for(uint8_t ic = 0u; ic < ADBMS6830_MAX_TRACKED_ICS; ic++)
        {
            uint32_t count = health->unexpected_counter_reset_count[ic];
            if(UINT32_MAX - total < count)
            {
                total = UINT32_MAX;
                break;
            }
            total += count;
        }
    }

    if(mask_out != NULL)
    {
        *mask_out = mask;
    }
    return total;
}

static bool adbms_task_s_redundancy_blocks(const app_data_t *data)
{
#if AMS_VOLTAGE_MODE == AMS_VOLTAGE_MODE_REDUNDANT_CS
    const adbms6830_diag_health_t *health;

    if(data == NULL)
    {
        return true;
    }

    health = adbms6830_diag_health_get(&data->acc.smb);
    return (health == NULL) || (health->cs_fault_ic_mask != 0u);
#else
    (void)data;
    return false;
#endif
}

bool adbms_task_diag_fault_from_components(const app_data_t *data)
{
    if(data == NULL)
    {
        return true;
    }

#if AMS_HIL_REPLACE_ADBMS
    return data->can_busoff_fault || data->can_recover_pending;
#else
    return data->adbms_chain_restart_needed ||
           data->adbms_config_fault ||
           data->adbms_status_fault ||
           data->adbms_open_wire_fault ||
           data->adbms_open_wire_restore_fault ||
           data->adbms_balance_write_fault ||
           adbms_task_s_redundancy_blocks(data);
#endif
}

/* One failed check is repeated soon; only repeated failures are a fault. Until
 * the first good check there is no allowance. */
static bool adbms_diag_confirm(uint8_t *streak, bool failed, uint32_t last_valid_tick)
{
    if(!failed)
    {
        *streak = 0u;
        return false;
    }
    if(*streak < UINT8_MAX)
    {
        (*streak)++;
    }
    return (last_valid_tick == 0u) || (*streak >= AMS_ADBMS_DIAG_CONFIRM_FAILS);
}

static bool adbms_open_wire_auto_allowed(const app_data_t *data)
{
#if AMS_ENABLE_AUTO_C_OPEN_WIRE && \
    !(AMS_ENABLE_PERIODIC_S_DIAGNOSTIC && AMS_S_PATH_ECO_VALIDATED)
    float abs_current;

    if(data == NULL)
    {
        return false;
    }
    abs_current = (data->current < 0.0f) ? -data->current : data->current;
    return ((data->state == STATE_START) ||
            (data->state == STATE_CHARGE)) &&
           data->voltage_valid &&
           !data->voltage_read_fault &&
           data->current_valid &&
           (abs_current <= 2.0f) &&
           !data->adbms_balance_active &&
           !accumulator_balance_shadow_active(&data->acc) &&
           !data->hard_fault &&
           !data->voltage_fault &&
           !data->current_fault;
#else
    (void)data;
    return false;
#endif
}

#if ((AMS_BUILD_PROFILE == AMS_PROFILE_TESTDAY) || \
     (AMS_BUILD_PROFILE == AMS_PROFILE_CHARGE_REVIEW) || AMS_VEHICLE_60S) && \
    !AMS_PROFILE_BALANCE_RUNTIME_AUTHORITY_ALLOWED && !AMS_ENABLE_ADBMS_DISCHARGE_TIMER
static HAL_StatusTypeDef adbms_task_refresh_disabled_discharge_timer(accumulator_t *acc)
{
    const uint32_t refresh_period_ms = 30000u;
    adbms6830_driver_t *smb = &acc->smb;

    if(!acc->smb_ready || !acc->last_balance_durable_zero_verified ||
       accumulator_balance_shadow_active(acc) || (smb->cfgb_write_history_count == 0u))
    {
        return HAL_OK;
    }

    const uint8_t last_index = (uint8_t)((smb->cfgb_write_history_index +
        ADBMS6830_CFGB_WRITE_HISTORY_DEPTH - 1u) % ADBMS6830_CFGB_WRITE_HISTORY_DEPTH);
    const adbms6830_cfgb_write_event_t *last = &smb->cfgb_write_history[last_index];
    if((last->status == HAL_OK) &&
       ((uint32_t)(HAL_GetTick() - last->tick_ms) < refresh_period_ms))
    {
        return HAL_OK;
    }

    /* The SMBs read back a counting DCTO about a minute after a
     * verified zero write. Refresh before that point, under the scan's SPI
     * lock. A failed initial config check never reaches this function. */
    HAL_StatusTypeDef status = adbms6830_verify_balance_readback(smb);
    if(status == HAL_OK)
    {
        status = adbms6830_wrcfgb_checked_reason(smb, ADBMS6830_CFGB_WRITE_BENCH_TIMER_REFRESH);
    }
    if(status == HAL_OK)
    {
        status = adbms6830_verify_config_readback(smb);
    }
    return status;
}
#endif

void adbms_task_run_periodic_diagnostics(app_data_t *data, bool after_acquisition)
{
    static bool status_pending = false;
    static uint32_t status_start_tick;
    static HAL_StatusTypeDef status_start_result;
    static uint8_t status_fail_streak;
    static uint8_t config_fail_streak;
    accumulator_t *acc;
    adbms6830_driver_t *smb;
    HAL_StatusTypeDef status;

    if(data == NULL)
    {
        return;
    }

    acc = &data->acc;
    smb = &acc->smb;

    uint32_t schedule_now = osKernelGetTickCount();
    if(!data->adbms_diag_schedule_initialized)
    {
        status_pending = false;
        data->adbms_status_next_due_tick = schedule_now + ADBMS_STATUS_DIAG_PERIOD_MS;
        data->adbms_config_next_due_tick = schedule_now + ADBMS_CONFIG_DIAG_PERIOD_MS;
        data->adbms_open_wire_next_due_tick = schedule_now + ADBMS_OPEN_WIRE_DIAG_PERIOD_MS;
        data->adbms_diag_schedule_initialized = true;
    }
    /* Launch AUX_ALL only after primary AUX acquisition. Consume its result
     * at the next scan entry, before primary AUX can overwrite it. */
    if(after_acquisition && !status_pending &&
       adbms_tick_due(schedule_now, data->adbms_status_next_due_tick))
    {
        status_start_result = adbms6830_start_status_conversion(smb);
        status_start_tick = osKernelGetTickCount();
        status_pending = true;
        if(!acc->delay_timer_ready || !acc->smb_transport_ready ||
           (status_start_result != HAL_OK))
        {
            /* Judged with the result at the next scan. */
            data->adbms_status_fault = data->adbms_status_fault ||
                !acc->delay_timer_ready || !acc->smb_transport_ready ||
                (data->adbms_status_last_valid_tick == 0u);
        }
        goto publish_diagnostic_fault;
    }
    if(!after_acquisition && status_pending)
    {
        bool status_fault;
        bool transport_ok;
        bool non_cs_ok;
        const adbms6830_diag_health_t *health;
        uint16_t expected_mask;
        uint32_t now;

        status_pending = false;
        status = ((status_start_result == HAL_OK) &&
                  ((uint32_t)(schedule_now - status_start_tick) >= 20u)) ?
                 adbms6830_complete_status_conversion(smb) : HAL_ERROR;
        health = adbms6830_diag_health_get(smb);
        expected_mask = adbms_task_expected_ic_mask(smb);
        now = osKernelGetTickCount();
        data->adbms_status_next_due_tick = adbms_next_future_due(
            now, data->adbms_status_next_due_tick, ADBMS_STATUS_DIAG_PERIOD_MS);
        transport_ok = (status_start_result == HAL_OK) &&
                       (status != HAL_BUSY) && (status != HAL_TIMEOUT) &&
                       ((uint32_t)(schedule_now - status_start_tick) >= 20u) &&
                       adbms6830_diagnostic_transport_ok(smb);
        non_cs_ok = adbms6830_non_cs_diagnostics_ok(smb);
        if(transport_ok && (smb->health.silicon_health_sweep_count != UINT32_MAX))
        {
            smb->health.silicon_health_sweep_count++;
        }
        /* A successful one-off Status transaction cannot re-authorize a chain
         * whose startup/transport baseline was never established.  Preserve
         * the separate safety_ready semantics for C-only degraded operation,
         * but make loss of read-only transport readiness an explicit status
         * fault. */
        status_fault = !acc->delay_timer_ready ||
                       !acc->smb_transport_ready ||
                       !transport_ok ||
                       !non_cs_ok;
        taskENTER_CRITICAL();
        /* adbms6830_refresh_diagnostics() intentionally returns HAL_ERROR for
         * a policy fault such as CSxFLT.  The application status-transport
         * result must not conflate that with a failed Status A-E transaction. */
        data->adbms_last_diag_status = transport_ok ? HAL_OK : status;
		if(data->adbms_status_diag_count != UINT32_MAX)
		{
			data->adbms_status_diag_count++;
		}
		data->adbms_status_fault = adbms_diag_confirm(&status_fail_streak, status_fault,
		    data->adbms_status_last_valid_tick) ||
		    !acc->delay_timer_ready || !acc->smb_transport_ready;
        if(status_fault)
        {
            /* A chip that reset shows its power-up flags. Checked right after. */
            smb->health.suspect_reset_mask |= expected_mask;
            data->adbms_status_next_due_tick = now + AMS_ADBMS_DIAG_RETRY_MS;
        }
        if(transport_ok)
        {
            data->adbms_status_last_valid_tick = now;
        }
        if(transport_ok && (health != NULL) &&
           (expected_mask != 0u) &&
           ((health->sid_valid_ic_mask & expected_mask) == expected_mask) &&
           ((health->sid_identity_mismatch_ic_mask & expected_mask) == 0u))
        {
            data->adbms_identity_last_valid_tick = now;
        }
        taskEXIT_CRITICAL();
    }

    if(!after_acquisition) goto publish_diagnostic_fault;
    /* A pending pair must expire even when an inflated cost estimate or
     * sustained overload prevents admitting its next phase. Cancellation is
     * metadata-only: every completed phase already restored normal CFGA. */
    if(smb->therm_phase.pending &&
       (uint32_t)(HAL_GetTick()-smb->therm_phase.started_ms)>1000u) {
        smb->therm_phase.pending=false;
        smb->therm_ow_health.valid_mask=0;
        if(smb->therm_ow_health.fail_count!=UINT32_MAX) smb->therm_ow_health.fail_count++;
        if(data->adbms_therm_ow_diag_count!=UINT32_MAX) data->adbms_therm_ow_diag_count++;
        if(data->adbms_therm_ow_diag_fail_count!=UINT32_MAX) data->adbms_therm_ow_diag_fail_count++;
        data->adbms_therm_attempt_tick[data->adbms_therm_ow_next_sensor]=osKernelGetTickCount();
        data->adbms_therm_ow_last_tick=osKernelGetTickCount();
        ams_diag_advance(false,&data->adbms_diag_retry[1],&data->adbms_therm_ow_next_sensor);
    }


    if(!data->adbms_diag_coverage_started) {
        data->adbms_diag_coverage_start = osKernelGetTickCount();
        data->adbms_diag_coverage_started = true;
    }
    schedule_now = osKernelGetTickCount();
    if(adbms_tick_due(schedule_now, data->adbms_config_next_due_tick))
    {
        const adbms6830_diag_health_t *health;
        uint32_t expected_fingerprint;
        uint32_t readback_fingerprint;
        uint32_t now;

        status = adbms6830_verify_config_readback(smb);
#if ((AMS_BUILD_PROFILE == AMS_PROFILE_TESTDAY) || \
     (AMS_BUILD_PROFILE == AMS_PROFILE_CHARGE_REVIEW) || AMS_VEHICLE_60S) && \
    !AMS_PROFILE_BALANCE_RUNTIME_AUTHORITY_ALLOWED && !AMS_ENABLE_ADBMS_DISCHARGE_TIMER
        if(status == HAL_OK)
        {
            status = adbms_task_refresh_disabled_discharge_timer(acc);
        }
#endif
        health = adbms6830_diag_health_get(smb);
        expected_fingerprint = adbms6830_config_expected_fingerprint(smb);
        readback_fingerprint = adbms6830_config_readback_fingerprint(smb);
        now = osKernelGetTickCount();
        data->adbms_config_next_due_tick = adbms_next_future_due(
            now, data->adbms_config_next_due_tick, ADBMS_CONFIG_DIAG_PERIOD_MS);
        taskENTER_CRITICAL();
        data->adbms_last_diag_status = status;
        if(data->adbms_config_diag_count != UINT32_MAX)
        {
            data->adbms_config_diag_count++;
        }
        bool config_rewrite = false;
        const bool config_failed = ((status != HAL_OK) ||
                                    ((health != NULL) &&
                                     (health->config_mismatch_mask != 0u)));
        data->adbms_config_fault = adbms_diag_confirm(&config_fail_streak, config_failed,
            data->adbms_config_last_valid_tick);
        if(config_failed)
        {
            data->adbms_config_next_due_tick = now + AMS_ADBMS_DIAG_RETRY_MS;
            config_rewrite = true;
        }
        data->adbms_config_expected_fingerprint = expected_fingerprint;
        data->adbms_config_readback_fingerprint = readback_fingerprint;
        if(!config_failed && (expected_fingerprint != 0u) &&
           (expected_fingerprint == readback_fingerprint))
        {
            data->adbms_config_last_valid_tick = now;
        }
        taskEXIT_CRITICAL();
        if(health != NULL)
        {
            /* Wrong settings without a wrong counter can be a reset too. */
            smb->health.suspect_reset_mask |= health->configa_mismatch_mask | health->configb_mismatch_mask;
            adbms_task_check_chip_reset(data);
        }
        if(config_rewrite && !data->chip_recovery.active)
        {
            /* A test setting can stay behind when the link drops during the
             * thermistor test: thermistors then read wrong. Write the normal
             * image again; the repeated check decides whether it took. */
            (void)adbms6830_wrcfga_checked(smb);
        }
        /* Never stack a second diagnostic onto configuration readback. */
        goto publish_diagnostic_fault;
    }

    schedule_now = osKernelGetTickCount();
    if(adbms_tick_due(schedule_now, data->adbms_open_wire_next_due_tick) &&
       adbms_open_wire_auto_allowed(data))
    {
        adbms6830_open_wire_result_t ow = {0};
        static voltage_fault_state_t post_ow_voltage_fault; /* large, one task only */
        uint32_t restore_tick;
        int ow_result;

        /* While the Rev5 S2N-S15N routing defect exists, use the C path. The
         * accumulator wrapper treats baseline/even/odd as one diagnostic and
         * always performs a normal checked conversion afterward. No open-wire
         * image is ever published as a cell-voltage image. */
        ow_result = accumulator_run_c_open_wire_diagnostic(acc, &ow);
        status = (ow_result == 0) ? HAL_OK : HAL_ERROR;
        restore_tick = osKernelGetTickCount();
        data->adbms_open_wire_next_due_tick = adbms_next_future_due(
            restore_tick, data->adbms_open_wire_next_due_tick,
            ADBMS_OPEN_WIRE_DIAG_PERIOD_MS);
        post_ow_voltage_fault = data->voltage_fault_state;
        voltage_fault_update_at(&post_ow_voltage_fault, acc, restore_tick,
                                adbms_task_uv_load_present(data));
        adbms_task_publish_voltage_state(data,
                                         &post_ow_voltage_fault,
                                         acc);
        taskENTER_CRITICAL();
        data->adbms_last_diag_status = status;
        data->adbms_open_wire_last_path = ow.path;
        data->adbms_open_wire_restore_fault = !ow.restored_normal_c_image;
        data->adbms_last_voltage_scan_ok = ow.restored_normal_c_image;
        if(ow.restored_normal_c_image && acc->voltage_full_updated)
        {
            data->adbms_c_last_valid_tick = restore_tick;
        }
        if(data->adbms_open_wire_diag_count != UINT32_MAX)
        {
            data->adbms_open_wire_diag_count++;
        }
        for(uint8_t ic = 0u; ic < (uint8_t)smb->num_ics; ic++)
        {
            data->adbms_sense_path_open_mask[ic] = ow.cell_fault_mask[ic];
            data->adbms_sense_path_open_sticky_mask[ic] |=
                ow.cell_fault_mask[ic];
        }
        if(status != HAL_OK)
        {
            /* This means electrical sense-path open/incomplete/restore failure.
             * Possible physical causes include the 1 A fuse, harness, cell tab,
             * connector, PCB trace, filter resistor or solder joint. */
            data->adbms_open_wire_fault = true;
        }
        taskEXIT_CRITICAL();
        goto publish_diagnostic_fault;
    }


#if AMS_ENABLE_ADBMS_AUX2_REDUNDANCY
    if(acc->smb_transport_ready && accumulator_final_ring_topology_valid(acc))
    {
        const uint32_t aux2_period_ms =
            1000u / AMS_ADBMS_AUX2_POSITIONS_PER_SECOND;
        const uint32_t now = osKernelGetTickCount();

        if(!data->adbms_aux2_schedule_initialized)
        {
            /* Do not treat boot/recovery time as missed diagnostic work. The
             * first AUX2 position becomes due one normal period after the
             * ring is actually ready. */
            data->adbms_aux2_next_due_tick = now + aux2_period_ms;
            data->adbms_aux2_schedule_initialized = true;
        }
        else if(adbms_tick_due(now, data->adbms_aux2_next_due_tick))
        {
            const uint8_t sensor = data->adbms_aux2_next_sensor;
#if AMS_ENABLE_ADBMS_THERM_OPEN_WIRE_DIAG
            /* A heavily delayed thermistor test wins over AUX2 once; otherwise
             * the faster AUX2 schedule could starve it under sustained load. */
            uint32_t therm_base = data->adbms_therm_ow_last_tick == 0u ?
                data->adbms_diag_coverage_start : data->adbms_therm_ow_last_tick;
            if(smb->therm_phase.pending || (uint32_t)(now - therm_base) >=
                AMS_ADBMS_THERM_OPEN_WIRE_PERIOD_MS + 2000u) goto try_therm_diag;
#endif
            bool forced;
            uint32_t cost = data->adbms_diag_cost_ms[0];
            if(cost < 30u) cost = 30u;
            if(!ams_diag_admit(now, data->adbms_diag_scan_start,
                AMS_ADBMS_TASK_PERIOD_MS, cost, data->adbms_aux2_next_due_tick,
                500u, &forced)) {
                if(data->adbms_diag_deferred[0] != UINT32_MAX) data->adbms_diag_deferred[0]++;
                goto try_therm_diag;
            }
            if(forced && data->adbms_diag_forced[0] != UINT32_MAX) data->adbms_diag_forced[0]++;
            uint32_t started = osKernelGetTickCount();
            HAL_StatusTypeDef aux2_status =
                adbms6830_run_aux2_redundancy(smb, sensor);

            data->adbms_aux2_attempt_tick[sensor] = osKernelGetTickCount();
            uint32_t duration = osKernelGetTickCount() - started;
            if(duration > data->adbms_diag_cost_ms[0]) data->adbms_diag_cost_ms[0] = duration;
            bool completed = smb->aux2_health.valid_mask == adbms_task_expected_ic_mask(smb);
            if(completed) {
                data->adbms_aux2_success_tick[sensor] = osKernelGetTickCount();
                data->adbms_aux2_completed_mask |= 1UL << sensor;
            }
            /* Keep an absolute deadline while skipping elapsed slots. At the
             * 10 Hz vehicle scan and 250 ms target this still gives the desired
             * 300/200 ms cadence in steady state, but a long pause causes only
             * one diagnostic instead of a catch-up burst. */
            data->adbms_aux2_next_due_tick = adbms_next_future_due(
                now, data->adbms_aux2_next_due_tick, aux2_period_ms);
            /* One delayed retry for incomplete transport, then rotate fairly.
             * A completed test reporting disagreement is not retried as a bus error. */
            ams_diag_advance(completed, &data->adbms_diag_retry[0], &data->adbms_aux2_next_sensor);
            if(data->adbms_aux2_diag_count != UINT32_MAX)
            {
                data->adbms_aux2_diag_count++;
            }
            if((aux2_status != HAL_OK) &&
               (data->adbms_aux2_diag_fail_count != UINT32_MAX))
            {
                /* Diagnostic-only until the AUX/AUX2 mismatch threshold is
                 * characterized on the complete mux/NTC network. Primary AUX
                 * temperature safety authority is not silently replaced. */
                data->adbms_aux2_diag_fail_count++;
            }
            /* One intrusive diagnostic per post-acquisition pass. */
            goto publish_diagnostic_fault;
        }
    }
    else
    {
        /* Re-arm from the next genuinely ready epoch. Without this reset, a
         * transport outage accumulates historical deadlines and can produce a
         * prolonged diagnostic burst while the ring is recovering. */
        data->adbms_aux2_schedule_initialized = false;
    }
#endif

#if AMS_ENABLE_ADBMS_AUX2_REDUNDANCY
try_therm_diag:
#endif
    ;
#if AMS_ENABLE_ADBMS_THERM_OPEN_WIRE_DIAG
    if(acc->smb_transport_ready && accumulator_final_ring_topology_valid(acc))
    {
        uint32_t now = osKernelGetTickCount();
        if(smb->therm_phase.pending || (data->adbms_therm_ow_last_tick == 0u) ||
           ((uint32_t)(now - data->adbms_therm_ow_last_tick) >=
            AMS_ADBMS_THERM_OPEN_WIRE_PERIOD_MS))
        {
            uint8_t sensor = data->adbms_therm_ow_next_sensor;
            bool forced;
            uint32_t cost = data->adbms_diag_cost_ms[1];
            if(cost < 35u) cost = 35u; /* one restored stimulus phase, not the full pair */
            uint32_t due = data->adbms_therm_ow_last_tick == 0u ?
                data->adbms_diag_coverage_start :
                data->adbms_therm_ow_last_tick + AMS_ADBMS_THERM_OPEN_WIRE_PERIOD_MS;
            uint32_t compact_cost=data->adbms_therm_compact_cost_ms;
            if(compact_cost<60u) compact_cost=60u;
            bool compact=!smb->therm_phase.pending && ams_diag_admit(now,
                data->adbms_diag_scan_start,AMS_ADBMS_TASK_PERIOD_MS,compact_cost,due,2000u,&forced);
            if(compact) cost=compact_cost;
            if(!ams_diag_admit(now, data->adbms_diag_scan_start,
                AMS_ADBMS_TASK_PERIOD_MS, cost, due, 2000u, &forced)) {
                if(data->adbms_diag_deferred[1] != UINT32_MAX) data->adbms_diag_deferred[1]++;
                goto publish_diagnostic_fault;
            }
            if(forced && data->adbms_diag_forced[1] != UINT32_MAX) data->adbms_diag_forced[1]++;
            uint32_t started = osKernelGetTickCount();
            bool therm_complete;
            uint32_t restore_fail_before=smb->therm_ow_health.config_restore_fail_count;
            HAL_StatusTypeDef therm_ow_status;
            if(compact) {
                therm_complete=true;
                therm_ow_status=adbms6830_run_thermistor_open_wire(smb,sensor);
            } else therm_ow_status=adbms6830_thermistor_open_wire_step(smb, sensor, &therm_complete);
            if(smb->therm_ow_health.config_restore_fail_count!=restore_fail_before) {
                /* Often one garbled reply: the configuration check decides. */
                data->adbms_config_next_due_tick = osKernelGetTickCount();
                data->adbms_last_diag_status=HAL_ERROR;
            }
            data->adbms_therm_attempt_tick[sensor] = osKernelGetTickCount();
            uint32_t duration = osKernelGetTickCount() - started;
            if(compact) {
                if(duration>data->adbms_therm_compact_cost_ms) data->adbms_therm_compact_cost_ms=duration;
            } else if(duration > data->adbms_diag_cost_ms[1]) data->adbms_diag_cost_ms[1] = duration;
            if(!therm_complete) goto publish_diagnostic_fault;
            bool completed = smb->therm_ow_health.valid_mask == adbms_task_expected_ic_mask(smb);
            if(completed) {
                data->adbms_therm_success_tick[sensor] = osKernelGetTickCount();
                data->adbms_therm_completed_mask |= 1UL << sensor;
            }
            data->adbms_therm_ow_last_tick = now;
            ams_diag_advance(completed, &data->adbms_diag_retry[1], &data->adbms_therm_ow_next_sensor);
            if(data->adbms_therm_ow_diag_count != UINT32_MAX)
            {
                data->adbms_therm_ow_diag_count++;
            }
            if((therm_ow_status != HAL_OK) &&
               (data->adbms_therm_ow_diag_fail_count != UINT32_MAX))
            {
                /* Also observational until the stimulated mux/NTC response is
                 * hardware characterized. Never promote the OW-stimulated AUX
                 * sample into the normal temperature image. */
                data->adbms_therm_ow_diag_fail_count++;
            }
            goto publish_diagnostic_fault;
        }
    }
#endif

#if AMS_ENABLE_PERIODIC_S_DIAGNOSTIC && AMS_S_PATH_ECO_VALIDATED
    if(acc->smb_transport_ready && accumulator_final_ring_topology_valid(acc))
    {
        uint32_t now = osKernelGetTickCount();
        if((data->adbms_s_diag_last_tick == 0u) ||
           ((uint32_t)(now - data->adbms_s_diag_last_tick) >=
            AMS_ADBMS_S_DIAGNOSTIC_PERIOD_MS))
        {
            HAL_StatusTypeDef s_status = adbms6830_run_s_periodic_diagnostic(smb);
            data->adbms_s_diag_last_tick = now;
            if(s_status != HAL_OK)
            {
                /* Once the S hardware ECO is explicitly validated and this
                 * feature is enabled, failed redundancy/open-wire coverage is
                 * a real measurement-path diagnostic fault. */
                data->adbms_open_wire_fault = true;
                data->adbms_last_diag_status = s_status;
            }
        }
    }
#endif

publish_diagnostic_fault:
    taskENTER_CRITICAL();
    data->adbms_diag_fault = adbms_task_diag_fault_from_components(data);
    taskEXIT_CRITICAL();
}
