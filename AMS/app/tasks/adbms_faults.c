/*
 * adbms_faults.c
 *
 *  Created on: June 3, 2025
 *      Author: Mahad Faisal* (current implementation, 2026)
 *      First version by: Cole Bardin
 *
 * Cell voltage authority, diagnostic reason bits and fault classification.
 */

#include "app/tasks/adbms_task_internal.h"

/* Authority ages are deliberately wider than the nominal diagnostic period,
 * but finite: a surviving old register snapshot must not remain authoritative
 * forever if the periodic diagnostic path stops updating. */
#define ADBMS_STATUS_AUTH_MAX_AGE_MS            2500u
#define ADBMS_CONFIG_AUTH_MAX_AGE_MS           13000u
#define ADBMS_IDENTITY_AUTH_MAX_AGE_MS           2500u

#define ADBMS_LIFECYCLE_COMMON_BLOCKERS ( \
    AMS_ADBMS_FAULT_COMMUNICATION | \
    AMS_ADBMS_FAULT_PEC | \
    AMS_ADBMS_FAULT_COMMAND_COUNTER | \
    AMS_ADBMS_FAULT_CONFIG_READBACK | \
    AMS_ADBMS_FAULT_REFERENCE | \
    AMS_ADBMS_FAULT_CELL_DATA_STALE | \
    AMS_ADBMS_FAULT_OPEN_WIRE | \
    AMS_ADBMS_FAULT_BALANCE_WRITE | \
    AMS_ADBMS_FAULT_STATUS | \
    AMS_ADBMS_FAULT_IDENTITY | \
    AMS_ADBMS_FAULT_C_DATA_INVALID | \
    AMS_ADBMS_FAULT_TOPOLOGY | \
    AMS_ADBMS_FAULT_DEVICE_RESET)

#if AMS_VOLTAGE_MODE == AMS_VOLTAGE_MODE_REDUNDANT_CS
#define ADBMS_LIFECYCLE_BLOCKERS \
    (ADBMS_LIFECYCLE_COMMON_BLOCKERS | AMS_ADBMS_FAULT_S_REDUNDANCY)
#else
#define ADBMS_LIFECYCLE_BLOCKERS ADBMS_LIFECYCLE_COMMON_BLOCKERS
#endif

static uint16_t adbms_task_compute_c_authority(const app_data_t *data)
{
    const adbms6830_driver_t *smb;
    const adbms6830_diag_health_t *health;
    uint16_t mask = 0u;
    uint16_t expected_ic_mask;
    uint16_t expected_cell_count;
    uint32_t now;

    if(data == NULL)
    {
        return 0u;
    }

    smb = &data->acc.smb;
    health = adbms6830_diag_health_get(smb);
    now = osKernelGetTickCount();
    expected_ic_mask = adbms_task_expected_ic_mask(smb);
    expected_cell_count = accumulator_required_cell_count();

#if AMS_HIL_REPLACE_ADBMS
    /* The HIL image has no physical ADBMS PEC, command counter, configuration,
     * reference or SID registers. A fresh, accepted CAN image satisfies those
     * not-applicable transport-contract checks; the same C-code/range/slew/
     * freshness and topology gates remain real. */
    if(data->adbms_last_voltage_scan_ok &&
       !data->can_busoff_fault && !data->can_recover_pending)
    {
        mask |= AMS_ADBMS_C_AUTH_TRANSPORT |
                AMS_ADBMS_C_AUTH_PEC |
                AMS_ADBMS_C_AUTH_COUNTER |
                AMS_ADBMS_C_AUTH_CONFIG |
                AMS_ADBMS_C_AUTH_REFERENCE |
                AMS_ADBMS_C_AUTH_IDENTITY;
    }
    if(data->acc.voltage_full_updated &&
       (data->voltage_updated_cell_count == expected_cell_count))
    {
        mask |= AMS_ADBMS_C_AUTH_CODES;
    }
    if((data->voltage_usable_cell_count == expected_cell_count) &&
       !data->voltage_read_fault)
    {
        mask |= AMS_ADBMS_C_AUTH_RANGE;
    }
    if(data->voltage_jump_cell_count == 0u)
    {
        mask |= AMS_ADBMS_C_AUTH_SLEW;
    }
    if((data->voltage_stale_cell_count == 0u) &&
       data->acc.voltage_full_usable)
    {
        mask |= AMS_ADBMS_C_AUTH_FRESH;
    }
    if(accumulator_final_ring_topology_valid(&data->acc))
    {
        mask |= AMS_ADBMS_C_AUTH_TOPOLOGY;
    }
    return mask;
#endif

    if(data->adbms_voltage_scan_attempted && data->adbms_last_voltage_scan_ok)
    {
        mask |= AMS_ADBMS_C_AUTH_TRANSPORT;
    }
    if(data->adbms_last_voltage_scan_ok &&
       (data->voltage_pec_fail_cell_count == 0u))
    {
        mask |= AMS_ADBMS_C_AUTH_PEC;
    }
    if(data->adbms_last_voltage_scan_ok &&
       (health != NULL) &&
       (health->last_cmd_counter_mismatch_mask == 0u))
    {
        mask |= AMS_ADBMS_C_AUTH_COUNTER;
    }
    if(data->acc.voltage_full_updated &&
       (data->voltage_updated_cell_count == expected_cell_count))
    {
        mask |= AMS_ADBMS_C_AUTH_CODES;
    }
    if((data->voltage_usable_cell_count == expected_cell_count) &&
       !data->voltage_read_fault)
    {
        mask |= AMS_ADBMS_C_AUTH_RANGE;
    }
    if(data->voltage_jump_cell_count == 0u)
    {
        mask |= AMS_ADBMS_C_AUTH_SLEW;
    }
    if((data->voltage_stale_cell_count == 0u) &&
       data->acc.voltage_full_usable)
    {
        mask |= AMS_ADBMS_C_AUTH_FRESH;
    }
    if(!data->adbms_config_fault &&
       (data->adbms_config_last_valid_tick != 0u) &&
       ((now - data->adbms_config_last_valid_tick) <=
        ADBMS_CONFIG_AUTH_MAX_AGE_MS) &&
       (data->adbms_config_expected_fingerprint != 0u) &&
       (data->adbms_config_expected_fingerprint ==
        data->adbms_config_readback_fingerprint))
    {
        mask |= AMS_ADBMS_C_AUTH_CONFIG;
    }
    if((health != NULL) &&
       (data->adbms_status_last_valid_tick != 0u) &&
       ((now - data->adbms_status_last_valid_tick) <=
        ADBMS_STATUS_AUTH_MAX_AGE_MS) &&
       ((health->reference_invalid_ic_mask |
         health->reference_fault_ic_mask) == 0u))
    {
        mask |= AMS_ADBMS_C_AUTH_REFERENCE;
    }
    if((health != NULL) && (expected_ic_mask != 0u) &&
       (data->adbms_identity_last_valid_tick != 0u) &&
       ((now - data->adbms_identity_last_valid_tick) <=
        ADBMS_IDENTITY_AUTH_MAX_AGE_MS) &&
       ((health->sid_valid_ic_mask & expected_ic_mask) == expected_ic_mask) &&
       ((health->sid_identity_mismatch_ic_mask & expected_ic_mask) == 0u))
    {
        mask |= AMS_ADBMS_C_AUTH_IDENTITY;
    }
    if(accumulator_final_ring_topology_valid(&data->acc))
    {
        mask |= AMS_ADBMS_C_AUTH_TOPOLOGY;
    }

    return mask;
}

uint16_t adbms_task_diag_reason_bits(const app_data_t *data)
{
    uint16_t reason = 0u;

    if(data == NULL)
    {
        return reason;
    }

    if(data->adbms_config_fault)
    {
        reason |= 0x0001u;
    }
    if(data->adbms_status_fault)
    {
        reason |= 0x0002u;
    }
    if(data->adbms_open_wire_fault)
    {
        reason |= 0x0004u;
    }
    if(data->adbms_balance_write_fault)
    {
        reason |= 0x0008u;
    }

    return reason;
}

static uint16_t adbms_task_fault_active_mask(const app_data_t *data)
{
    uint16_t mask = 0u;
    const adbms6830_diag_health_t *health;
    const adbms6830_driver_t *smb;
    uint16_t expected_ic_mask = 0u;
    uint16_t expected_cell_count;
    uint32_t now;

    if(data == NULL)
    {
        return AMS_ADBMS_FAULT_TOPOLOGY;
    }

    smb = &data->acc.smb;
    health = adbms6830_diag_health_get(smb);
    now = osKernelGetTickCount();
    if((smb->num_ics > 0) &&
       (smb->num_ics <= (int)ADBMS6830_MAX_TRACKED_ICS))
    {
        expected_ic_mask = (uint16_t)((1u << (uint8_t)smb->num_ics) - 1u);
    }
    expected_cell_count = accumulator_required_cell_count();

#if AMS_HIL_REPLACE_ADBMS
    /* In CAN-fed HIL there is no physical ADBMS chain to classify.  Preserve
     * the same mask vocabulary, but derive it only from injected-image
     * freshness and the CAN transport. */
    if(data->can_busoff_fault || data->can_recover_pending ||
       !data->adbms_last_voltage_scan_ok)
    {
        mask |= AMS_ADBMS_FAULT_COMMUNICATION;
    }
    if(!data->acc.voltage_full_updated ||
       (data->voltage_updated_cell_count == 0u))
    {
        mask |= AMS_ADBMS_FAULT_C_DATA_INVALID;
    }
    if(data->voltage_stale_cell_count != 0u)
    {
        mask |= AMS_ADBMS_FAULT_CELL_DATA_STALE;
    }
    if(!data->temp_valid || data->temp_read_fault)
    {
        mask |= AMS_ADBMS_FAULT_TEMP_UNAVAILABLE;
    }
    return mask;
#endif

    if(!accumulator_final_ring_topology_valid(&data->acc) ||
       (expected_ic_mask == 0u))
    {
        mask |= AMS_ADBMS_FAULT_TOPOLOGY;
    }
    if(data->adbms_voltage_scan_attempted &&
       !data->adbms_last_voltage_scan_ok)
    {
        mask |= AMS_ADBMS_FAULT_COMMUNICATION;
    }
    if(data->adbms_config_fault ||
       ((data->adbms_config_last_valid_tick != 0u) &&
        ((now - data->adbms_config_last_valid_tick) >
         ADBMS_CONFIG_AUTH_MAX_AGE_MS)))
    {
        mask |= AMS_ADBMS_FAULT_CONFIG_READBACK;
    }
    if((data->adbms_status_last_valid_tick != 0u) &&
       ((now - data->adbms_status_last_valid_tick) >
        ADBMS_STATUS_AUTH_MAX_AGE_MS))
    {
        mask |= AMS_ADBMS_FAULT_STATUS;
    }
    if((data->adbms_identity_last_valid_tick != 0u) &&
       ((now - data->adbms_identity_last_valid_tick) >
        ADBMS_IDENTITY_AUTH_MAX_AGE_MS))
    {
        mask |= AMS_ADBMS_FAULT_IDENTITY;
    }
    if(data->adbms_open_wire_fault)
    {
        mask |= AMS_ADBMS_FAULT_OPEN_WIRE;
    }
    if(data->adbms_balance_write_fault)
    {
        mask |= AMS_ADBMS_FAULT_BALANCE_WRITE;
    }
    if(!data->temp_valid || data->temp_read_fault)
    {
        mask |= AMS_ADBMS_FAULT_TEMP_UNAVAILABLE;
    }
    if(data->voltage_stale_cell_count != 0u)
    {
        mask |= AMS_ADBMS_FAULT_CELL_DATA_STALE;
    }
    if(!data->acc.voltage_full_updated ||
       (data->voltage_updated_cell_count < expected_cell_count))
    {
        mask |= AMS_ADBMS_FAULT_C_DATA_INVALID;
    }

    if(health != NULL)
    {
        if(health->last_pec_fail_mask != 0u)
        {
            mask |= AMS_ADBMS_FAULT_PEC;
        }
        if(health->last_cmd_counter_mismatch_mask != 0u)
        {
            mask |= AMS_ADBMS_FAULT_COMMAND_COUNTER;
        }
        if(health->unexpected_counter_reset_mask != 0u)
        {
            mask |= AMS_ADBMS_FAULT_DEVICE_RESET;
        }
        if((health->config_mismatch_mask |
            health->config_write_guard_fault_mask) != 0u)
        {
            mask |= AMS_ADBMS_FAULT_CONFIG_READBACK;
        }
        if((health->reference_invalid_ic_mask |
            health->reference_fault_ic_mask) != 0u)
        {
            mask |= AMS_ADBMS_FAULT_REFERENCE;
        }
        if(health->cs_fault_ic_mask != 0u)
        {
            mask |= AMS_ADBMS_FAULT_S_REDUNDANCY;
        }
        if((health->status_invalid_ic_mask |
            health->supply_flag_fault_ic_mask |
            health->memory_fault_ic_mask |
            health->digital_fault_ic_mask |
            health->oscillator_counter_fault_ic_mask) != 0u)
        {
            mask |= AMS_ADBMS_FAULT_STATUS;
        }
        if(((health->sid_valid_ic_mask & expected_ic_mask) != expected_ic_mask) ||
           ((health->sid_identity_mismatch_ic_mask & expected_ic_mask) != 0u))
        {
            mask |= AMS_ADBMS_FAULT_IDENTITY;
        }
    }

#if AMS_VOLTAGE_MODE == AMS_VOLTAGE_MODE_C_ONLY_MVP
    mask |= AMS_ADBMS_FAULT_VOLTAGE_DEGRADED;
#endif
#if AMS_ENABLE_ADBMS_FAULT_INJECTION
    mask |= data->adbms_fault_injection_mask;
#endif
    return mask;
}

void adbms_task_update_fault_classification(app_data_t *data)
{
    uint16_t active;
    uint16_t previous_active;
    uint16_t new_bits;
    uint16_t cleared_bits;
    uint16_t latched_after;
    uint16_t c_authority;
    uint16_t reset_mask = 0u;
    uint32_t driver_reset_total;
    uint32_t driver_reset_seen;
    uint32_t reset_delta;
    uint32_t previous_reset_total;
    uint32_t updated_reset_total;
    uint32_t now;
    bool log_fault_change = false;
    bool log_recovery = false;
    bool log_device_reset = false;
    ams_adbms_state_t next_state;
    ams_adbms_state_reason_t state_reason;

    if(data == NULL)
    {
        return;
    }

    now = osKernelGetTickCount();
    taskENTER_CRITICAL();
    previous_reset_total = data->adbms_device_reset_count;
    driver_reset_seen = data->adbms_device_reset_driver_count_seen;
    taskEXIT_CRITICAL();

    active = adbms_task_fault_active_mask(data);
    c_authority = adbms_task_compute_c_authority(data);
    driver_reset_total = adbms_task_device_reset_total(&data->acc.smb,
                                                       &reset_mask);
    /* The service-level diagnostic counter can be cleared independently of
     * the application.  Accumulate deltas so the application-level count is
     * monotonic across a diagnostic clear and still recognizes the first new
     * reset after that clear. */
    reset_delta = (driver_reset_total >= driver_reset_seen) ?
                  (driver_reset_total - driver_reset_seen) :
                  driver_reset_total;
    updated_reset_total = previous_reset_total;
    if(UINT32_MAX - updated_reset_total < reset_delta)
    {
        updated_reset_total = UINT32_MAX;
    }
    else
    {
        updated_reset_total += reset_delta;
    }
    if(reset_delta != 0u)
    {
        /* A later checked read can legitimately clear the driver's current
         * per-transaction reset mask before classification runs. Preserve the
         * newly observed reset for this scan using the accumulated counter. */
        active |= AMS_ADBMS_FAULT_DEVICE_RESET;
    }

    taskENTER_CRITICAL();
    previous_active = data->adbms_fault_active_mask;
    new_bits = (uint16_t)(active & (uint16_t)~previous_active);
    cleared_bits = (uint16_t)(previous_active & (uint16_t)~active);

    data->adbms_fault_active_mask = active;
#if AMS_BUILD_PROFILE == AMS_PROFILE_CHARGE_REVIEW
    if((active & ADBMS_LIFECYCLE_BLOCKERS) != 0u || reset_delta != 0u)
        data->charge_open_wire_passed = false;
#endif
    data->adbms_fault_latched_mask |= active;
    latched_after = data->adbms_fault_latched_mask;
    data->adbms_c_authority_mask = c_authority;
    data->adbms_c_authority_valid =
        ((c_authority & AMS_ADBMS_C_AUTH_REQUIRED_MASK) ==
         AMS_ADBMS_C_AUTH_REQUIRED_MASK);

    if((new_bits | cleared_bits) != 0u)
    {
        if(data->adbms_fault_transition_count != UINT32_MAX)
        {
            data->adbms_fault_transition_count++;
        }
        log_fault_change = true;
    }

    if((new_bits & (uint16_t)~AMS_ADBMS_FAULT_VOLTAGE_DEGRADED) != 0u)
    {
        uint16_t first_candidates =
            (uint16_t)(new_bits & (uint16_t)~AMS_ADBMS_FAULT_VOLTAGE_DEGRADED);
        if(data->adbms_first_fault_mask == 0u)
        {
            data->adbms_first_fault_mask = first_candidates;
            data->adbms_first_fault_tick = now;
        }
        data->adbms_last_fault_tick = now;
    }

    if(((previous_active & ADBMS_LIFECYCLE_BLOCKERS) != 0u) &&
       ((active & ADBMS_LIFECYCLE_BLOCKERS) == 0u))
    {
        data->adbms_last_recovery_tick = now;
        log_recovery = true;
    }

    data->adbms_device_reset_count = updated_reset_total;
    data->adbms_device_reset_driver_count_seen = driver_reset_total;
    if(reset_delta != 0u)
    {
        data->adbms_last_device_reset_mask = reset_mask;
    }
    log_device_reset = (reset_delta != 0u);
    /* adbms_recovery.c already decided; this covers resets seen elsewhere. */
    if(log_device_reset && !data->chip_recovery.unclassified)
    {
#if !(AMS_ENABLE_APM_2950 || AMS_HIL_REPLACE_ADBMS)
        /* That chip lost its configuration. */
        data->adbms_chain_restart_needed = true;
#endif
        data->adbms_diag_fault = true;
        data->adbms_last_diag_status = HAL_ERROR;
    }
    data->chip_recovery.unclassified = false;

#if AMS_VOLTAGE_MODE == AMS_VOLTAGE_MODE_C_ONLY_MVP
    data->adbms_voltage_redundancy_degraded = true;
#else
    data->adbms_voltage_redundancy_degraded = false;
#endif

#if AMS_ENABLE_ADBMS_FAULT_INJECTION
    if(data->adbms_fault_injection_mask != 0u)
    {
        data->adbms_diag_fault = true;
        data->adbms_last_diag_status = HAL_ERROR;
    }
#endif

    if((active & ADBMS_LIFECYCLE_BLOCKERS) != 0u)
    {
        next_state = AMS_ADBMS_STATE_FAULTED;
        state_reason = AMS_ADBMS_STATE_REASON_FAULT_ACTIVE;
    }
    else if(!data->acc.smb_ready)
    {
        next_state = AMS_ADBMS_STATE_WAKING;
        state_reason = AMS_ADBMS_STATE_REASON_SCAN_BEGIN;
    }
    else if(data->adbms_c_authority_valid)
    {
#if AMS_VOLTAGE_MODE == AMS_VOLTAGE_MODE_C_ONLY_MVP
        next_state = AMS_ADBMS_STATE_READY_C_ONLY_DEGRADED;
#else
        next_state = (data->voltage_valid && !data->voltage_read_fault) ?
                     AMS_ADBMS_STATE_READY_REDUNDANT :
                     AMS_ADBMS_STATE_MEASURING;
#endif
        state_reason = AMS_ADBMS_STATE_REASON_MEASUREMENT_OK;
    }
    else
    {
        next_state = AMS_ADBMS_STATE_MEASURING;
        state_reason = AMS_ADBMS_STATE_REASON_SCAN_BEGIN;
    }
    taskEXIT_CRITICAL();

    if(log_fault_change)
    {
        ams_fault_log_event(AMS_FAULT_LOG_ADBMS_FAULT_CHANGE,
                            new_bits,
                            active,
                            (((uint32_t)cleared_bits) << 16u) | latched_after);
    }
    if(log_recovery)
    {
        ams_fault_log_event(AMS_FAULT_LOG_ADBMS_FAULT_CHANGE,
                            0u,
                            active,
                            cleared_bits);
    }
    if(log_device_reset)
    {
        ams_fault_log_event(AMS_FAULT_LOG_ADBMS_DEVICE_RESET,
                            reset_mask,
                            updated_reset_total,
                            previous_reset_total);
    }

    ams_adbms_transition_state(data, next_state, state_reason, now);
}
