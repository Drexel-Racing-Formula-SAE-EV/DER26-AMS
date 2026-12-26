/*
 * adbms_sim.c
 * Author: Mahad Faisal* (2026)
 *
 * What the simulator build does in place of the cell chips, see adbms_sim.h.
 */
#include "app/tasks/adbms_sim.h"

#include <string.h>

void adbms_sim_read_temps(app_data_t *data)
{
    accumulator_hil_refresh_update_masks(&data->acc, osKernelGetTickCount(),
                                         AMS_HIL_ADBMS_IMAGE_TIMEOUT_MS);
}

void adbms_sim_read_cells(app_data_t *data)
{
    adbms_sim_read_temps(data);
    data->adbms_voltage_scan_attempted = true;
    data->adbms_last_voltage_scan_ok = data->acc.voltage_full_updated;
}

void adbms_sim_diagnostics(app_data_t *data)
{
    taskENTER_CRITICAL();
    data->adbms_config_fault = false;
    data->adbms_status_fault = false;
    data->adbms_open_wire_fault = false;
    data->adbms_open_wire_restore_fault = false;
    memset(data->adbms_sense_path_open_mask, 0,
           sizeof(data->adbms_sense_path_open_mask));
    data->adbms_balance_write_fault = false;
    /* In ADBMS-image HIL mode, CAN is the measurement transport. Do not
     * clear a CAN bus-off/recovery-pending condition inside the ADBMS task
     * just because the last injected image has not aged out yet. */
    data->adbms_diag_fault = (data->can_busoff_fault || data->can_recover_pending);
    data->adbms_last_diag_status = data->adbms_diag_fault ? CELL_ERROR : CELL_OK;
    taskEXIT_CRITICAL();
}

uint16_t adbms_sim_authority_mask(const app_data_t *data, uint16_t expected_cell_count)
{
    uint16_t mask = 0u;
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
}

uint16_t adbms_sim_fault_mask(const app_data_t *data)
{
    uint16_t mask = 0u;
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
}
