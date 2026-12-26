/*
 * accumulator_balance.c
 *
 *  Created on: Feb 1, 2024
 *      Author: Mahad Faisal* (current implementation, 2026)
 *      First version by: Cole Bardin
 *
 * Cell balancing: shadow, plan, set, emergency inhibit and requalify.
 */

#include "logic/cells/accumulator.h"
#include <string.h>

bool accumulator_balance_shadow_active(const accumulator_t *dev)
{
    if(dev == NULL)
    {
        return false;
    }

    uint8_t ic_count = accumulator_configured_smb_count(dev);
    const adbms6830_asic *smb_ics = (dev->smb.ics != NULL) ?
                                      dev->smb.ics : dev->smb_ics;

    for(uint8_t ic = 0u; ic < ic_count; ic++)
    {
        if(smb_ics[ic].tx_cfgb.dcc != 0u)
        {
            return true;
        }
        for(uint8_t cell = 0u; cell < PWMA; cell++)
        {
            if(smb_ics[ic].PwmA.pwma[cell] != 0u)
            {
                return true;
            }
        }
        for(uint8_t cell = 0u; cell < PWMB; cell++)
        {
            if(smb_ics[ic].PwmB.pwmb[cell] != 0u)
            {
                return true;
            }
        }
    }

    return false;
}

uint16_t accumulator_balance_shadow_mask(const accumulator_t *dev, uint8_t seg)
{
    if(dev == NULL)
    {
        return 0u;
    }

    uint8_t ic_count = accumulator_configured_smb_count(dev);
    if(seg >= ic_count)
    {
        return 0u;
    }

    const adbms6830_asic *smb_ics = (dev->smb.ics != NULL) ?
                                      dev->smb.ics : dev->smb_ics;
    uint16_t mask = (uint16_t)(smb_ics[seg].tx_cfgb.dcc & 0x7FFFu);
    for(uint8_t cell = 0u; cell < NCELLS; cell++)
    {
        uint8_t duty = (cell < PWMA) ? smb_ics[seg].PwmA.pwma[cell] :
                       smb_ics[seg].PwmB.pwmb[cell - PWMA];
        if(duty != 0u)
        {
            mask |= (uint16_t)(1u << cell);
        }
    }
    return mask;
}

bool accumulator_plan_balance(const accumulator_t *dev,
                              uint16_t planned_mask[NSMBS])
{
    if(planned_mask == NULL)
    {
        return false;
    }

    memset(planned_mask, 0, sizeof(uint16_t) * NSMBS);

    if((dev == NULL) || !dev->smb_ready ||
       !accumulator_final_ring_topology_valid(dev) ||
       !dev->voltage_full_usable || (dev->min_voltage_mv == 0u))
    {
        return false;
    }

    uint8_t ic_count = accumulator_configured_smb_count(dev);

    for(uint8_t ic = 0; ic < ic_count; ic++)
    {
        uint16_t cohort_min_mv = UINT16_MAX;
        uint8_t balance_count = 0u;

        for(uint8_t cell = 0; cell < NCELLS; cell++)
        {
            if(!accumulator_cell_voltage_usable(dev, ic, cell))
            {
                continue;
            }

            uint16_t cell_mv = dev->cell_voltage_mv[ic][cell];
            if((cell_mv >= BALANCE_START_MV) && (cell_mv < cohort_min_mv))
            {
                cohort_min_mv = cell_mv;
            }
        }

        if(cohort_min_mv == UINT16_MAX)
        {
            continue;
        }

        for(uint8_t cell = 0; cell < NCELLS; cell++)
        {
            if(!accumulator_cell_voltage_usable(dev, ic, cell))
            {
                continue;
            }

            uint16_t cell_mv = dev->cell_voltage_mv[ic][cell];
            if((cell_mv >= BALANCE_START_MV) &&
			   (cell_mv > cohort_min_mv) &&
			   ((uint16_t)(cell_mv - cohort_min_mv) > BALANCE_ON_DELTA_MV) &&
               (balance_count < BALANCE_MAX_CELLS_PER_SEG))
            {
                planned_mask[ic] |= (uint16_t)(1u << cell);
                balance_count++;
            }
        }
    }

    return true;
}

int accumulator_set_balance(accumulator_t *dev)
{
    uint16_t planned_mask[NSMBS] = {0u};

    if((dev == NULL) || !dev->smb_transport_ready ||
       !accumulator_final_ring_topology_valid(dev) ||
       !accumulator_plan_balance(dev, planned_mask))
    {
        return -1;
    }

    bool any_balance_requested = false;
    for(uint8_t ic = 0u; ic < NSMBS; ic++)
    {
        if(planned_mask[ic] != 0u)
        {
            any_balance_requested = true;
            break;
        }
    }

    /* A zero-cell plan is not a reason to expose the Sx switches. Keep the
     * verified durable-zero state if it is already established; otherwise
     * establish it once with MUTE + DCC/PWM zero/readback. This also prevents
     * a charge scan with no balancing demand from clearing the BMS_OK
     * durable-zero qualification merely because UNMUTE succeeded. */
    if(!any_balance_requested)
    {
        if(dev->balance.muted &&
           dev->balance.off_checked)
        {
            dev->balance.on = false;
            dev->last_balance_inhibit_reason =
                (uint8_t)ACCUMULATOR_BALANCE_INHIBIT_NONE;
            return 0;
        }
        return accumulator_emergency_balance_inhibit(
            dev, ACCUMULATOR_BALANCE_INHIBIT_NONE);
    }

    dev->last_balance_inhibit_reason = (uint8_t)ACCUMULATOR_BALANCE_INHIBIT_NONE;
    if(cell_set_balancing(&dev->smb, planned_mask, BALANCE_PWM_DUTY, &dev->balance) == CELL_OK)
    {
        return 0;
    }
    dev->last_balance_inhibit_reason = (uint8_t)ACCUMULATOR_BALANCE_INHIBIT_WRITE_FAILURE;
    return -1;
}

int accumulator_emergency_balance_inhibit(
    accumulator_t *dev,
    accumulator_balance_inhibit_reason_t reason)
{
    if(dev == NULL)
    {
        return -1;
    }

    /* Emergency inhibition is allowed before POST/readiness. Requiring the
     * measurement baseline here creates a bootstrap deadlock after POST
     * failure. Timer/topology integrity and checked hardware readback still
     * apply; this operation never grants measurement or balancing authority. */
    dev->balance.muted = false;
    dev->balance.off_checked = false;
    dev->balance.on = false;
    dev->last_balance_inhibit_reason = (uint8_t)reason;
    if(!dev->delay_timer_ready || !accumulator_final_ring_topology_valid(dev))
    {
        return -1;
    }

    return cell_stop_balancing(&dev->smb, &dev->balance) == CELL_OK ? 0 : -1;
}

int accumulator_balance_requalify_and_unmute(accumulator_t *dev)
{
    if((dev == NULL) || !dev->smb_transport_ready ||
       !accumulator_final_ring_topology_valid(dev))
    {
        return -1;
    }

    /* The caller owns policy qualification; the library owns the final hardware proof. */
    return cell_resume_balancing(&dev->smb, &dev->balance) == CELL_OK ? 0 : -1;
}

int accumulator_clear_balance(accumulator_t *dev)
{
    return accumulator_emergency_balance_inhibit(
        dev, ACCUMULATOR_BALANCE_INHIBIT_USER);
}
