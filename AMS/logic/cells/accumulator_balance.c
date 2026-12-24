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

static void accumulator_clear_balance_shadow(adbms6830_asic *ic)
{
    if(ic == NULL)
    {
        return;
    }

    /* Balancing policy owns only DCC/PWM.  The ADBMS6830 discharge timer is a
     * separate feature and must never be armed implicitly by a clear/apply
     * helper. */
    ic->tx_cfgb.dcc = 0u;
    memset(ic->PwmA.pwma, 0, sizeof(ic->PwmA.pwma));
    memset(ic->PwmB.pwmb, 0, sizeof(ic->PwmB.pwmb));
}

static void accumulator_set_balance_pwm_cell(adbms6830_asic *ic, uint8_t cell, uint8_t duty)
{
    if((ic == NULL) || (cell >= CELL))
    {
        return;
    }

    if(cell < PWMA)
    {
        ic->PwmA.pwma[cell] = (uint8_t)(duty & 0x0Fu);
    }
    else
    {
        uint8_t pwmb_index = (uint8_t)(cell - PWMA);
        if(pwmb_index < PWMB)
        {
            ic->PwmB.pwmb[pwmb_index] = (uint8_t)(duty & 0x0Fu);
        }
    }
}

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

/* Caller owns the ADBMS SPI lock.  This is intentionally best-effort: the
 * original write/readback error remains the reported result, but every failed
 * balance transaction still gets an immediate second attempt to command all
 * discharge paths off. */
static void accumulator_best_effort_clear_balance_locked(adbms6830_driver_t *smb,
                                                          adbms6830_asic *smb_ics,
                                                          uint8_t ic_count)
{
    if((smb == NULL) || (smb_ics == NULL))
    {
        return;
    }

    for(uint8_t ic = 0u; ic < ic_count; ic++)
    {
        accumulator_clear_balance_shadow(&smb_ics[ic]);
    }

    adbms6830_disable_discharge_timer_shadow(smb);
    (void)adbms6830_wrcfgb_checked_reason(
        smb, ADBMS6830_CFGB_WRITE_BALANCE_RECOVERY);
    (void)adbms6830_write_pwm_checked(smb);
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
        if(dev->last_balance_mute_ok &&
           dev->last_balance_durable_zero_verified)
        {
            dev->last_balance_unmute_ok = false;
            dev->last_balance_inhibit_reason =
                (uint8_t)ACCUMULATOR_BALANCE_INHIBIT_NONE;
            return 0;
        }
        return accumulator_emergency_balance_inhibit(
            dev, ACCUMULATOR_BALANCE_INHIBIT_NONE);
    }

    adbms6830_driver_t *smb = &dev->smb;
    adbms6830_asic *smb_ics = (smb->ics != NULL) ? smb->ics : dev->smb_ics;
    uint8_t ic_count = accumulator_configured_smb_count(dev);
    HAL_StatusTypeDef mute_status = HAL_ERROR;
    HAL_StatusTypeDef cfg_status = HAL_ERROR;
    HAL_StatusTypeDef pwm_status = HAL_ERROR;
    HAL_StatusTypeDef verify_status = HAL_ERROR;
    HAL_StatusTypeDef unmute_status = HAL_ERROR;
    int result = -1;

    dev->last_balance_mute_ok = false;
    dev->last_balance_durable_zero_verified = false;
    dev->last_balance_unmute_ok = false;
    dev->last_balance_inhibit_reason = (uint8_t)ACCUMULATOR_BALANCE_INHIBIT_NONE;

    adbms_spi_lock();

    /* Program a new balance plan only while discharge is muted.  This avoids
     * exposing a partially written CFGB/PWM image on the physical switches. */
    mute_status = adbms6830_mute_checked(smb);
    dev->last_balance_mute_ok = (mute_status == HAL_OK);
    if(mute_status == HAL_OK)
    {
        /* Applying balance owns only DCC/PWM.  It must not silently rewrite
         * the separate discharge-timer policy. */
        for(uint8_t ic = 0u; ic < ic_count; ic++)
        {
            accumulator_clear_balance_shadow(&smb_ics[ic]);
            for(uint8_t cell = 0u; cell < NCELLS; cell++)
            {
                if((planned_mask[ic] & (uint16_t)(1u << cell)) != 0u)
                {
                    accumulator_set_balance_pwm_cell(&smb_ics[ic],
                                                      cell,
                                                      BALANCE_PWM_DUTY);
                }
            }
        }

        cfg_status = adbms6830_wrcfgb_checked_reason(
            smb, ADBMS6830_CFGB_WRITE_BALANCE_APPLY);
        if(cfg_status == HAL_OK)
        {
            pwm_status = adbms6830_write_pwm_checked(smb);
        }
        if((cfg_status == HAL_OK) && (pwm_status == HAL_OK))
        {
            verify_status = adbms6830_verify_balance_readback(smb);
        }

        if((cfg_status == HAL_OK) && (pwm_status == HAL_OK) &&
           (verify_status == HAL_OK))
        {
            /* Only a completely written/read-back plan is eligible to become
             * physically active.  UNMUTE is deliberately the final bus action. */
            unmute_status = adbms6830_unmute_checked(smb);
            dev->last_balance_unmute_ok = (unmute_status == HAL_OK);
            if(unmute_status == HAL_OK)
            {
                result = 0;
            }
        }
    }

    if(result != 0)
    {
        /* Keep or re-establish the fast inhibit, then force the durable state
         * back to DCC/PWM zero.  Do not leave a latent nonzero plan underneath
         * MUTE after any failed apply/unmute transaction. */
        (void)adbms6830_mute_checked(smb);
        accumulator_best_effort_clear_balance_locked(smb, smb_ics, ic_count);
        dev->last_balance_inhibit_reason =
            (uint8_t)ACCUMULATOR_BALANCE_INHIBIT_WRITE_FAILURE;
    }

    adbms_spi_unlock();
    return result;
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
    dev->last_balance_mute_ok = false;
    dev->last_balance_durable_zero_verified = false;
    dev->last_balance_unmute_ok = false;
    dev->last_balance_inhibit_reason = (uint8_t)reason;
    if(!dev->delay_timer_ready || !accumulator_final_ring_topology_valid(dev))
    {
        return -1;
    }

    adbms6830_driver_t *smb = &dev->smb;
    adbms6830_asic *smb_ics = (smb->ics != NULL) ? smb->ics : dev->smb_ics;
    uint8_t ic_count = accumulator_configured_smb_count(dev);
    HAL_StatusTypeDef mute_status;
    HAL_StatusTypeDef cfg_status;
    HAL_StatusTypeDef pwm_status;
    HAL_StatusTypeDef verify_status = HAL_ERROR;
    bool session_owned = false;

    adbms_spi_lock();
    const bool previous_inhibit_in_progress = smb->balance_inhibit_in_progress;
    smb->balance_inhibit_in_progress = true;
    /* A newly queued fail-low request cannot cancel the fail-low transaction
     * already fulfilling it. Interrupts/tasks still run during all waits. */

    /* Failed session opening does not skip the checked safety actions. */
    (void)adbms6830_transaction_session_begin(smb, &session_owned);
    /* Stage 1: fastest ASIC-native discharge inhibit. */
    mute_status = adbms6830_mute_checked(smb);
    dev->last_balance_mute_ok = (mute_status == HAL_OK);

    /* Stage 2: make the safe state durable even if the ADBMS watchdog later
     * clears MUTE.  Clear every static/PWM request and disable the discharge
     * timer, then require physical-register readback. */
    adbms6830_disable_discharge_timer_shadow(smb);
    for(uint8_t ic = 0u; ic < ic_count; ic++)
    {
        accumulator_clear_balance_shadow(&smb_ics[ic]);
    }

    cfg_status = adbms6830_wrcfgb_checked_reason(
        smb, ADBMS6830_CFGB_WRITE_BALANCE_CLEAR);
    pwm_status = adbms6830_write_pwm_checked(smb);
    if((cfg_status == HAL_OK) && (pwm_status == HAL_OK))
    {
        verify_status = adbms6830_verify_balance_readback(smb);
    }

    dev->last_balance_durable_zero_verified =
        (cfg_status == HAL_OK) && (pwm_status == HAL_OK) &&
        (verify_status == HAL_OK);

    if(!dev->last_balance_durable_zero_verified)
    {
        accumulator_best_effort_clear_balance_locked(smb, smb_ics, ic_count);
    }

    adbms6830_transaction_session_end(smb, session_owned);
    smb->balance_inhibit_in_progress = previous_inhibit_in_progress;
    adbms_spi_unlock();

    /* MUTE failure is still a failed emergency transition even when the slower
     * durable zero ultimately succeeds.  Callers retain both result bits. */
    return (dev->last_balance_mute_ok &&
            dev->last_balance_durable_zero_verified) ? 0 : -1;
}

int accumulator_balance_requalify_and_unmute(accumulator_t *dev)
{
    if((dev == NULL) || !dev->smb_transport_ready ||
       !accumulator_final_ring_topology_valid(dev))
    {
        return -1;
    }

    adbms6830_driver_t *smb = &dev->smb;
    int result = -1;

    dev->last_balance_unmute_ok = false;
    adbms_spi_lock();

    /* The caller owns policy qualification; this function owns the final
     * hardware proof.  Never UNMUTE until the exact programmed DCC/PWM image
     * has been read back successfully. */
    if(adbms6830_verify_balance_readback(smb) == HAL_OK)
    {
        if(adbms6830_unmute_checked(smb) == HAL_OK)
        {
            dev->last_balance_unmute_ok = true;
            result = 0;
        }
    }

    adbms_spi_unlock();
    return result;
}

int accumulator_clear_balance(accumulator_t *dev)
{
    return accumulator_emergency_balance_inhibit(
        dev, ACCUMULATOR_BALANCE_INHIBIT_USER);
}
