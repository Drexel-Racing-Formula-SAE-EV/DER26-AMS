/*
 * adbms6830.c
 *
 *  Created on: May 13, 2025
 *      Author: Mahad Faisal* (current implementation, 2026)
 *      First version by: Brendan Hoag
 */

#include <math.h>
#include <stddef.h>
#include <string.h>
#include "cmsis_os2.h"

#include "drivers/cell_monitor/adbms6830_functions.h"
#include "config/ams_build_profile.h"
#include "drivers/cell_monitor/ams_spi6_board.h"
#include "drivers/cell_monitor/adbms6830_internal.h"

static uint8_t RDAUXC[2]        = { 0x00, 0x1B };
static uint8_t RDAUXD[2]        = { 0x00, 0x1F };

/* Read status registers */
static uint8_t RDSTATA[2]       = { 0x00, 0x30 };
static uint8_t RDSTATB[2]       = { 0x00, 0x31 };
uint8_t adbms6830_RDSTATC[2]       = { 0x00, 0x32 };
static uint8_t RDSTATCERR[2]    = { 0x00, 0x72 };              /* ERR */
uint8_t adbms6830_RDSTATD[2]       = { 0x00, 0x33 };
static uint8_t RDSTATE[2]       = { 0x00, 0x34 };
uint8_t adbms6830_CLRFLAG[2]       = { 0x07, 0x17 };
uint8_t adbms6830_CLOVUV[2]        = { 0x07, 0x15 };

/* Diagn command */
static uint8_t DIAG[2]         = {0x07 , 0x15};

/* Read SID command */
static uint8_t RDSID[2]         = { 0x00, 0x2C };

static bool adbms6830_status_code_valid(int16_t code)
{
    return (code != INT16_MIN) && (code != INT16_MAX) && (code != (int16_t)-1);
}

static bool adbms6830_status_voltage_mv(int16_t code, int16_t *millivolts)
{
    int32_t mv;

    if((millivolts == NULL) || !adbms6830_status_code_valid(code))
    {
        return false;
    }

    /* Status voltage code: V = 1.5 V + code * 150 uV. */
    mv = 1500 + (((int32_t)code * 150) / 1000);
    if((mv < INT16_MIN) || (mv > INT16_MAX))
    {
        return false;
    }

    *millivolts = (int16_t)mv;
    return true;
}

static bool adbms6830_status_die_temp_deci_c(int16_t code, int16_t *deci_c)
{
    int32_t temperature;

    if((deci_c == NULL) || !adbms6830_status_code_valid(code))
    {
        return false;
    }

    /* Datasheet ITMP transfer function expressed directly in 0.1 deg C. */
    temperature = (((int32_t)code + 10000) / 5) - 2730;
    if((temperature < INT16_MIN) || (temperature > INT16_MAX))
    {
        return false;
    }

    *deci_c = (int16_t)temperature;
    return true;
}
static void adbms6830_parse_sid(adbms6830_driver_t *dev, const uint8_t *data);
static void adbms6830_parse_stata(adbms6830_driver_t *dev, const uint8_t *data);
static void adbms6830_parse_statb(adbms6830_driver_t *dev, const uint8_t *data);
static void adbms6830_parse_state(adbms6830_driver_t *dev, const uint8_t *data);
static void adbms6830_refresh_status_health(adbms6830_driver_t *dev);
static HAL_StatusTypeDef adbms6830_clear_all_ovuv_flags(adbms6830_driver_t *dev);

void adbms6830_diag_note_status(adbms6830_driver_t *dev,
                                       adbms6830_spi_op_t op,
                                       HAL_StatusTypeDef status)
{
    if(dev == NULL)
    {
        return;
    }

    dev->health.last_op = op;
    dev->health.last_status = status;
}

static void adbms6830_parse_sid(adbms6830_driver_t *dev, const uint8_t *data)
{
    if((dev == NULL) || (dev->ics == NULL) || (data == NULL))
    {
        return;
    }

    for(uint8_t curr_ic = 0u; (curr_ic < (uint8_t)dev->num_ics) && (curr_ic < ADBMS6830_MAX_TRACKED_ICS); curr_ic++)
    {
        const uint8_t *d = &data[(uint16_t)curr_ic * RX_DATA];
        bool pec_ok = adbms6830_read_packet_pec_ok(d);
        bool transport_valid = pec_ok && adbms6830_read_packet_counter_ok(dev, curr_ic);
        uint8_t device_id = transport_valid ?
            (uint8_t)((d[1] >> 1u) & 0x3Fu) : UINT8_MAX;
        bool identity_valid = transport_valid &&
                              (device_id == ADBMS6830B_DEVICE_ID);
        uint16_t ic_bit = (uint16_t)(1u << curr_ic);

        dev->ics[curr_ic].cccrc.sid_pec = pec_ok ? 0u : 1u;
        dev->diag[curr_ic].device_id = device_id;
        dev->diag[curr_ic].sid_valid = identity_valid;
        if(transport_valid)
        {
            memcpy(dev->ics[curr_ic].sid.sid, d, RSID);
            memcpy(dev->diag[curr_ic].sid, d, RSID);
        }
        if(identity_valid)
        {
            dev->health.sid_valid_ic_mask |= ic_bit;
        }
        else if(transport_valid)
        {
            dev->health.sid_identity_mismatch_ic_mask |= ic_bit;
            dev->health.sticky_sid_identity_mismatch_ic_mask |= ic_bit;
        }
    }
}

static void adbms6830_update_reference_validity(adbms6830_ic_diag_t *diag)
{
    bool valid;

    if(diag == NULL)
    {
        return;
    }

    valid = diag->stata_valid && diag->statb_valid;
    valid = valid && adbms6830_status_voltage_mv(diag->vref2_raw, &diag->vref2_mv);
    valid = valid && adbms6830_status_die_temp_deci_c(diag->itmp_raw,
                                                       &diag->die_temp_deci_c);
    valid = valid && adbms6830_status_voltage_mv(diag->vd_raw, &diag->vd_mv);
    valid = valid && adbms6830_status_voltage_mv(diag->va_raw, &diag->va_mv);
    valid = valid && adbms6830_status_voltage_mv(diag->vres_raw, &diag->vres_mv);
    diag->reference_values_valid = valid;
}

static void adbms6830_parse_stata(adbms6830_driver_t *dev, const uint8_t *data)
{
    if((dev == NULL) || (dev->ics == NULL) || (data == NULL))
    {
        return;
    }

    for(uint8_t curr_ic = 0u;
        (curr_ic < (uint8_t)dev->num_ics) && (curr_ic < ADBMS6830_MAX_TRACKED_ICS);
        curr_ic++)
    {
        const uint8_t *d = &data[(uint16_t)curr_ic * RX_DATA];
        bool pec_ok = adbms6830_read_packet_pec_ok(d);
        bool packet_valid = pec_ok && adbms6830_read_packet_counter_ok(dev, curr_ic);
        adbms6830_ic_diag_t *diag = &dev->diag[curr_ic];

        dev->ics[curr_ic].cccrc.stat_pec = pec_ok ? 0u : 1u;
        diag->stata_valid = packet_valid;
        diag->reference_values_valid = false;
        if(packet_valid)
        {
            diag->vref2_raw = (int16_t)((uint16_t)d[0] | ((uint16_t)d[1] << 8u));
            diag->itmp_raw = (int16_t)((uint16_t)d[2] | ((uint16_t)d[3] << 8u));
            dev->ics[curr_ic].stata.vref2 = (uint16_t)diag->vref2_raw;
            dev->ics[curr_ic].stata.itmp = (uint16_t)diag->itmp_raw;
            dev->ics[curr_ic].stata.vref3 =
                (uint16_t)d[4] | ((uint16_t)d[5] << 8u);
        }
        adbms6830_update_reference_validity(diag);
    }
}

static void adbms6830_parse_statb(adbms6830_driver_t *dev, const uint8_t *data)
{
    if((dev == NULL) || (dev->ics == NULL) || (data == NULL))
    {
        return;
    }

    for(uint8_t curr_ic = 0u;
        (curr_ic < (uint8_t)dev->num_ics) && (curr_ic < ADBMS6830_MAX_TRACKED_ICS);
        curr_ic++)
    {
        const uint8_t *d = &data[(uint16_t)curr_ic * RX_DATA];
        bool pec_ok = adbms6830_read_packet_pec_ok(d);
        bool packet_valid = pec_ok && adbms6830_read_packet_counter_ok(dev, curr_ic);
        adbms6830_ic_diag_t *diag = &dev->diag[curr_ic];

        dev->ics[curr_ic].cccrc.stat_pec = pec_ok ? 0u : 1u;
        diag->statb_valid = packet_valid;
        diag->reference_values_valid = false;
        if(packet_valid)
        {
            diag->vd_raw = (int16_t)((uint16_t)d[0] | ((uint16_t)d[1] << 8u));
            diag->va_raw = (int16_t)((uint16_t)d[2] | ((uint16_t)d[3] << 8u));
            diag->vres_raw = (int16_t)((uint16_t)d[4] | ((uint16_t)d[5] << 8u));
            dev->ics[curr_ic].statb.vd = (uint16_t)diag->vd_raw;
            dev->ics[curr_ic].statb.va = (uint16_t)diag->va_raw;
            dev->ics[curr_ic].statb.vr4k = (uint16_t)diag->vres_raw;
        }
        adbms6830_update_reference_validity(diag);
    }
}

void adbms6830_parse_statc(adbms6830_driver_t *dev, const uint8_t *data)
{
    if((dev == NULL) || (dev->ics == NULL) || (data == NULL))
    {
        return;
    }

    for(uint8_t curr_ic = 0u; (curr_ic < (uint8_t)dev->num_ics) && (curr_ic < ADBMS6830_MAX_TRACKED_ICS); curr_ic++)
    {
        const uint8_t *d = &data[(uint16_t)curr_ic * RX_DATA];
        bool pec_ok = adbms6830_read_packet_pec_ok(d);
        bool packet_valid = pec_ok && adbms6830_read_packet_counter_ok(dev, curr_ic);
        adbms6830_ic_diag_t *diag = &dev->diag[curr_ic];

        dev->ics[curr_ic].cccrc.stat_pec = pec_ok ? 0u : 1u;
        diag->statc_valid = packet_valid;
        if(!packet_valid)
        {
            continue;
        }

        diag->cs_flt_mask = (uint16_t)d[0] | ((uint16_t)d[1] << 8u);
        diag->cadc_counter = (uint16_t)(((uint16_t)(d[2] & 0x1Fu) << 6u) |
                                        ((uint16_t)(d[3] & 0xFCu) >> 2u));
        diag->cadc_subcounter = (uint8_t)(d[3] & 0x03u);
        diag->va_ov = (uint8_t)((d[4] >> 7u) & 0x01u);
        diag->va_uv = (uint8_t)((d[4] >> 6u) & 0x01u);
        diag->vd_ov = (uint8_t)((d[4] >> 5u) & 0x01u);
        diag->vd_uv = (uint8_t)((d[4] >> 4u) & 0x01u);
        diag->ced = (uint8_t)((d[4] >> 3u) & 0x01u);
        diag->cmed = (uint8_t)((d[4] >> 2u) & 0x01u);
        diag->sed = (uint8_t)((d[4] >> 1u) & 0x01u);
        diag->smed = (uint8_t)(d[4] & 0x01u);
        diag->vdel = (uint8_t)((d[5] >> 7u) & 0x01u);
        diag->vde = (uint8_t)((d[5] >> 6u) & 0x01u);
        diag->comp = (uint8_t)((d[5] >> 5u) & 0x01u);
        diag->spiflt = (uint8_t)((d[5] >> 4u) & 0x01u);
        diag->sleep = (uint8_t)((d[5] >> 3u) & 0x01u);
        diag->thsd = (uint8_t)((d[5] >> 2u) & 0x01u);
        diag->tmodchk = (uint8_t)((d[5] >> 1u) & 0x01u);
        diag->oscchk = (uint8_t)(d[5] & 0x01u);

        dev->ics[curr_ic].statc.cs_flt = diag->cs_flt_mask;
        dev->ics[curr_ic].statc.va_ov = diag->va_ov;
        dev->ics[curr_ic].statc.va_uv = diag->va_uv;
        dev->ics[curr_ic].statc.vd_ov = diag->vd_ov;
        dev->ics[curr_ic].statc.vd_uv = diag->vd_uv;
        dev->ics[curr_ic].statc.otp1_ed = diag->ced;
        dev->ics[curr_ic].statc.otp1_med = diag->cmed;
        dev->ics[curr_ic].statc.otp2_ed = diag->sed;
        dev->ics[curr_ic].statc.otp2_med = diag->smed;
        dev->ics[curr_ic].statc.vde = diag->vde;
        dev->ics[curr_ic].statc.vdel = diag->vdel;
        dev->ics[curr_ic].statc.comp = diag->comp;
        dev->ics[curr_ic].statc.spiflt = diag->spiflt;
        dev->ics[curr_ic].statc.sleep = diag->sleep;
        dev->ics[curr_ic].statc.thsd = diag->thsd;
        dev->ics[curr_ic].statc.tmodchk = diag->tmodchk;
        dev->ics[curr_ic].statc.oscchk = diag->oscchk;
    }
}

void adbms6830_parse_statd(adbms6830_driver_t *dev, const uint8_t *data)
{
    if((dev == NULL) || (dev->ics == NULL) || (data == NULL))
    {
        return;
    }

    for(uint8_t curr_ic = 0u; (curr_ic < (uint8_t)dev->num_ics) && (curr_ic < ADBMS6830_MAX_TRACKED_ICS); curr_ic++)
    {
        const uint8_t *d = &data[(uint16_t)curr_ic * RX_DATA];
        bool pec_ok = adbms6830_read_packet_pec_ok(d);
        bool packet_valid = pec_ok && adbms6830_read_packet_counter_ok(dev, curr_ic);
        adbms6830_ic_diag_t *diag = &dev->diag[curr_ic];

        dev->ics[curr_ic].cccrc.stat_pec = pec_ok ? 0u : 1u;
        diag->statd_valid = packet_valid;
        if(!packet_valid)
        {
            continue;
        }

        diag->cell_ov_mask = 0u;
        diag->cell_uv_mask = 0u;
        for(uint8_t cell = 0u; cell < CELL; cell++)
        {
            uint8_t byte = d[cell / 4u];
            uint8_t shift = (uint8_t)((cell % 4u) * 2u);
            uint8_t uv = (uint8_t)((byte >> shift) & 0x01u);
            uint8_t ov = (uint8_t)((byte >> (shift + 1u)) & 0x01u);
            dev->ics[curr_ic].statd.c_uv[cell] = uv;
            dev->ics[curr_ic].statd.c_ov[cell] = ov;
            if(uv)
            {
                diag->cell_uv_mask |= (uint16_t)(1u << cell);
            }
            if(ov)
            {
                diag->cell_ov_mask |= (uint16_t)(1u << cell);
            }
        }

        diag->osc_counter = d[5];
        dev->ics[curr_ic].statd.oc_cntr = d[5];
    }
}

static void adbms6830_parse_state(adbms6830_driver_t *dev, const uint8_t *data)
{
    if((dev == NULL) || (dev->ics == NULL) || (data == NULL))
    {
        return;
    }

    for(uint8_t curr_ic = 0u; (curr_ic < (uint8_t)dev->num_ics) && (curr_ic < ADBMS6830_MAX_TRACKED_ICS); curr_ic++)
    {
        const uint8_t *d = &data[(uint16_t)curr_ic * RX_DATA];
        bool pec_ok = adbms6830_read_packet_pec_ok(d);
        bool packet_valid = pec_ok && adbms6830_read_packet_counter_ok(dev, curr_ic);
        adbms6830_ic_diag_t *diag = &dev->diag[curr_ic];

        dev->ics[curr_ic].cccrc.stat_pec = pec_ok ? 0u : 1u;
        diag->state_valid = packet_valid;
        if(!packet_valid)
        {
            continue;
        }

        diag->gpi_mask = (uint16_t)d[4] | ((uint16_t)(d[5] & 0x03u) << 8u);
        diag->revision = (uint8_t)((d[5] >> 4u) & 0x0Fu);
        dev->ics[curr_ic].state.gpi = diag->gpi_mask;
        dev->ics[curr_ic].state.rev = diag->revision;
    }
}

static void adbms6830_refresh_status_health(adbms6830_driver_t *dev)
{
    uint16_t expected_mask;
    uint16_t cell_mask;

    if(!adbms6830_topology_valid(dev))
    {
        return;
    }

    expected_mask = adbms6830_expected_ic_mask(dev);
    cell_mask = adbms6830_monitored_cell_mask(dev);
    dev->health.status_invalid_ic_mask = 0u;
    dev->health.status_fault_ic_mask = 0u;
    dev->health.reference_invalid_ic_mask = 0u;
    dev->health.reference_fault_ic_mask = 0u;
    dev->health.cs_fault_ic_mask = 0u;
    dev->health.supply_flag_fault_ic_mask = 0u;
    dev->health.memory_fault_ic_mask = 0u;
    dev->health.digital_fault_ic_mask = 0u;
    dev->health.oscillator_counter_fault_ic_mask = 0u;
    dev->health.cell_ovuv_fault_ic_mask = 0u;

    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
    {
        const adbms6830_ic_diag_t *diag = &dev->diag[ic];
        uint16_t ic_bit = (uint16_t)(1u << ic);
        int32_t vres_delta_mv;

        if(!diag->statc_valid || !diag->statd_valid || !diag->state_valid ||
           (cell_mask == 0u))
        {
            dev->health.status_invalid_ic_mask |= ic_bit;
        }
        else
        {
            if((diag->cs_flt_mask & cell_mask) != 0u)
            {
                dev->health.cs_fault_ic_mask |= ic_bit;
            }
            if((diag->va_ov != 0u) || (diag->va_uv != 0u) ||
               (diag->vd_ov != 0u) || (diag->vd_uv != 0u))
            {
                dev->health.supply_flag_fault_ic_mask |= ic_bit;
            }
            /* Treat both correctable and multiple-bit OTP errors as safety
             * faults.  A corrected read is useful diagnostically but is not a
             * clean basis for asserting BMS_OK. */
            if((diag->ced != 0u) || (diag->cmed != 0u) ||
               (diag->sed != 0u) || (diag->smed != 0u))
            {
                dev->health.memory_fault_ic_mask |= ic_bit;
            }
            /* Rev. 0 Table 91 and ADI's Release 1.0.3 parser disagree on the
             * VDE/VDEL names for bits 6 and 7.  Both raw bits are gated here,
             * so that naming ambiguity cannot create a fail-open path. */
            /* COMP is an activity indication, not a fault: it is expected to
             * be one while the configured C-ADC/S-ADC comparison is running.
             * The actual comparison failures are reported in CSxFLT. */
            if((diag->vde != 0u) || (diag->vdel != 0u) ||
               (diag->spiflt != 0u) ||
               (diag->sleep != 0u) || (diag->thsd != 0u) ||
               (diag->tmodchk != 0u) || (diag->oscchk != 0u))
            {
                dev->health.digital_fault_ic_mask |= ic_bit;
            }
            /* OSCCHK is the monitor's own pass/fail bit. Independently check
             * the reported count against the documented passing range so a
             * corrupt or inconsistent flag image cannot mask the failure. */
            if((diag->osc_counter < ADBMS6830_OSC_COUNTER_MIN) ||
               (diag->osc_counter > ADBMS6830_OSC_COUNTER_MAX))
            {
                dev->health.oscillator_counter_fault_ic_mask |= ic_bit;
            }
            if(((diag->cell_ov_mask | diag->cell_uv_mask) & cell_mask) != 0u)
            {
                dev->health.cell_ovuv_fault_ic_mask |= ic_bit;
            }
        }

        if(!diag->stata_valid || !diag->statb_valid ||
           !diag->reference_values_valid)
        {
            dev->health.reference_invalid_ic_mask |= ic_bit;
        }
        else
        {
            vres_delta_mv = (int32_t)diag->vres_mv - (int32_t)diag->vref2_mv;
            if(vres_delta_mv < 0)
            {
                vres_delta_mv = -vres_delta_mv;
            }
            if((diag->vref2_mv < ADBMS6830_VREF2_MIN_MV) ||
               (diag->vref2_mv > ADBMS6830_VREF2_MAX_MV) ||
               (diag->vd_mv < ADBMS6830_VD_MIN_MV) ||
               (diag->vd_mv > ADBMS6830_VD_MAX_MV) ||
               (diag->va_mv < ADBMS6830_VA_MIN_MV) ||
               (diag->va_mv > ADBMS6830_VA_MAX_MV) ||
               (vres_delta_mv > ADBMS6830_VRES_MAX_DELTA_MV) ||
               (diag->die_temp_deci_c < ADBMS6830_DIE_TEMP_MIN_DECI_C) ||
               (diag->die_temp_deci_c > ADBMS6830_DIE_TEMP_MAX_DECI_C))
            {
                dev->health.reference_fault_ic_mask |= ic_bit;
            }
        }
    }

    dev->health.status_invalid_ic_mask &= expected_mask;
    dev->health.reference_invalid_ic_mask &= expected_mask;
    dev->health.reference_fault_ic_mask &= expected_mask;
    dev->health.status_fault_ic_mask =
        (uint16_t)((dev->health.cs_fault_ic_mask |
                    dev->health.supply_flag_fault_ic_mask |
                    dev->health.memory_fault_ic_mask |
                    dev->health.digital_fault_ic_mask |
                    dev->health.oscillator_counter_fault_ic_mask) & expected_mask);
    /* Cell OV/UV is kept in its dedicated mask and evaluated by the voltage
     * policy.  It is a legitimate operating protection condition, not a
     * transport/silicon diagnostic failure and must not pollute the generic
     * sticky status-fault history. */
    dev->health.sticky_status_fault_ic_mask |=
        (uint16_t)(dev->health.status_invalid_ic_mask |
                   dev->health.status_fault_ic_mask);
    dev->health.sticky_reference_fault_ic_mask |=
        (uint16_t)(dev->health.reference_invalid_ic_mask |
                   dev->health.reference_fault_ic_mask);
}

bool adbms6830_diagnostic_transport_ok(const adbms6830_driver_t *dev)
{
    const adbms6830_diag_health_t *health;
    uint16_t expected_mask;

    if(!adbms6830_topology_valid(dev))
    {
        return false;
    }

    health = &dev->health;
    expected_mask = adbms6830_expected_ic_mask(dev);

    return (expected_mask != 0u) &&
           ((health->sid_valid_ic_mask & expected_mask) == expected_mask) &&
           ((health->sid_identity_mismatch_ic_mask & expected_mask) == 0u) &&
           ((health->status_invalid_ic_mask & expected_mask) == 0u) &&
           ((health->reference_invalid_ic_mask & expected_mask) == 0u);
}

bool adbms6830_non_cs_diagnostics_ok(const adbms6830_driver_t *dev)
{
    const adbms6830_diag_health_t *health;
    uint16_t expected_mask;
    uint16_t non_cs_fault_mask;

    if(!adbms6830_diagnostic_transport_ok(dev))
    {
        return false;
    }

    health = &dev->health;
    expected_mask = adbms6830_expected_ic_mask(dev);
    non_cs_fault_mask =
        (uint16_t)((health->supply_flag_fault_ic_mask |
                    health->memory_fault_ic_mask |
                    health->digital_fault_ic_mask |
                    health->oscillator_counter_fault_ic_mask |
                    health->reference_fault_ic_mask) & expected_mask);

    return non_cs_fault_mask == 0u;
}

static bool adbms6830_current_diagnostic_image_ok(const adbms6830_driver_t *dev)
{
    const adbms6830_diag_health_t *health;
    uint16_t expected_mask;

    if(!adbms6830_non_cs_diagnostics_ok(dev))
    {
        return false;
    }

    health = &dev->health;
    expected_mask = adbms6830_expected_ic_mask(dev);

#if AMS_VOLTAGE_MODE == AMS_VOLTAGE_MODE_C_ONLY_MVP
    /* The known SMB routing defect leaves S2N-S15N without their required
     * lower-cell references. In the explicit MVP build only, preserve and
     * report CSxFLT but do not let that one fault class prevent C-ADC bring-up.
     * Every other status/reference/identity fault remains blocking. */
    (void)health;
    (void)expected_mask;
    return true;
#else
    return (health->cs_fault_ic_mask & expected_mask) == 0u;
#endif
}

HAL_StatusTypeDef adbms6830_read_sid(adbms6830_driver_t *dev)
{
    HAL_StatusTypeDef status;
    uint16_t expected_mask;

    if(!adbms6830_topology_valid(dev))
    {
        return HAL_ERROR;
    }

    expected_mask = adbms6830_expected_ic_mask(dev);
    dev->health.sid_valid_ic_mask = 0u;
    dev->health.sid_identity_mismatch_ic_mask = 0u;
    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
    {
        dev->diag[ic].sid_valid = false;
        dev->diag[ic].device_id = UINT8_MAX;
    }

    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = ADBMS6830_SPI_OP_READ_SID;
    }

    status = adbms6830_rd48_checked(dev, RDSID, shared_buf);
    if(status == HAL_OK)
    {
        adbms6830_parse_sid(dev, shared_buf);
        if(!adbms6830_last_read_integrity_ok(dev) ||
           ((dev->health.sid_valid_ic_mask & expected_mask) != expected_mask) ||
           ((dev->health.sid_identity_mismatch_ic_mask & expected_mask) != 0u))
        {
            status = HAL_ERROR;
        }
    }

    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = ADBMS6830_SPI_OP_READ_SID;
    }

    return status;
}

HAL_StatusTypeDef adbms6830_read_status(adbms6830_driver_t *dev, bool inject_spiflt)
{
    HAL_StatusTypeDef first_error = HAL_OK;
    HAL_StatusTypeDef status;
    bool session_owned = false;

    if(!adbms6830_topology_valid(dev))
    {
        return HAL_ERROR;
    }

    status = adbms6830_read_session_begin(dev, &session_owned);
    if(status != HAL_OK)
    {
        return status;
    }

    for(uint8_t ic = 0u;
        (ic < (uint8_t)dev->num_ics) && (ic < ADBMS6830_MAX_TRACKED_ICS);
        ic++)
    {
        dev->diag[ic].statc_valid = false;
        dev->diag[ic].statd_valid = false;
        dev->diag[ic].state_valid = false;
    }

    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = ADBMS6830_SPI_OP_READ_STATUS;
    }

    status = adbms6830_rd48_checked(dev, inject_spiflt ? RDSTATCERR : adbms6830_RDSTATC, shared_buf);
    if(status == HAL_OK)
    {
        adbms6830_parse_statc(dev, shared_buf);
        if(!adbms6830_last_read_integrity_ok(dev))
        {
            first_error = HAL_ERROR;
        }
    }
    else
    {
        first_error = status;
    }

    status = adbms6830_rd48_checked(dev, adbms6830_RDSTATD, shared_buf);
    if(status == HAL_OK)
    {
        adbms6830_parse_statd(dev, shared_buf);
        if(!adbms6830_last_read_integrity_ok(dev) && (first_error == HAL_OK))
        {
            first_error = HAL_ERROR;
        }
    }
    else if(first_error == HAL_OK)
    {
        first_error = status;
    }

    status = adbms6830_rd48_checked(dev, RDSTATE, shared_buf);
    if(status == HAL_OK)
    {
        adbms6830_parse_state(dev, shared_buf);
        if(!adbms6830_last_read_integrity_ok(dev) && (first_error == HAL_OK))
        {
            first_error = HAL_ERROR;
        }
    }
    else if(first_error == HAL_OK)
    {
        first_error = status;
    }

    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = ADBMS6830_SPI_OP_READ_STATUS;
    }

    adbms6830_refresh_status_health(dev);
    adbms6830_read_session_end(dev, session_owned);

    return first_error;
}

static HAL_StatusTypeDef adbms6830_refresh_diagnostics_internal(adbms6830_driver_t *dev,
                                                               bool convert)
{
    HAL_StatusTypeDef first_error = HAL_OK;
    HAL_StatusTypeDef status;
    uint8_t adax_cmd[2] = { ADAX_CMD_BYTE0, ADAX_CMD_BYTE1 };

    if(!adbms6830_topology_valid(dev))
    {
        return HAL_ERROR;
    }

    adbms6830_increment_u32_sat(&dev->health.diagnostic_refresh_count);
    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
    {
        dev->diag[ic].stata_valid = false;
        dev->diag[ic].statb_valid = false;
        dev->diag[ic].statc_valid = false;
        dev->diag[ic].statd_valid = false;
        dev->diag[ic].state_valid = false;
        dev->diag[ic].reference_values_valid = false;
    }

    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = ADBMS6830_SPI_OP_DIAGNOSTIC_REFRESH;
    }

    /* ADAX with AUX_ALL updates VREF2, ITMP, VD, VA and VRES before Status
     * A/B are evaluated.  Reading stale reset values is never accepted. */
    status = convert ? adbms6830_wakeup_checked(dev) : HAL_OK;
    if(convert && (status == HAL_OK))
    {
        status = adbms6830_cmd_checked(dev, adax_cmd);
    }
    if(convert && (status == HAL_OK))
    {
        status = adbms6830_wait_cooperative(dev, ADBMS6830_AUX_CONVERSION_WAIT_US);
    }
    if(status != HAL_OK)
    {
        first_error = status;
    }

    if(first_error == HAL_OK)
    {
        bool read_session_owned = false;
        status = adbms6830_read_session_begin(dev, &read_session_owned);
        if(status != HAL_OK)
        {
            first_error = status;
        }

        if(first_error == HAL_OK)
        {
        status = adbms6830_rd48_checked(dev, RDSTATA, shared_buf);
        if(status == HAL_OK)
        {
            adbms6830_parse_stata(dev, shared_buf);
            if(!adbms6830_last_read_integrity_ok(dev))
            {
                first_error = HAL_ERROR;
            }
        }
        else
        {
            first_error = status;
        }

        status = adbms6830_rd48_checked(dev, RDSTATB, shared_buf);
        if(status == HAL_OK)
        {
            adbms6830_parse_statb(dev, shared_buf);
            if(!adbms6830_last_read_integrity_ok(dev) && (first_error == HAL_OK))
            {
                first_error = HAL_ERROR;
            }
        }
        else if(first_error == HAL_OK)
        {
            first_error = status;
        }

        status = adbms6830_read_status(dev, false);
        if((status != HAL_OK) && (first_error == HAL_OK))
        {
            first_error = status;
        }
        }
        adbms6830_read_session_end(dev, read_session_owned);
    }

    adbms6830_refresh_status_health(dev);
    if((first_error == HAL_OK) && !adbms6830_current_diagnostic_image_ok(dev))
    {
        first_error = HAL_ERROR;
    }

    adbms6830_diag_note_status(dev, ADBMS6830_SPI_OP_DIAGNOSTIC_REFRESH, first_error);
    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = ADBMS6830_SPI_OP_DIAGNOSTIC_REFRESH;
        dev->spi_debug.last_status = first_error;
    }
    return first_error;
}

HAL_StatusTypeDef adbms6830_start_status_conversion(adbms6830_driver_t *dev)
{
    uint8_t cmd[2] = { ADAX_CMD_BYTE0, ADAX_CMD_BYTE1 };
    HAL_StatusTypeDef status = adbms6830_cmd_checked(dev, cmd);
    if(dev != NULL)
    {
        dev->status_conversion_pending = (status == HAL_OK);
        dev->status_conversion_start_ms = HAL_GetTick();
    }
    return status;
}

HAL_StatusTypeDef adbms6830_complete_status_conversion(adbms6830_driver_t *dev)
{
    if((dev == NULL) || !dev->status_conversion_pending) return HAL_BUSY;
    uint32_t age = HAL_GetTick() - dev->status_conversion_start_ms;
    dev->status_conversion_pending = false;
    if((age < 20u) || (age > 1500u)) return HAL_BUSY;
    return adbms6830_refresh_diagnostics_internal(dev, false);
}

HAL_StatusTypeDef adbms6830_refresh_diagnostics(adbms6830_driver_t *dev)
{
    return adbms6830_refresh_diagnostics_internal(dev, true);
}

HAL_StatusTypeDef adbms6830_establish_diagnostic_baseline(adbms6830_driver_t *dev)
{
    HAL_StatusTypeDef status;

    if(!adbms6830_topology_valid(dev) || (adbms6830_monitored_cell_mask(dev) == 0u))
    {
        return HAL_ERROR;
    }

    adbms6830_increment_u32_sat(&dev->health.startup_baseline_count);
    dev->health.startup_baseline_passed = false;

    /* Status C/D flags power up asserted.  Clear both the general latched
     * flags and cell OV/UV latches once, then run real conversions and require
     * the newly produced diagnostic image to be clean. */
    status = adbms6830_clear_all_flags(dev);
    if(status == HAL_OK)
    {
        status = adbms6830_clear_all_ovuv_flags(dev);
    }
    if(status == HAL_OK)
    {
        status = adbms6830_adcv_checked(dev,
                                        RD_ON,
                                        SINGLE,
                                        DCP_OFF,
                                        RSTF_ON,
                                        OW_OFF_ALL_CH);
    }
    if(status == HAL_OK)
    {
        status = adbms6830_wait_cooperative(dev,
                                    ADBMS6830_REDUNDANT_CONVERSION_WAIT_US);
    }
    if(status == HAL_OK)
    {
        status = adbms6830_refresh_diagnostics(dev);
    }

    if((status == HAL_OK) && adbms6830_current_diagnostic_image_ok(dev))
    {
        dev->health.startup_baseline_passed = true;
    }
    else if(status == HAL_OK)
    {
        status = HAL_ERROR;
    }

    adbms6830_diag_note_status(dev, ADBMS6830_SPI_OP_STARTUP_BASELINE, status);
    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = ADBMS6830_SPI_OP_STARTUP_BASELINE;
        dev->spi_debug.last_status = status;
    }
    return status;
}

bool adbms6830_safety_diagnostics_ok(const adbms6830_driver_t *dev)
{
    return adbms6830_current_diagnostic_image_ok(dev) &&
           dev->health.startup_baseline_passed;
}

static HAL_StatusTypeDef adbms6830_clear_all_ovuv_flags(adbms6830_driver_t *dev)
{
    if(!adbms6830_topology_valid(dev))
    {
        return HAL_ERROR;
    }

    /* CLOVUV is a WR48 command, not a command-only transaction.  Bytes 0..3
     * select the sixteen UV/OV pairs to clear; bytes 4..5 are reserved and
     * are deliberately written as zero. */
    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
    {
        uint16_t offset = (uint16_t)ic * TX_DATA;
        shared_buf[offset + 0u] = 0xFFu;
        shared_buf[offset + 1u] = 0xFFu;
        shared_buf[offset + 2u] = 0xFFu;
        shared_buf[offset + 3u] = 0xFFu;
        shared_buf[offset + 4u] = 0x00u;
        shared_buf[offset + 5u] = 0x00u;
    }

    return adbms6830_wr48_checked(dev, adbms6830_CLOVUV, shared_buf);
}

HAL_StatusTypeDef adbms6830_clear_all_flags(adbms6830_driver_t *dev)
{
    HAL_StatusTypeDef status;

    if(!adbms6830_topology_valid(dev))
    {
        return HAL_ERROR;
    }

    for(uint8_t curr_ic = 0u; curr_ic < (uint8_t)dev->num_ics; curr_ic++)
    {
        dev->ics[curr_ic].clflag.cl_csflt = 0xFFFFu;
        dev->ics[curr_ic].clflag.cl_smed = 1u;
        dev->ics[curr_ic].clflag.cl_sed = 1u;
        dev->ics[curr_ic].clflag.cl_cmed = 1u;
        dev->ics[curr_ic].clflag.cl_ced = 1u;
        dev->ics[curr_ic].clflag.cl_vduv = 1u;
        dev->ics[curr_ic].clflag.cl_vdov = 1u;
        dev->ics[curr_ic].clflag.cl_vauv = 1u;
        dev->ics[curr_ic].clflag.cl_vaov = 1u;
        dev->ics[curr_ic].clflag.cl_oscchk = 1u;
        dev->ics[curr_ic].clflag.cl_tmode = 1u;
        dev->ics[curr_ic].clflag.cl_thsd = 1u;
        dev->ics[curr_ic].clflag.cl_sleep = 1u;
        dev->ics[curr_ic].clflag.cl_spiflt = 1u;
        dev->ics[curr_ic].clflag.cl_vdel = 1u;
        dev->ics[curr_ic].clflag.cl_vde = 1u;
    }

    adbms6830_pack_clr_flag_data(dev);
    for(uint8_t curr_ic = 0u; curr_ic < (uint8_t)dev->num_ics; curr_ic++)
    {
        for(uint8_t data = 0u; data < TX_DATA; data++)
        {
            shared_buf[((uint16_t)curr_ic * TX_DATA) + data] =
                dev->ics[curr_ic].clrflag.tx_data[data];
        }
    }

    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = ADBMS6830_SPI_OP_CLEAR_FLAGS;
    }

    status = adbms6830_wr48_checked(dev, adbms6830_CLRFLAG, shared_buf);
    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = ADBMS6830_SPI_OP_CLEAR_FLAGS;
    }
    return status;
}

HAL_StatusTypeDef adbms6830_clear_chip_flags(adbms6830_driver_t *dev, uint8_t ic)
{
    if(!adbms6830_topology_valid(dev) || (ic >= (uint8_t)dev->num_ics))
    {
        return HAL_ERROR;
    }

    adbms_spi_lock();
    const uint16_t length = (uint16_t)dev->num_ics * TX_DATA;
    uint8_t *const chip = &shared_buf[(uint16_t)ic * TX_DATA];
    /* Same layout as the two functions above, 0 for the other chips. */
    memset(shared_buf, 0, length);
    memset(chip, 0xFF, 4u);
    HAL_StatusTypeDef status = adbms6830_wr48_checked(dev, adbms6830_CLOVUV, shared_buf);
    if(status == HAL_OK)
    {
        adbms6830_pack_clr_flag_data(dev);
        memset(shared_buf, 0, length);
        memcpy(chip, dev->ics[ic].clrflag.tx_data, TX_DATA);
        status = adbms6830_wr48_checked(dev, adbms6830_CLRFLAG, shared_buf);
    }
    adbms_spi_unlock();
    return status;
}

const adbms6830_diag_health_t *adbms6830_diag_health_get(const adbms6830_driver_t *dev)
{
    return (dev == NULL) ? NULL : &dev->health;
}

void adbms6830_diag_health_clear(adbms6830_driver_t *dev)
{
    bool startup_baseline_passed;
    uint16_t sid_valid_ic_mask;
    uint16_t sid_identity_mismatch_ic_mask;

    if(dev == NULL)
    {
        return;
    }

    startup_baseline_passed = dev->health.startup_baseline_passed;
    sid_valid_ic_mask = dev->health.sid_valid_ic_mask;
    sid_identity_mismatch_ic_mask = dev->health.sid_identity_mismatch_ic_mask;
    memset(&dev->health, 0, sizeof(dev->health));
    dev->health.last_status = HAL_OK;
    dev->health.startup_baseline_passed = startup_baseline_passed;
    dev->health.sid_valid_ic_mask = sid_valid_ic_mask;
    dev->health.sid_identity_mismatch_ic_mask = sid_identity_mismatch_ic_mask;
    adbms6830_refresh_status_health(dev);
}

HAL_StatusTypeDef adbms6830_run_cell_adc_self_test(adbms6830_driver_t *dev)
{
    HAL_StatusTypeDef status;
    uint16_t monitored_mask;

    if(!adbms6830_topology_valid(dev))
    {
        return HAL_ERROR;
    }

    monitored_mask = adbms6830_monitored_cell_mask(dev);
    if(monitored_mask == 0u)
    {
        return HAL_ERROR;
    }

    adbms6830_increment_u32_sat(&dev->health.cell_adc_self_test_count);
    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = ADBMS6830_SPI_OP_CELL_ADC_SELF_TEST;
    }

    /* This legacy-named API is a conversion-path diagnostic, not a silicon
     * latent-fault self-test.  Start a redundant single-shot C/S conversion,
     * wait for the documented worst-case completion time, then require every
     * configured cell register to arrive with valid PEC/CCNT and a clean,
     * freshly converted Status A-E image.  PLCADC is intentionally not used:
     * a command-only transmit cannot observe or interpret its poll response.
     */
    status = adbms6830_adcv_checked(dev,
                                    RD_ON,
                                    SINGLE,
                                    DCP_OFF,
                                    RSTF_ON,
                                    OW_OFF_ALL_CH);
    if(status == HAL_OK)
    {
        status = adbms6830_wait_cooperative(dev,
                                    ADBMS6830_REDUNDANT_CONVERSION_WAIT_US);
    }
    if(status == HAL_OK)
    {
        status = adbms6830_read_cell_voltages(dev);
    }
    if(status == HAL_OK)
    {
        for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
        {
            if((dev->last_cell_updated_mask[ic] & monitored_mask) != monitored_mask)
            {
                status = HAL_ERROR;
                break;
            }
        }
    }
    if(status == HAL_OK)
    {
        status = adbms6830_refresh_diagnostics(dev);
    }

    adbms6830_diag_note_status(dev, ADBMS6830_SPI_OP_CELL_ADC_SELF_TEST, status);
    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = ADBMS6830_SPI_OP_CELL_ADC_SELF_TEST;
        dev->spi_debug.last_status = status;
    }
    return status;
}

uint8_t adbms6830_cell_group_first_index(GRP group)
{
    switch(group)
    {
    case A: return 0u;
    case B: return 3u;
    case C: return 6u;
    case D: return 9u;
    case E: return 12u;
    case F: return 15u;
    default: return UINT8_MAX;
    }
}

static bool adbms6830_open_wire_code_to_mv(int16_t code, uint16_t *millivolts)
{
    int32_t mv;

    if((millivolts == NULL) || (code == INT16_MIN) ||
       (code == INT16_MAX) || (code == (int16_t)-1))
    {
        return false;
    }

    /* ADBMS6830 cell and S-channel result: V = (code + 10000) * 150 uV. */
    mv = (((int32_t)code + 10000) * 150) / 1000;
    if((mv < 0) || (mv > 5500))
    {
        return false;
    }

    *millivolts = (uint16_t)mv;
    return true;
}

static void adbms6830_open_wire_refresh_health(adbms6830_driver_t *dev)
{
    uint16_t expected_mask;
    uint16_t baseline_valid_mask = 0u;
    uint16_t even_valid_mask = 0u;
    uint16_t odd_valid_mask = 0u;
    uint16_t fault_ic_mask = 0u;

    if(!adbms6830_topology_valid(dev))
    {
        return;
    }

    expected_mask = adbms6830_expected_ic_mask(dev);
    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
    {
        adbms6830_ic_diag_t *diag = &dev->diag[ic];
        uint16_t ic_bit = (uint16_t)(1u << ic);

        diag->open_wire_fault_mask =
            (uint16_t)(diag->open_wire_even_fault_mask |
                       diag->open_wire_odd_fault_mask);
        dev->health.open_wire_cell_fault_mask[ic] = diag->open_wire_fault_mask;
        if(diag->open_wire_baseline_valid)
        {
            baseline_valid_mask |= ic_bit;
        }
        if(diag->open_wire_even_valid)
        {
            even_valid_mask |= ic_bit;
        }
        if(diag->open_wire_odd_valid)
        {
            odd_valid_mask |= ic_bit;
        }
        if(diag->open_wire_fault_mask != 0u)
        {
            fault_ic_mask |= ic_bit;
        }
    }

    dev->health.open_wire_baseline_valid_ic_mask = baseline_valid_mask;
    dev->health.open_wire_even_valid_ic_mask = even_valid_mask;
    dev->health.open_wire_odd_valid_ic_mask = odd_valid_mask;
    dev->health.open_wire_incomplete_ic_mask =
        (uint16_t)(expected_mask &
                   (uint16_t)~(baseline_valid_mask & even_valid_mask & odd_valid_mask));
    dev->health.open_wire_fault_ic_mask = fault_ic_mask;
    dev->health.sticky_open_wire_fault_ic_mask |= fault_ic_mask;
}

bool adbms6830_set_monitored_cell_count(adbms6830_driver_t *dev, uint8_t cell_count)
{
    if(!adbms6830_topology_valid(dev) || (cell_count == 0u) || (cell_count > CELL))
    {
        return false;
    }

    dev->monitored_cell_count = cell_count;
    return true;
}

static HAL_StatusTypeDef adbms6830_run_open_wire_phase(
    adbms6830_driver_t *dev,
    adbms6830_open_wire_path_t path,
    OW_C_S owcs)
{
    static uint8_t *const c_read_commands[] = {adbms6830_RDCVA, adbms6830_RDCVB, adbms6830_RDCVC, adbms6830_RDCVD, adbms6830_RDCVE, adbms6830_RDCVF};
    static uint8_t *const s_read_commands[] = {adbms6830_RDSVA, adbms6830_RDSVB, adbms6830_RDSVC, adbms6830_RDSVD, adbms6830_RDSVE, adbms6830_RDSVF};
    static const GRP groups[] = {A, B, C, D, E, F};
    bool phase_valid[ADBMS6830_MAX_TRACKED_ICS] = {false};
    uint16_t phase_fault_mask[ADBMS6830_MAX_TRACKED_ICS] = {0u};
    HAL_StatusTypeDef first_error = HAL_OK;
    HAL_StatusTypeDef status;
    uint8_t adsv_ow_cmd[2];
    bool baseline_phase = (owcs == OW_OFF_ALL_CH);
    bool odd_channels = (owcs == OW_ON_ODD_CH);
    adbms6830_spi_op_t op = baseline_phase ? ADBMS6830_SPI_OP_OPEN_WIRE_BASELINE :
                              (odd_channels ? ADBMS6830_SPI_OP_OPEN_WIRE_ODD :
                                              ADBMS6830_SPI_OP_OPEN_WIRE_EVEN);
    uint16_t threshold_mv;
    uint16_t attenuation_min_permille;
    uint16_t attenuation_max_permille;
    uint8_t group_count;
    uint8_t *const *read_commands;
    bool read_session_owned = false;

    if(!adbms6830_topology_valid(dev) ||
       ((path != ADBMS6830_OPEN_WIRE_PATH_C) &&
        (path != ADBMS6830_OPEN_WIRE_PATH_S)) ||
       (!baseline_phase && (owcs != OW_ON_EVEN_CH) && (owcs != OW_ON_ODD_CH)) ||
       (dev->monitored_cell_count == 0u) ||
       (dev->monitored_cell_count > CELL))
    {
        return HAL_ERROR;
    }

    threshold_mv = ((dev->thresholds.OWC_Threshold > 0) &&
                    (dev->thresholds.OWC_Threshold <= 5500))
                       ? (uint16_t)dev->thresholds.OWC_Threshold
                       : ADBMS6830_OPEN_WIRE_THRESHOLD_MV;
    group_count = (uint8_t)((dev->monitored_cell_count + 2u) / 3u);
    read_commands = (path == ADBMS6830_OPEN_WIRE_PATH_C) ?
                    c_read_commands : s_read_commands;
    attenuation_min_permille =
        (path == ADBMS6830_OPEN_WIRE_PATH_C) ?
        ADBMS6830_C_OPEN_WIRE_MIN_ATTENUATION_PERMILLE :
        ADBMS6830_S_OPEN_WIRE_MIN_ATTENUATION_PERMILLE;
    attenuation_max_permille =
        (path == ADBMS6830_OPEN_WIRE_PATH_C) ?
        ADBMS6830_C_OPEN_WIRE_MAX_ATTENUATION_PERMILLE :
        ADBMS6830_S_OPEN_WIRE_MAX_ATTENUATION_PERMILLE;

    dev->health.open_wire_last_path = path;
    if(baseline_phase)
    {
        adbms6830_increment_u32_sat(&dev->health.open_wire_baseline_count);
    }
    else if(odd_channels)
    {
        adbms6830_increment_u32_sat(&dev->health.open_wire_odd_count);
    }
    else
    {
        adbms6830_increment_u32_sat(&dev->health.open_wire_even_count);
    }

    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
    {
        phase_valid[ic] = true;
        dev->diag[ic].open_wire_path = path;
        if(baseline_phase)
        {
            dev->diag[ic].open_wire_baseline_valid = false;
            dev->diag[ic].open_wire_even_valid = false;
            dev->diag[ic].open_wire_odd_valid = false;
            dev->diag[ic].open_wire_even_fault_mask = 0u;
            dev->diag[ic].open_wire_odd_fault_mask = 0u;
            dev->diag[ic].open_wire_even_attenuation_fault_mask = 0u;
            dev->diag[ic].open_wire_odd_attenuation_fault_mask = 0u;
            memset(dev->diag[ic].open_wire_baseline_mv,
                   0,
                   sizeof(dev->diag[ic].open_wire_baseline_mv));
            memset(dev->diag[ic].open_wire_even_mv,
                   0,
                   sizeof(dev->diag[ic].open_wire_even_mv));
            memset(dev->diag[ic].open_wire_odd_mv,
                   0,
                   sizeof(dev->diag[ic].open_wire_odd_mv));
        }
        else if(odd_channels)
        {
            dev->diag[ic].open_wire_odd_valid = false;
            dev->diag[ic].open_wire_odd_fault_mask = 0u;
            dev->diag[ic].open_wire_odd_attenuation_fault_mask = 0u;
            memset(dev->diag[ic].open_wire_odd_mv,
                   0,
                   sizeof(dev->diag[ic].open_wire_odd_mv));
        }
        else
        {
            dev->diag[ic].open_wire_even_valid = false;
            dev->diag[ic].open_wire_even_fault_mask = 0u;
            dev->diag[ic].open_wire_even_attenuation_fault_mask = 0u;
            memset(dev->diag[ic].open_wire_even_mv,
                   0,
                   sizeof(dev->diag[ic].open_wire_even_mv));
        }
    }

    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = op;
    }

    if(path == ADBMS6830_OPEN_WIRE_PATH_C)
    {
        /* C-path open-wire is legitimate when the redundant S input network is
         * unavailable, but it overwrites the C result registers. The
         * accumulator-level API must perform and validate a normal restoring
         * C conversion before any voltage image is republished. */
        status = adbms6830_adcv_checked(dev,
                                        RD_OFF,
                                        SINGLE,
                                        DCP_OFF,
                                        RSTF_OFF,
                                        owcs);
    }
    else
    {
        /* S-path open-wire preserves the continuously authoritative C image and
         * is preferred after the SMB S2N-S15N hardware has been corrected. */
        adsv_ow_cmd[0] = 0x01u;
        adsv_ow_cmd[1] = ((uint8_t)SINGLE << 7u) |
                         ((uint8_t)DCP_OFF << 4u) |
                         ((uint8_t)owcs & 0x03u) | 0x68u;
        status = adbms6830_wakeup_checked(dev);
        if(status == HAL_OK)
        {
            status = adbms6830_cmd_checked(dev, adsv_ow_cmd);
        }
    }

    if(status == HAL_OK)
    {
        status = adbms6830_wait_cooperative(dev, ADBMS6830_OPEN_WIRE_CONVERSION_WAIT_US);
    }
    if(status != HAL_OK)
    {
        first_error = status;
        for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
        {
            phase_valid[ic] = false;
        }
    }
    else
    {
        /* The millisecond conversion wait deliberately ends any prior serial
         * readiness assumption.  Re-establish chain readiness once, then batch
         * the result groups in one short read session. */
        status = adbms6830_read_session_begin(dev, &read_session_owned);
        if(status != HAL_OK)
        {
            first_error = status;
            for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
            {
                phase_valid[ic] = false;
            }
        }

        for(uint8_t group_index = 0u;
            (status == HAL_OK) && (group_index < group_count);
            group_index++)
        {
            uint8_t first_cell = adbms6830_cell_group_first_index(groups[group_index]);

            status = adbms6830_rd48_checked(dev,
                                             read_commands[group_index],
                                             shared_buf);
            if(status != HAL_OK)
            {
                if(first_error == HAL_OK)
                {
                    first_error = status;
                }
                for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
                {
                    phase_valid[ic] = false;
                }
                continue;
            }

            for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
            {
                const uint8_t *packet = &shared_buf[(uint16_t)ic * RX_DATA];
                bool packet_valid = adbms6830_read_packet_pec_ok(packet) &&
                                    adbms6830_read_packet_counter_ok(dev, ic);

                if(!packet_valid)
                {
                    phase_valid[ic] = false;
                    if(first_error == HAL_OK)
                    {
                        first_error = HAL_ERROR;
                    }
                    continue;
                }

                for(uint8_t slot = 0u; slot < 3u; slot++)
                {
                    uint8_t cell = (uint8_t)(first_cell + slot);
                    int16_t code;
                    uint16_t mv;
                    bool selected_parity;

                    if(cell >= dev->monitored_cell_count)
                    {
                        continue;
                    }

                    code = (int16_t)((uint16_t)packet[slot * 2u] |
                                     ((uint16_t)packet[(slot * 2u) + 1u] << 8u));

                    if(!adbms6830_open_wire_code_to_mv(code, &mv))
                    {
                        phase_valid[ic] = false;
                        phase_fault_mask[ic] |= (uint16_t)(1u << cell);
                        if(first_error == HAL_OK)
                        {
                            first_error = HAL_ERROR;
                        }
                        continue;
                    }

                    if(baseline_phase)
                    {
                        dev->diag[ic].open_wire_baseline_mv[cell] = mv;
                        if(mv < threshold_mv)
                        {
                            phase_valid[ic] = false;
                            if(first_error == HAL_OK)
                            {
                                first_error = HAL_ERROR;
                            }
                        }
                        continue;
                    }

                    if(odd_channels)
                    {
                        dev->ics[ic].owcell.cell_ow_odd[cell] = (int)code;
                        dev->diag[ic].open_wire_odd_mv[cell] = mv;
                    }
                    else
                    {
                        dev->ics[ic].owcell.cell_ow_even[cell] = (int)code;
                        dev->diag[ic].open_wire_even_mv[cell] = mv;
                    }

                    /* ADI channel numbering is one-based: odd channels have
                     * even zero-based indices in the firmware arrays. */
                    selected_parity = odd_channels ? ((cell & 1u) == 0u)
                                                   : ((cell & 1u) != 0u);
                    if(!selected_parity)
                    {
                        continue;
                    }

                    if(!dev->diag[ic].open_wire_baseline_valid ||
                       (dev->diag[ic].open_wire_baseline_mv[cell] == 0u))
                    {
                        phase_valid[ic] = false;
                        phase_fault_mask[ic] |= (uint16_t)(1u << cell);
                        if(first_error == HAL_OK)
                        {
                            first_error = HAL_ERROR;
                        }
                    }
                    else
                    {
                        uint16_t baseline_mv =
                            dev->diag[ic].open_wire_baseline_mv[cell];
                        uint32_t attenuation_permille;
                        bool attenuation_fault = false;

                        if(mv > baseline_mv)
                        {
                            attenuation_fault = true;
                        }
                        else
                        {
                            attenuation_permille =
                                (((uint32_t)(baseline_mv - mv) * 1000u) +
                                 ((uint32_t)baseline_mv / 2u)) /
                                (uint32_t)baseline_mv;
                            attenuation_fault =
                                (attenuation_permille < attenuation_min_permille) ||
                                (attenuation_permille > attenuation_max_permille);
                        }

                        if(mv < threshold_mv)
                        {
                            phase_fault_mask[ic] |= (uint16_t)(1u << cell);
                        }
                        if(attenuation_fault)
                        {
                            phase_fault_mask[ic] |= (uint16_t)(1u << cell);
                            if(odd_channels)
                            {
                                dev->diag[ic].open_wire_odd_attenuation_fault_mask |=
                                    (uint16_t)(1u << cell);
                            }
                            else
                            {
                                dev->diag[ic].open_wire_even_attenuation_fault_mask |=
                                    (uint16_t)(1u << cell);
                            }
                        }
                    }
                }
            }
        }
        adbms6830_read_session_end(dev, read_session_owned);
    }

    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
    {
        if(baseline_phase)
        {
            dev->diag[ic].open_wire_baseline_valid = phase_valid[ic];
        }
        else if(odd_channels)
        {
            dev->diag[ic].open_wire_odd_valid = phase_valid[ic];
            dev->diag[ic].open_wire_odd_fault_mask = phase_fault_mask[ic];
        }
        else
        {
            dev->diag[ic].open_wire_even_valid = phase_valid[ic];
            dev->diag[ic].open_wire_even_fault_mask = phase_fault_mask[ic];
        }

        if((!phase_valid[ic] || (phase_fault_mask[ic] != 0u)) &&
           (first_error == HAL_OK))
        {
            first_error = HAL_ERROR;
        }
    }

    adbms6830_open_wire_refresh_health(dev);
    adbms6830_diag_note_status(dev, op, first_error);
    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = op;
        dev->spi_debug.last_status = first_error;
    }
    return first_error;
}

HAL_StatusTypeDef adbms6830_run_open_wire_check_path(
    adbms6830_driver_t *dev,
    adbms6830_open_wire_path_t path,
    bool odd_channels)
{
    HAL_StatusTypeDef status;

    status = adbms6830_run_open_wire_phase(dev, path, OW_OFF_ALL_CH);
    if(status != HAL_OK)
    {
        return status;
    }

    return adbms6830_run_open_wire_phase(dev,
                                         path,
                                         odd_channels ? OW_ON_ODD_CH :
                                                        OW_ON_EVEN_CH);
}

HAL_StatusTypeDef adbms6830_run_open_wire_diagnostic_path(
    adbms6830_driver_t *dev,
    adbms6830_open_wire_path_t path)
{
    HAL_StatusTypeDef baseline_status;
    HAL_StatusTypeDef even_status;
    HAL_StatusTypeDef odd_status;
    HAL_StatusTypeDef result;

    if(!adbms6830_topology_valid(dev) ||
       ((path != ADBMS6830_OPEN_WIRE_PATH_C) &&
        (path != ADBMS6830_OPEN_WIRE_PATH_S)))
    {
        return HAL_ERROR;
    }

    adbms6830_increment_u32_sat(&dev->health.open_wire_full_count);
    if(path == ADBMS6830_OPEN_WIRE_PATH_C)
    {
        adbms6830_increment_u32_sat(&dev->health.open_wire_c_full_count);
    }
    else
    {
        adbms6830_increment_u32_sat(&dev->health.open_wire_s_full_count);
    }

    baseline_status = adbms6830_run_open_wire_phase(dev,
                                                     path,
                                                     OW_OFF_ALL_CH);
    even_status = (baseline_status == HAL_OK) ?
                  adbms6830_run_open_wire_phase(dev,
                                                path,
                                                OW_ON_EVEN_CH) :
                  baseline_status;
    odd_status = ((baseline_status == HAL_OK) && (even_status == HAL_OK)) ?
                 adbms6830_run_open_wire_phase(dev,
                                               path,
                                               OW_ON_ODD_CH) :
                 ((baseline_status != HAL_OK) ? baseline_status : even_status);
    adbms6830_open_wire_refresh_health(dev);

    result = ((baseline_status == HAL_OK) &&
              (even_status == HAL_OK) &&
              (odd_status == HAL_OK) &&
              (dev->health.open_wire_incomplete_ic_mask == 0u) &&
              (dev->health.open_wire_fault_ic_mask == 0u)) ? HAL_OK : HAL_ERROR;
    if(baseline_status != HAL_OK)
    {
        result = baseline_status;
    }
    else if(even_status != HAL_OK)
    {
        result = even_status;
    }
    else if(odd_status != HAL_OK)
    {
        result = odd_status;
    }
    adbms6830_diag_note_status(dev, ADBMS6830_SPI_OP_OPEN_WIRE_FULL, result);
    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = ADBMS6830_SPI_OP_OPEN_WIRE_FULL;
        dev->spi_debug.last_status = result;
    }
    return result;
}

HAL_StatusTypeDef adbms6830_run_open_wire_check(adbms6830_driver_t *dev,
                                                 bool odd_channels)
{
    return adbms6830_run_open_wire_check_path(dev,
                                               ADBMS6830_OPEN_WIRE_PATH_S,
                                               odd_channels);
}

HAL_StatusTypeDef adbms6830_run_open_wire_diagnostic(adbms6830_driver_t *dev)
{
    return adbms6830_run_open_wire_diagnostic_path(
        dev,
        ADBMS6830_OPEN_WIRE_PATH_S);
}

HAL_StatusTypeDef adbms6830_run_aux_gpio_diagnostic(adbms6830_driver_t *dev)
{
    HAL_StatusTypeDef first_error = HAL_OK;
    HAL_StatusTypeDef status;
    uint8_t adax_cmd[2] = { ADAX_CMD_BYTE0, ADAX_CMD_BYTE1 };
    bool read_session_owned = false;

    if(!adbms6830_topology_valid(dev))
    {
        return HAL_ERROR;
    }

    adbms6830_increment_u32_sat(&dev->health.aux_gpio_diag_count);
    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = ADBMS6830_SPI_OP_AUX_GPIO_DIAG;
    }

    status = adbms6830_wakeup_checked(dev);
    if(status == HAL_OK)
    {
        status = adbms6830_cmd_checked(dev, adax_cmd);
    }
    if(status == HAL_OK)
    {
        /* AUX_ALL is an 18-channel sequential conversion.  Reading RDAUXA
         * before the full sequence finishes can republish an older sample. */
        status = adbms6830_wait_cooperative(dev, ADBMS6830_AUX_CONVERSION_WAIT_US);
    }
    if(status != HAL_OK)
    {
        first_error = status;
    }

    if(first_error == HAL_OK)
    {
        /* The 20 ms AUX conversion wait intentionally allows isoSPI to idle.
         * Wake once afterward and batch RDAUXA plus Status C/D/E in the same
         * short read session. */
        status = adbms6830_read_session_begin(dev, &read_session_owned);
        if(status != HAL_OK)
        {
            first_error = status;
        }
        else
        {
            status = adbms6830_rd48_checked(dev, adbms6830_RDAUXA, shared_buf);
            if(status == HAL_OK)
            {
                adbms6830_parse_aux_gpio(dev, shared_buf);
                if(!adbms6830_last_read_integrity_ok(dev))
                {
                    first_error = HAL_ERROR;
                }
            }
            else
            {
                first_error = status;
            }

            status = adbms6830_read_status(dev, false);
            if((status != HAL_OK) && (first_error == HAL_OK))
            {
                first_error = status;
            }
        }
        adbms6830_read_session_end(dev, read_session_owned);
    }
    else
    {
        /* Preserve the legacy diagnostic refresh after a failed conversion. */
        status = adbms6830_read_status(dev, false);
        if((status != HAL_OK) && (first_error == HAL_OK))
        {
            first_error = status;
        }
    }

    adbms6830_diag_note_status(dev, ADBMS6830_SPI_OP_AUX_GPIO_DIAG, first_error);
    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = ADBMS6830_SPI_OP_AUX_GPIO_DIAG;
        dev->spi_debug.last_status = first_error;
    }
    return first_error;
}

static bool adbms6830_post_stage_matches(const adbms6830_driver_t *dev,
                                         adbms6830_post_stage_t stage,
                                         uint16_t *failed_mask,
                                         uint16_t *unexpected_mask)
{
    uint16_t failed = 0u;
    uint16_t unexpected = 0u;

    if(!adbms6830_topology_valid(dev))
    {
        return false;
    }

    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
    {
        const adbms6830_ic_diag_t *d = &dev->diag[ic];
        uint16_t bit = (uint16_t)(1u << ic);
        bool hit = false;
        bool extra = false;

        if(!d->statc_valid)
        {
            failed |= bit;
            continue;
        }
        switch(stage)
        {
        case ADBMS6830_POST_OSC_FAST:
        case ADBMS6830_POST_OSC_SLOW:
            hit = d->oscchk != 0u;
            extra = (d->thsd || d->tmodchk || d->cmed || d->smed);
            break;
        case ADBMS6830_POST_SUPPLY_UV:
            hit = (d->va_uv != 0u) || (d->vd_uv != 0u);
            extra = (d->thsd || d->tmodchk || d->cmed || d->smed);
            break;
        case ADBMS6830_POST_SUPPLY_OV:
            hit = (d->va_ov != 0u) || (d->vd_ov != 0u) ||
                  (d->vde != 0u) || (d->vdel != 0u);
            extra = (d->thsd || d->tmodchk || d->cmed || d->smed);
            break;
        case ADBMS6830_POST_THSD_FLAG:
            hit = d->thsd != 0u;
            extra = d->tmodchk || d->cmed || d->smed;
            break;
        case ADBMS6830_POST_NVM_ED:
            hit = (d->ced != 0u) && (d->sed != 0u);
            extra = d->cmed || d->smed || d->tmodchk;
            break;
        case ADBMS6830_POST_NVM_MED:
            hit = (d->cmed != 0u) && (d->smed != 0u);
            extra = d->tmodchk;
            break;
        case ADBMS6830_POST_TMOD:
            hit = d->tmodchk != 0u;
            break;
        case ADBMS6830_POST_SPIFLT:
            hit = d->spiflt != 0u;
            extra = d->thsd || d->tmodchk || d->cmed || d->smed;
            break;
        default:
            hit = true;
            break;
        }
        if(!hit) failed |= bit;
        if(extra) unexpected |= bit;
    }
    if(failed_mask != NULL) *failed_mask = failed;
    if(unexpected_mask != NULL) *unexpected_mask = unexpected;
    return (failed == 0u) && (unexpected == 0u);
}

static HAL_StatusTypeDef adbms6830_run_startup_post_once(
    adbms6830_driver_t *dev,
    const cfa6830_ production_cfga[ADBMS6830_MAX_TRACKED_ICS])
{
    static const struct
    {
        adbms6830_post_stage_t stage;
        uint8_t flag_d;
    } tests[] =
    {
        {ADBMS6830_POST_OSC_FAST,  0x01u},
        {ADBMS6830_POST_OSC_SLOW,  0x02u},
        {ADBMS6830_POST_SUPPLY_UV, 0x04u},
        {ADBMS6830_POST_SUPPLY_OV, 0x0Cu},
        {ADBMS6830_POST_THSD_FLAG, 0x10u},
        {ADBMS6830_POST_NVM_ED,    0x20u},
        {ADBMS6830_POST_NVM_MED,   0x40u},
        {ADBMS6830_POST_TMOD,      0x80u}
    };
    HAL_StatusTypeDef status = HAL_OK;
    uint16_t failed = 0u;
    uint16_t unexpected = 0u;

    dev->post.stage = ADBMS6830_POST_BASELINE;
    dev->post.failed_stage = ADBMS6830_POST_IDLE;
    dev->post.restore_status = HAL_ERROR;
    dev->post.last_status = HAL_ERROR;
    dev->post.failed_ic_mask = 0u;
    dev->post.unexpected_ic_mask = 0u;
    dev->post.expected_flag_d = 0u;

    /* Start every attempt from the exact production CFGA image, not merely
     * FLAG_D=0. This prevents a failed attempt from carrying modified test
     * bits or filter settings into the retry. */
    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
    {
        dev->ics[ic].tx_cfga = production_cfga[ic];
    }
    status = adbms6830_wrcfga_checked(dev);
    if(status == HAL_OK)
    {
        status = adbms6830_clear_all_flags(dev);
    }
    if(status == HAL_OK)
    {
        status = adbms6830_establish_diagnostic_baseline(dev);
    }

    for(uint8_t i = 0u;
        (status == HAL_OK) && (i < (uint8_t)(sizeof(tests) / sizeof(tests[0])));
        i++)
    {
        dev->post.stage = tests[i].stage;
        dev->post.expected_flag_d = tests[i].flag_d;
        failed = 0u;
        unexpected = 0u;
        for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
        {
            dev->ics[ic].tx_cfga = production_cfga[ic];
            dev->ics[ic].tx_cfga.flag_d = tests[i].flag_d;
        }
        status = adbms6830_wrcfga_checked(dev);
        if(status == HAL_OK)
        {
            /* Discard the preceding stimulus before exercising this one.
             * Supply and oscillator diagnostics are evaluated during ADC
             * operation; FLAG_D followed only by RDSTAT cannot prove them.
             * SINGLE/RD_ON keeps the test bounded with discharge inhibited. */
            status = adbms6830_clear_all_flags(dev);
        }
        if(status == HAL_OK)
        {
            status = adbms6830_adcv_checked(dev, RD_ON, SINGLE, DCP_OFF,
                                            RSTF_ON, OW_OFF_ALL_CH);
        }
        if(status == HAL_OK)
        {
            status = adbms6830_wait_cooperative(dev,
                                    ADBMS6830_REDUNDANT_CONVERSION_WAIT_US);
        }
        if(status == HAL_OK)
        {
            status = adbms6830_read_status(dev, false);
        }
        if((status != HAL_OK) ||
           !adbms6830_post_stage_matches(dev, tests[i].stage,
                                         &failed, &unexpected))
        {
            dev->post.failed_ic_mask |= failed;
            dev->post.unexpected_ic_mask |= unexpected;
            status = HAL_ERROR;
            break;
        }

        /* Clear each deliberately injected status before moving to the next
         * stimulus. FLAG_D proves the report/clear path only; it does not
         * emulate the actual physical diagnostic mechanism. */
        status = adbms6830_clear_all_flags(dev);
    }

    /* SPIFLT has a dedicated read-path injection rather than a FLAG_D bit.
     * RDSTATC with ERR=1 must report SPIFLT, proving the redundant SPI-slave
     * comparison/reporting path can assert. As with FLAG_D, this validates the
     * reporting diagnostic, not a physical external-bus corruption event. */
    if(status == HAL_OK)
    {
        dev->post.stage = ADBMS6830_POST_SPIFLT;
        dev->post.expected_flag_d = 0u;
        failed = 0u;
        unexpected = 0u;
        /* TMOD's FLAG_D[7] remains active after clearing its status latch.
         * Remove every preceding stimulus in hardware and require a fresh
         * clean conversion baseline before injecting the SPI comparison bit.
         * Merely assigning expected_flag_d does not write the ASIC. */
        for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
        {
            dev->ics[ic].tx_cfga = production_cfga[ic];
        }
        status = adbms6830_wrcfga_checked(dev);
        if(status == HAL_OK)
        {
            status = adbms6830_establish_diagnostic_baseline(dev);
        }
        if(status == HAL_OK)
        {
            status = adbms6830_read_status(dev, true);
        }
        if((status != HAL_OK) ||
           !adbms6830_post_stage_matches(dev, ADBMS6830_POST_SPIFLT,
                                         &failed, &unexpected))
        {
            dev->post.failed_ic_mask |= failed;
            dev->post.unexpected_ic_mask |= unexpected;
            status = HAL_ERROR;
        }
        if(status == HAL_OK)
        {
            status = adbms6830_clear_all_flags(dev);
        }
    }

    if(status != HAL_OK)
    {
        dev->post.failed_stage = dev->post.stage;
    }

    /* Restoration is mandatory even when an injected stage failed. */
    dev->post.stage = ADBMS6830_POST_RESTORE_CONFIG;
    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
    {
        dev->ics[ic].tx_cfga = production_cfga[ic];
    }
    {
        HAL_StatusTypeDef restore_status = adbms6830_wrcfga_checked(dev);
        if(restore_status == HAL_OK)
        {
            restore_status = adbms6830_clear_all_flags(dev);
        }
        dev->post.restore_status = restore_status;
        if((status == HAL_OK) && (restore_status != HAL_OK))
        {
            dev->post.failed_stage = ADBMS6830_POST_RESTORE_CONFIG;
            status = restore_status;
        }
    }

    dev->post.stage = ADBMS6830_POST_FINAL_BASELINE;
    if(status == HAL_OK)
    {
        status = adbms6830_establish_diagnostic_baseline(dev);
    }
    if(status == HAL_OK)
    {
        status = adbms6830_verify_config_readback(dev);
    }
    if((status != HAL_OK) && (dev->post.failed_stage == ADBMS6830_POST_IDLE))
    {
        dev->post.failed_stage = ADBMS6830_POST_FINAL_BASELINE;
    }
    return status;
}

HAL_StatusTypeDef adbms6830_run_startup_post(adbms6830_driver_t *dev)
{
#if AMS_ENABLE_ADBMS_STARTUP_POST
    HAL_StatusTypeDef status = HAL_ERROR;
    cfa6830_ production_cfga[ADBMS6830_MAX_TRACKED_ICS];
    uint32_t prior_run_count;
    uint32_t prior_fail_count;
    uint16_t prior_sticky_status;
    uint16_t prior_sticky_reference;
    uint16_t prior_sticky_open_wire;

    if(!adbms6830_topology_valid(dev))
    {
        return HAL_ERROR;
    }

    prior_run_count = dev->post.run_count;
    prior_fail_count = dev->post.fail_count;
    prior_sticky_status = dev->health.sticky_status_fault_ic_mask;
    prior_sticky_reference = dev->health.sticky_reference_fault_ic_mask;
    prior_sticky_open_wire = dev->health.sticky_open_wire_fault_ic_mask;
    memset(production_cfga, 0, sizeof(production_cfga));
    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
    {
        production_cfga[ic] = dev->ics[ic].tx_cfga;
        production_cfga[ic].flag_d = 0u;
    }

    memset(&dev->post, 0, sizeof(dev->post));
    dev->post.run_count = prior_run_count;
    dev->post.fail_count = prior_fail_count;
    adbms6830_increment_u32_sat(&dev->post.run_count);

    /* One bounded retry is permitted. Every attempt starts from and restores
     * the exact production configuration; there is no unbounded startup loop. */
    for(uint8_t attempt = 1u; attempt <= 2u; attempt++)
    {
        dev->post.attempts = attempt;
        status = adbms6830_run_startup_post_once(dev, production_cfga);
        if(status == HAL_OK)
        {
            break;
        }
    }

    /* A passing POST intentionally exercised Status-C fault bits. Do not let
     * those injected observations poison runtime sticky fault history. Restore
     * the sticky state that existed before POST. Transport/counter statistics
     * remain untouched and therefore still expose any real communication
     * errors encountered while running the test. */
    if(status == HAL_OK)
    {
        dev->health.sticky_status_fault_ic_mask = prior_sticky_status;
        dev->health.sticky_reference_fault_ic_mask = prior_sticky_reference;
        dev->health.sticky_open_wire_fault_ic_mask = prior_sticky_open_wire;
    }
    else
    {
        dev->health.sticky_status_fault_ic_mask |= prior_sticky_status;
        dev->health.sticky_reference_fault_ic_mask |= prior_sticky_reference;
        dev->health.sticky_open_wire_fault_ic_mask |= prior_sticky_open_wire;
    }

    dev->post.last_status = status;
    dev->post.passed = (status == HAL_OK);
    dev->post.stage = dev->post.passed ? ADBMS6830_POST_PASS : ADBMS6830_POST_FAIL;
    if(!dev->post.passed)
    {
        adbms6830_increment_u32_sat(&dev->post.fail_count);
    }
    return status;
#else
    (void)dev;
    return HAL_OK;
#endif
}

void adbms6830_pack_clr_flag_data(adbms6830_driver_t* dev)
{
	if(!adbms6830_topology_valid(dev))
	{
		return;
	}

	adbms6830_asic *ics = dev->ics;
	/* The Rev. 0 status table and ADI Release 1.0.3 reference parser swap the
	 * VDE/VDEL names for bits 6 and 7.  The production clear path deliberately
	 * sets both bits; do not introduce a selective clear until that naming is
	 * resolved against the exact ordered silicon documentation. */
	for(uint8_t curr_ic = 0; curr_ic < dev->num_ics; curr_ic++)
	{
		ics[curr_ic].clrflag.tx_data[0] = (ics[curr_ic].clflag.cl_csflt & 0x00FF);
		ics[curr_ic].clrflag.tx_data[1] = ((ics[curr_ic].clflag.cl_csflt & 0xFF00) >> 8);
		ics[curr_ic].clrflag.tx_data[2] = 0x00;
		ics[curr_ic].clrflag.tx_data[3] = 0x00;
		ics[curr_ic].clrflag.tx_data[4] = ((ics[curr_ic].clflag.cl_vaov << 7) | (ics[curr_ic].clflag.cl_vauv << 6) | (ics[curr_ic].clflag.cl_vdov << 5) | (ics[curr_ic].clflag.cl_vduv << 4)
			  																  |(ics[curr_ic].clflag.cl_ced << 3)   | (ics[curr_ic].clflag.cl_cmed << 2) | (ics[curr_ic].clflag.cl_sed << 1) | (ics[curr_ic].clflag.cl_smed));
		ics[curr_ic].clrflag.tx_data[5] = ((ics[curr_ic].clflag.cl_vde << 7)  | (ics[curr_ic].clflag.cl_vdel << 6) | (ics[curr_ic].clflag.cl_spiflt << 4) |(ics[curr_ic].clflag.cl_sleep << 3)
																			  | (ics[curr_ic].clflag.cl_thsd << 2) | (ics[curr_ic].clflag.cl_tmode << 1) | (ics[curr_ic].clflag.cl_oscchk));
	}
}

static uint8_t *adbms6830_raw_command(adbms6830_raw_register_t reg)
{
    switch(reg)
    {
    case ADBMS6830_RAW_CFGA:  return adbms6830_RDCFGA;
    case ADBMS6830_RAW_CFGB:  return adbms6830_RDCFGB;
    case ADBMS6830_RAW_CVA:   return adbms6830_RDCVA;
    case ADBMS6830_RAW_CVB:   return adbms6830_RDCVB;
    case ADBMS6830_RAW_CVC:   return adbms6830_RDCVC;
    case ADBMS6830_RAW_CVD:   return adbms6830_RDCVD;
    case ADBMS6830_RAW_CVE:   return adbms6830_RDCVE;
    case ADBMS6830_RAW_CVF:   return adbms6830_RDCVF;
    case ADBMS6830_RAW_SVA:   return adbms6830_RDSVA;
    case ADBMS6830_RAW_SVB:   return adbms6830_RDSVB;
    case ADBMS6830_RAW_SVC:   return adbms6830_RDSVC;
    case ADBMS6830_RAW_SVD:   return adbms6830_RDSVD;
    case ADBMS6830_RAW_SVE:   return adbms6830_RDSVE;
    case ADBMS6830_RAW_SVF:   return adbms6830_RDSVF;
    case ADBMS6830_RAW_AUXA:  return adbms6830_RDAUXA;
    case ADBMS6830_RAW_AUXB:  return adbms6830_RDAUXB;
    case ADBMS6830_RAW_AUXC:  return RDAUXC;
    case ADBMS6830_RAW_AUXD:  return RDAUXD;
    case ADBMS6830_RAW_STATA: return RDSTATA;
    case ADBMS6830_RAW_STATB: return RDSTATB;
    case ADBMS6830_RAW_STATC: return adbms6830_RDSTATC;
    case ADBMS6830_RAW_STATD: return adbms6830_RDSTATD;
    case ADBMS6830_RAW_STATE: return RDSTATE;
    case ADBMS6830_RAW_COMM:  return adbms6830_RDCOMM;
    case ADBMS6830_RAW_PWMA:  return adbms6830_RDPWM1;
    case ADBMS6830_RAW_PWMB:  return adbms6830_RDPWM2;
    default:                  return NULL;
    }
}

const char *adbms6830_raw_register_name(adbms6830_raw_register_t reg)
{
    switch(reg)
    {
    case ADBMS6830_RAW_CFGA:  return "RDCFGA";
    case ADBMS6830_RAW_CFGB:  return "RDCFGB";
    case ADBMS6830_RAW_CVA:   return "RDCVA";
    case ADBMS6830_RAW_CVB:   return "RDCVB";
    case ADBMS6830_RAW_CVC:   return "RDCVC";
    case ADBMS6830_RAW_CVD:   return "RDCVD";
    case ADBMS6830_RAW_CVE:   return "RDCVE";
    case ADBMS6830_RAW_CVF:   return "RDCVF";
    case ADBMS6830_RAW_SVA:   return "RDSVA";
    case ADBMS6830_RAW_SVB:   return "RDSVB";
    case ADBMS6830_RAW_SVC:   return "RDSVC";
    case ADBMS6830_RAW_SVD:   return "RDSVD";
    case ADBMS6830_RAW_SVE:   return "RDSVE";
    case ADBMS6830_RAW_SVF:   return "RDSVF";
    case ADBMS6830_RAW_AUXA:  return "RDAUXA";
    case ADBMS6830_RAW_AUXB:  return "RDAUXB";
    case ADBMS6830_RAW_AUXC:  return "RDAUXC";
    case ADBMS6830_RAW_AUXD:  return "RDAUXD";
    case ADBMS6830_RAW_STATA: return "RDSTATA";
    case ADBMS6830_RAW_STATB: return "RDSTATB";
    case ADBMS6830_RAW_STATC: return "RDSTATC";
    case ADBMS6830_RAW_STATD: return "RDSTATD";
    case ADBMS6830_RAW_STATE: return "RDSTATE";
    case ADBMS6830_RAW_COMM:  return "RDCOMM";
    case ADBMS6830_RAW_PWMA:  return "RDPWMA";
    case ADBMS6830_RAW_PWMB:  return "RDPWMB";
    default:                  return "UNKNOWN";
    }
}

HAL_StatusTypeDef adbms6830_read_raw_register(adbms6830_driver_t *dev,
                                              adbms6830_raw_register_t reg,
                                              adbms6830_raw_read_t *result)
{
    uint8_t *command;
    HAL_StatusTypeDef status;

    if(!adbms6830_topology_valid(dev) || (result == NULL))
    {
        return HAL_ERROR;
    }

    command = adbms6830_raw_command(reg);
    if(command == NULL)
    {
        return HAL_ERROR;
    }

    memset(result, 0, sizeof(*result));
    result->reg = reg;
    result->status = HAL_ERROR;

    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = ADBMS6830_SPI_OP_RAW_DUMP;
    }

    status = adbms6830_rd48_checked(dev, command, shared_buf);
    result->status = status;
    if(status == HAL_OK)
    {
        for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
        {
            memcpy(result->packet[ic],
                   &shared_buf[(uint16_t)ic * RX_DATA],
                   RX_DATA);
        }
        result->pec_pass_mask = dev->health.last_pec_pass_mask;
        result->pec_fail_mask = dev->health.last_pec_fail_mask;
        result->counter_mismatch_mask =
            dev->health.last_cmd_counter_mismatch_mask;
    }

    adbms6830_diag_note_status(dev, ADBMS6830_SPI_OP_RAW_DUMP, status);
    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = ADBMS6830_SPI_OP_RAW_DUMP;
        dev->spi_debug.last_status = status;
    }
    return status;
}


HAL_StatusTypeDef adbms6830_run_s_periodic_diagnostic(adbms6830_driver_t *dev)
{
#if AMS_ENABLE_PERIODIC_S_DIAGNOSTIC && AMS_S_PATH_ECO_VALIDATED
    HAL_StatusTypeDef status;
    HAL_StatusTypeDef ow_status;
    uint8_t adsv_sync_cmd[2] = { 0x01u, 0xE8u }; /* CONT=1,DCP=0,OW=0 */
    uint8_t adsv_stop_cmd[2] = { 0x01u, 0x78u }; /* CONT=0,DCP=1,OW=0 */

    if(!adbms6830_topology_valid(dev))
    {
        return HAL_ERROR;
    }

    adbms6830_increment_u32_sat(&dev->health.s_periodic_diag_count);

    /* Synchronize S to the already-running C average and let the silicon run
     * its C/S comparison. Discharge is inhibited during this diagnostic. */
    status = adbms6830_wakeup_checked(dev);
    if(status == HAL_OK)
    {
        status = adbms6830_cmd_checked(dev, adsv_sync_cmd);
    }
    if(status == HAL_OK)
    {
        status = adbms6830_wait_cooperative(dev, 16000u);
    }
    if(status == HAL_OK)
    {
        /* Refresh Status C so CSxFLT generated by the synchronized comparison
         * is captured before the S open-wire phases alter S measurements. */
        status = adbms6830_read_status(dev, false);
    }

    /* Perform baseline/even/odd S-path open-wire. This path never overwrites
     * the continuously authoritative C result registers. */
    ow_status = (status == HAL_OK) ?
                adbms6830_run_open_wire_diagnostic_path(dev,
                    ADBMS6830_OPEN_WIRE_PATH_S) : status;
    if((status == HAL_OK) && (ow_status != HAL_OK))
    {
        status = ow_status;
    }

    /* Explicitly return the S path to a final single conversion with discharge
     * permitted, after which S stops while C continues. */
    {
        HAL_StatusTypeDef stop_status = adbms6830_wakeup_checked(dev);
        if(stop_status == HAL_OK)
        {
            stop_status = adbms6830_cmd_checked(dev, adsv_stop_cmd);
        }
        if(stop_status == HAL_OK)
        {
            stop_status = adbms6830_wait_cooperative(dev,
                ADBMS6830_OPEN_WIRE_CONVERSION_WAIT_US);
        }
        if((status == HAL_OK) && (stop_status != HAL_OK))
        {
            status = stop_status;
        }
    }

    if(status != HAL_OK)
    {
        adbms6830_increment_u32_sat(&dev->health.s_periodic_diag_fail_count);
    }
    return status;
#else
    (void)dev;
    return HAL_OK;
#endif
}
