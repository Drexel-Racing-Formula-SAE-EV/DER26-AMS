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

/* Read cell voltage result registers commands */
uint8_t adbms6830_RDCVA[2]         = { 0x00, 0x04 };
uint8_t adbms6830_RDCVB[2]         = { 0x00, 0x06 };
uint8_t adbms6830_RDCVC[2]         = { 0x00, 0x08 };
uint8_t adbms6830_RDCVD[2]         = { 0x00, 0x0A };
uint8_t adbms6830_RDCVE[2]         = { 0x00, 0x09 };
uint8_t adbms6830_RDCVF[2]         = { 0x00, 0x0B };

/* Read average cell voltage result registers commands commands */
static uint8_t RDACA[2]         = { 0x00, 0x44 };
static uint8_t RDACB[2]         = { 0x00, 0x46 };
static uint8_t RDACC[2]         = { 0x00, 0x48 };
static uint8_t RDACD[2]         = { 0x00, 0x4A };
static uint8_t RDACE[2]         = { 0x00, 0x49 };
static uint8_t RDACF[2]         = { 0x00, 0x4B };

/* Read s voltage result registers commands */
uint8_t adbms6830_RDSVA[2]         = { 0x00, 0x03 };
uint8_t adbms6830_RDSVB[2]         = { 0x00, 0x05 };
uint8_t adbms6830_RDSVC[2]         = { 0x00, 0x07 };
uint8_t adbms6830_RDSVD[2]         = { 0x00, 0x0D };
uint8_t adbms6830_RDSVE[2]         = { 0x00, 0x0E };
uint8_t adbms6830_RDSVF[2]         = { 0x00, 0x0F };

/* Read filtered cell voltage result registers*/
static uint8_t RDFCA[2]         = { 0x00, 0x12 };
static uint8_t RDFCB[2]         = { 0x00, 0x13 };
static uint8_t RDFCC[2]         = { 0x00, 0x14 };
static uint8_t RDFCD[2]         = { 0x00, 0x15 };
static uint8_t RDFCE[2]         = { 0x00, 0x16 };
static uint8_t RDFCF[2]         = { 0x00, 0x17 };

uint16_t adbms6830_monitored_cell_mask(const adbms6830_driver_t *dev)
{
    if((dev == NULL) || (dev->monitored_cell_count == 0u) ||
       (dev->monitored_cell_count > CELL))
    {
        return 0u;
    }

    return (dev->monitored_cell_count == 16u) ? UINT16_MAX :
           (uint16_t)((1UL << dev->monitored_cell_count) - 1UL);
}

void adbms6830_adcv(adbms6830_driver_t *dev, RD rd, CONT cont, DCP dcp, RSTF rstf, OW_C_S owcs)
{
    (void)adbms6830_adcv_checked(dev, rd, cont, dcp, rstf, owcs);
}

cell_result_t adbms6830_adcv_checked(adbms6830_driver_t *dev,
                                                RD rd,
                                                CONT cont,
                                                DCP dcp,
                                                RSTF rstf,
                                                OW_C_S owcs)
{
    uint8_t cmd[2];
    cell_result_t status;
    cmd[0] = 0x02u | (uint8_t)rd;
    cmd[1] = ((uint8_t)cont << 7u) | ((uint8_t)dcp << 4u)
           | ((uint8_t)rstf << 2u) | ((uint8_t)owcs & 0x03u) | 0x60u;
    /* Every ADCV restarts the C converters and resets CCTS. A diagnostic ADCV
     * therefore invalidates the post-ECO "continuous C already established"
     * state until the production command is explicitly issued again. */
    if(dev != NULL)
    {
        dev->continuous_c_running = false;
    }
    status = adbms6830_wakeup_checked(dev);
    return (status == CELL_OK) ? adbms6830_cmd_checked(dev, cmd) : status;
}

cell_result_t adbms6830_start_adc_cell_voltage_measurement(adbms6830_driver_t *dev)
{
#if AMS_ENABLE_PERIODIC_S_DIAGNOSTIC && AMS_S_PATH_ECO_VALIDATED
    /* Post-ECO production architecture: keep the primary C converters
     * continuous and uninterrupted so raw C remains authoritative and the
     * AVG8/IIR products retain continuous history. The independent S path is
     * brought up only by adbms6830_run_s_periodic_diagnostic(). */
    cell_result_t status;
    if(dev == NULL)
    {
        return CELL_ERROR;
    }
    if(dev->continuous_c_running)
    {
        return CELL_OK;
    }
    status = adbms6830_adcv_checked(dev,
                                    RD_OFF,
                                    CONTINUOUS,
                                    DCP_OFF,
                                    RSTF_OFF,
                                    OW_OFF_ALL_CH);
    if(status == CELL_OK)
    {
        dev->continuous_c_running = true;
    }
    return status;
#else
#if AMS_VOLTAGE_MODE == AMS_VOLTAGE_MODE_C_ONLY_MVP
    /* Current hardware has no qualified S input network. Explicit C-only
     * acquisition must not trigger the redundant C/S conversion sequence. */
    return adbms6830_adcv_checked(dev,RD_OFF,CONTINUOUS,DCP_OFF,RSTF_OFF,OW_OFF_ALL_CH);
#else
    /* Current Rev5 hardware intentionally keeps S observable because the
     * S2N-S15N routing defect is still under qualification. Published voltage
     * remains C-authoritative; there is no automatic S fallback. */
    return adbms6830_adcv_checked(dev,
                                 RD_ON,
                                 CONTINUOUS,
                                 DCP_OFF,
                                 RSTF_OFF,
                                 OW_OFF_ALL_CH);
#endif
#endif
}

//void adbms6830_parse_cell(adbms6830_driver_t *dev, uint8_t *data, GRP grp)
//{
//    for (uint8_t curr_ic = 0; curr_ic < (uint8_t)dev->num_ics; curr_ic++)
//    {
//        uint8_t *d = &data[curr_ic * RX_DATA];
//
//        switch (grp)
//        {
//        case A:
//            dev->ics[curr_ic].cell.c_codes[0]  = (int16_t)((uint16_t)d[0] | ((uint16_t)d[1] << 8u));
//            dev->ics[curr_ic].cell.c_codes[1]  = (int16_t)((uint16_t)d[2] | ((uint16_t)d[3] << 8u));
//            dev->ics[curr_ic].cell.c_codes[2]  = (int16_t)((uint16_t)d[4] | ((uint16_t)d[5] << 8u));
//            break;
//        case B:
//            dev->ics[curr_ic].cell.c_codes[3]  = (int16_t)((uint16_t)d[0] | ((uint16_t)d[1] << 8u));
//            dev->ics[curr_ic].cell.c_codes[4]  = (int16_t)((uint16_t)d[2] | ((uint16_t)d[3] << 8u));
//            dev->ics[curr_ic].cell.c_codes[5]  = (int16_t)((uint16_t)d[4] | ((uint16_t)d[5] << 8u));
//            break;
//        case C:
//            dev->ics[curr_ic].cell.c_codes[6]  = (int16_t)((uint16_t)d[0] | ((uint16_t)d[1] << 8u));
//            dev->ics[curr_ic].cell.c_codes[7]  = (int16_t)((uint16_t)d[2] | ((uint16_t)d[3] << 8u));
//            dev->ics[curr_ic].cell.c_codes[8]  = (int16_t)((uint16_t)d[4] | ((uint16_t)d[5] << 8u));
//            break;
//        case D:
//            dev->ics[curr_ic].cell.c_codes[9]  = (int16_t)((uint16_t)d[0] | ((uint16_t)d[1] << 8u));
//            dev->ics[curr_ic].cell.c_codes[10] = (int16_t)((uint16_t)d[2] | ((uint16_t)d[3] << 8u));
//            dev->ics[curr_ic].cell.c_codes[11] = (int16_t)((uint16_t)d[4] | ((uint16_t)d[5] << 8u));
//            break;
//        case E:
//            dev->ics[curr_ic].cell.c_codes[12] = (int16_t)((uint16_t)d[0] | ((uint16_t)d[1] << 8u));
//            dev->ics[curr_ic].cell.c_codes[13] = (int16_t)((uint16_t)d[2] | ((uint16_t)d[3] << 8u));
//            dev->ics[curr_ic].cell.c_codes[14] = (int16_t)((uint16_t)d[4] | ((uint16_t)d[5] << 8u));
//            break;
//        case F:
//            dev->ics[curr_ic].cell.c_codes[15] = (int16_t)((uint16_t)d[0] | ((uint16_t)d[1] << 8u));
//            break;
//        default:
//            break;
//        }
//
//        uint16_t received_pec = (uint16_t)(((d[RX_DATA - 2u] & 0x03u) << 8u)
//                                           | d[RX_DATA - 1u]);
//        uint16_t calc_pec     = pec10_calc(1, RX_DATA - 2, d);
//
//        dev->ics[curr_ic].cccrc.cmd_cntr = d[RX_DATA - 2u] >> 2u;
//        dev->ics[curr_ic].cccrc.cell_pec = (received_pec != calc_pec) ? 1u : 0u;
//    }
//}

static uint16_t adbms6830_cell_group_mask(GRP grp)
{
    switch(grp)
    {
        case A: return 0x0007u;       /* cells 0..2 */
        case B: return 0x0038u;       /* cells 3..5 */
        case C: return 0x01C0u;       /* cells 6..8 */
        case D: return 0x0E00u;       /* cells 9..11 */
        case E: return 0x7000u;       /* cells 12..14 */
        case F: return 0x8000u;       /* cell 15, unused on DER26 SMB */
        default: return 0u;
    }
}

void adbms6830_parse_cell(adbms6830_driver_t *dev, uint8_t *data, GRP grp)
{
    if(!adbms6830_topology_valid(dev) || (data == NULL))
    {
        return;
    }

    #define IS_VALID_CODE(lo, hi) \
        (!((d[lo] == 0xFFu) && (d[hi] == 0xFFu)) && \
         !((d[lo] == 0x00u) && (d[hi] == 0x80u)))

    #define STORE_CODE(idx, byte_lo, byte_hi)                                       \
    do {                                                                            \
        if (IS_VALID_CODE(byte_lo, byte_hi)) {                                      \
            dev->ics[curr_ic].cell.c_codes[idx] =                                   \
                (int16_t)((uint16_t)d[byte_lo] | ((uint16_t)d[byte_hi] << 8u));    \
            if(curr_ic < ADBMS6830_MAX_TRACKED_ICS) {                              \
                dev->last_cell_updated_mask[curr_ic] |= (uint16_t)(1u << (idx));   \
            }                                                                       \
        }                                                                           \
    } while(0)

    for (uint8_t curr_ic = 0; curr_ic < (uint8_t)dev->num_ics; curr_ic++)
    {
        uint8_t *d = &data[curr_ic * RX_DATA];

        uint16_t received_pec = (uint16_t)(((d[RX_DATA - 2u] & 0x03u) << 8u)
                                           | d[RX_DATA - 1u]);
        uint16_t calc_pec     = pec10_calc(1, RX_DATA - 2, d);
        dev->ics[curr_ic].cccrc.cmd_cntr = d[RX_DATA - 2u] >> 2u;
        dev->ics[curr_ic].cccrc.cell_pec = (received_pec != calc_pec) ? 1u : 0u;

        if (dev->ics[curr_ic].cccrc.cell_pec)
        {
            if(curr_ic < ADBMS6830_MAX_TRACKED_ICS)
            {
                dev->last_cell_pec_mask[curr_ic] |= adbms6830_cell_group_mask(grp);
            }
            continue;
        }

        /* A valid PEC proves the bytes were received intact, but a command
         * counter mismatch means they do not belong to the transaction that
         * requested them.  Do not refresh any cells from that IC/group. */
        if(!adbms6830_read_packet_counter_ok(dev, curr_ic))
        {
            continue;
        }

        switch (grp)
        {
        case A:
            STORE_CODE(0,  0, 1);
            STORE_CODE(1,  2, 3);
            STORE_CODE(2,  4, 5);
            break;
        case B:
            STORE_CODE(3,  0, 1);
            STORE_CODE(4,  2, 3);
            STORE_CODE(5,  4, 5);
            break;
        case C:
            STORE_CODE(6,  0, 1);
            STORE_CODE(7,  2, 3);
            STORE_CODE(8,  4, 5);
            break;
        case D:
            STORE_CODE(9,  0, 1);
            STORE_CODE(10, 2, 3);
            STORE_CODE(11, 4, 5);
            break;
        case E:
            STORE_CODE(12, 0, 1);
            STORE_CODE(13, 2, 3);
            STORE_CODE(14, 4, 5);
            break;
        case F:
            STORE_CODE(15, 0, 1);
            break;
        default:
            break;
        }
    }

    #undef STORE_CODE
    #undef IS_VALID_CODE
}

static void adbms6830_mask_open_wire_cells(adbms6830_driver_t *dev)
{
    if(!adbms6830_topology_valid(dev))
    {
        return;
    }

    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
    {
        /* The most recent complete even/odd diagnostic owns this channel mask.
         * Suppress apparently plausible normal C-ADC data from a lead already
         * diagnosed open. A later complete pass may clear the active mask, but
         * the application safety fault remains latched until reset. */
        dev->last_cell_updated_mask[ic] &=
            (uint16_t)~dev->diag[ic].open_wire_fault_mask;
    }
}

static void adbms6830_parse_cell_product(adbms6830_driver_t *dev,
                                         const uint8_t *data,
                                         GRP grp,
                                         bool filtered)
{
    uint8_t first_cell;
    uint16_t group_mask;

    if(!adbms6830_topology_valid(dev) || (data == NULL))
    {
        return;
    }

    first_cell = adbms6830_cell_group_first_index(grp);
    group_mask = adbms6830_cell_group_mask(grp);
    if((first_cell == UINT8_MAX) || (group_mask == 0u))
    {
        return;
    }

    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
    {
        const uint8_t *packet = &data[(uint16_t)ic * RX_DATA];
        bool pec_ok = adbms6830_read_packet_pec_ok(packet);
        bool counter_ok = adbms6830_read_packet_counter_ok(dev, ic);
        uint16_t *updated = filtered ? &dev->last_fcell_updated_mask[ic] :
                                      &dev->last_acell_updated_mask[ic];
        uint16_t *pec_mask = filtered ? &dev->last_fcell_pec_mask[ic] :
                                       &dev->last_acell_pec_mask[ic];

        if(!pec_ok)
        {
            *pec_mask |= group_mask;
            continue;
        }
        if(!counter_ok)
        {
            continue;
        }

        for(uint8_t slot = 0u; slot < 3u; slot++)
        {
            uint8_t cell = (uint8_t)(first_cell + slot);
            uint8_t lo = (uint8_t)(slot * 2u);
            uint8_t hi = (uint8_t)(lo + 1u);
            int16_t code;

            if(cell >= dev->monitored_cell_count)
            {
                continue;
            }
            if(((packet[lo] == 0xFFu) && (packet[hi] == 0xFFu)) ||
               ((packet[lo] == 0x00u) && (packet[hi] == 0x80u)))
            {
                continue;
            }

            code = (int16_t)((uint16_t)packet[lo] |
                             ((uint16_t)packet[hi] << 8u));
            if(filtered)
            {
                dev->ics[ic].fcell.fc_codes[cell] = code;
            }
            else
            {
                dev->ics[ic].acell.ac_codes[cell] = code;
            }
            *updated |= (uint16_t)(1u << cell);
        }
    }
}

static cell_result_t adbms6830_capture_coherent_cadc_counter(
    adbms6830_driver_t *dev,
    const uint8_t *data)
{
    uint16_t expected_mask;
    uint16_t valid_mask = 0u;
    uint16_t fault_mask = 0u;

    if(!adbms6830_topology_valid(dev) || (data == NULL))
    {
        return CELL_ERROR;
    }

    expected_mask = adbms6830_expected_ic_mask(dev);
    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
    {
        const uint8_t *packet = &data[(uint16_t)ic * RX_DATA];
        uint16_t bit = (uint16_t)(1u << ic);
        uint16_t ct;
        uint16_t ccts;

        if(!adbms6830_read_packet_pec_ok(packet) ||
           !adbms6830_read_packet_counter_ok(dev, ic))
        {
            fault_mask |= bit;
            continue;
        }

        ct = (uint16_t)(((uint16_t)(packet[2] & 0x1Fu) << 6u) |
                        ((uint16_t)(packet[3] & 0xFCu) >> 2u));
        ccts = (uint16_t)((ct << 2u) | (uint16_t)(packet[3] & 0x03u));
        ccts &= 0x1FFFu;
        dev->health.cadc_ccts_last[ic] = ccts;
        valid_mask |= bit;

#if AMS_ENABLE_PERIODIC_S_DIAGNOSTIC && AMS_S_PATH_ECO_VALIDATED
        /* In the post-ECO architecture C conversion is intentionally left
         * running between scans.  Equal coherent counters on consecutive
         * epochs are therefore a real stale-conversion indication.  Modular
         * wrap (including a value of zero) is valid as long as it advanced. */
        if((dev->health.cadc_ccts_initialized_mask & bit) != 0u)
        {
            uint16_t previous = dev->health.cadc_ccts_previous[ic];
            uint16_t delta = (uint16_t)((ccts - previous) & 0x1FFFu);
            if(delta == 0u)
            {
                fault_mask |= bit;
            }
        }
#else
        /* Current Rev5 restarts ADCV for each scan. After the bounded
         * conversion wait the coherent counter must have left reset zero.
         * This catches a plausible-but-stale C register image without adding
         * a guessed minimum conversion-count threshold. */
        if(ccts == 0u)
        {
            fault_mask |= bit;
        }
#endif

        dev->health.cadc_ccts_previous[ic] = ccts;
        dev->health.cadc_ccts_initialized_mask |= bit;
    }

    dev->health.cadc_ccts_valid_ic_mask = valid_mask;
    dev->health.cadc_ccts_fault_ic_mask = fault_mask;
    dev->health.sticky_cadc_ccts_fault_ic_mask |= fault_mask;
    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
    {
        if((fault_mask & (uint16_t)(1u << ic)) != 0u)
        {
            adbms6830_increment_u32_sat(&dev->health.cadc_ccts_fault_count[ic]);
        }
    }

    return ((valid_mask == expected_mask) && (fault_mask == 0u)) ?
           CELL_OK : CELL_ERROR;
}

static void adbms6830_invalidate_avg8_product(adbms6830_driver_t *dev)
{
    if(dev == NULL)
    {
        return;
    }
    memset(dev->last_acell_updated_mask, 0, sizeof(dev->last_acell_updated_mask));
    memset(dev->last_acell_pec_mask, 0, sizeof(dev->last_acell_pec_mask));
}

static void adbms6830_invalidate_filtered_product(adbms6830_driver_t *dev)
{
    if(dev == NULL)
    {
        return;
    }
    memset(dev->last_fcell_updated_mask, 0, sizeof(dev->last_fcell_updated_mask));
    memset(dev->last_fcell_pec_mask, 0, sizeof(dev->last_fcell_pec_mask));
    dev->filtered_voltage_ready = false;
    dev->filtered_successful_epoch_count = 0u;
}

static cell_result_t adbms6830_read_voltage_epoch(adbms6830_driver_t *dev,
                                                       bool read_avg8,
                                                       bool read_filtered)
{
    static uint8_t *const raw_commands[] = {adbms6830_RDCVA, adbms6830_RDCVB, adbms6830_RDCVC, adbms6830_RDCVD, adbms6830_RDCVE, adbms6830_RDCVF};
    static uint8_t *const avg_commands[] = {RDACA, RDACB, RDACC, RDACD, RDACE, RDACF};
    static uint8_t *const filt_commands[] = {RDFCA, RDFCB, RDFCC, RDFCD, RDFCE, RDFCF};
    static const GRP groups[] = {A, B, C, D, E, F};
    cell_result_t critical_error = CELL_OK;
    cell_result_t status = CELL_OK;
    bool snapped = false;

    for(uint8_t ic = 0u; ic < ADBMS6830_MAX_TRACKED_ICS; ic++)
    {
        dev->last_cell_updated_mask[ic] = 0u;
        dev->last_cell_pec_mask[ic] = 0u;
        dev->last_acell_updated_mask[ic] = 0u;
        dev->last_acell_pec_mask[ic] = 0u;
        dev->last_fcell_updated_mask[ic] = 0u;
        dev->last_fcell_pec_mask[ic] = 0u;
        dev->last_temp_updated_mask[ic] = 0u;
        dev->diag[ic].statd_valid = false;
    }
    dev->health.cadc_ccts_valid_ic_mask = 0u;
    dev->health.cadc_ccts_fault_ic_mask = 0u;

    status = adbms6830_wakeup_checked(dev);
    if(status != CELL_OK)
    {
        return status;
    }

#if AMS_ENABLE_ADBMS_AWAKE_SESSION
    adbms6830_session_open(dev);
#endif
    status = adbms6830_cmd_checked(dev, adbms6830_SNAP);
    if(status == CELL_OK)
    {
        dev->session.coherent_snapshot_active = true;
        snapped = true;
        status = adbms6830_us_delay(dev, 10u);
    }
    if(status != CELL_OK)
    {
        critical_error = status;
    }

    /* Raw C voltage is the safety-authoritative product. Any raw group
     * integrity failure invalidates this coherent epoch. */
    cell_result_t missing_reply = CELL_OK;
    for(uint8_t group = 0u;
        (critical_error == CELL_OK) &&
        (group < (uint8_t)(sizeof(groups) / sizeof(groups[0])));
        group++)
    {
        status = adbms6830_rd48_checked(dev, raw_commands[group], shared_buf);
        if(status == CELL_OK)
        {
            adbms6830_parse_cell(dev, shared_buf, groups[group]);
            if(!adbms6830_last_read_integrity_ok(dev))
            {
                status = CELL_ERROR;
#if AMS_TEST_RELAXED
                /* BMS_OK can stay on, so the cells of the other chips must
                 * still be read and judged. */
                if((dev->health.last_pec_pass_mask != 0u) &&
                   (dev->health.last_cmd_counter_mismatch_mask == 0u))
                {
                    missing_reply = CELL_ERROR;
                    status = CELL_OK;
                }
#endif
            }
        }
        if(status != CELL_OK)
        {
            critical_error = status;
        }
    }
    if(critical_error == CELL_OK)
    {
        critical_error = missing_reply;
    }

    /* Status C is captured in the same SNAP epoch as raw C. CCTS is an
     * independent freshness proof for the C converter. Unlike AVG8/IIR, a
     * failed/stalled coherent conversion counter makes the raw image unsafe. */
    if(critical_error == CELL_OK)
    {
        status = adbms6830_rd48_checked(dev, adbms6830_RDSTATC, shared_buf);
        if(status == CELL_OK)
        {
            adbms6830_increment_u32_sat(&dev->health.coherent_statc_read_count);
            adbms6830_parse_statc(dev, shared_buf);
            if(!adbms6830_last_read_integrity_ok(dev) ||
               (adbms6830_capture_coherent_cadc_counter(dev, shared_buf) != CELL_OK))
            {
                status = CELL_ERROR;
            }
        }
        if(status != CELL_OK)
        {
            adbms6830_increment_u32_sat(&dev->health.coherent_statc_read_fail_count);
            critical_error = status;
        }
    }

    /* Status D is also frozen by SNAP, so keep the ASIC CxOV/CxUV image
     * aligned with the raw software-threshold image. A transport error here
     * is diagnostic degradation rather than permission to discard otherwise
     * valid raw C measurements. A guard expiry is different: the coherent
     * snapshot session itself has become uncertain and must restart. */
    if(critical_error == CELL_OK)
    {
        status = adbms6830_rd48_checked(dev, adbms6830_RDSTATD, shared_buf);
        if(status == CELL_OK)
        {
            adbms6830_increment_u32_sat(&dev->health.coherent_statd_read_count);
            adbms6830_parse_statd(dev, shared_buf);
            if(!adbms6830_last_read_integrity_ok(dev))
            {
                status = CELL_ERROR;
            }
        }
        if(status != CELL_OK)
        {
            adbms6830_increment_u32_sat(&dev->health.coherent_statd_read_fail_count);
            for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
            {
                dev->diag[ic].statd_valid = false;
            }
            if(status == CELL_BUSY)
            {
                critical_error = status;
            }
        }
    }

    /* AVG8 and filtered values are estimator/diagnostic products only. A PEC
     * or register failure in either product withdraws that product but never
     * revokes a clean raw safety image. A session guard expiry still forces a
     * coherent-epoch restart because no product may be spliced across wakes. */
    if(read_avg8 && (critical_error == CELL_OK))
    {
        cell_result_t product_status = CELL_OK;
        for(uint8_t group = 0u;
            group < (uint8_t)(sizeof(groups) / sizeof(groups[0]));
            group++)
        {
            status = adbms6830_rd48_checked(dev, avg_commands[group], shared_buf);
            if(status == CELL_OK)
            {
                adbms6830_parse_cell_product(dev, shared_buf, groups[group], false);
                if(!adbms6830_last_read_integrity_ok(dev))
                {
                    status = CELL_ERROR;
                }
            }
            if(status != CELL_OK)
            {
                product_status = status;
                break;
            }
        }
        if(product_status == CELL_OK)
        {
            adbms6830_increment_u32_sat(&dev->health.avg8_read_count);
        }
        else
        {
            adbms6830_increment_u32_sat(&dev->health.avg8_read_fail_count);
            adbms6830_invalidate_avg8_product(dev);
            if(product_status == CELL_BUSY)
            {
                critical_error = product_status;
            }
        }
    }

    if(read_filtered && (critical_error == CELL_OK))
    {
        cell_result_t product_status = CELL_OK;
        for(uint8_t group = 0u;
            group < (uint8_t)(sizeof(groups) / sizeof(groups[0]));
            group++)
        {
            status = adbms6830_rd48_checked(dev, filt_commands[group], shared_buf);
            if(status == CELL_OK)
            {
                adbms6830_parse_cell_product(dev, shared_buf, groups[group], true);
                if(!adbms6830_last_read_integrity_ok(dev))
                {
                    status = CELL_ERROR;
                }
            }
            if(status != CELL_OK)
            {
                product_status = status;
                break;
            }
        }
        if(product_status == CELL_OK)
        {
            adbms6830_increment_u32_sat(&dev->health.filtered_read_count);
            if(dev->filtered_successful_epoch_count < UINT8_MAX)
            {
                dev->filtered_successful_epoch_count++;
            }
            /* Require two complete coherent filtered epochs after reset. At
             * the 10 Hz vehicle cadence this is >=100 ms, conservatively past
             * the 21 Hz filter's ~52 ms 0.1% settling time. */
            if((AMS_ADBMS_IIR_FC != 0u) &&
               (dev->filtered_successful_epoch_count >= 2u))
            {
                dev->filtered_voltage_ready = true;
            }
        }
        else
        {
            adbms6830_increment_u32_sat(&dev->health.filtered_read_fail_count);
            adbms6830_invalidate_filtered_product(dev);
            if(product_status == CELL_BUSY)
            {
                critical_error = product_status;
            }
        }
    }

    if(snapped)
    {
        /* If a session-age guard expired during a coherent snapshot, do not
         * silently re-wake and splice epochs. A best-effort wake+UNSNAP is
         * cleanup only; the caller discards/restarts the whole image. */
        dev->session.coherent_snapshot_active = false;
        if(critical_error == CELL_BUSY)
        {
            (void)adbms6830_wakeup_checked(dev);
        }
        status = adbms6830_cmd_checked(dev, adbms6830_UNSNAP);
        if((status != CELL_OK) && (critical_error == CELL_OK))
        {
            critical_error = status;
        }
    }

#if AMS_ENABLE_ADBMS_AWAKE_SESSION
    adbms6830_session_close(dev);
#endif
    return critical_error;
}

cell_result_t adbms6830_read_cell_voltage_products(adbms6830_driver_t *dev,
                                                       bool read_avg8,
                                                       bool read_filtered)
{
    cell_result_t status;

    if(!adbms6830_topology_valid(dev))
    {
        return CELL_ERROR;
    }

    for(uint8_t attempt = 0u; attempt < 2u; attempt++)
    {
        status = adbms6830_read_voltage_epoch(dev, read_avg8, read_filtered);
        if(status == CELL_OK)
        {
            adbms6830_mask_open_wire_cells(dev);
            return CELL_OK;
        }

        /* Retry exactly once for any coherent-epoch transport/integrity
         * failure. CELL_BUSY is the explicit session-age restart request; a
         * PEC/SPI/UNSNAP error can also be a transient consequence of the
         * unavoidable guard check/act preemption race. The second failure is
         * returned to the existing per-scan read-fault qualification. */
        if(attempt == 0u)
        {
            if(dev->session.coherent_restart_count != UINT32_MAX)
            {
                dev->session.coherent_restart_count++;
            }
            continue;
        }
        break;
    }

    if(dev->session.coherent_restart_fail_count != UINT32_MAX)
    {
        dev->session.coherent_restart_fail_count++;
    }
    adbms6830_mask_open_wire_cells(dev);
    return status;
}

cell_result_t adbms6830_read_cell_voltages(adbms6830_driver_t *dev)
{
    return adbms6830_read_cell_voltage_products(dev, false, false);
}


static void adbms6830_parse_scell(adbms6830_driver_t *dev,
                                  const uint8_t *data,
                                  GRP grp)
{
    uint8_t first_cell;
    uint16_t group_mask;

    if(!adbms6830_topology_valid(dev) || (data == NULL))
    {
        return;
    }

    first_cell = adbms6830_cell_group_first_index(grp);
    group_mask = adbms6830_cell_group_mask(grp);
    if((first_cell == UINT8_MAX) || (group_mask == 0u))
    {
        return;
    }

    for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
    {
        const uint8_t *packet = &data[(uint16_t)ic * RX_DATA];
        bool pec_ok = adbms6830_read_packet_pec_ok(packet);
        bool counter_ok = adbms6830_read_packet_counter_ok(dev, ic);

        dev->ics[ic].cccrc.scell_pec = pec_ok ? 0u : 1u;
        if(!pec_ok)
        {
            dev->last_scell_pec_mask[ic] |= group_mask;
            continue;
        }
        if(!counter_ok)
        {
            continue;
        }

        for(uint8_t slot = 0u; slot < 3u; slot++)
        {
            uint8_t cell = (uint8_t)(first_cell + slot);
            uint8_t lo = (uint8_t)(slot * 2u);
            uint8_t hi = (uint8_t)(lo + 1u);
            bool code_valid;

            if(cell >= dev->monitored_cell_count)
            {
                continue;
            }

            code_valid = !(((packet[lo] == 0xFFu) && (packet[hi] == 0xFFu)) ||
                           ((packet[lo] == 0x00u) && (packet[hi] == 0x80u)));
            if(!code_valid)
            {
                continue;
            }

            dev->ics[ic].scell.sc_codes[cell] =
                (int16_t)((uint16_t)packet[lo] |
                          ((uint16_t)packet[hi] << 8u));
            dev->last_scell_updated_mask[ic] |= (uint16_t)(1u << cell);
        }
    }
}

cell_result_t adbms6830_capture_cs_comparison(adbms6830_driver_t *dev)
{
    static uint8_t *const c_commands[] = {adbms6830_RDCVA, adbms6830_RDCVB, adbms6830_RDCVC, adbms6830_RDCVD, adbms6830_RDCVE, adbms6830_RDCVF};
    static uint8_t *const s_commands[] = {adbms6830_RDSVA, adbms6830_RDSVB, adbms6830_RDSVC, adbms6830_RDSVD, adbms6830_RDSVE, adbms6830_RDSVF};
    static const GRP groups[] = {A, B, C, D, E, F};
    cell_result_t first_error = CELL_OK;
    cell_result_t status;
    uint16_t monitored_mask;
    uint8_t group_count;
    bool snapped = false;
    bool read_session_owned = false;

    if(!adbms6830_topology_valid(dev))
    {
        return CELL_ERROR;
    }

    monitored_mask = adbms6830_monitored_cell_mask(dev);
    if(monitored_mask == 0u)
    {
        return CELL_ERROR;
    }
    group_count = (uint8_t)((dev->monitored_cell_count + 2u) / 3u);
    if(group_count > (uint8_t)(sizeof(groups) / sizeof(groups[0])))
    {
        return CELL_ERROR;
    }

    for(uint8_t ic = 0u; ic < ADBMS6830_MAX_TRACKED_ICS; ic++)
    {
        dev->last_cell_updated_mask[ic] = 0u;
        dev->last_cell_pec_mask[ic] = 0u;
        dev->last_scell_updated_mask[ic] = 0u;
        dev->last_scell_pec_mask[ic] = 0u;
    }

    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = ADBMS6830_SPI_OP_CS_COMPARE;
    }

    /* Recreate the exact startup comparison that is currently asserting
     * CSxFLT: clear the old latch, request a single redundant C/S conversion
     * with filter reset, and wait the documented worst-case completion time. */
    status = adbms6830_clear_all_flags(dev);
    if(status == CELL_OK)
    {
        status = adbms6830_adcv_checked(dev,
                                        RD_ON,
                                        SINGLE,
                                        DCP_OFF,
                                        RSTF_ON,
                                        OW_OFF_ALL_CH);
    }
    if(status == CELL_OK)
    {
        status = adbms6830_wait_cooperative(dev,
                                    ADBMS6830_REDUNDANT_CONVERSION_WAIT_US);
    }
    if(status != CELL_OK)
    {
        first_error = status;
    }

    /* Hold one coherent conversion image while both register banks and the
     * associated Status-C comparison latch are read. */
    if(first_error == CELL_OK)
    {
        status = adbms6830_read_session_begin(dev, &read_session_owned);
        if(status == CELL_OK)
        {
            status = adbms6830_cmd_checked(dev, adbms6830_SNAP);
        }
        if(status == CELL_OK)
        {
            dev->session.coherent_snapshot_active = true;
            status = adbms6830_us_delay(dev, 10u);
        }
        if(status == CELL_OK)
        {
            snapped = true;
        }
        else
        {
            first_error = status;
        }
    }

    if(snapped)
    {
        for(uint8_t group = 0u; group < group_count; group++)
        {
            status = adbms6830_rd48_checked(dev, c_commands[group], shared_buf);
            if(status == CELL_OK)
            {
                adbms6830_parse_cell(dev, shared_buf, groups[group]);
                if(!adbms6830_last_read_integrity_ok(dev))
                {
                    status = CELL_ERROR;
                }
            }
            if((status != CELL_OK) && (first_error == CELL_OK))
            {
                first_error = status;
            }
        }

        for(uint8_t group = 0u; group < group_count; group++)
        {
            status = adbms6830_rd48_checked(dev, s_commands[group], shared_buf);
            if(status == CELL_OK)
            {
                adbms6830_parse_scell(dev, shared_buf, groups[group]);
                if(!adbms6830_last_read_integrity_ok(dev))
                {
                    status = CELL_ERROR;
                }
            }
            if((status != CELL_OK) && (first_error == CELL_OK))
            {
                first_error = status;
            }
        }

        /* Read Status C even when one register group failed so the command
         * still returns the freshest CSxFLT image alongside partial data. */
        status = adbms6830_rd48_checked(dev, adbms6830_RDSTATC, shared_buf);
        if(status == CELL_OK)
        {
            adbms6830_parse_statc(dev, shared_buf);
            if(!adbms6830_last_read_integrity_ok(dev))
            {
                status = CELL_ERROR;
            }
        }
        if((status != CELL_OK) && (first_error == CELL_OK))
        {
            first_error = status;
        }
    }

    /* Always release SNAP after it was accepted. If the guard expired during
     * the diagnostic epoch, coherence is already lost, so a re-wake here is
     * cleanup only and never licenses the partial image. */
    if(snapped)
    {
        dev->session.coherent_snapshot_active = false;
        status = adbms6830_session_require_awake(dev);
        if(status == CELL_OK)
        {
            status = adbms6830_cmd_checked(dev, adbms6830_UNSNAP);
        }
        if((status != CELL_OK) && (first_error == CELL_OK))
        {
            first_error = status;
        }
    }
    adbms6830_read_session_end(dev, read_session_owned);

    if(first_error == CELL_OK)
    {
        for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
        {
            if(((dev->last_cell_updated_mask[ic] & monitored_mask) != monitored_mask) ||
               ((dev->last_scell_updated_mask[ic] & monitored_mask) != monitored_mask) ||
               !dev->diag[ic].statc_valid)
            {
                first_error = CELL_ERROR;
                break;
            }
        }
    }

    adbms6830_diag_note_status(dev, ADBMS6830_SPI_OP_CS_COMPARE, first_error);
    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = ADBMS6830_SPI_OP_CS_COMPARE;
        dev->spi_debug.last_status = first_error;
    }
    return first_error;
}

cell_result_t adbms6830_capture_s_adc(adbms6830_driver_t *dev)
{
    static uint8_t *const s_commands[ADBMS6830_SADC_GROUP_COUNT] =
    {
        adbms6830_RDSVA, adbms6830_RDSVB, adbms6830_RDSVC, adbms6830_RDSVD, adbms6830_RDSVE, adbms6830_RDSVF
    };
    static const GRP groups[ADBMS6830_SADC_GROUP_COUNT] =
    {
        A, B, C, D, E, F
    };
    uint8_t adsv_cmd[2];
    adbms6830_sadc_debug_t *dbg;
    cell_result_t first_error = CELL_OK;
    cell_result_t status;
    uint16_t monitored_mask;
    uint8_t group_count;
    bool read_session_owned = false;

    if(!adbms6830_topology_valid(dev))
    {
        return CELL_ERROR;
    }

    monitored_mask = adbms6830_monitored_cell_mask(dev);
    if(monitored_mask == 0u)
    {
        return CELL_ERROR;
    }

    group_count = (uint8_t)((dev->monitored_cell_count + 2u) / 3u);
    if((group_count == 0u) || (group_count > ADBMS6830_SADC_GROUP_COUNT))
    {
        return CELL_ERROR;
    }

    dbg = &dev->sadc_debug;
    memset(dbg, 0, sizeof(*dbg));
    dbg->valid = true;
    dbg->group_count = group_count;
    dbg->expected_ic_mask = adbms6830_expected_ic_mask(dev);
    dbg->wake_status = CELL_ERROR;
    dbg->command_status = CELL_ERROR;
    dbg->delay_status = CELL_ERROR;
    dbg->overall_status = CELL_ERROR;
    for(uint8_t group = 0u; group < ADBMS6830_SADC_GROUP_COUNT; group++)
    {
        dbg->group_read_status[group] = CELL_ERROR;
    }

    for(uint8_t ic = 0u; ic < ADBMS6830_MAX_TRACKED_ICS; ic++)
    {
        dev->last_scell_updated_mask[ic] = 0u;
        dev->last_scell_pec_mask[ic] = 0u;
    }

    /* Standalone ADSV, single conversion, discharge disabled, open-wire
     * switches disabled. This is the same proven command encoding used by the
     * open-wire baseline path, without enabling any diagnostic switch. */
    adsv_cmd[0] = 0x01u;
    adsv_cmd[1] = ((uint8_t)SINGLE << 7u) |
                  ((uint8_t)DCP_OFF << 4u) |
                  ((uint8_t)OW_OFF_ALL_CH & 0x03u) |
                  0x68u;

    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = ADBMS6830_SPI_OP_S_ADC_DUMP;
    }

    dbg->wake_status = adbms6830_wakeup_checked(dev);
    if(dbg->wake_status == CELL_OK)
    {
        dbg->command_status = adbms6830_cmd_checked(dev, adsv_cmd);
    }
    if(dbg->command_status == CELL_OK)
    {
        dbg->delay_status = adbms6830_wait_cooperative(
            dev,
            ADBMS6830_OPEN_WIRE_CONVERSION_WAIT_US);
    }

    if(dbg->wake_status != CELL_OK)
    {
        first_error = dbg->wake_status;
    }
    else if(dbg->command_status != CELL_OK)
    {
        first_error = dbg->command_status;
    }
    else if(dbg->delay_status != CELL_OK)
    {
        first_error = dbg->delay_status;
    }

    if(first_error == CELL_OK)
    {
        status = adbms6830_read_session_begin(dev, &read_session_owned);
        if(status != CELL_OK)
        {
            first_error = status;
        }
    }

    if(first_error == CELL_OK)
    {
        for(uint8_t group = 0u; group < group_count; group++)
        {
            status = adbms6830_rd48_checked(dev, s_commands[group], shared_buf);
            dbg->group_read_status[group] = status;

            if(status != CELL_OK)
            {
                if(first_error == CELL_OK)
                {
                    first_error = status;
                }
                continue;
            }

            for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
            {
                memcpy(dbg->packet[ic][group],
                       &shared_buf[(uint16_t)ic * RX_DATA],
                       RX_DATA);
            }

            dbg->pec_pass_mask[group] = dev->health.last_pec_pass_mask;
            dbg->pec_fail_mask[group] = dev->health.last_pec_fail_mask;
            dbg->counter_mismatch_mask[group] =
                dev->health.last_cmd_counter_mismatch_mask;
            dbg->transport_valid_mask[group] =
                (uint16_t)(dbg->pec_pass_mask[group] &
                           (uint16_t)~dbg->counter_mismatch_mask[group] &
                           dbg->expected_ic_mask);

            adbms6830_parse_scell(dev, shared_buf, groups[group]);
            if(!adbms6830_last_read_integrity_ok(dev) && (first_error == CELL_OK))
            {
                first_error = CELL_ERROR;
            }
        }
    }

    adbms6830_read_session_end(dev, read_session_owned);

    if(first_error == CELL_OK)
    {
        for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
        {
            if((dev->last_scell_updated_mask[ic] & monitored_mask) != monitored_mask)
            {
                first_error = CELL_ERROR;
                break;
            }
        }
    }

    dbg->overall_status = first_error;
    adbms6830_diag_note_status(dev, ADBMS6830_SPI_OP_S_ADC_DUMP, first_error);
    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = ADBMS6830_SPI_OP_S_ADC_DUMP;
        dev->spi_debug.last_status = first_error;
    }

    return first_error;
}


cell_result_t adbms6830_capture_c_adc(adbms6830_driver_t *dev)
{
    static uint8_t *const c_commands[ADBMS6830_CADC_GROUP_COUNT] =
    {
        adbms6830_RDCVA, adbms6830_RDCVB, adbms6830_RDCVC, adbms6830_RDCVD, adbms6830_RDCVE, adbms6830_RDCVF
    };
    static const GRP groups[ADBMS6830_CADC_GROUP_COUNT] =
    {
        A, B, C, D, E, F
    };
    uint8_t adcv_cmd[2];
    adbms6830_cadc_debug_t *dbg;
    cell_result_t first_error = CELL_OK;
    bool observed_busy = false;
    cell_result_t status;
    uint16_t monitored_mask;
    uint8_t group_count;
    bool read_session_owned = false;

    if(!adbms6830_topology_valid(dev))
    {
        return CELL_ERROR;
    }

    monitored_mask = adbms6830_monitored_cell_mask(dev);
    if(monitored_mask == 0u)
    {
        return CELL_ERROR;
    }

    group_count = (uint8_t)((dev->monitored_cell_count + 2u) / 3u);
    if((group_count == 0u) || (group_count > ADBMS6830_CADC_GROUP_COUNT))
    {
        return CELL_ERROR;
    }

    dbg = &dev->cadc_debug;
    memset(dbg, 0, sizeof(*dbg));
    dbg->valid = true;
    dbg->group_count = group_count;
    dbg->expected_ic_mask = adbms6830_expected_ic_mask(dev);
    dbg->wake_status = CELL_ERROR;
    dbg->command_status = CELL_ERROR;
    dbg->poll_status = CELL_ERROR;
    dbg->overall_status = CELL_ERROR;
    for(uint8_t group = 0u; group < ADBMS6830_CADC_GROUP_COUNT; group++)
    {
        dbg->group_read_status[group] = CELL_ERROR;
    }

    for(uint8_t ic = 0u; ic < ADBMS6830_MAX_TRACKED_ICS; ic++)
    {
        dev->last_cell_updated_mask[ic] = 0u;
        dev->last_cell_pec_mask[ic] = 0u;
    }

    /* C-ADC only: RD=0, single-shot, discharge disabled, filter not reset,
     * open-wire switches disabled. */
    adcv_cmd[0] = 0x02u | (uint8_t)RD_OFF;
    adcv_cmd[1] = ((uint8_t)SINGLE << 7u) |
                  ((uint8_t)DCP_OFF << 4u) |
                  ((uint8_t)RSTF_OFF << 2u) |
                  ((uint8_t)OW_OFF_ALL_CH & 0x03u) |
                  0x60u;

    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = ADBMS6830_SPI_OP_C_ADC_DUMP;
    }

    dbg->wake_status = adbms6830_wakeup_checked(dev);
    if(dbg->wake_status == CELL_OK)
    {
        dbg->command_status = adbms6830_cmd_checked(dev, adcv_cmd);
    }
    if(dbg->command_status == CELL_OK)
    {
        dbg->poll_status = adbms6830_poll_conversion_checked(
            dev,
            adbms6830_PLCADC,
            ADBMS6830_CONVERSION_POLL_TIMEOUT_US,
            &dbg->conversion_time_us,
            &dbg->poll_clock_bytes,
            &observed_busy,
            &dbg->poll_complete);
    }

    if(dbg->wake_status != CELL_OK)
    {
        first_error = dbg->wake_status;
    }
    else if(dbg->command_status != CELL_OK)
    {
        first_error = dbg->command_status;
    }
    else if(dbg->poll_status != CELL_OK)
    {
        first_error = dbg->poll_status;
    }

    if(first_error == CELL_OK)
    {
        status = adbms6830_read_session_begin(dev, &read_session_owned);
        if(status != CELL_OK)
        {
            first_error = status;
        }
    }

    if(first_error == CELL_OK)
    {
        for(uint8_t group = 0u; group < group_count; group++)
        {
            status = adbms6830_rd48_checked(dev, c_commands[group], shared_buf);
            dbg->group_read_status[group] = status;

            if(status != CELL_OK)
            {
                if(first_error == CELL_OK)
                {
                    first_error = status;
                }
                continue;
            }

            for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
            {
                memcpy(dbg->packet[ic][group],
                       &shared_buf[(uint16_t)ic * RX_DATA],
                       RX_DATA);
            }

            dbg->pec_pass_mask[group] = dev->health.last_pec_pass_mask;
            dbg->pec_fail_mask[group] = dev->health.last_pec_fail_mask;
            dbg->counter_mismatch_mask[group] =
                dev->health.last_cmd_counter_mismatch_mask;
            dbg->transport_valid_mask[group] =
                (uint16_t)(dbg->pec_pass_mask[group] &
                           (uint16_t)~dbg->counter_mismatch_mask[group] &
                           dbg->expected_ic_mask);

            adbms6830_parse_cell(dev, shared_buf, groups[group]);
            if(!adbms6830_last_read_integrity_ok(dev) && (first_error == CELL_OK))
            {
                first_error = CELL_ERROR;
            }
        }
    }

    adbms6830_read_session_end(dev, read_session_owned);

    if(first_error == CELL_OK)
    {
        for(uint8_t ic = 0u; ic < (uint8_t)dev->num_ics; ic++)
        {
            if((dev->last_cell_updated_mask[ic] & monitored_mask) != monitored_mask)
            {
                first_error = CELL_ERROR;
                break;
            }
        }
    }

    dbg->overall_status = first_error;
    adbms6830_diag_note_status(dev, ADBMS6830_SPI_OP_C_ADC_DUMP, first_error);
    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = ADBMS6830_SPI_OP_C_ADC_DUMP;
        dev->spi_debug.last_status = first_error;
    }
    return first_error;
}

const char *adbms6830_timing_kind_name(adbms6830_timing_kind_t kind)
{
    switch(kind)
    {
    case ADBMS6830_TIMING_C_ADC:   return "C-ADC";
    case ADBMS6830_TIMING_S_ADC:   return "S-ADC";
    case ADBMS6830_TIMING_AUX_ADC: return "AUX";
    default:                       return "unknown";
    }
}

cell_result_t adbms6830_profile_conversion_timing(
    adbms6830_driver_t *dev,
    adbms6830_timing_kind_t kind,
    adbms6830_timing_result_t *result)
{
    uint8_t command[2] = {0u, 0u};
    const uint8_t *poll_command = NULL;
    cell_result_t first_error = CELL_OK;

    if(!adbms6830_topology_valid(dev) || (result == NULL))
    {
        return CELL_ERROR;
    }

    memset(result, 0, sizeof(*result));
    result->kind = kind;
    result->wake_status = CELL_ERROR;
    result->command_status = CELL_ERROR;
    result->poll_status = CELL_ERROR;
    result->overall_status = CELL_ERROR;

    switch(kind)
    {
    case ADBMS6830_TIMING_C_ADC:
        command[0] = 0x02u | (uint8_t)RD_OFF;
        command[1] = ((uint8_t)SINGLE << 7u) |
                     ((uint8_t)DCP_OFF << 4u) |
                     ((uint8_t)RSTF_OFF << 2u) |
                     ((uint8_t)OW_OFF_ALL_CH & 0x03u) |
                     0x60u;
        poll_command = adbms6830_PLCADC;
        break;

    case ADBMS6830_TIMING_S_ADC:
        command[0] = 0x01u;
        command[1] = ((uint8_t)SINGLE << 7u) |
                     ((uint8_t)DCP_OFF << 4u) |
                     ((uint8_t)OW_OFF_ALL_CH & 0x03u) |
                     0x68u;
        poll_command = adbms6830_PLSADC;
        break;

    case ADBMS6830_TIMING_AUX_ADC:
        command[0] = ADAX_CMD_BYTE0;
        command[1] = ADAX_CMD_BYTE1;
        poll_command = adbms6830_PLAUX1;
        break;

    default:
        return CELL_ERROR;
    }

    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = ADBMS6830_SPI_OP_CONVERSION_TIMING;
    }

    result->wake_status = adbms6830_wakeup_checked(dev);
    if(result->wake_status == CELL_OK)
    {
        result->command_status = adbms6830_cmd_checked(dev, command);
    }
    if(result->command_status == CELL_OK)
    {
        result->poll_status = adbms6830_poll_conversion_checked(
            dev,
            poll_command,
            ADBMS6830_CONVERSION_POLL_TIMEOUT_US,
            &result->elapsed_us,
            &result->poll_clock_bytes,
            &result->observed_busy,
            &result->complete);
    }

    if(result->wake_status != CELL_OK)
    {
        first_error = result->wake_status;
    }
    else if(result->command_status != CELL_OK)
    {
        first_error = result->command_status;
    }
    else if(result->poll_status != CELL_OK)
    {
        first_error = result->poll_status;
    }

    result->overall_status = first_error;
    adbms6830_diag_note_status(dev, ADBMS6830_SPI_OP_CONVERSION_TIMING, first_error);
    if(dev->spi_debug.enabled)
    {
        dev->spi_debug.last_op = ADBMS6830_SPI_OP_CONVERSION_TIMING;
        dev->spi_debug.last_status = first_error;
    }
    return first_error;
}
