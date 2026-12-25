/**
* @file cli_adc.c
* @author Mahad Faisal* (current implementation, 2026)
* @note First version by Cole Bardin (cab572@drexel.edu)
* @brief S-ADC and C-ADC dumps, the C-ADC soak and stream, and the cell map check
* @version 0.1
* @date 2023-10-24
*
* @copyright Copyright (c) 2023
*
*/

#include "app/cli/cli_internal.h"
#include <stdio.h>
#include <string.h>

/* C-ADC soak state is kept in BSS so a long diagnostic never consumes the
 * deliberately small CLI task stack. */
static int32_t cli_csoak_min_uv[ADBMS6830_MAX_TRACKED_ICS][CELL];
static int32_t cli_csoak_max_uv[ADBMS6830_MAX_TRACKED_ICS][CELL];
static int64_t cli_csoak_sum_uv[ADBMS6830_MAX_TRACKED_ICS][CELL];
static uint16_t cli_csoak_valid_count[ADBMS6830_MAX_TRACKED_ICS][CELL];
static int32_t cli_csoak_prev_uv[ADBMS6830_MAX_TRACKED_ICS][CELL];
static int32_t cli_csoak_max_jump_uv[ADBMS6830_MAX_TRACKED_ICS][CELL];
static bool cli_csoak_prev_valid[ADBMS6830_MAX_TRACKED_ICS][CELL];
static uint32_t cli_csoak_hal_fail_count[ADBMS6830_MAX_TRACKED_ICS];
static uint32_t cli_csoak_pec_fail_count[ADBMS6830_MAX_TRACKED_ICS];
static uint32_t cli_csoak_counter_fail_count[ADBMS6830_MAX_TRACKED_ICS];

/* Guided cell-map verification keeps a known C-ADC baseline in BSS.  It is
 * intentionally single-SMB and operator-driven so it cannot alter safety
 * state or infer mapping from stale data. */
static bool cli_mapcheck_baseline_valid;
static uint16_t cli_mapcheck_baseline_mask;
static int32_t cli_mapcheck_baseline_uv[CELL];
static uint32_t cli_mapcheck_baseline_tick;

int cli_print_sadc_dump(adbms6830_driver_t *smb,
                         HAL_StatusTypeDef capture_status)
{
    const adbms6830_sadc_debug_t *dbg;
    uint8_t ic_count;
    uint16_t monitored_mask;
    int ret = 0;

    if(smb == NULL)
    {
        return cli_printline(cli, "Standalone S-ADC state unavailable");
    }

    dbg = &smb->sadc_debug;
    ic_count = smb_ic_count(smb);
    monitored_mask = (smb->monitored_cell_count == 16u) ? UINT16_MAX :
                     (uint16_t)((1UL << smb->monitored_cell_count) - 1UL);

    snprintf(outline, CLI_LINESZ,
             "Standalone ADSV status:%s wake:%s cmd:%s wait:%s groups:%u safety_state_unchanged:1",
             cli_hal_status_str(capture_status),
             cli_hal_status_str(dbg->wake_status),
             cli_hal_status_str(dbg->command_status),
             cli_hal_status_str(dbg->delay_status),
             (unsigned)dbg->group_count);
    ret |= cli_printline(cli, outline);

    for(uint8_t ic = 0u; ic < ic_count; ic++)
    {
        for(uint8_t group = 0u; group < dbg->group_count; group++)
        {
            const uint8_t *packet = dbg->packet[ic][group];
            uint16_t ic_bit = (uint16_t)(1u << ic);
            bool pec_ok = (dbg->pec_pass_mask[group] & ic_bit) != 0u;
            bool counter_mismatch =
                (dbg->counter_mismatch_mask[group] & ic_bit) != 0u;
            const char *counter_state =
                (dbg->group_read_status[group] != HAL_OK) ? "NA" :
                (!pec_ok ? "NA" : (counter_mismatch ? "FAIL" : "PASS"));
            uint8_t command_counter = (uint8_t)(packet[6] >> 2u);

            snprintf(outline, CLI_LINESZ,
                     "IC%u RDSV%c raw:%02X %02X %02X %02X %02X %02X %02X %02X HAL:%s PEC:%s CTR:%s cnt:%u",
                     (unsigned)ic,
                     (char)('A' + group),
                     packet[0], packet[1], packet[2], packet[3],
                     packet[4], packet[5], packet[6], packet[7],
                     cli_hal_status_str(dbg->group_read_status[group]),
                     pec_ok ? "PASS" : "FAIL",
                     counter_state,
                     (unsigned)command_counter);
            ret |= cli_printline(cli, outline);
        }

        snprintf(outline, CLI_LINESZ,
                 "IC%u Svalid:0x%04X Spec:0x%04X expected_cells:0x%04X",
                 (unsigned)ic,
                 (unsigned)(smb->last_scell_updated_mask[ic] & monitored_mask),
                 (unsigned)(smb->last_scell_pec_mask[ic] & monitored_mask),
                 (unsigned)monitored_mask);
        ret |= cli_printline(cli, outline);
        ret |= cli_printline(cli, "Cell   raw_code     S-ADC mV      valid");

        for(uint8_t cell = 0u; cell < smb->monitored_cell_count; cell++)
        {
            uint16_t bit = (uint16_t)(1u << cell);
            bool valid = (smb->last_scell_updated_mask[ic] & bit) != 0u;

            if(valid)
            {
                int16_t raw = smb->ics[ic].scell.sc_codes[cell];
                int32_t microvolts = ((int32_t)raw + 10000) * 150;
                char mv[20];

                cli_microvolts_mv_string(microvolts, mv, sizeof(mv));
                snprintf(outline, CLI_LINESZ,
                         "S%02u    %7d      %9smV   yes",
                         (unsigned)(cell + 1u),
                         (int)raw,
                         mv);
            }
            else
            {
                snprintf(outline, CLI_LINESZ,
                         "S%02u    unavailable                 no",
                         (unsigned)(cell + 1u));
            }
            ret |= cli_printline(cli, outline);
        }
    }

    return ret;
}

int cli_print_cadc_dump(adbms6830_driver_t *smb,
                         HAL_StatusTypeDef capture_status)
{
    const adbms6830_cadc_debug_t *dbg;
    uint8_t ic_count;
    uint16_t monitored_mask;
    int ret = 0;

    if(smb == NULL)
    {
        return cli_printline(cli, "Standalone C-ADC state unavailable");
    }

    dbg = &smb->cadc_debug;
    ic_count = smb_ic_count(smb);
    monitored_mask = (smb->monitored_cell_count == 16u) ? UINT16_MAX :
                     (uint16_t)((1UL << smb->monitored_cell_count) - 1UL);

    snprintf(outline, CLI_LINESZ,
             "Standalone ADCV(C-only) status:%s wake:%s cmd:%s poll:%s complete:%d",
             cli_hal_status_str(capture_status),
             cli_hal_status_str(dbg->wake_status),
             cli_hal_status_str(dbg->command_status),
             cli_hal_status_str(dbg->poll_status),
             dbg->poll_complete);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "Standalone ADCV time:%luus clocks:%lu groups:%u safety_state_unchanged:1",
             (unsigned long)dbg->conversion_time_us,
             (unsigned long)dbg->poll_clock_bytes,
             (unsigned)dbg->group_count);
    ret |= cli_printline(cli, outline);

    for(uint8_t ic = 0u; ic < ic_count; ic++)
    {
        for(uint8_t group = 0u; group < dbg->group_count; group++)
        {
            const uint8_t *packet = dbg->packet[ic][group];
            uint16_t ic_bit = (uint16_t)(1u << ic);
            bool pec_ok = (dbg->pec_pass_mask[group] & ic_bit) != 0u;
            bool counter_mismatch =
                (dbg->counter_mismatch_mask[group] & ic_bit) != 0u;
            const char *counter_state =
                (dbg->group_read_status[group] != HAL_OK) ? "NA" :
                (!pec_ok ? "NA" : (counter_mismatch ? "FAIL" : "PASS"));
            uint8_t command_counter = (uint8_t)(packet[6] >> 2u);

            snprintf(outline, CLI_LINESZ,
                     "IC%u RDCV%c raw:%02X %02X %02X %02X %02X %02X %02X %02X HAL:%s PEC:%s CTR:%s cnt:%u",
                     (unsigned)ic,
                     (char)('A' + group),
                     packet[0], packet[1], packet[2], packet[3],
                     packet[4], packet[5], packet[6], packet[7],
                     cli_hal_status_str(dbg->group_read_status[group]),
                     pec_ok ? "PASS" : "FAIL",
                     counter_state,
                     (unsigned)command_counter);
            ret |= cli_printline(cli, outline);
        }

        snprintf(outline, CLI_LINESZ,
                 "IC%u Cvalid:0x%04X Cpec:0x%04X expected_cells:0x%04X",
                 (unsigned)ic,
                 (unsigned)(smb->last_cell_updated_mask[ic] & monitored_mask),
                 (unsigned)(smb->last_cell_pec_mask[ic] & monitored_mask),
                 (unsigned)monitored_mask);
        ret |= cli_printline(cli, outline);
        ret |= cli_printline(cli, "Cell   raw_code     C-ADC mV      valid");

        for(uint8_t cell = 0u; cell < smb->monitored_cell_count; cell++)
        {
            uint16_t bit = (uint16_t)(1u << cell);
            bool valid = (smb->last_cell_updated_mask[ic] & bit) != 0u;

            if(valid)
            {
                int16_t raw = smb->ics[ic].cell.c_codes[cell];
                int32_t microvolts = ((int32_t)raw + 10000) * 150;
                char mv[20];

                cli_microvolts_mv_string(microvolts, mv, sizeof(mv));
                snprintf(outline, CLI_LINESZ,
                         "C%02u    %7d      %9smV   yes",
                         (unsigned)(cell + 1u), (int)raw, mv);
            }
            else
            {
                snprintf(outline, CLI_LINESZ,
                         "C%02u          --             --      no",
                         (unsigned)(cell + 1u));
            }
            ret |= cli_printline(cli, outline);
        }
    }

    return ret;
}

int cli_run_cadc_soak(adbms6830_driver_t *smb, uint16_t repeat_count)
{
    uint8_t ic_count;
    uint16_t monitored_mask;
    uint32_t timing_min_us = UINT32_MAX;
    uint32_t timing_max_us = 0u;
    uint64_t timing_sum_us = 0u;
    uint32_t timing_valid = 0u;
    uint32_t capture_errors = 0u;
    int ret = 0;

    if((smb == NULL) || (repeat_count == 0u))
    {
        return cli_printline(cli, "C-ADC soak state unavailable");
    }

    ic_count = smb_ic_count(smb);
    monitored_mask = (smb->monitored_cell_count == 16u) ? UINT16_MAX :
                     (uint16_t)((1UL << smb->monitored_cell_count) - 1UL);

    memset(cli_csoak_sum_uv, 0, sizeof(cli_csoak_sum_uv));
    memset(cli_csoak_valid_count, 0, sizeof(cli_csoak_valid_count));
    memset(cli_csoak_prev_uv, 0, sizeof(cli_csoak_prev_uv));
    memset(cli_csoak_max_jump_uv, 0, sizeof(cli_csoak_max_jump_uv));
    memset(cli_csoak_prev_valid, 0, sizeof(cli_csoak_prev_valid));
    memset(cli_csoak_hal_fail_count, 0, sizeof(cli_csoak_hal_fail_count));
    memset(cli_csoak_pec_fail_count, 0, sizeof(cli_csoak_pec_fail_count));
    memset(cli_csoak_counter_fail_count, 0, sizeof(cli_csoak_counter_fail_count));

    for(uint8_t ic = 0u; ic < ADBMS6830_MAX_TRACKED_ICS; ic++)
    {
        for(uint8_t cell = 0u; cell < CELL; cell++)
        {
            cli_csoak_min_uv[ic][cell] = INT32_MAX;
            cli_csoak_max_uv[ic][cell] = INT32_MIN;
        }
    }

    for(uint16_t sample = 0u; sample < repeat_count; sample++)
    {
        HAL_StatusTypeDef status;
        const adbms6830_cadc_debug_t *dbg;
        if(cli->report_cancel)return HAL_BUSY;

        if(!adbms_spi_cli_try_lock())
        {
            return cli_result(CLI_RESULT_BUSY, "ADBMS SPI busy; C-ADC soak stopped");
        }
        status = adbms6830_capture_c_adc(smb);
        dbg = &smb->cadc_debug;

        if(status != HAL_OK)
        {
            capture_errors++;
        }
        if(dbg->poll_complete && (dbg->poll_status == HAL_OK))
        {
            if(dbg->conversion_time_us < timing_min_us)
            {
                timing_min_us = dbg->conversion_time_us;
            }
            if(dbg->conversion_time_us > timing_max_us)
            {
                timing_max_us = dbg->conversion_time_us;
            }
            timing_sum_us += dbg->conversion_time_us;
            timing_valid++;
        }

        for(uint8_t ic = 0u; ic < ic_count; ic++)
        {
            uint16_t ic_bit = (uint16_t)(1u << ic);

            for(uint8_t group = 0u; group < dbg->group_count; group++)
            {
                if(dbg->group_read_status[group] != HAL_OK)
                {
                    cli_csoak_hal_fail_count[ic]++;
                }
                if((dbg->pec_fail_mask[group] & ic_bit) != 0u)
                {
                    cli_csoak_pec_fail_count[ic]++;
                }
                if((dbg->counter_mismatch_mask[group] & ic_bit) != 0u)
                {
                    cli_csoak_counter_fail_count[ic]++;
                }
            }

            for(uint8_t cell = 0u; cell < smb->monitored_cell_count; cell++)
            {
                uint16_t bit = (uint16_t)(1u << cell);
                bool valid = ((smb->last_cell_updated_mask[ic] & bit) != 0u) &&
                             ((smb->last_cell_pec_mask[ic] & bit) == 0u);

                if(valid)
                {
                    int16_t raw = smb->ics[ic].cell.c_codes[cell];
                    int32_t uv = ((int32_t)raw + 10000) * 150;

                    if(uv < cli_csoak_min_uv[ic][cell])
                    {
                        cli_csoak_min_uv[ic][cell] = uv;
                    }
                    if(uv > cli_csoak_max_uv[ic][cell])
                    {
                        cli_csoak_max_uv[ic][cell] = uv;
                    }
                    cli_csoak_sum_uv[ic][cell] += uv;
                    if(cli_csoak_valid_count[ic][cell] != UINT16_MAX)
                    {
                        cli_csoak_valid_count[ic][cell]++;
                    }
                    if(cli_csoak_prev_valid[ic][cell])
                    {
                        int32_t jump = uv - cli_csoak_prev_uv[ic][cell];
                        if(jump < 0)
                        {
                            jump = -jump;
                        }
                        if(jump > cli_csoak_max_jump_uv[ic][cell])
                        {
                            cli_csoak_max_jump_uv[ic][cell] = jump;
                        }
                    }
                    cli_csoak_prev_uv[ic][cell] = uv;
                    cli_csoak_prev_valid[ic][cell] = true;
                }
                else
                {
                    cli_csoak_prev_valid[ic][cell] = false;
                }
            }
        }
        adbms_spi_unlock();
        osDelay(1u);
    }

    snprintf(outline, CLI_LINESZ,
             "C-ADC soak requested:%u capture_errors:%lu timing_valid:%lu safety_state_unchanged:1",
             (unsigned)repeat_count,
             (unsigned long)capture_errors,
             (unsigned long)timing_valid);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "C-ADC timing min:%luus avg:%luus max:%luus",
             (unsigned long)((timing_valid != 0u) ? timing_min_us : 0u),
             (unsigned long)((timing_valid != 0u) ?
                 (uint32_t)(timing_sum_us / timing_valid) : 0u),
             (unsigned long)((timing_valid != 0u) ? timing_max_us : 0u));
    ret |= cli_printline(cli, outline);

    for(uint8_t ic = 0u; ic < ic_count; ic++)
    {
        int64_t pack_avg_uv = 0;
        int32_t cell_avg_min_uv = INT32_MAX;
        int32_t cell_avg_max_uv = INT32_MIN;
        uint16_t complete_cells = 0u;

        snprintf(outline, CLI_LINESZ,
                 "IC%u transport group_fail HAL:%lu PEC:%lu CTR:%lu final_valid:0x%04X expected:0x%04X",
                 (unsigned)ic,
                 (unsigned long)cli_csoak_hal_fail_count[ic],
                 (unsigned long)cli_csoak_pec_fail_count[ic],
                 (unsigned long)cli_csoak_counter_fail_count[ic],
                 (unsigned)(smb->last_cell_updated_mask[ic] & monitored_mask),
                 (unsigned)monitored_mask);
        ret |= cli_printline(cli, outline);
        ret |= cli_printline(cli,
            "Cell valid/N    min mV       avg mV       max mV       p-p mV      max_jump mV");

        for(uint8_t cell = 0u; cell < smb->monitored_cell_count; cell++)
        {
            uint16_t valid = cli_csoak_valid_count[ic][cell];
            if(valid != 0u)
            {
                int32_t avg_uv = (int32_t)(cli_csoak_sum_uv[ic][cell] / valid);
                char min_mv[20], avg_mv[20], max_mv[20], pp_mv[20], jump_mv[20];
                int32_t pp_uv = cli_csoak_max_uv[ic][cell] - cli_csoak_min_uv[ic][cell];

                cli_microvolts_mv_string(cli_csoak_min_uv[ic][cell], min_mv, sizeof(min_mv));
                cli_microvolts_mv_string(avg_uv, avg_mv, sizeof(avg_mv));
                cli_microvolts_mv_string(cli_csoak_max_uv[ic][cell], max_mv, sizeof(max_mv));
                cli_microvolts_mv_string(pp_uv, pp_mv, sizeof(pp_mv));
                cli_microvolts_mv_string(cli_csoak_max_jump_uv[ic][cell], jump_mv, sizeof(jump_mv));
                snprintf(outline, CLI_LINESZ,
                         "C%02u  %4u/%-4u  %10s  %10s  %10s  %10s  %10s",
                         (unsigned)(cell + 1u), (unsigned)valid,
                         (unsigned)repeat_count, min_mv, avg_mv, max_mv,
                         pp_mv, jump_mv);

                pack_avg_uv += avg_uv;
                if(avg_uv < cell_avg_min_uv)
                {
                    cell_avg_min_uv = avg_uv;
                }
                if(avg_uv > cell_avg_max_uv)
                {
                    cell_avg_max_uv = avg_uv;
                }
                if(valid == repeat_count)
                {
                    complete_cells++;
                }
            }
            else
            {
                snprintf(outline, CLI_LINESZ,
                         "C%02u     0/%-4u          --          --          --          --          --",
                         (unsigned)(cell + 1u), (unsigned)repeat_count);
            }
            ret |= cli_printline(cli, outline);
        }

        if(cell_avg_min_uv != INT32_MAX)
        {
            char pack_mv[20], min_mv[20], max_mv[20], delta_mv[20];
            cli_microvolts_mv_string((int32_t)pack_avg_uv, pack_mv, sizeof(pack_mv));
            cli_microvolts_mv_string(cell_avg_min_uv, min_mv, sizeof(min_mv));
            cli_microvolts_mv_string(cell_avg_max_uv, max_mv, sizeof(max_mv));
            cli_microvolts_mv_string(cell_avg_max_uv - cell_avg_min_uv,
                                      delta_mv, sizeof(delta_mv));
            snprintf(outline, CLI_LINESZ,
                     "IC%u C plausibility complete_cells:%u/%u pack_sum_avg:%smV diagnostic_only:1",
                     (unsigned)ic, (unsigned)complete_cells,
                     (unsigned)smb->monitored_cell_count, pack_mv);
            ret |= cli_printline(cli, outline);
            snprintf(outline, CLI_LINESZ,
                     "IC%u C cell_avg min:%smV max:%smV delta:%smV",
                     (unsigned)ic, min_mv, max_mv, delta_mv);
            ret |= cli_printline(cli, outline);
        }
    }

    return ret;
}

int cli_handle_mapcheck(adbms6830_driver_t *smb, int argc, char *argv[])
{
    uint16_t monitored_mask;
    HAL_StatusTypeDef status;
    int ret = 0;

    if((smb == NULL) || (smb_ic_count(smb) != 1u))
    {
        return cli_printline(cli, "mapcheck requires exactly one logical SMB");
    }
    if(data->adbms_balance_active)
    {
        return cli_printline(cli,
            "mapcheck refused while balancing is active; inhibit/clear balancing first");
    }

    monitored_mask = (smb->monitored_cell_count == 16u) ? UINT16_MAX :
                     (uint16_t)((1UL << smb->monitored_cell_count) - 1UL);

    if((argc < 3) || (argv[2] == NULL))
    {
        ret |= cli_printline(cli,
            "Usage: spi mapcheck [baseline|verify <cell 1-15> [min_delta_mV 1-500]|clear]");
        return ret;
    }

    if(!strcmp(argv[2], "clear"))
    {
        cli_mapcheck_baseline_valid = false;
        cli_mapcheck_baseline_mask = 0u;
        cli_mapcheck_baseline_tick = 0u;
        memset(cli_mapcheck_baseline_uv, 0, sizeof(cli_mapcheck_baseline_uv));
        return cli_printline(cli, "C-channel mapping baseline cleared");
    }

    if(!strcmp(argv[2], "baseline"))
    {
        status = adbms6830_capture_c_adc(smb);
        uint16_t valid_mask =
            (uint16_t)(smb->last_cell_updated_mask[0] &
                       (uint16_t)~smb->last_cell_pec_mask[0] &
                       monitored_mask);

        if((status != HAL_OK) || (valid_mask != monitored_mask))
        {
            snprintf(outline, CLI_LINESZ,
                     "mapcheck baseline FAILED status:%s valid:0x%04X expected:0x%04X",
                     cli_hal_status_str(status), valid_mask, monitored_mask);
            return cli_printline(cli, outline);
        }

        for(uint8_t cell = 0u; cell < smb->monitored_cell_count; cell++)
        {
            cli_mapcheck_baseline_uv[cell] =
                ((int32_t)smb->ics[0].cell.c_codes[cell] + 10000) * 150;
        }
        cli_mapcheck_baseline_mask = valid_mask;
        cli_mapcheck_baseline_tick = osKernelGetTickCount();
        cli_mapcheck_baseline_valid = true;

        snprintf(outline, CLI_LINESZ,
                 "mapcheck baseline stored cells:%u mask:0x%04X tick:%lu safety_state_unchanged:1",
                 (unsigned)smb->monitored_cell_count,
                 valid_mask,
                 (unsigned long)cli_mapcheck_baseline_tick);
        ret |= cli_printline(cli, outline);
        ret |= cli_printline(cli,
            "Now change exactly one low-voltage cell-simulator channel, then run spi mapcheck verify <cell>");
        return ret;
    }

    if(!strcmp(argv[2], "verify"))
    {
        int expected_cell;
        int min_delta_mv = 20;
        uint8_t largest_cell = 0u;
        int32_t largest_delta_uv = 0;
        uint8_t unexpected_count = 0u;
        uint16_t valid_mask;

        if(!cli_mapcheck_baseline_valid)
        {
            return cli_printline(cli, "mapcheck verify refused: capture a baseline first");
        }
        if((argc < 4) ||
           !cli_parse_int_range(argv[3], 1, (int)smb->monitored_cell_count,
                                &expected_cell) ||
           ((argc >= 5) &&
            !cli_parse_int_range(argv[4], 1, 500, &min_delta_mv)))
        {
            return cli_printline(cli,
                "Usage: spi mapcheck verify <cell 1-15> [min_delta_mV 1-500]");
        }

        status = adbms6830_capture_c_adc(smb);
        valid_mask =
            (uint16_t)(smb->last_cell_updated_mask[0] &
                       (uint16_t)~smb->last_cell_pec_mask[0] &
                       monitored_mask);
        if((status != HAL_OK) ||
           (valid_mask != monitored_mask) ||
           (cli_mapcheck_baseline_mask != monitored_mask))
        {
            snprintf(outline, CLI_LINESZ,
                     "mapcheck verify FAILED status:%s valid:0x%04X baseline:0x%04X expected:0x%04X",
                     cli_hal_status_str(status), valid_mask,
                     cli_mapcheck_baseline_mask, monitored_mask);
            return cli_printline(cli, outline);
        }

        snprintf(outline, CLI_LINESZ,
                 "mapcheck expected:C%02d threshold:%dmV baseline_age:%lu ticks",
                 expected_cell,
                 min_delta_mv,
                 (unsigned long)(osKernelGetTickCount() - cli_mapcheck_baseline_tick));
        ret |= cli_printline(cli, outline);
        for(uint8_t cell = 0u; cell < smb->monitored_cell_count; cell++)
        {
            int32_t current_uv =
                ((int32_t)smb->ics[0].cell.c_codes[cell] + 10000) * 150;
            int32_t delta_uv = current_uv - cli_mapcheck_baseline_uv[cell];
            int32_t magnitude_uv = (delta_uv < 0) ? -delta_uv : delta_uv;
            char delta_mv[20];

            if(magnitude_uv > largest_delta_uv)
            {
                largest_delta_uv = magnitude_uv;
                largest_cell = (uint8_t)(cell + 1u);
            }
            if(((int)(cell + 1u) != expected_cell) &&
               (magnitude_uv >= ((int32_t)min_delta_mv * 1000)))
            {
                unexpected_count++;
            }
            cli_microvolts_mv_string(delta_uv, delta_mv, sizeof(delta_mv));
            snprintf(outline, CLI_LINESZ,
                     "  C%02u delta:%smV%s",
                     (unsigned)(cell + 1u),
                     delta_mv,
                     ((int)(cell + 1u) == expected_cell) ? " expected" : "");
            ret |= cli_printline(cli, outline);
        }

        bool pass = ((int)largest_cell == expected_cell) &&
                    (largest_delta_uv >= ((int32_t)min_delta_mv * 1000)) &&
                    (unexpected_count == 0u);
        snprintf(outline, CLI_LINESZ,
                 "mapcheck result:%s largest:C%02u %lduV unexpected_channels:%u",
                 pass ? "PASS" : "REVIEW",
                 (unsigned)largest_cell,
                 (long)largest_delta_uv,
                 (unsigned)unexpected_count);
        ret |= cli_printline(cli, outline);
        ret |= cli_printline(cli,
            "Mapping result is diagnostic only; it never changes readiness, cell authority or balancing");
        return ret;
    }

    return cli_printline(cli,
        "Usage: spi mapcheck [baseline|verify <cell 1-15> [min_delta_mV 1-500]|clear]");
}

int cli_run_cadc_stream(int argc, char *argv[])
{
    if(AMS_ENABLE_SERVICE_CLI)
    {
        adbms6830_driver_t *smb;
        int samples = 60;
        int interval_ms = 1000;
        int ret = 0;

        if((argc >= 3) && !cli_parse_int_range(argv[2], 1, 3600, &samples))
        {
            return cli_printline(cli, "Usage: spi cstream [samples 1-3600] [interval_ms 10-60000]");
        }
        if((argc >= 4) && !cli_parse_int_range(argv[3], 10, 60000, &interval_ms))
        {
            return cli_printline(cli, "Usage: spi cstream [samples 1-3600] [interval_ms 10-60000]");
        }
        if(data == NULL)
        {
            return cli_printline(cli, "C stream unavailable");
        }

        smb = &data->acc.smb;
        if(smb_ic_count(smb) != 1u)
        {
            return cli_result(CLI_RESULT_UNAVAILABLE, "C stream currently requires one logical SMB");
        }

        snprintf(outline, CLI_LINESZ,
                 "CSTREAM_BEGIN,samples,%d,interval_ms,%d,cells,%u,mode,%s",
                 samples, interval_ms,
                 (unsigned)smb->monitored_cell_count,
                 cli_voltage_mode_str());
        ret |= cli_printline(cli, outline);

        for(int sample = 0; sample < samples; sample++)
        {
            if(cli->report_cancel)return HAL_BUSY;
            HAL_StatusTypeDef status;
            uint32_t tick;
            uint32_t conversion_us;
            uint16_t valid_mask;
            uint16_t pec_mask;
            uint16_t counter_mask = 0u;
            int32_t cell_uv[CELL] = {0};
            uint8_t cell_count;

            if(!adbms_spi_cli_try_lock())
            {
                return cli_result(CLI_RESULT_BUSY, "CSTREAM_ABORT,SPI_BUSY");
            }
            status = adbms6830_capture_c_adc(smb);
            tick = osKernelGetTickCount();
            conversion_us = smb->cadc_debug.conversion_time_us;
            cell_count = smb->monitored_cell_count;
            valid_mask = smb->last_cell_updated_mask[0];
            pec_mask = smb->last_cell_pec_mask[0];
            for(uint8_t group = 0u; group < smb->cadc_debug.group_count; group++)
            {
                counter_mask |= smb->cadc_debug.counter_mismatch_mask[group];
            }
            for(uint8_t cell = 0u; cell < cell_count; cell++)
            {
                cell_uv[cell] =
                    ((int32_t)smb->ics[0].cell.c_codes[cell] + 10000) * 150;
            }
            adbms_spi_unlock();

            snprintf(outline, CLI_LINESZ,
                     "CSTREAM_META,%d,%lu,%s,%lu,0x%04X,0x%04X,0x%04X",
                     sample,
                     (unsigned long)tick,
                     cli_hal_status_str(status),
                     (unsigned long)conversion_us,
                     valid_mask,
                     pec_mask,
                     counter_mask);
            ret |= cli_printline(cli, outline);

            for(uint8_t cell = 0u; cell < cell_count; cell++)
            {
                snprintf(outline, CLI_LINESZ,
                         "CSTREAM_C,%d,C%u,%ld",
                         sample,
                         (unsigned)(cell + 1u),
                         (long)cell_uv[cell]);
                ret |= cli_printline(cli, outline);
            }

            if(sample + 1 < samples)
            {
                osDelay((uint32_t)interval_ms);
            }
        }

        ret |= cli_printline(cli, "CSTREAM_END,safety_state_unchanged,1");
        return ret;
    }
    else
    {
        (void)argc;
        (void)argv;
        return cli_service_action_refused("C-ADC stream");
    }
}
