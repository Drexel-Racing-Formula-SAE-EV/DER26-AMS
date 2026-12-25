/**
* @file cli_spi.c
* @author Mahad Faisal* (current implementation, 2026)
* @note First version by Cole Bardin (cab572@drexel.edu)
* @brief spi command: its sub-command list, help, status, trace and the actions that hold the bus
* @version 0.1
* @date 2023-10-24
*
* @copyright Copyright (c) 2023
*
*/

#include "app/cli/cli_internal.h"
#include "config/ams_diag_budget.h"
#include "drivers/cell_monitor/ams_spi6_transport.h"
#include "drivers/cell_monitor/ams_spi_session.h"
#include <stdio.h>
#include <string.h>

static bool cli_adbms_open_wire_state_allowed(void)
{
    return (data != NULL) &&
           ((data->state == STATE_START) ||
            (data->state == STATE_CHARGE) ||
            (data->state == STATE_DISCARGE) ||
            (data->state == STATE_BALANCE)) &&
           !data->bms_state &&
           !data->adbms_balance_active &&
           !accumulator_balance_shadow_active(&data->acc) &&
           data->acc.smb_transport_ready &&
           data->voltage_valid;
}

typedef enum
{
    CLI_SPI_HEALTH,
    CLI_SPI_STATUS,
    CLI_SPI_PINS,
    CLI_SPI_ONBOARD,
    CLI_SPI_FAULTS,
    CLI_SPI_LIFECYCLE,
    CLI_SPI_AGES,
    CLI_SPI_AUTHORITY,
    CLI_SPI_EVENTS,
    CLI_SPI_TRACE,
    CLI_SPI_LOCKDIAG,
    CLI_SPI_TEMPEMU,
    CLI_SPI_SCOPE,
    CLI_SPI_CSTREAM,
    CLI_SPI_CSOAK,
    CLI_SPI_CLEAR,
    CLI_SPI_ENABLE,
    CLI_SPI_DISABLE,
    CLI_SPI_CSPINS,
    CLI_SPI_CS,
    CLI_SPI_PRESET,
    CLI_SPI_TOGGLE,
    CLI_SPI_PROBE,
    CLI_SPI_PROBEA,
    CLI_SPI_PROBEB,
    CLI_SPI_SID,
    CLI_SPI_STAT,
    CLI_SPI_STATERR,
    CLI_SPI_WAKE,
    CLI_SPI_COLDWAKE,
    CLI_SPI_CLRFLAG,
    CLI_SPI_DIAGCLEAR,
    CLI_SPI_CFGCHK,
    CLI_SPI_CSDUMP,
    CLI_SPI_SDUMP,
    CLI_SPI_CDUMP,
    CLI_SPI_INJECT,
    CLI_SPI_MAPCHECK,
    CLI_SPI_OWC,
    CLI_SPI_RETIRED,
} cli_spi_action_t;

static const struct
{
    const char *name;
    cli_spi_action_t action;
    bool service;
    uint8_t max_args;
    const char *usage_suffix;
} cli_spi_commands[] =
{
    {"health", CLI_SPI_HEALTH, false, 0u, ""},
    {"status", CLI_SPI_STATUS, false, 1u, " [detail]"},
    {"pins", CLI_SPI_PINS, false, 0u, ""},
    {"onboard", CLI_SPI_ONBOARD, false, 0u, ""},
    {"faults", CLI_SPI_FAULTS, false, 0u, ""},
    {"lifecycle", CLI_SPI_LIFECYCLE, false, 0u, ""},
    {"ages", CLI_SPI_AGES, false, 0u, ""},
    {"authority", CLI_SPI_AUTHORITY, false, 0u, ""},
    {"events", CLI_SPI_EVENTS, false, 0u, ""},
    {"trace", CLI_SPI_TRACE, false, 1u, " [count 1-32]"},
    {"lockdiag", CLI_SPI_LOCKDIAG, false, 0u, ""},
    {"tempemu", CLI_SPI_TEMPEMU, false, 1u, " [temperature_C]"},
    {"scope", CLI_SPI_SCOPE, true, 3u, " [a|b] [wake|cmd|read|pattern] [count]"},
    {"cstream", CLI_SPI_CSTREAM, true, 2u, " [samples] [interval_ms]"},
    {"csoak", CLI_SPI_CSOAK, true, 1u, " [count]"},
    {"clear", CLI_SPI_CLEAR, true, 0u, ""},
    {"enable", CLI_SPI_ENABLE, true, 0u, ""},
    {"disable", CLI_SPI_DISABLE, true, 0u, ""},
    {"cspins", CLI_SPI_CSPINS, true, 2u, " [alt|both|pe4|pf4] [count]"},
    {"cs", CLI_SPI_CS, true, 3u, " [a|b|all] [low|high|pulse] [count]"},
    {"preset", CLI_SPI_PRESET, true, 2u, " [status|normal|a|b|cmd|pattern|toggle|repeat] [count]"},
    {"toggle", CLI_SPI_TOGGLE, true, 0u, ""},
    {"probe", CLI_SPI_PROBE, true, 0u, ""},
    {"probea", CLI_SPI_PROBEA, true, 0u, ""},
    {"probeb", CLI_SPI_PROBEB, true, 0u, ""},
    {"sid", CLI_SPI_SID, true, 0u, ""},
    {"stat", CLI_SPI_STAT, true, 0u, ""},
    {"staterr", CLI_SPI_STATERR, true, 0u, ""},
    {"wake", CLI_SPI_WAKE, true, 0u, ""},
    {"coldwake", CLI_SPI_COLDWAKE, true, 0u, ""},
    {"clrflag", CLI_SPI_CLRFLAG, true, 0u, ""},
    {"diagclear", CLI_SPI_DIAGCLEAR, true, 0u, ""},
    {"cfgchk", CLI_SPI_CFGCHK, true, 0u, ""},
    {"csdump", CLI_SPI_CSDUMP, true, 0u, ""},
    {"sdump", CLI_SPI_SDUMP, true, 0u, ""},
    {"cdump", CLI_SPI_CDUMP, true, 0u, ""},
    {"inject", CLI_SPI_INJECT, true, 2u, " [fault|status|clear] [cell]"},
    {"mapcheck", CLI_SPI_MAPCHECK, true, 3u, " [baseline|verify|clear] [cell] [min_delta_mV]"},
    {"owc", CLI_SPI_OWC, true, 0u, ""},
    {"owcheck", CLI_SPI_OWC, true, 0u, NULL},
    {"recovery", CLI_SPI_RETIRED, true, 0u, NULL},
    {"sessiongap", CLI_SPI_RETIRED, true, 0u, NULL},
    {"cfgrepeat", CLI_SPI_RETIRED, true, 0u, NULL},
    {"srepeat", CLI_SPI_RETIRED, true, 0u, NULL},
    {"timing", CLI_SPI_RETIRED, true, 0u, NULL},
    {"rawdump", CLI_SPI_RETIRED, true, 0u, NULL},
    {"snapshot", CLI_SPI_RETIRED, true, 0u, NULL},
    {"ows", CLI_SPI_RETIRED, true, 0u, NULL},
    {"oweven", CLI_SPI_RETIRED, true, 0u, NULL},
    {"owodd", CLI_SPI_RETIRED, true, 0u, NULL},
    {"auxdiag", CLI_SPI_RETIRED, true, 0u, NULL},
    {"cellst", CLI_SPI_RETIRED, true, 0u, NULL},
};

static int get_spi_debug_locked(cli_spi_action_t action, int argc, char *argv[]);

static int cli_spi_status_summary(void)
{
    taskENTER_CRITICAL();
    uint32_t scans = data->adbms_scan_count;
    uint32_t last_ms = data->adbms_last_scan_duration_ms;
    uint32_t max_ms = data->adbms_max_scan_duration_ms;
    uint32_t misses = data->adbms_scan_deadline_miss_count;
    uint16_t active = data->adbms_fault_active_mask;
    uint16_t latched = data->adbms_fault_latched_mask;
    bool scan_active = data->adbms_scan_active;
    taskEXIT_CRITICAL();

    snprintf(outline, CLI_LINESZ, "SPI scan count:%lu active:%d last_ms:%lu max_ms:%lu misses:%lu",
             (unsigned long)scans, scan_active, (unsigned long)last_ms,
             (unsigned long)max_ms, (unsigned long)misses);
    int ret = cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ, "SPI faults active:0x%04X latched:0x%04X", active, latched);
    ret |= cli_printline(cli, outline);

    ams_spi6_dma_stats_t dma = ams_spi6_dma_stats();
    snprintf(outline, CLI_LINESZ,
             "SPI DMA en:%u start/ok:%lu/%lu err/timeout:%lu/%lu poll:%lu quarantine:%lu",
             (unsigned)AMS_ADBMS_SPI_DMA, (unsigned long)dma.started,
             (unsigned long)dma.completed, (unsigned long)dma.errors,
             (unsigned long)dma.timeouts, (unsigned long)dma.polling,
             (unsigned long)dma.quarantined);
    ret |= cli_printline(cli, outline);
    if(AMS_SPI6_CHECKED)
    {
        snprintf(outline, CLI_LINESZ,
                 "SPI checked reg_poll:%u fifo reject/fail:%lu/%lu poll err/timeout:%lu/%lu",
                 (unsigned)AMS_SPI6_REGISTER_POLL, (unsigned long)dma.fifo_rejections,
                 (unsigned long)dma.fifo_failures, (unsigned long)dma.poll_errors,
                 (unsigned long)dma.poll_timeouts);
        ret |= cli_printline(cli, outline);
    }
    return ret;
}

static int cli_spi_trace(int argc, char *argv[])
{
    const adbms6830_session_health_t *session = &data->acc.smb.session;
    static adbms6830_frame_trace_t frames[sizeof(session->frame_trace) / sizeof(session->frame_trace[0])];
    static uint8_t wire[sizeof(session->frame_trace_wire)];
    const uint16_t capacity = sizeof(frames) / sizeof(frames[0]);
    uint16_t requested = 8u;
    if(argc == 3 && !cli_parse_u16_range(argv[2], 1u, capacity, &requested))
        return cli_result(CLI_RESULT_BAD_ARGS, "Usage: spi trace [count 1-32]");
    if(!adbms_spi_cli_try_lock())
        return cli_result(CLI_RESULT_BUSY, "ADBMS SPI busy; trace unavailable");
    uint16_t count = session->frame_trace_count < requested ? session->frame_trace_count : requested;
    uint32_t first = session->frame_trace_sequence - count;
    for(uint16_t i = 0u; i < count; i++)
    {
        uint32_t slot = (first + i) % capacity;
        frames[i] = session->frame_trace[slot];
        wire[i] = session->frame_trace_wire[slot];
    }
    adbms_spi_unlock();

    snprintf(outline, CLI_LINESZ, "SPI trace count:%u elapsed:software_us", (unsigned)count);
    int result = cli_printline(cli, outline);
    for(uint16_t i = 0u; i < count && result == HAL_OK; i++)
    {
        const adbms6830_frame_trace_t *frame = &frames[i];
        const char *progress = wire[i] == AMS_SPI_WIRE_COMPLETE ? "complete" :
                               wire[i] == AMS_SPI_WIRE_NONE ? "none" : "unknown";
        snprintf(outline, CLI_LINESZ,
                 "SPI frame seq:%lu start_us:%lu elapsed_us:%lu bytes:%u status:%s coherent:%u wire:%s",
                 (unsigned long)(first + i), (unsigned long)frame->start_us,
                 (unsigned long)(frame->end_us - frame->start_us), (unsigned)frame->bytes,
                 cli_hal_status_str((HAL_StatusTypeDef)frame->status), (unsigned)frame->coherent, progress);
        result = cli_printline(cli, outline);
    }
    return result;
}

static int cli_spi_help(void)
{
    int result = cli_printline(cli, "SPI commands (service actions require START and BMS_OK inhibit):");
    for(size_t i = 0u; i < sizeof(cli_spi_commands) / sizeof(cli_spi_commands[0]); i++)
    {
        if(cli_spi_commands[i].usage_suffix == NULL ||
           (cli_spi_commands[i].service && !AMS_ENABLE_SERVICE_CLI) ||
           (cli_spi_commands[i].action == CLI_SPI_INJECT && !AMS_ENABLE_ADBMS_FAULT_INJECTION))
            continue;
        snprintf(outline, CLI_LINESZ, "spi %s%s", cli_spi_commands[i].name,
                 cli_spi_commands[i].usage_suffix);
        if(result != HAL_OK)
            break;
        result = cli_printline(cli, outline);
    }
    return result;
}

int get_spi_debug(int argc, char *argv[])
{
    const char *name = argc >= 2 ? argv[1] : "status";
    if(!strcmp(name, "help"))
        return argc == 2 ? cli_spi_help() : cli_result(CLI_RESULT_BAD_ARGS, "Usage: spi help");

    size_t count = sizeof(cli_spi_commands) / sizeof(cli_spi_commands[0]);
    size_t index = 0u;
    while(index < count && strcmp(name, cli_spi_commands[index].name))
        index++;
    if(index == count)
        return cli_result(CLI_RESULT_NOT_FOUND, "Unknown SPI action; use spi help");

    cli_spi_action_t action = cli_spi_commands[index].action;
    if(action == CLI_SPI_RETIRED || (action == CLI_SPI_OWC && !AMS_CHARGER_ONLY_BUILD))
        return cli_result(CLI_RESULT_REFUSED, "REFUSED: compound diagnostic needs parked acquisition; use single-shot/status");
    if(argc > 2 + cli_spi_commands[index].max_args)
        return cli_result(CLI_RESULT_BAD_ARGS, "Too many SPI arguments; use spi help");
    if(action == CLI_SPI_INJECT && !AMS_ENABLE_ADBMS_FAULT_INJECTION)
        return cli_result(CLI_RESULT_UNAVAILABLE, "ADBMS fault injection is disabled in this build");
    if(cli_spi_commands[index].service && (!AMS_ENABLE_SERVICE_CLI || !cli_service_inhibited()))
        return cli_result(CLI_RESULT_REFUSED, "REFUSED: hardware diagnostics require START and BMS_OK inhibit");

    switch(action)
    {
        case CLI_SPI_HEALTH:
            return cli_spi_health();
        case CLI_SPI_STATUS:
            if(argc < 3)
                return cli_spi_status_summary();
            if(strcmp(argv[2], "detail"))
                return cli_result(CLI_RESULT_BAD_ARGS, "Usage: spi status [detail]");
            break;
        case CLI_SPI_FAULTS:
            return cli_print_adbms_fault_classes(data);
        case CLI_SPI_AGES:
            return cli_print_adbms_ages(data);
        case CLI_SPI_TRACE:
            return cli_spi_trace(argc, argv);
        case CLI_SPI_SCOPE:
            return cli_scope_bounded(argc, argv);
        case CLI_SPI_CSTREAM:
            return cli_run_cadc_stream(argc, argv);
        case CLI_SPI_CSOAK:
        {
            uint16_t repeat_count = 1000u;
            if(argc >= 3 && !cli_parse_u16_range(argv[2], 1u, 1000u, &repeat_count))
                return cli_result(CLI_RESULT_BAD_ARGS, "Usage: spi csoak [1-1000]");
            return cli_run_cadc_soak(&data->acc.smb, repeat_count);
        }
        case CLI_SPI_ONBOARD:
            return cli_print_onboard_6822(&data->acc.smb);
        case CLI_SPI_LOCKDIAG:
            return cli_print_adbms_lockdiag(data);
        default:
            break;
    }

    if(!adbms_spi_cli_try_lock())
        return cli_result(CLI_RESULT_BUSY, "ADBMS SPI busy; retry after scan");
    cli_spi_report_begin();
    int result = get_spi_debug_locked(action, argc, argv);
    adbms_spi_unlock();
    return cli_spi_report_finish(result);
}

static int cli_print_adbms_ic_health(const adbms6830_diag_health_t *health, uint8_t ic)
{
    snprintf(outline, CLI_LINESZ,
             "IC%u health PEC pass:%lu fail:%lu cmd_mis:%lu cfg_mis:%lu",
             (unsigned)ic,
             (unsigned long)health->pec_pass_count[ic],
             (unsigned long)health->pec_fail_count[ic],
             (unsigned long)health->cmd_counter_mismatch_count[ic],
             (unsigned long)health->config_mismatch_count[ic]);
    return cli_printline(cli, outline);
}

static int get_spi_debug_locked(cli_spi_action_t action, int argc, char *argv[])
{
    int ret = 0;

    adbms6830_driver_t *smb = &data->acc.smb;
    const adbms6830_spi_debug_t *dbg;
    const adbms6830_diag_health_t *health;
    HAL_StatusTypeDef probe_status;
    SPI_HandleTypeDef *hspi = smb->hspi;
    uint8_t ic_count = smb_ic_count(smb);

	    if(action != CLI_SPI_STATUS)
	    {
        if(action == CLI_SPI_CLEAR)
        {
            adbms6830_spi_debug_clear(smb);
            ret |= cli_printline(cli, "ADBMS SPI debug counters cleared");
        }
        else if(action == CLI_SPI_ENABLE)
        {
            adbms6830_spi_debug_enable(smb, true);
            ret |= cli_printline(cli, "ADBMS SPI debug enabled");
        }
        else if(action == CLI_SPI_DISABLE)
        {
            adbms6830_spi_debug_enable(smb, false);
            ret |= cli_printline(cli, "ADBMS SPI debug disabled");
        }
        else if(action == CLI_SPI_PINS)
        {
            ret |= cli_print_adbms_pin_report(smb);
        }
        else if(action == CLI_SPI_CSPINS)
        {
            if(cli_adbms_refuse_active_scan("spi cspins"))
            {
                return CLI_RESULT_BUSY;
            }
            ret |= cli_handle_spi_candidate_pins(argc, argv, smb->hspi);
        }
        else if(action == CLI_SPI_CS)
        {
            if(cli_adbms_refuse_active_scan("spi cs"))
            {
                return CLI_RESULT_BUSY;
            }
            ret |= cli_handle_spi_cs(argc, argv, smb);
        }
        else if(action == CLI_SPI_PRESET || action == CLI_SPI_TOGGLE)
        {
            if(action == CLI_SPI_TOGGLE)
            {
                cli_adbms_scope_apply_preset((uint8_t)(cli_adbms_scope_preset_index + 1u));
                ret |= cli_print_adbms_scope_preset();
            }
            else if((argc < 3) || !strcmp(argv[2], "status"))
            {
                ret |= cli_print_adbms_scope_preset();
            }
            else if(!strcmp(argv[2], "normal"))
            {
                cli_adbms_scope_apply_preset(0u);
                ret |= cli_print_adbms_scope_preset();
            }
            else if(!strcmp(argv[2], "a"))
            {
                cli_adbms_scope_preset_index = 0u;
                cli_adbms_scope_default_string = STRING_A;
                cli_adbms_scope_default_mode = ADBMS6830_SCOPE_READ;
                cli_adbms_scope_default_repeat = 20u;
                ret |= cli_print_adbms_scope_preset();
            }
            else if(!strcmp(argv[2], "cmd"))
            {
                cli_adbms_scope_apply_preset(1u);
                ret |= cli_print_adbms_scope_preset();
            }
            else if(!strcmp(argv[2], "pattern"))
            {
                cli_adbms_scope_apply_preset(2u);
                ret |= cli_print_adbms_scope_preset();
            }
			else if(!strcmp(argv[2], "b"))
            {
                cli_adbms_scope_apply_preset(3u);
                ret |= cli_print_adbms_scope_preset();
            }
            else if(!strcmp(argv[2], "toggle"))
            {
                cli_adbms_scope_apply_preset((uint8_t)(cli_adbms_scope_preset_index + 1u));
                ret |= cli_print_adbms_scope_preset();
            }
            else if(!strcmp(argv[2], "repeat") || !strcmp(argv[2], "count"))
            {
                if((argc < 4) || !cli_parse_scope_repeat(argv[3], &cli_adbms_scope_default_repeat))
                {
                    ret |= cli_printline(cli, "ERROR: repeat must be 1-100");
                    return ret;
                }
                ret |= cli_print_adbms_scope_preset();
            }
            else
            {
                ret |= cli_printline(cli, "Usage: spi preset [status|normal|cmd|pattern|a|b|toggle|repeat <1-100>]");
                return ret;
            }
        }
	        else if(action == CLI_SPI_PROBE)
	        {
	            if(cli_adbms_refuse_active_scan("spi probe"))
	            {
	                return CLI_RESULT_BUSY;
	            }
	            probe_status = adbms6830_spi_probe_rdcfga(smb);
	            adbms6830_resync_command_counter_tracking(smb);
	            snprintf(outline, CLI_LINESZ, "RDCFGA probe status: %s", cli_hal_status_str(probe_status));
	            ret |= cli_printline(cli, outline);
	        }
	        else if(action == CLI_SPI_PROBEA)
	        {
	            if(cli_adbms_refuse_active_scan("spi probea"))
	            {
	                return CLI_RESULT_BUSY;
	            }
	            probe_status = adbms6830_spi_probe_rdcfga_on_string(smb, STRING_A);
	            adbms6830_resync_command_counter_tracking(smb);
	            snprintf(outline, CLI_LINESZ, "RDCFGA CS_A/stringA probe status: %s", cli_hal_status_str(probe_status));
	            ret |= cli_printline(cli, outline);
	        }
	        else if(action == CLI_SPI_PROBEB)
	        {
	            if(cli_adbms_refuse_active_scan("spi probeb"))
	            {
	                return CLI_RESULT_BUSY;
	            }
                if(AMS_ENABLE_APM_2950 && !AMS_APM_STANDALONE_EVAL_BENCH)
                {
                    probe_status = adbms2950_spi_probe_sid(&data->acc.apm);
                    snprintf(outline, CLI_LINESZ,
                             "ADBMS2950 RDSID CS_B/stringB probe status: %s",
                             cli_hal_status_str(probe_status));
                }
                else
                {
                    probe_status = adbms6830_spi_probe_rdcfga_on_string(smb, STRING_B);
                    snprintf(outline, CLI_LINESZ,
                             "RDCFGA CS_B/stringB probe status: %s",
                             cli_hal_status_str(probe_status));
                }
                adbms6830_resync_command_counter_tracking(smb);
	            ret |= cli_printline(cli, outline);
	        }
	        else if(action == CLI_SPI_SID)
	        {
	            if(cli_adbms_refuse_active_scan("spi sid"))
	            {
	                return CLI_RESULT_BUSY;
	            }
	            probe_status = adbms6830_read_sid(smb);
	            snprintf(outline, CLI_LINESZ, "RDSID status: %s", cli_hal_status_str(probe_status));
	            ret |= cli_printline(cli, outline);
	        }
	        else if(action == CLI_SPI_STAT)
	        {
	            const adbms6830_diag_health_t *health;
	            bool transport_ok;
	            bool non_cs_ok;
	            bool s_ok;

	            if(cli_adbms_refuse_active_scan("spi stat"))
	            {
	                return CLI_RESULT_BUSY;
	            }
	            probe_status = adbms6830_refresh_diagnostics(smb);
	            health = adbms6830_diag_health_get(smb);
	            transport_ok = adbms6830_diagnostic_transport_ok(smb);
	            non_cs_ok = adbms6830_non_cs_diagnostics_ok(smb);
	            s_ok = (health != NULL) && (health->cs_fault_ic_mask == 0u);
	            snprintf(outline, CLI_LINESZ,
	                     "ADAX + RDSTATA-E api:%s transport:%s non_cs:%s S_redundancy:%s",
	                     cli_hal_status_str(probe_status),
	                     transport_ok ? "OK" : "ERROR",
	                     non_cs_ok ? "OK" : "ERROR",
	                     s_ok ? "OK" : "ERROR");
	            ret |= cli_printline(cli, outline);
	        }
	        else if(action == CLI_SPI_STATERR)
	        {
	            if(cli_adbms_refuse_active_scan("spi staterr"))
	            {
	                return CLI_RESULT_BUSY;
	            }
	            probe_status = adbms6830_read_status(smb, true);
	            snprintf(outline, CLI_LINESZ, "RDSTATCERR/D/E status: %s", cli_hal_status_str(probe_status));
	            ret |= cli_printline(cli, outline);
	        }
	        else if(action == CLI_SPI_WAKE)
	        {
	            if(cli_adbms_refuse_active_scan("spi wake"))
	            {
	                return CLI_RESULT_BUSY;
	            }
	            if(smb->spi_debug.enabled)
	            {
	                smb->spi_debug.last_op = ADBMS6830_SPI_OP_WAKE;
	            }
	            adbms6830_wakeup(smb);
	            ret |= cli_printline(cli, "ADBMS wake pulses sent");
	        }
	        else if(action == CLI_SPI_COLDWAKE)
	        {
	            if(cli_adbms_refuse_active_scan("spi coldwake"))
	            {
	                return CLI_RESULT_BUSY;
	            }
	            adbms6830_wakeup_cold(smb);
	            ret |= cli_printline(cli, "ADBMS cold wake pulse train sent");
	        }
	        else if(action == CLI_SPI_CLRFLAG)
	        {
	            if(cli_adbms_refuse_active_scan("spi clrflag"))
	            {
	                return CLI_RESULT_BUSY;
	            }
	            probe_status = adbms6830_clear_all_flags(smb);
	            snprintf(outline, CLI_LINESZ, "CLRFLAG all status: %s", cli_hal_status_str(probe_status));
	            ret |= cli_printline(cli, outline);
	        }
        else if(action == CLI_SPI_DIAGCLEAR)
        {
            if(cli_adbms_refuse_active_scan("spi diagclear"))
            {
                return CLI_RESULT_BUSY;
            }
            adbms6830_diag_health_clear(smb);
            ret |= cli_printline(cli, "ADBMS diagnostic counters cleared; safety latches require reset");
        }
	        else if(action == CLI_SPI_CFGCHK)
	        {
	            if(cli_adbms_refuse_active_scan("spi cfgchk"))
	            {
	                return CLI_RESULT_BUSY;
	            }
	            probe_status = adbms6830_verify_config_readback(smb);
	            snprintf(outline, CLI_LINESZ, "CFGA/CFGB readback check status: %s", cli_hal_status_str(probe_status));
	            ret |= cli_printline(cli, outline);
	            const adbms6830_diag_health_t *config_health = adbms6830_diag_health_get(smb);
	            snprintf(outline, CLI_LINESZ,
	                     "diag op:config_check status:%s cfgA:0x%04X cfgB:0x%04X cfg:0x%04X",
	                     cli_hal_status_str(probe_status),
	                     config_health->configa_mismatch_mask, config_health->configb_mismatch_mask,
	                     config_health->config_mismatch_mask);
	            ret |= cli_printline(cli, outline);
	            for(uint8_t ic = 0u; ic < ic_count; ic++)
	            {
	                ret |= cli_print_adbms_ic_health(config_health, ic);
	            }
	            if(ret != HAL_OK || probe_status == HAL_OK)
	            {
	                return ret;
	            }
	            return cli_hardware_outcome(probe_status);
	        }
        else if(action == CLI_SPI_CSDUMP)
        {
            if(cli_adbms_refuse_active_scan("spi csdump"))
            {
                return CLI_RESULT_BUSY;
            }

            probe_status = adbms6830_capture_cs_comparison(smb);
            snprintf(outline, CLI_LINESZ,
                     "Fresh startup-style C/S capture status: %s",
                     cli_hal_status_str(probe_status));
            ret |= cli_printline(cli, outline);

            for(uint8_t ic = 0u; ic < ic_count; ic++)
            {
                uint16_t monitored_mask =
                    (smb->monitored_cell_count == 16u) ? UINT16_MAX :
                    (uint16_t)((1UL << smb->monitored_cell_count) - 1UL);
                uint16_t c_valid = smb->last_cell_updated_mask[ic] & monitored_mask;
                uint16_t s_valid = smb->last_scell_updated_mask[ic] & monitored_mask;
                uint16_t c_pec = smb->last_cell_pec_mask[ic] & monitored_mask;
                uint16_t s_pec = smb->last_scell_pec_mask[ic] & monitored_mask;
                uint16_t csflt = smb->diag[ic].cs_flt_mask & monitored_mask;

                snprintf(outline, CLI_LINESZ,
                         "IC%u Cvalid:0x%04X Svalid:0x%04X Cpec:0x%04X Spec:0x%04X CSFLT:0x%04X",
                         (unsigned)ic,
                         (unsigned)c_valid,
                         (unsigned)s_valid,
                         (unsigned)c_pec,
                         (unsigned)s_pec,
                         (unsigned)csflt);
                ret |= cli_printline(cli, outline);
                ret |= cli_printline(cli, "Cell     C-ADC mV     S-ADC mV     |delta| mV   CSFLT");

                for(uint8_t cell = 0u; cell < smb->monitored_cell_count; cell++)
                {
                    uint16_t bit = (uint16_t)(1u << cell);
                    bool c_ok = (c_valid & bit) != 0u;
                    bool s_ok = (s_valid & bit) != 0u;

                    if(c_ok && s_ok)
                    {
                        int32_t c_uv =
                            ((int32_t)smb->ics[ic].cell.c_codes[cell] + 10000) * 150;
                        int32_t s_uv =
                            ((int32_t)smb->ics[ic].scell.sc_codes[cell] + 10000) * 150;
                        int32_t delta_uv = c_uv - s_uv;

                        if(delta_uv < 0)
                        {
                            delta_uv = -delta_uv;
                        }

                        char c_mv[20];
                        char s_mv[20];
                        char delta_mv[20];
                        cli_microvolts_mv_string(c_uv, c_mv, sizeof(c_mv));
                        cli_microvolts_mv_string(s_uv, s_mv, sizeof(s_mv));
                        cli_microvolts_mv_string(delta_uv, delta_mv, sizeof(delta_mv));
                        snprintf(outline, CLI_LINESZ,
                                 "C%02u   %11s     %11s     %11s       %u",
                                 (unsigned)(cell + 1u), c_mv, s_mv, delta_mv,
                                 (unsigned)((csflt & bit) != 0u));
                    }
                    else
                    {
                        snprintf(outline, CLI_LINESZ,
                                 "C%02u   C:%s S:%s                         %u",
                                 (unsigned)(cell + 1u),
                                 c_ok ? "valid" : "invalid",
                                 s_ok ? "valid" : "invalid",
                                 (unsigned)((csflt & bit) != 0u));
                    }
                    ret |= cli_printline(cli, outline);
                }
            }
        }
        else if(action == CLI_SPI_SDUMP)
        {
            if(cli_adbms_refuse_active_scan("spi sdump"))
            {
                return CLI_RESULT_BUSY;
            }

            probe_status = adbms6830_capture_s_adc(smb);
            ret |= cli_print_sadc_dump(smb, probe_status);
        }
        else if(action == CLI_SPI_CDUMP)
        {
            if(cli_adbms_refuse_active_scan("spi cdump"))
            {
                return CLI_RESULT_BUSY;
            }
            probe_status = adbms6830_capture_c_adc(smb);
            ret |= cli_print_cadc_dump(smb, probe_status);
        }
        else if(action == CLI_SPI_LIFECYCLE)
        {
            ret |= cli_print_adbms_lifecycle(data);
        }
        else if(action == CLI_SPI_AUTHORITY)
        {
            ret |= cli_print_adbms_authority(data);
        }
        else if(action == CLI_SPI_EVENTS)
        {
            ret |= cli_print_adbms_events();
        }
        else if(action == CLI_SPI_TEMPEMU)
        {
            ret |= cli_run_temperature_emulator(argc, argv);
        }
        else if(action == CLI_SPI_INJECT)
        {
            ret |= cli_handle_adbms_injection(argc, argv);
        }
        else if(action == CLI_SPI_MAPCHECK)
        {
            if(cli_adbms_refuse_active_scan("spi mapcheck"))
            {
                return CLI_RESULT_BUSY;
            }
            ret |= cli_handle_mapcheck(smb, argc, argv);
        }
	        else if(action == CLI_SPI_OWC)
        {
            adbms6830_open_wire_result_t ow = {0};
            int ow_rc;

            if(cli_adbms_refuse_active_scan("spi owc"))
            {
                return CLI_RESULT_BUSY;
            }
            if(!cli_adbms_open_wire_state_allowed())
            {
                ret |= cli_printline(cli,
                    "C open-wire refused: require BMS off, balancing off, transport ready and a valid normal C image");
                return CLI_RESULT_REFUSED;
            }

            if(AMS_BUILD_PROFILE == AMS_PROFILE_CHARGE_REVIEW)
            {
                if(data->state != STATE_START)
                    return cli_result(CLI_RESULT_REFUSED, "Stop charging before spi owc");
                taskENTER_CRITICAL();
                data->charge_open_wire_passed = false;
                set_bms(false);
                taskEXIT_CRITICAL();
            }
            ow_rc = accumulator_run_c_open_wire_diagnostic(&data->acc, &ow);
            probe_status = (ow_rc == 0) ? HAL_OK : HAL_ERROR;
            taskENTER_CRITICAL();
            data->adbms_open_wire_last_path = ow.path;
            data->adbms_open_wire_restore_fault = !ow.restored_normal_c_image;
            data->adbms_last_diag_status = probe_status;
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
#if AMS_BUILD_PROFILE == AMS_PROFILE_CHARGE_REVIEW
            const adbms6830_diag_health_t *ow_health = adbms6830_diag_health_get(smb);
            const uint16_t required = (uint16_t)((1u << NSMBS) - 1u);
            if(probe_status == HAL_OK && ow.complete && ow.restored_normal_c_image &&
               ow_health != NULL && smb->num_ics == NSMBS &&
               ow_health->open_wire_baseline_valid_ic_mask == required &&
               ow_health->open_wire_even_valid_ic_mask == required &&
               ow_health->open_wire_odd_valid_ic_mask == required &&
               !data->adbms_open_wire_fault)
            {
                if(!cli->stop_requested && cli->command_stop_count == cli->stop_count &&
                   data->state == STATE_START)
                {
                    data->charge_open_wire_passed = true;
                    data->charge_open_wire_tick = osKernelGetTickCount();
                    data->charge_open_wire_scan_count = data->adbms_scan_count;
                }
            }
            else
                probe_status = HAL_ERROR;
            data->adbms_last_diag_status = probe_status;
#endif
            if(probe_status != HAL_OK)
            {
                data->adbms_open_wire_fault = true;
                data->adbms_diag_fault = true;
            }
            taskEXIT_CRITICAL();
            if(probe_status != HAL_OK)
            {
                set_bms(false);
            }

            snprintf(outline, CLI_LINESZ,
                     "C-path sense-open diag:%s restore:%s complete:%d incompleteIC:0x%04X faultIC:0x%04X",
                     cli_hal_status_str(ow.diagnostic_status),
                     cli_hal_status_str(ow.restore_status),
                     ow.complete,
                     ow.incomplete_ic_mask,
                     ow.fault_ic_mask);
            ret |= cli_printline(cli, outline);
            for(uint8_t ic = 0u; ic < (uint8_t)smb->num_ics; ic++)
            {
                snprintf(outline, CLI_LINESZ,
                         "IC%u sense-path-open cells:0x%04X sticky:0x%04X",
                         (unsigned)ic,
                         ow.cell_fault_mask[ic],
                         data->adbms_sense_path_open_sticky_mask[ic]);
                ret |= cli_printline(cli, outline);
            }
            ret |= cli_printline(cli,
                "Meaning: electrical cell-tap path open; inspect 1 A fuse, wire, connector, tab, trace, filter resistor and solder joint");
            ret |= cli_printline(cli,
                "The diagnostic C image was discarded; restore must PASS before normal C authority can return");
            if(AMS_BUILD_PROFILE == AMS_PROFILE_CHARGE_REVIEW)
            {
                ret |= cli_printline(cli, data->charge_open_wire_passed ?
                    "Pre-charge OW PASS; wait for fresh normal scan, then state charge within 60 s" :
                    "Pre-charge OW NOT PASSED; charge inhibited");
                if(!data->charge_open_wire_passed) ret = CLI_RESULT_HW_ERROR;
            }
            else
            {
                if(probe_status != HAL_OK) ret = CLI_RESULT_HW_ERROR;
            }
        }
    }

    dbg = adbms6830_spi_debug_get(smb);
    if(dbg == NULL)
    {
        ret |= cli_printline(cli, "ADBMS SPI debug unavailable");
        return ret;
    }

    if(hspi != NULL)
    {
        snprintf(outline, CLI_LINESZ,
                 "SPI6 mode CPOL:%s CPHA:%s prescaler:%lu firstbit:%s",
                 cli_spi_polarity_str(hspi->Init.CLKPolarity),
                 cli_spi_phase_str(hspi->Init.CLKPhase),
                 (unsigned long)hspi->Init.BaudRatePrescaler,
                 (hspi->Init.FirstBit == SPI_FIRSTBIT_MSB) ? "MSB" : "LSB");
        ret |= cli_printline(cli, outline);
    }
    else
    {
        ret |= cli_printline(cli, "SPI handle is NULL");
    }

    snprintf(outline, CLI_LINESZ,
             "dbg en:%d op:%s string:%u status:%s tx:%lu rx:%lu err:%lu",
             dbg->enabled,
             adbms6830_spi_op_str(dbg->last_op),
             (unsigned)dbg->last_string,
             cli_hal_status_str(dbg->last_status),
             (unsigned long)dbg->tx_count,
             (unsigned long)dbg->rx_count,
             (unsigned long)dbg->error_count);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "voltage mode:%s degraded:%d S_policy:%s active_faults:0x%04X latched_faults:0x%04X",
             cli_voltage_mode_str(),
             (AMS_VOLTAGE_MODE == AMS_VOLTAGE_MODE_C_ONLY_MVP),
             (AMS_VOLTAGE_MODE == AMS_VOLTAGE_MODE_C_ONLY_MVP) ?
                 "diagnostic_only" : "required",
             data->adbms_fault_active_mask,
             data->adbms_fault_latched_mask);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "balance timing verified on:%lums off-to-voltage:%lums apply_tick:%lu",
             (unsigned long)data->adbms_last_balance_on_ms,
             (unsigned long)data->adbms_last_balance_off_ms,
             (unsigned long)data->adbms_balance_apply_tick);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "scan active:%d count:%lu diag fault:%d cfg:%d stat:%d ow:%d balance_fault:%d balance_fail:%lu last:%s",
             data->adbms_scan_active,
             (unsigned long)data->adbms_scan_count,
             data->adbms_diag_fault,
             data->adbms_config_fault,
             data->adbms_status_fault,
             data->adbms_open_wire_fault,
             data->adbms_balance_write_fault,
             (unsigned long)data->adbms_balance_write_fail_count,
             cli_hal_status_str(data->adbms_last_diag_status));
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "timing last:%lums max:%lums interval:%lums misses:%lu balance_active:%d recoveries:%lu",
             (unsigned long)data->adbms_last_scan_duration_ms,
             (unsigned long)data->adbms_max_scan_duration_ms,
             (unsigned long)data->adbms_last_schedule_interval_ms,
             (unsigned long)data->adbms_scan_deadline_miss_count,
             data->adbms_balance_active,
             (unsigned long)data->adbms_balance_recovery_count);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "timing nonyield-wall last/max:%lu/%luus yielded:%lu/%luus guard:%uus SPIdiv:/%u",
             (unsigned long)data->adbms_last_scan_cpu_us,
             (unsigned long)data->adbms_max_scan_cpu_us,
             (unsigned long)data->adbms_last_scan_yield_us,
             (unsigned long)data->adbms_max_scan_yield_us,
             (unsigned)AMS_ADBMS_SESSION_GUARD_US,
             (unsigned)AMS_ADBMS_SPI_PRESCALER_DIV);
    ret |= cli_printline(cli, outline);

    {
        static const char *const phases[8] = {
            "lock", "pre_diag", "balance_prep", "voltage", "processing",
            "temperature", "post_diag", "finalize"
        };
        uint32_t last[8], maximum[8];
        taskENTER_CRITICAL();
        memcpy(last, data->adbms_phase_last_us, sizeof(last));
        memcpy(maximum, data->adbms_phase_max_us, sizeof(maximum));
        taskEXIT_CRITICAL();
        for(unsigned phase = 0u; phase < 8u; phase++)
        {
            snprintf(outline, CLI_LINESZ, "phase %s wall_us last/max:%lu/%lu",
                     phases[phase], (unsigned long)last[phase], (unsigned long)maximum[phase]);
            ret |= cli_printline(cli, outline);
        }
        const adbms6830_session_health_t *session = adbms6830_session_health_get(smb);
        if(session != NULL)
        {
            snprintf(outline, CLI_LINESZ,
                     "session count:%lu wakes_scan:%lu gap last/max:%lu/%luus",
                     (unsigned long)session->session_count,
                     (unsigned long)session->wake_count_last_scan,
                     (unsigned long)session->last_gap_us,
                     (unsigned long)session->max_gap_us);
            ret |= cli_printline(cli, outline);
            snprintf(outline, CLI_LINESZ,
                     "wake cold:%lu warm:%lu reused:%lu gap_abort:%lu edge_us:%u/%u",
                     (unsigned long)session->cold_wake_count,
                     (unsigned long)session->warm_wake_count,
                     (unsigned long)session->skipped_wake_count,
                     (unsigned long)session->wake_gap_abort_count,
                     (unsigned)WAKEUP_US_DELAY,
                     (unsigned)AMS_ADBMS_WARM_WAKE_EDGE_US);
            ret |= cli_printline(cli, outline);
            snprintf(outline, CLI_LINESZ,
                     "session expiry:%lu rewake:%lu restart:%lu restart_fail:%lu inject:%lu",
                     (unsigned long)session->guard_expiry_count,
                     (unsigned long)session->guard_rewake_count,
                     (unsigned long)session->coherent_restart_count,
                     (unsigned long)session->coherent_restart_fail_count,
                     (unsigned long)session->injected_gap_count);
            ret |= cli_printline(cli, outline);
            snprintf(outline, CLI_LINESZ,
                     "waitopt ref probe/wait/reuse:%lu/%lu/%lu aux_short:%lu",
                     (unsigned long)session->reference_probe_count,
                     (unsigned long)session->reference_wait_count,
                     (unsigned long)session->reference_reuse_count,
                     (unsigned long)session->aux_short_wait_count);
            ret |= cli_printline(cli, outline);
            snprintf(outline,CLI_LINESZ,"AUX ready_poll:%u polls/busy/fail:%lu/%lu/%lu",
                (unsigned)AMS_ADBMS_READY_POLL,(unsigned long)session->aux_poll_count,
                (unsigned long)session->aux_poll_busy_count,(unsigned long)session->aux_poll_fail_count);
            ret |= cli_printline(cli,outline);
            ret |= cli_printline(cli,"SPI mux policy:STCOMM /256; normal rate restored after frame");
            snprintf(outline,CLI_LINESZ,"diag enabled AUX2:%u THERM:%u compact_max_ms:%lu",
                (unsigned)AMS_ENABLE_ADBMS_AUX2_REDUNDANCY,(unsigned)AMS_ENABLE_ADBMS_THERM_OPEN_WIRE_DIAG,
                (unsigned long)data->adbms_therm_compact_cost_ms);
            ret |= cli_printline(cli,outline);
            snprintf(outline,CLI_LINESZ,"pipeline settle_saved_us:%lu therm_phase_pending:%u",
                     (unsigned long)smb->temp_settle_saved_us,(unsigned)smb->therm_phase.pending);
            ret |= cli_printline(cli,outline);
            ams_spi6_dma_stats_t dma_stats=ams_spi6_dma_stats();
            snprintf(outline, CLI_LINESZ,
                     "SPI DMA en:%u start/ok:%lu/%lu err/timeout:%lu/%lu poll:%lu quarantine:%lu",
                     (unsigned)AMS_ADBMS_SPI_DMA,
                     (unsigned long)dma_stats.started, (unsigned long)dma_stats.completed,
                     (unsigned long)dma_stats.errors, (unsigned long)dma_stats.timeouts,
                     (unsigned long)dma_stats.polling, (unsigned long)dma_stats.quarantined);
            ret |= cli_printline(cli, outline);
            snprintf(outline, CLI_LINESZ,
                     "session waits:%lu interrupted:%lu requested_us:0x%08lX%08lX duration last/max:%lu/%luus",
                     (unsigned long)session->long_wait_count,
                     (unsigned long)session->long_wait_interrupted_count,
                     (unsigned long)(uint32_t)(session->long_wait_requested_us >> 32),
                     (unsigned long)(uint32_t)session->long_wait_requested_us,
                     (unsigned long)session->last_duration_us,
                     (unsigned long)session->max_duration_us);
            ret |= cli_printline(cli, outline);
        }
    }

    if(data->adbms_diag_coverage_started) {
        uint32_t now = osKernelGetTickCount();
        uint32_t aux_overdue = !AMS_ENABLE_ADBMS_AUX2_REDUNDANCY ? 0u : ams_diag_overdue_mask(now, data->adbms_diag_coverage_start,
            data->adbms_aux2_success_tick, data->adbms_aux2_completed_mask, 12000u);
        uint32_t therm_overdue = !AMS_ENABLE_ADBMS_THERM_OPEN_WIRE_DIAG ? 0u : ams_diag_overdue_mask(now, data->adbms_diag_coverage_start,
            data->adbms_therm_success_tick, data->adbms_therm_completed_mask, 144000u);
        snprintf(outline, CLI_LINESZ, "diag coverage AUX2 done/overdue:%06lX/%06lX therm:%06lX/%06lX",
            (unsigned long)data->adbms_aux2_completed_mask, (unsigned long)aux_overdue,
            (unsigned long)data->adbms_therm_completed_mask, (unsigned long)therm_overdue);
        ret |= cli_printline(cli, outline);
        snprintf(outline, CLI_LINESZ, "diag cost max ms:%lu/%lu deferred:%lu/%lu late_admitted:%lu/%lu (advisory)",
            (unsigned long)data->adbms_diag_cost_ms[0], (unsigned long)data->adbms_diag_cost_ms[1],
            (unsigned long)data->adbms_diag_deferred[0], (unsigned long)data->adbms_diag_deferred[1],
            (unsigned long)data->adbms_diag_forced[0], (unsigned long)data->adbms_diag_forced[1]);
        ret |= cli_printline(cli, outline);
    }

    snprintf(outline, CLI_LINESZ,
             "task gaps ms CAN:%lu/%lu EST:%lu/%lu FAN:%lu/%lu IMD:%lu/%lu",
             (unsigned long)data->heartbeat.last_gap_ms[AMS_HEARTBEAT_CAN],
             (unsigned long)data->heartbeat.max_gap_ms[AMS_HEARTBEAT_CAN],
             (unsigned long)data->heartbeat.last_gap_ms[AMS_HEARTBEAT_ESTIMATOR],
             (unsigned long)data->heartbeat.max_gap_ms[AMS_HEARTBEAT_ESTIMATOR],
             (unsigned long)data->heartbeat.last_gap_ms[AMS_HEARTBEAT_FAN],
             (unsigned long)data->heartbeat.max_gap_ms[AMS_HEARTBEAT_FAN],
             (unsigned long)data->heartbeat.last_gap_ms[AMS_HEARTBEAT_IMD],
             (unsigned long)data->heartbeat.max_gap_ms[AMS_HEARTBEAT_IMD]);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "task gaps ms CUR:%lu/%lu TEMP:%lu/%lu ADBMS:%lu/%lu",
             (unsigned long)data->heartbeat.last_gap_ms[AMS_HEARTBEAT_CURRENT],
             (unsigned long)data->heartbeat.max_gap_ms[AMS_HEARTBEAT_CURRENT],
             (unsigned long)data->heartbeat.last_gap_ms[AMS_HEARTBEAT_TEMP],
             (unsigned long)data->heartbeat.max_gap_ms[AMS_HEARTBEAT_TEMP],
             (unsigned long)data->heartbeat.last_gap_ms[AMS_HEARTBEAT_ADBMS],
             (unsigned long)data->heartbeat.max_gap_ms[AMS_HEARTBEAT_ADBMS]);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "task kicks CAN:%lu EST:%lu FAN:%lu IMD:%lu ADBMS:%lu CUR:%lu TEMP:%lu",
             (unsigned long)data->heartbeat.count[AMS_HEARTBEAT_CAN],
             (unsigned long)data->heartbeat.count[AMS_HEARTBEAT_ESTIMATOR],
             (unsigned long)data->heartbeat.count[AMS_HEARTBEAT_FAN],
             (unsigned long)data->heartbeat.count[AMS_HEARTBEAT_IMD],
             (unsigned long)data->heartbeat.count[AMS_HEARTBEAT_ADBMS],
             (unsigned long)data->heartbeat.count[AMS_HEARTBEAT_CURRENT],
             (unsigned long)data->heartbeat.count[AMS_HEARTBEAT_TEMP]);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "balance mute:%d durable_zero:%d reason:%u urgent req/service/fail:%lu/%lu/%lu",
             data->adbms_mute_asserted,
             data->adbms_balance_durable_zero_verified,
             (unsigned)data->adbms_balance_inhibit_reason,
             (unsigned long)data->adbms_urgent_mute_request_count,
             (unsigned long)data->adbms_urgent_mute_service_count,
             (unsigned long)data->adbms_urgent_mute_fail_count);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "inhibit retry streak:%lu deferred:%lu edge:%d due:%lu",
             (unsigned long)data->adbms_urgent_mute_fail_streak,
             (unsigned long)data->adbms_urgent_mute_deferred_count,
             data->adbms_urgent_mute_edge,
             (unsigned long)data->adbms_urgent_mute_retry_tick);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "voltage products FC:%u ready:%d estimator_src:%d avg_mask0:0x%04X iir_mask0:0x%04X",
             (unsigned)AMS_ADBMS_IIR_FC,
             smb->filtered_voltage_ready,
             (int)AMS_ESTIMATOR_VOLTAGE_SOURCE,
             data->acc.avg8_usable_voltage_mask[0],
             data->acc.iir_usable_voltage_mask[0]);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "POST pass:%d stage:%u attempts:%u runs:%lu fail:%lu bad:0x%04X extra:0x%04X",
             smb->post.passed, (unsigned)smb->post.stage,
             (unsigned)smb->post.attempts,
             (unsigned long)smb->post.run_count,
             (unsigned long)smb->post.fail_count,
             smb->post.failed_ic_mask, smb->post.unexpected_ic_mask);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "POST failed_step:%u restore_HAL:%u result_HAL:%u stimulus:0x%02X",
             (unsigned)smb->post.failed_stage,
             (unsigned)smb->post.restore_status,
             (unsigned)smb->post.last_status,
             (unsigned)smb->post.expected_flag_d);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "AUX2 sensor:%u valid:0x%04X disagree:0x%04X count/fail:%lu/%lu app:%lu/%lu",
             (unsigned)smb->aux2_health.sensor, smb->aux2_health.valid_mask,
             smb->aux2_health.disagree_mask,
             (unsigned long)smb->aux2_health.count,
             (unsigned long)smb->aux2_health.fail_count,
             (unsigned long)data->adbms_aux2_diag_count,
             (unsigned long)data->adbms_aux2_diag_fail_count);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "thermOW sensor:%u valid:0x%04X suspect:0x%04X count/fail:%lu/%lu restore_fail:%lu",
             (unsigned)smb->therm_ow_health.sensor, smb->therm_ow_health.valid_mask,
             smb->therm_ow_health.suspect_mask,
             (unsigned long)smb->therm_ow_health.count,
             (unsigned long)smb->therm_ow_health.fail_count,
             (unsigned long)smb->therm_ow_health.config_restore_fail_count);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "thermOW app count/fail:%lu/%lu",
             (unsigned long)data->adbms_therm_ow_diag_count,
             (unsigned long)data->adbms_therm_ow_diag_fail_count);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "thermOW IC0 baseD/baseU/down/up/recover:%d/%d/%d/%d/%d delta_mV D/U/R:%d/%d/%d",
             (int)smb->therm_ow_health.baseline_raw[0],
             (int)smb->therm_ow_health.pullup_baseline_raw[0],
             (int)smb->therm_ow_health.pulldown_raw[0],
             (int)smb->therm_ow_health.pullup_raw[0],
             (int)smb->therm_ow_health.recovery_raw[0],
             (int)smb->therm_ow_health.pulldown_delta_mv[0],
             (int)smb->therm_ow_health.pullup_delta_mv[0],
             (int)smb->therm_ow_health.recovery_delta_mv[0]);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "diag periodic status:%lu cfg:%lu openwire:%lu transport_ready:%d safety_ready:%d",
             (unsigned long)data->adbms_status_diag_count,
             (unsigned long)data->adbms_config_diag_count,
             (unsigned long)data->adbms_open_wire_diag_count,
             data->acc.smb_transport_ready,
             data->acc.smb_ready);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "diag init:%s timer_ready:%d timer_status:%s",
             cli_hal_status_str(data->acc.smb_init_status),
             data->acc.delay_timer_ready,
             cli_hal_status_str(data->acc.delay_timer_status));
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "topology logical:%u physical:%u monitored_cells:%u string:%u write_string:%u final_ring:%d",
             (unsigned)smb->num_ics,
             (unsigned)smb->physical_chain_count,
             (unsigned)smb->monitored_cell_count,
             (unsigned)smb->string,
             (unsigned)smb->write_string,
             accumulator_final_ring_topology_valid(&data->acc));
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "cmd:%02X %02X len tx:%u rx:%u total:%u",
             dbg->last_cmd[0],
             dbg->last_cmd[1],
             (unsigned)dbg->last_tx_len,
             (unsigned)dbg->last_rx_len,
             (unsigned)dbg->last_total_len);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "HAL tx:%s rx:%s xfer:%s PEC pass:0x%04X fail:0x%04X",
             cli_hal_status_str(dbg->last_tx_status),
             cli_hal_status_str(dbg->last_rx_status),
             cli_hal_status_str(dbg->last_xfer_status),
             dbg->last_read_pec_pass_mask,
             dbg->last_read_pec_fail_mask);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "cmdcnt IC0:%u IC1:%u IC2:%u IC3:%u IC4:%u",
             dbg->last_cmd_counter[0],
             dbg->last_cmd_counter[1],
             dbg->last_cmd_counter[2],
             dbg->last_cmd_counter[3],
             dbg->last_cmd_counter[4]);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "cmdcnt seen:0x%04X expect:0x%04X mismatch:0x%04X errors:%lu",
             dbg->cmd_counter_seen_mask,
             dbg->cmd_counter_expected_mask,
             dbg->cmd_counter_mismatch_mask,
             (unsigned long)dbg->cmd_counter_error_count);
    ret |= cli_printline(cli, outline);

    health = adbms6830_diag_health_get(smb);
    if(health != NULL)
    {
        snprintf(outline, CLI_LINESZ,
                 "diag op:%s status:%s cfgA:0x%04X cfgB:0x%04X cfg:0x%04X",
                 adbms6830_spi_op_str(health->last_op),
                 cli_hal_status_str(health->last_status),
                 health->configa_mismatch_mask,
                 health->configb_mismatch_mask,
                 health->config_mismatch_mask);
        ret |= cli_printline(cli, outline);
        snprintf(outline, CLI_LINESZ,
                 "diag balance readback cfgB:0x%04X pwmA:0x%04X pwmB:0x%04X",
                 health->balance_cfgb_mismatch_mask,
                 health->balance_pwma_mismatch_mask,
                 health->balance_pwmb_mismatch_mask);
        ret |= cli_printline(cli, outline);

        snprintf(outline, CLI_LINESZ,
                 "diag CFGB write guard current:0x%04X sticky:0x%04X IC0_rejects:%lu",
                 health->config_write_guard_fault_mask,
                 health->sticky_config_write_guard_fault_mask,
                 (unsigned long)health->config_write_guard_reject_count[0]);
        ret |= cli_printline(cli, outline);

        snprintf(outline, CLI_LINESZ,
                 "diag PEC last pass:0x%04X fail:0x%04X sticky:0x%04X cmd sticky:0x%04X",
                 health->last_pec_pass_mask,
                 health->last_pec_fail_mask,
                 health->sticky_pec_fail_mask,
                 health->sticky_cmd_counter_mismatch_mask);
        ret |= cli_printline(cli, outline);

        snprintf(outline, CLI_LINESZ,
                 "diag SID valid:0x%04X identity_mismatch:0x%04X sticky:0x%04X expected_id:0x%02X",
                 health->sid_valid_ic_mask,
                 health->sid_identity_mismatch_ic_mask,
                 health->sticky_sid_identity_mismatch_ic_mask,
                 ADBMS6830B_DEVICE_ID);
        ret |= cli_printline(cli, outline);

        snprintf(outline, CLI_LINESZ,
                 "diag startup:%d refresh:%lu start:%lu status invalid:0x%04X fault:0x%04X",
                 health->startup_baseline_passed,
                 (unsigned long)health->diagnostic_refresh_count,
                 (unsigned long)health->startup_baseline_count,
                 health->status_invalid_ic_mask,
                 health->status_fault_ic_mask);
        ret |= cli_printline(cli, outline);

        snprintf(outline, CLI_LINESZ,
                 "diag reference invalid:0x%04X fault:0x%04X sticky status:0x%04X ref:0x%04X",
                 health->reference_invalid_ic_mask,
                 health->reference_fault_ic_mask,
                 health->sticky_status_fault_ic_mask,
                 health->sticky_reference_fault_ic_mask);
        ret |= cli_printline(cli, outline);

        snprintf(outline, CLI_LINESZ,
                 "diag classes cs:0x%04X supply:0x%04X memory:0x%04X digital:0x%04X osc:0x%04X cell:0x%04X",
                 health->cs_fault_ic_mask,
                 health->supply_flag_fault_ic_mask,
                 health->memory_fault_ic_mask,
                 health->digital_fault_ic_mask,
                 health->oscillator_counter_fault_ic_mask,
                 health->cell_ovuv_fault_ic_mask);
        ret |= cli_printline(cli, outline);

        snprintf(outline, CLI_LINESZ,
                 "diag counts cfg:%lu cell:%lu owfull:%lu owbase:%lu owe:%lu owo:%lu",
                 (unsigned long)health->config_readback_count,
                 (unsigned long)health->cell_adc_self_test_count,
                 (unsigned long)health->open_wire_full_count,
                 (unsigned long)health->open_wire_baseline_count,
                 (unsigned long)health->open_wire_even_count,
                 (unsigned long)health->open_wire_odd_count);
        ret |= cli_printline(cli, outline);

        snprintf(outline, CLI_LINESZ,
                 "diag counts balance:%lu aux:%lu mute ok/fail/verify:%lu/%lu/%lu",
                 (unsigned long)health->balance_readback_count,
                 (unsigned long)health->aux_gpio_diag_count,
                 (unsigned long)health->mute_count,
                 (unsigned long)health->mute_fail_count,
                 (unsigned long)health->mute_verify_fail_count);
        ret |= cli_printline(cli, outline);
        snprintf(outline, CLI_LINESZ,
                 "diag unmute ok/fail/verify:%lu/%lu/%lu",
                 (unsigned long)health->unmute_count,
                 (unsigned long)health->unmute_fail_count,
                 (unsigned long)health->unmute_verify_fail_count);
        ret |= cli_printline(cli, outline);
        snprintf(outline, CLI_LINESZ,
                 "diag products avg:%lu/%lu filt:%lu/%lu silicon:%lu Sdiag:%lu/%lu",
                 (unsigned long)health->avg8_read_count,
                 (unsigned long)health->avg8_read_fail_count,
                 (unsigned long)health->filtered_read_count,
                 (unsigned long)health->filtered_read_fail_count,
                 (unsigned long)health->silicon_health_sweep_count,
                 (unsigned long)health->s_periodic_diag_count,
                 (unsigned long)health->s_periodic_diag_fail_count);
        ret |= cli_printline(cli, outline);
        snprintf(outline, CLI_LINESZ,
                 "diag coherent STATC:%lu/%lu STATD:%lu/%lu CCTS valid/fault/sticky:0x%04X/0x%04X/0x%04X",
                 (unsigned long)health->coherent_statc_read_count,
                 (unsigned long)health->coherent_statc_read_fail_count,
                 (unsigned long)health->coherent_statd_read_count,
                 (unsigned long)health->coherent_statd_read_fail_count,
                 health->cadc_ccts_valid_ic_mask,
                 health->cadc_ccts_fault_ic_mask,
                 health->sticky_cadc_ccts_fault_ic_mask);
        ret |= cli_printline(cli, outline);
        snprintf(outline, CLI_LINESZ,
                 "diag CCTS IC0:%u IC1:%u IC2:%u IC3:%u IC4:%u",
                 (unsigned)health->cadc_ccts_last[0],
                 (unsigned)health->cadc_ccts_last[1],
                 (unsigned)health->cadc_ccts_last[2],
                 (unsigned)health->cadc_ccts_last[3],
                 (unsigned)health->cadc_ccts_last[4]);
        ret |= cli_printline(cli, outline);

        snprintf(outline, CLI_LINESZ,
                 "openwire cells:%u base_valid:0x%04X even_valid:0x%04X odd_valid:0x%04X",
                 (unsigned)smb->monitored_cell_count,
                 health->open_wire_baseline_valid_ic_mask,
                 health->open_wire_even_valid_ic_mask,
                 health->open_wire_odd_valid_ic_mask);
        ret |= cli_printline(cli, outline);

        snprintf(outline, CLI_LINESZ,
                 "openwire incomplete:0x%04X fault_ic:0x%04X sticky:0x%04X",
                 health->open_wire_incomplete_ic_mask,
                 health->open_wire_fault_ic_mask,
                 health->sticky_open_wire_fault_ic_mask);
        ret |= cli_printline(cli, outline);
    }

    for(uint8_t ic = 0u; ic < ic_count; ic++)
    {
        const adbms6830_ic_diag_t *diag = &smb->diag[ic];
        if(health != NULL)
        {
            ret |= cli_print_adbms_ic_health(health, ic);
        }

        snprintf(outline, CLI_LINESZ,
                 "IC%u SID:%s device_id:0x%02X %02X%02X%02X%02X%02X%02X",
                 (unsigned)ic,
                 diag->sid_valid ? "ok" : "--",
                 diag->device_id,
                 diag->sid[5], diag->sid[4], diag->sid[3],
                 diag->sid[2], diag->sid[1], diag->sid[0]);
        ret |= cli_printline(cli, outline);

        snprintf(outline, CLI_LINESZ,
                 "IC%u refs A:%d B:%d valid:%d VREF2:%dmV VD:%dmV VA:%dmV VRES:%dmV die:%ddC",
                 (unsigned)ic,
                 diag->stata_valid,
                 diag->statb_valid,
                 diag->reference_values_valid,
                 (int)diag->vref2_mv,
                 (int)diag->vd_mv,
                 (int)diag->va_mv,
                 (int)diag->vres_mv,
                 (int)diag->die_temp_deci_c);
        ret |= cli_printline(cli, outline);

        snprintf(outline, CLI_LINESZ,
                 "IC%u status C:%d D:%d E:%d cs:0x%04X ov:0x%04X uv:0x%04X osc:%u gpi:0x%03X rev:%u",
                 (unsigned)ic,
                 diag->statc_valid,
                 diag->statd_valid,
                 diag->state_valid,
                 diag->cs_flt_mask,
                 diag->cell_ov_mask,
                 diag->cell_uv_mask,
                 diag->osc_counter,
                 diag->gpi_mask,
                 diag->revision);
        ret |= cli_printline(cli, outline);

        snprintf(outline, CLI_LINESZ,
                 "IC%u supply VA:%u/%u VD:%u/%u memory C:%u CM:%u S:%u SM:%u",
                 (unsigned)ic,
                 diag->va_ov,
                 diag->va_uv,
                 diag->vd_ov,
                 diag->vd_uv,
                 diag->ced,
                 diag->cmed,
                 diag->sed,
                 diag->smed);
        ret |= cli_printline(cli, outline);

        snprintf(outline, CLI_LINESZ,
                 "IC%u digital VDE:%u VDEL:%u comp:%u spi:%u sleep:%u thsd:%u tmod:%u osc:%u",
                 (unsigned)ic,
                 diag->vde,
                 diag->vdel,
                 diag->comp,
                 diag->spiflt,
                 diag->sleep,
                 diag->thsd,
                 diag->tmodchk,
                 diag->oscchk);
        ret |= cli_printline(cli, outline);

        snprintf(outline, CLI_LINESZ,
                 "IC%u openwire base:%d even:%d/0x%04X odd:%d/0x%04X combined:0x%04X",
                 (unsigned)ic,
                 diag->open_wire_baseline_valid,
                 diag->open_wire_even_valid,
                 diag->open_wire_even_fault_mask,
                 diag->open_wire_odd_valid,
                 diag->open_wire_odd_fault_mask,
                 diag->open_wire_fault_mask);
        ret |= cli_printline(cli, outline);

        snprintf(outline, CLI_LINESZ,
                 "IC%u openwire attenuation even:0x%04X odd:0x%04X",
                 (unsigned)ic,
                 diag->open_wire_even_attenuation_fault_mask,
                 diag->open_wire_odd_attenuation_fault_mask);
        ret |= cli_printline(cli, outline);
    }

    ret |= cli_print_hex_preview("TX:", dbg->last_tx_preview, ADBMS6830_SPI_DEBUG_PREVIEW_BYTES);
    ret |= cli_print_hex_preview("RX:", dbg->last_rx_preview, ADBMS6830_SPI_DEBUG_PREVIEW_BYTES);

    return ret;
}
