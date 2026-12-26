/**
* @file cli_adbms.c
* @author Mahad Faisal* (current implementation, 2026)
* @note First version by Cole Bardin (cab572@drexel.edu)
* @brief cell-chip faults, lifecycle, ages, authority, events, lock report, fault injection and scope presets
* @version 0.1
* @date 2023-10-24
*
* @copyright Copyright (c) 2023
*
*/

#include "app/cli/cli_internal.h"
#include <stdio.h>
#include <string.h>

/* Snapshot the bounded CFGB audit ring under the ADBMS owner mutex, then print
 * after releasing it so UART output never blocks safety-critical bus traffic. */
static adbms6830_cfgb_write_event_t
    cli_cfgb_write_history_snapshot[ADBMS6830_CFGB_WRITE_HISTORY_DEPTH];

/* Kept in BSS rather than on the 512-word CLI task stack. */

static bool cli_parse_scope_mode(const char *arg, adbms6830_scope_mode_t *mode_out)
{
    if((arg == NULL) || (mode_out == NULL))
    {
        return false;
    }

    if(!strcmp(arg, "wake"))
    {
        *mode_out = ADBMS6830_SCOPE_WAKE;
        return true;
    }

    if(!strcmp(arg, "cmd"))
    {
        *mode_out = ADBMS6830_SCOPE_CMD;
        return true;
    }

    if(!strcmp(arg, "read"))
    {
        *mode_out = ADBMS6830_SCOPE_READ;
        return true;
    }

    if(!strcmp(arg, "pattern"))
    {
        *mode_out = ADBMS6830_SCOPE_PATTERN;
        return true;
    }

    return false;
}

static const char *cli_scope_mode_str(adbms6830_scope_mode_t mode)
{
    switch(mode)
    {
    case ADBMS6830_SCOPE_WAKE:    return "wake";
    case ADBMS6830_SCOPE_CMD:     return "cmd";
    case ADBMS6830_SCOPE_READ:    return "read";
    case ADBMS6830_SCOPE_PATTERN: return "pattern";
    default:                      return "unknown";
    }
}

adbms_string cli_adbms_scope_default_string = ACCUMULATOR_SMB_STRING;
adbms6830_scope_mode_t cli_adbms_scope_default_mode = ADBMS6830_SCOPE_READ;
uint16_t cli_adbms_scope_default_repeat = 20u;
uint8_t cli_adbms_scope_preset_index = 0u;

void cli_adbms_scope_apply_preset(uint8_t preset)
{
    cli_adbms_scope_preset_index = (uint8_t)(preset % 4u);

    switch(cli_adbms_scope_preset_index)
    {
    case 0u:
		cli_adbms_scope_default_string = ACCUMULATOR_SMB_STRING;
        cli_adbms_scope_default_mode = ADBMS6830_SCOPE_READ;
        cli_adbms_scope_default_repeat = 20u;
        break;
    case 1u:
		cli_adbms_scope_default_string = ACCUMULATOR_SMB_STRING;
        cli_adbms_scope_default_mode = ADBMS6830_SCOPE_CMD;
        cli_adbms_scope_default_repeat = 50u;
        break;
    case 2u:
		cli_adbms_scope_default_string = ACCUMULATOR_SMB_STRING;
        cli_adbms_scope_default_mode = ADBMS6830_SCOPE_PATTERN;
        cli_adbms_scope_default_repeat = 20u;
        break;
    default:
		cli_adbms_scope_default_string = STRING_B;
        cli_adbms_scope_default_mode = ADBMS6830_SCOPE_READ;
        cli_adbms_scope_default_repeat = 20u;
        break;
    }
}

int cli_print_adbms_scope_preset(void)
{
    int ret = 0;

    snprintf(outline, CLI_LINESZ,
             "scope preset string:%s mode:%s repeat:%u",
             cli_adbms_string_str(cli_adbms_scope_default_string),
             cli_scope_mode_str(cli_adbms_scope_default_mode),
             (unsigned)cli_adbms_scope_default_repeat);
    ret |= cli_printline(cli, outline);
    ret |= cli_printline(cli, "preset choices: normal|cmd|pattern|a|b|toggle|repeat <1-100>");
    ret |= cli_printline(cli, "run selected preset with: spi scope");
    return ret;
}

int cli_print_adbms_fault_classes(const app_data_t *app)
{
    static const struct
    {
        uint16_t mask;
        const char *name;
    } classes[] =
    {
        {AMS_ADBMS_FAULT_COMMUNICATION, "COMMUNICATION"},
        {AMS_ADBMS_FAULT_PEC, "PEC"},
        {AMS_ADBMS_FAULT_COMMAND_COUNTER, "COMMAND_COUNTER"},
        {AMS_ADBMS_FAULT_CONFIG_READBACK, "CONFIG_READBACK"},
        {AMS_ADBMS_FAULT_REFERENCE, "REFERENCE"},
        {AMS_ADBMS_FAULT_S_REDUNDANCY, "S_REDUNDANCY"},
        {AMS_ADBMS_FAULT_TEMP_UNAVAILABLE, "TEMP_UNAVAILABLE"},
        {AMS_ADBMS_FAULT_CELL_DATA_STALE, "CELL_DATA_STALE"},
        {AMS_ADBMS_FAULT_OPEN_WIRE, "OPEN_WIRE"},
        {AMS_ADBMS_FAULT_BALANCE_WRITE, "BALANCE_WRITE"},
        {AMS_ADBMS_FAULT_STATUS, "STATUS"},
        {AMS_ADBMS_FAULT_IDENTITY, "IDENTITY"},
        {AMS_ADBMS_FAULT_C_DATA_INVALID, "C_DATA_INVALID"},
        {AMS_ADBMS_FAULT_TOPOLOGY, "TOPOLOGY"},
        {AMS_ADBMS_FAULT_VOLTAGE_DEGRADED, "VOLTAGE_DEGRADED"},
        {AMS_ADBMS_FAULT_DEVICE_RESET, "DEVICE_RESET"}
    };
    int ret = 0;

    if(app == NULL)
    {
        return cli_printline(cli, "ADBMS fault classification unavailable");
    }

    /* Capture the report fields together, then render without the SPI mutex. */
    taskENTER_CRITICAL();
    uint16_t active_mask = app->adbms_fault_active_mask;
    uint16_t latched_mask = app->adbms_fault_latched_mask;
    uint16_t first_mask = app->adbms_first_fault_mask;
    uint32_t transitions = app->adbms_fault_transition_count;
    uint32_t first_tick = app->adbms_first_fault_tick;
    uint32_t last_tick = app->adbms_last_fault_tick;
    uint32_t recovery_tick = app->adbms_last_recovery_tick;
    uint32_t comm_failures = app->adbms_comm_failure_count;
    bool scan_ok = app->adbms_last_voltage_scan_ok;
    bool scan_attempted = app->adbms_voltage_scan_attempted;
    uint16_t injection_mask = app->adbms_fault_injection_mask;
    uint8_t injection_cell = app->adbms_fault_injection_cell;
    uint32_t resets = app->adbms_device_reset_count;
    uint16_t reset_mask = app->adbms_last_device_reset_mask;
    uint16_t authority_mask = app->adbms_c_authority_mask;
    bool authority_valid = app->adbms_c_authority_valid;
    taskEXIT_CRITICAL();

    snprintf(outline, CLI_LINESZ,
             "ADBMS faults active:0x%04X latched:0x%04X first:0x%04X transitions:%lu",
             active_mask,
             latched_mask,
             first_mask,
             (unsigned long)transitions);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "fault ticks first:%lu last:%lu recovery:%lu comm_failures:%lu scan_ok:%d/%d",
             (unsigned long)first_tick,
             (unsigned long)last_tick,
             (unsigned long)recovery_tick,
             (unsigned long)comm_failures,
             scan_ok,
             scan_attempted);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "injection:0x%04X cell:%u device_resets:%lu mask:0x%04X C_authority:0x%04X valid:%d",
             injection_mask,
             (unsigned)injection_cell,
             (unsigned long)resets,
             reset_mask,
             authority_mask,
             authority_valid);
    ret |= cli_printline(cli, outline);
    for(size_t index = 0u; index < (sizeof(classes) / sizeof(classes[0])); index++)
    {
        if(((active_mask | latched_mask) &
            classes[index].mask) != 0u)
        {
            snprintf(outline, CLI_LINESZ,
                     "  %-20s active:%d latched:%d",
                     classes[index].name,
                     (active_mask & classes[index].mask) != 0u,
                     (latched_mask & classes[index].mask) != 0u);
            ret |= cli_printline(cli, outline);
        }
    }
    return ret;
}

int cli_print_adbms_lifecycle(const app_data_t *app)
{
    uint32_t now;
    bool transition_valid;
    int ret = 0;

    if(app == NULL)
    {
        return cli_printline(cli, "ADBMS lifecycle unavailable");
    }

    now = osKernelGetTickCount();
    transition_valid = app->adbms_lifecycle_transition_count != 0u;
    snprintf(outline, CLI_LINESZ,
             "ADBMS lifecycle current:%s previous:%s reason:%s transitions:%lu",
             ams_adbms_state_str(app->adbms_lifecycle_state),
             ams_adbms_state_str(app->adbms_lifecycle_previous_state),
             ams_adbms_state_reason_str(app->adbms_lifecycle_reason),
             (unsigned long)app->adbms_lifecycle_transition_count);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "lifecycle now:%lu last_transition:%lu age:%lu valid:%d",
             (unsigned long)now,
             (unsigned long)app->adbms_lifecycle_last_transition_tick,
             (unsigned long)(transition_valid ?
                             (now - app->adbms_lifecycle_last_transition_tick) : 0u),
             transition_valid);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "first_fault:0x%04X at:%lu last_fault:%lu recovery:%lu",
             app->adbms_first_fault_mask,
             (unsigned long)app->adbms_first_fault_tick,
             (unsigned long)app->adbms_last_fault_tick,
             (unsigned long)app->adbms_last_recovery_tick);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "device resets:%lu last_mask:0x%04X fault_transitions:%lu injection:0x%04X cell:%u",
             (unsigned long)app->adbms_device_reset_count,
             app->adbms_last_device_reset_mask,
             (unsigned long)app->adbms_fault_transition_count,
             app->adbms_fault_injection_mask,
             (unsigned)app->adbms_fault_injection_cell);
    ret |= cli_printline(cli, outline);
    taskENTER_CRITICAL();
    const ams_chip_reset_event_t event = app->chip_recovery.event;
    taskEXIT_CRITICAL();
    snprintf(outline, CLI_LINESZ,
             "chip resets quiet:%lu full:%lu last mask:0x%02X %s BMS_OK dropped:%d ms:%d",
             (unsigned long)event.quiet_count, (unsigned long)event.full_count,
             event.chip_mask, event.full ? "full restart" : "quiet", event.bms_dropped,
             (event.duration_ms == 0xFFFFu) ? -1 : (int)event.duration_ms);
    ret |= cli_printline(cli, outline);
    return ret;
}

int cli_print_adbms_ages(const app_data_t *app)
{
    int ret = 0;

    if(app == NULL)
    {
        return cli_printline(cli, "ADBMS measurement ages unavailable");
    }

    static const char *const names[] = {"C", "S", "TEMP", "STATUS", "CONFIG", "IDENTITY"};
    taskENTER_CRITICAL();
    uint32_t now = osKernelGetTickCount();
    uint32_t ticks[] = {
        app->adbms_c_last_valid_tick, app->adbms_s_last_valid_tick,
        app->adbms_temp_last_valid_tick, app->adbms_status_last_valid_tick,
        app->adbms_config_last_valid_tick, app->adbms_identity_last_valid_tick
    };
    taskEXIT_CRITICAL();
    snprintf(outline, CLI_LINESZ, "ADBMS ages now:%lu units:kernel_ticks", (unsigned long)now);
    ret |= cli_printline(cli, outline);
    for(size_t index = 0u; index < sizeof(ticks) / sizeof(ticks[0]); index++)
    {
        uint32_t tick = ticks[index];

        if(tick == 0u)
        {
            snprintf(outline, CLI_LINESZ, "  %-8s last:never age:INVALID", names[index]);
        }
        else
        {
            snprintf(outline, CLI_LINESZ, "  %-8s last:%lu age:%lu",
                     names[index],
                     (unsigned long)tick,
                     (unsigned long)(now - tick));
        }
        ret |= cli_printline(cli, outline);
    }
    return ret;
}

int cli_print_adbms_authority(const app_data_t *app)
{
    static const struct
    {
        uint16_t mask;
        const char *name;
    } checks[] =
    {
        {AMS_ADBMS_C_AUTH_TRANSPORT, "TRANSPORT"},
        {AMS_ADBMS_C_AUTH_PEC, "PEC"},
        {AMS_ADBMS_C_AUTH_COUNTER, "COUNTER"},
        {AMS_ADBMS_C_AUTH_CODES, "CODES"},
        {AMS_ADBMS_C_AUTH_RANGE, "RANGE"},
        {AMS_ADBMS_C_AUTH_SLEW, "SLEW"},
        {AMS_ADBMS_C_AUTH_FRESH, "FRESH"},
        {AMS_ADBMS_C_AUTH_CONFIG, "CONFIG"},
        {AMS_ADBMS_C_AUTH_REFERENCE, "REFERENCE"},
        {AMS_ADBMS_C_AUTH_IDENTITY, "IDENTITY"},
        {AMS_ADBMS_C_AUTH_TOPOLOGY, "TOPOLOGY"}
    };
    int ret = 0;

    if(app == NULL)
    {
        return cli_printline(cli, "ADBMS C authority unavailable");
    }

    snprintf(outline, CLI_LINESZ,
             "C authority mask:0x%04X required:0x%04X valid:%d voltage_mode:%s",
             app->adbms_c_authority_mask,
             AMS_ADBMS_C_AUTH_REQUIRED_MASK,
             app->adbms_c_authority_valid,
             cli_voltage_mode_str());
    ret |= cli_printline(cli, outline);
    for(size_t index = 0u; index < (sizeof(checks) / sizeof(checks[0])); index++)
    {
        snprintf(outline, CLI_LINESZ, "  %-12s %s",
                 checks[index].name,
                 ((app->adbms_c_authority_mask & checks[index].mask) != 0u) ?
                     "PASS" : "FAIL");
        ret |= cli_printline(cli, outline);
    }
    ret |= cli_printline(cli,
        "C_AUTHORITY_VALID is separate from REDUNDANT_VOLTAGE_VALID; no automatic fallback exists");
    return ret;
}

static bool cli_is_adbms_event(uint16_t event)
{
    return (event == AMS_FAULT_LOG_ADBMS_DIAG_FAIL) ||
           (event == AMS_FAULT_LOG_ADBMS_FAULT_CHANGE) ||
           (event == AMS_FAULT_LOG_ADBMS_STATE_TRANSITION) ||
           (event == AMS_FAULT_LOG_ADBMS_DEVICE_RESET) ||
           (event == AMS_FAULT_LOG_ADBMS_FAULT_INJECTION);
}

int cli_print_adbms_events(void)
{
    const ams_fault_log_t *log = ams_fault_log_get();
    const adbms6830_driver_t *smb = (data != NULL) ? &data->acc.smb : NULL;
    uint32_t shown = 0u;
    int ret = 0;

    if(log == NULL)
    {
        return cli_printline(cli, "ADBMS event history unavailable");
    }

    snprintf(outline, CLI_LINESZ,
             "ADBMS retained events log_count:%lu depth:%u boot:%lu",
             (unsigned long)log->count,
             (unsigned)AMS_FAULT_LOG_DEPTH,
             (unsigned long)log->boot_sequence);
    ret |= cli_printline(cli, outline);
    for(uint32_t i = 0u; i < log->count; i++)
    {
        uint32_t idx =
            (log->write_index + AMS_FAULT_LOG_DEPTH - log->count + i) %
            AMS_FAULT_LOG_DEPTH;
        const ams_fault_log_entry_t *entry = &log->entry[idx];

        if(!cli_is_adbms_event(entry->event))
        {
            continue;
        }
        snprintf(outline, CLI_LINESZ,
                 "seq:%lu tick:%lu event:%s reason:0x%04X arg0:0x%08lX arg1:0x%08lX",
                 (unsigned long)entry->sequence,
                 (unsigned long)entry->tick,
                 ams_fault_log_event_str(entry->event),
                 entry->reason,
                 (unsigned long)entry->arg0,
                 (unsigned long)entry->arg1);
        ret |= cli_printline(cli, outline);
        shown++;
    }
    if(shown == 0u)
    {
        ret |= cli_printline(cli, "No retained ADBMS events");
    }

    if(smb != NULL)
    {
        uint32_t total_count;
        uint8_t count;
        uint8_t write_index;
        uint16_t guard_mask;
        uint16_t sticky_guard_mask;

        if(!adbms_spi_cli_try_lock())
        {
            return ret | cli_printline(cli, "ADBMS SPI busy; history unavailable");
        }
        total_count = smb->cfgb_write_total_count;
        count = smb->cfgb_write_history_count;
        write_index = smb->cfgb_write_history_index;
        guard_mask = smb->health.config_write_guard_fault_mask;
        sticky_guard_mask = smb->health.sticky_config_write_guard_fault_mask;
        memcpy(cli_cfgb_write_history_snapshot,
               smb->cfgb_write_history,
               sizeof(cli_cfgb_write_history_snapshot));
        adbms_spi_unlock();

        if(count > ADBMS6830_CFGB_WRITE_HISTORY_DEPTH)
        {
            count = ADBMS6830_CFGB_WRITE_HISTORY_DEPTH;
        }
        snprintf(outline, CLI_LINESZ,
                 "WRCFGB history total:%lu count:%u depth:%u guard:0x%04X sticky:0x%04X",
                 (unsigned long)total_count,
                 (unsigned)count,
                 (unsigned)ADBMS6830_CFGB_WRITE_HISTORY_DEPTH,
                 guard_mask,
                 sticky_guard_mask);
        ret |= cli_printline(cli, outline);

        uint8_t start = (uint8_t)((write_index +
                                  ADBMS6830_CFGB_WRITE_HISTORY_DEPTH - count) %
                                 ADBMS6830_CFGB_WRITE_HISTORY_DEPTH);
        for(uint8_t i = 0u; i < count; i++)
        {
            uint8_t index = (uint8_t)((start + i) %
                                      ADBMS6830_CFGB_WRITE_HISTORY_DEPTH);
            const adbms6830_cfgb_write_event_t *event =
                &cli_cfgb_write_history_snapshot[index];

            snprintf(outline, CLI_LINESZ,
                     "cfgb seq:%lu tick:%lu reason:%s status:%s string:%u timer:0x%04X balance:0x%04X rejected:0x%04X",
                     (unsigned long)event->sequence,
                     (unsigned long)event->tick_ms,
                     adbms6830_cfgb_write_reason_str(event->reason),
                     cli_cell_result_str(event->status),
                     (unsigned)event->string,
                     event->timer_nonzero_mask,
                     event->balance_shadow_mask,
                     event->rejected_mask);
            ret |= cli_printline(cli, outline);

            for(uint8_t ic = 0u; ic < event->ic_count; ic++)
            {
                const uint8_t *p = event->payload[ic];
                snprintf(outline, CLI_LINESZ,
                         "  IC%u CFGB:%02X %02X %02X %02X %02X %02X DTMEN:%u DTRNG:%u DCTO:%u DCC:0x%04X",
                         (unsigned)ic,
                         p[0], p[1], p[2], p[3], p[4], p[5],
                         (unsigned)((p[3] >> 7u) & 0x01u),
                         (unsigned)((p[3] >> 6u) & 0x01u),
                         (unsigned)(p[3] & 0x3Fu),
                         (unsigned)((uint16_t)p[4] |
                                    ((uint16_t)p[5] << 8u)));
                ret |= cli_printline(cli, outline);
            }
        }
    }
    ret |= cli_printline(cli, "Use 'fault log' for all system events; clearing is intentionally global/service-only");
    return ret;
}

int cli_print_adbms_lockdiag(const app_data_t *app)
{
    int ret = 0;

    if(app == NULL)
    {
        return cli_printline(cli, "ADBMS SPI owner diagnostics unavailable");
    }

    snprintf(outline, CLI_LINESZ,
             "SPI owner lock acquires:%lu contention:%lu violations:%lu",
             (unsigned long)app->adbms_spi_lock_acquire_count,
             (unsigned long)app->adbms_spi_lock_contention_count,
             (unsigned long)app->adbms_spi_lock_violation_count);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "SPI owner max_wait:%lu ticks max_hold:%lu ticks scan_active:%d",
             (unsigned long)app->adbms_spi_lock_max_wait_ticks,
             (unsigned long)app->adbms_spi_lock_max_hold_ticks,
             app->adbms_scan_active);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ, "SPI CLI busy:%lu (bounded wait:%u ticks)",
             (unsigned long)app->adbms_spi_cli_busy_count,
             (unsigned)AMS_ADBMS_CLI_MUTEX_TIMEOUT_TICKS);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "SPI scan last:%lums max:%lums schedule:%lums deadline_miss:%lu",
             (unsigned long)app->adbms_last_scan_duration_ms,
             (unsigned long)app->adbms_max_scan_duration_ms,
             (unsigned long)app->adbms_last_schedule_interval_ms,
             (unsigned long)app->adbms_scan_deadline_miss_count);
    ret |= cli_printline(cli, outline);
    ret |= cli_printline(cli,
        "All periodic/CLI ADBMS traffic uses the recursive owner mutex; CLI printing occurs after transactions");
    return ret;
}

int cli_handle_adbms_injection(int argc, char *argv[])
{
#if AMS_ENABLE_ADBMS_FAULT_INJECTION
    static const struct
    {
        const char *name;
        uint16_t mask;
    } faults[] =
    {
        {"comm", AMS_ADBMS_FAULT_COMMUNICATION},
        {"pec", AMS_ADBMS_FAULT_PEC},
        {"counter", AMS_ADBMS_FAULT_COMMAND_COUNTER},
        {"config", AMS_ADBMS_FAULT_CONFIG_READBACK},
        {"reference", AMS_ADBMS_FAULT_REFERENCE},
        {"s", AMS_ADBMS_FAULT_S_REDUNDANCY},
        {"temp", AMS_ADBMS_FAULT_TEMP_UNAVAILABLE},
        {"stale", AMS_ADBMS_FAULT_CELL_DATA_STALE},
        {"openwire", AMS_ADBMS_FAULT_OPEN_WIRE},
        {"balance", AMS_ADBMS_FAULT_BALANCE_WRITE},
        {"status", AMS_ADBMS_FAULT_STATUS},
        {"identity", AMS_ADBMS_FAULT_IDENTITY},
        {"invalidc", AMS_ADBMS_FAULT_C_DATA_INVALID},
        {"topology", AMS_ADBMS_FAULT_TOPOLOGY},
        {"reset", AMS_ADBMS_FAULT_DEVICE_RESET}
    };
    uint16_t mask = 0u;
    uint8_t cell = 0u;
    int ret = 0;

    if((argc < 3) || (argv[2] == NULL) || !strcmp(argv[2], "status"))
    {
        snprintf(outline, CLI_LINESZ,
                 "ADBMS software injection mask:0x%04X cell:%u compiled:1",
                 data->adbms_fault_injection_mask,
                 (unsigned)data->adbms_fault_injection_cell);
        ret |= cli_printline(cli, outline);
        ret |= cli_printline(cli,
            "Usage: spi inject [clear|comm|pec|counter|config|reference|s|temp|stale|openwire|balance|status|identity|invalidc [1-15]|topology|reset]");
        return ret;
    }

    if(!strcmp(argv[2], "clear"))
    {
        taskENTER_CRITICAL();
        data->adbms_fault_injection_mask = 0u;
        data->adbms_fault_injection_cell = 0u;
        taskEXIT_CRITICAL();
        ams_fault_log_event(AMS_FAULT_LOG_ADBMS_FAULT_INJECTION, 0u, 0u, 0u);
        ret |= cli_printline(cli,
            "ADBMS software injection cleared; normal recovery still requires valid fresh diagnostics");
        return ret;
    }

    for(size_t index = 0u; index < (sizeof(faults) / sizeof(faults[0])); index++)
    {
        if(!strcmp(argv[2], faults[index].name))
        {
            mask = faults[index].mask;
            break;
        }
    }
    if(mask == 0u)
    {
        ret |= cli_printline(cli, "Unknown injection fault; use 'spi inject status'");
        return ret;
    }

    if(mask == AMS_ADBMS_FAULT_C_DATA_INVALID)
    {
        int parsed_cell = 1;
        if((argc >= 4) &&
           !cli_parse_int_range(argv[3], 1, (int)data->acc.smb.monitored_cell_count,
                                &parsed_cell))
        {
            ret |= cli_printline(cli, "Usage: spi inject invalidc [cell 1-15]");
            return ret;
        }
        cell = (uint8_t)parsed_cell;
    }

    taskENTER_CRITICAL();
    data->adbms_fault_injection_mask = mask;
    data->adbms_fault_injection_cell = cell;
    data->adbms_diag_fault = true;
    data->adbms_last_diag_status = CELL_ERROR;
    taskEXIT_CRITICAL();
    set_bms(false);
    ams_fault_log_event(AMS_FAULT_LOG_ADBMS_FAULT_INJECTION,
                        mask,
                        cell,
                        1u);
    snprintf(outline, CLI_LINESZ,
             "Injected software validation fault 0x%04X cell:%u; bus traffic is unmodified and BMS_OK forced low",
             mask, (unsigned)cell);
    ret |= cli_printline(cli, outline);
    ret |= cli_printline(cli,
        "Fault becomes classified on the next ADBMS scan; clear only removes injection, not real or latched evidence");
    return ret;
#else
    (void)argc;
    (void)argv;
    return cli_printline(cli,
        "ADBMS fault injection is compiled out in this profile (AMS_ENABLE_ADBMS_FAULT_INJECTION=0)");
#endif
}

int cli_scope_bounded(int argc, char *argv[])
{
    if(argc>5)return cli_result(CLI_RESULT_BAD_ARGS, "Too many scope arguments");
    adbms_string string=cli_adbms_scope_default_string;
    adbms6830_scope_mode_t mode=cli_adbms_scope_default_mode;
    uint16_t repeat=cli_adbms_scope_default_repeat;
    if((argc>=3 && !cli_parse_adbms_string(argv[2],&string)) ||
       (argc>=4 && !cli_parse_scope_mode(argv[3],&mode)) ||
       (argc>=5 && !cli_parse_scope_repeat(argv[4],&repeat)))
        return cli_result(CLI_RESULT_BAD_ARGS, "Usage: spi scope [a|b] [wake|cmd|read|pattern] [1-100]");
    for(uint16_t i=0;i<repeat;i++)
    {
        if(cli->report_cancel)return CLI_RESULT_BUSY;
        if(!cli_service_inhibited())return cli_result(CLI_RESULT_REFUSED, "Scope cancelled: START/inhibit ended");
        if(!adbms_spi_cli_try_lock())return cli_result(CLI_RESULT_BUSY, "SPI busy; scope cancelled");
        cell_result_t result=adbms6830_scope_activity(&data->acc.smb,string,mode,1u);
        adbms6830_resync_command_counter_tracking(&data->acc.smb);
        adbms_spi_unlock();
        if(result!=CELL_OK)return cli_result(cli_hardware_outcome(cli_from_cell(result)), "Scope transaction failed; stopped");
        osDelay(1u);
    }
    return cli_printline(cli,"Scope complete; SPI released between repetitions");
}
