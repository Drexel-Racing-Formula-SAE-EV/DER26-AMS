/**
* @file cli_cells.c
* @author Mahad Faisal* (current implementation, 2026)
* @note First version by Cole Bardin (cab572@drexel.edu)
* @brief volt, temp and balance commands, and the measurement snapshot that spi health also prints
* @version 0.1
* @date 2023-10-24
*
* @copyright Copyright (c) 2023
*
*/

#include "app/cli/cli_internal.h"
#include "app/tasks/adbms_task.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static ams_measurement_snapshot_t cli_measurement_report;

int cli_clear_balance_recorded(void)
{
    int result;

    if(data == NULL)
    {
        return CLI_RESULT_UNAVAILABLE;
    }

    if(!adbms_spi_cli_try_lock())
    {
        /* Queue fail-low work; never panic because a service command is busy. */
        taskENTER_CRITICAL();
        data->adbms_urgent_mute_requested = true;
        data->adbms_urgent_mute_edge = true;
        data->adbms_urgent_mute_generation++;
        taskEXIT_CRITICAL();
        cli_printline(cli, "ADBMS SPI busy; balance inhibit queued, clear unverified");
        return CLI_RESULT_BUSY;
    }
    result = accumulator_clear_balance(&data->acc);
    taskENTER_CRITICAL();
    data->adbms_mute_asserted = data->acc.last_balance_mute_ok;
    data->adbms_balance_durable_zero_verified = data->acc.last_balance_durable_zero_verified;
    if(result == 0)
    {
        data->adbms_balance_active = false;
    }
    taskEXIT_CRITICAL();
    (void)adbms_record_balance_write_result(data, result);
    adbms_spi_unlock();
    return result == 0 ? HAL_OK : CLI_RESULT_HW_ERROR;
}

static int get_voltage_raw(int argc, char *argv[])
{
    int ret = 0;
    adbms6830_driver_t *smb = &data->acc.smb;

    snprintf(outline, CLI_LINESZ,
             "Voltage valid:%d fault:%d read:%d pending:%d streak:%u/%u warn:%d charge_stop:%d complete:%d reason:%s",
             data->voltage_valid,
             data->voltage_fault,
             data->voltage_read_fault,
             data->voltage_read_fault_pending,
             (unsigned)data->voltage_read_fault_streak,
             (unsigned)VOLTAGE_READ_FAULT_CONFIRM_SCANS,
             data->voltage_warning,
             data->charge_voltage_stop,
             data->charge_complete_latched,
             voltage_fault_reason_str(data->voltage_fault_reason));
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "Cells usable:%u updated:%u stale:%u pec:%u",
             (unsigned)data->acc.usable_voltage_count,
             (unsigned)data->acc.updated_voltage_count,
             (unsigned)data->acc.stale_voltage_count,
             (unsigned)data->acc.pec_fail_cell_count);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ, "Observation required:%u physical:%u pack_voltage_complete:%d",
             (unsigned)accumulator_required_cell_count(), (unsigned)(NSMBS * NCELLS),
             data->acc.voltage_full_usable && data->acc.usable_voltage_count == AMS_PACK_SERIES_CELLS);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "Voltage diag jump:%u stuck:%u max_delta:%umV at S%u/C%u",
             (unsigned)data->voltage_jump_cell_count,
             (unsigned)data->voltage_stuck_cell_count,
             (unsigned)data->voltage_max_delta_mv,
             (unsigned)(data->voltage_max_delta_seg + 1u),
             (unsigned)(data->voltage_max_delta_cell + 1u));
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "Max S%u C%u:%umV Min S%u C%u:%umV",
             (unsigned)(data->acc.max_voltage_seg + 1u),
             (unsigned)(data->acc.max_voltage_cell + 1u),
             (unsigned)data->acc.max_voltage_mv,
             (unsigned)(data->acc.min_voltage_seg + 1u),
             (unsigned)(data->acc.min_voltage_cell + 1u),
             (unsigned)data->acc.min_voltage_mv);
    ret |= cli_printline(cli, outline);

    for (uint8_t ic = 0; ic < smb_ic_count(smb); ic++)
    {
        snprintf(outline, CLI_LINESZ, "--- SMB %d usable:0x%04x updated:0x%04x stale:0x%04x pec:0x%04x jump:0x%04x stuck:0x%04x ---",
                 ic,
                 data->acc.usable_voltage_mask[ic],
                 data->acc.updated_voltage_mask[ic],
                 data->acc.stale_voltage_mask[ic],
                 data->acc.pec_fail_voltage_mask[ic],
                 data->acc.voltage_jump_mask[ic],
                 data->acc.voltage_stuck_mask[ic]);
        ret |= cli_printline(cli, outline);
        snprintf(outline, CLI_LINESZ,
                 "    SW_OV:0x%04X SW_UV:0x%04X HW_OV:0x%04X HW_UV:0x%04X disagree:0x%04X",
                 data->voltage_fault_state.software_ov_mask[ic],
                 data->voltage_fault_state.software_uv_mask[ic],
                 data->voltage_fault_state.hardware_ov_mask[ic],
                 data->voltage_fault_state.hardware_uv_mask[ic],
                 data->voltage_fault_state.hardware_disagreement_mask[ic]);
        ret |= cli_printline(cli, outline);
        snprintf(outline, CLI_LINESZ,
                 "    sense-path-open:0x%04X sticky:0x%04X bond_candidate:0x%04X bond_suspect:0x%04X",
                 data->adbms_sense_path_open_mask[ic],
                 data->adbms_sense_path_open_sticky_mask[ic],
                 data->parallel_connection_observer.candidate_mask[ic],
                 data->parallel_connection_observer.suspect_mask[ic]);
        ret |= cli_printline(cli, outline);

        for (int cell = 0; cell < NCELLS; cell++)
        {
            uint16_t mv = accumulator_cell_voltage_mv(&data->acc, ic, (uint8_t)cell);
            if(mv != 0u)
            {
                snprintf(outline, CLI_LINESZ, "  C%-2d: %u.%03u V",
                         cell + 1,
                         (unsigned)(mv / 1000u),
                         (unsigned)(mv % 1000u));
            }
            else
            {
                snprintf(outline, CLI_LINESZ, "  C%-2d: unavailable", cell + 1);
            }
            ret |= cli_printline(cli, outline);
        }
    }
    return ret;
}

static int get_temperature_raw(int argc, char *argv[])
{
    int ret = 0;
    adbms6830_driver_t *smb = &data->acc.smb;

    snprintf(outline, CLI_LINESZ,
             "Temp auto_scan:%d vehicle_pullup_gate:%d (bench validation tracked separately)",
             AMS_ENABLE_AUTO_TEMP_MUX_SCAN,
             AMS_TEMP_PULLUPS_TARGET_VALIDATED);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "Temp valid:%d fault:%d warn:%d fanmax:%d stop:%d pending:%s %lums reason:%s",
             data->temp_valid,
             data->temp_fault,
             data->temp_warning,
             data->temp_fan_max,
             data->temp_charge_stop,
             temperature_fault_reason_str(data->temp_fault_pending_reason),
             (unsigned long)data->temp_fault_pending_ms,
             temperature_fault_reason_str(data->temp_fault_reason));
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "Temp counts usable:%u updated:%u stale:%u invalid:%u open:%u short:%u jump:%u rate:%u",
             (unsigned)data->temp_usable_sensor_count,
             (unsigned)data->temp_updated_sensor_count,
             (unsigned)data->temp_stale_sensor_count,
             (unsigned)data->temp_invalid_sensor_count,
             (unsigned)data->temp_open_sensor_count,
             (unsigned)data->temp_short_sensor_count,
             (unsigned)data->temp_jump_sensor_count,
             (unsigned)data->temp_rate_rise_sensor_count);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "Temp filtered max:%.1f avg:%.1f max_rate:%.1fC/s at SMB%u/S%u",
             (double)data->temp_filtered_max,
             (double)data->temp_filtered_avg,
             (double)data->temp_max_rate_c_per_s,
             (unsigned)data->temp_max_rate_seg,
             (unsigned)data->temp_max_rate_sensor);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "Temperature max SMB%u/S%u min SMB%u/S%u",
             (unsigned)data->max_temp_seg,
             (unsigned)data->max_temp_sensor,
             (unsigned)data->min_temp_seg,
             (unsigned)data->min_temp_sensor);
    ret |= cli_printline(cli, outline);
    ret |= cli_print_stuck_thermistor();

    snprintf(outline, CLI_LINESZ,
             "Temp sweep count:%lu tick:%lu span:%lums oldest:%lums revisit_limit:%lums",
             (unsigned long)data->acc.temp_sweep_count,
             (unsigned long)data->acc.temp_last_sweep_tick,
             (unsigned long)data->acc.temp_last_sweep_span_ms,
             (unsigned long)data->acc.temp_oldest_required_age_ms,
             (unsigned long)ACCUMULATOR_TEMP_REVISIT_TIMEOUT_MS);
    ret |= cli_printline(cli, outline);
    taskENTER_CRITICAL();
    uint32_t authority_now = osKernelGetTickCount();
    bool authority_valid = data->temp_authority_valid;
    uint32_t oldest_tick = data->temp_authority_oldest_tick;
    bool authority_fresh = ams_temperature_authority_fresh(data, authority_now);
    taskEXIT_CRITICAL();
    snprintf(outline, CLI_LINESZ, "Temp authority fresh:%d valid:%d oldest_tick:%lu age_ms:%lu",
             authority_fresh, authority_valid, (unsigned long)oldest_tick,
             (unsigned long)(authority_valid ? authority_now - oldest_tick : UINT32_MAX));
    ret |= cli_printline(cli, outline);
    for(unsigned mux = 0u; mux < 3u; mux++)
    {
        snprintf(outline, CLI_LINESZ, "Temp mux%u select:%lums capture:%lums settle:%lums",
                 mux, (unsigned long)smb->temp_select_last_ms[mux],
                 (unsigned long)smb->temp_capture_last_ms[mux],
                 (unsigned long)smb->temp_settle_last_ms);
        ret |= cli_printline(cli, outline);
    }

    for (uint8_t ic = 0; ic < smb_ic_count(smb); ic++)
    {

        snprintf(outline, CLI_LINESZ, "--- SMB %d upd:0x%06lx usable:0x%06lx invalid:0x%06lx ---",
                 ic,
                 (unsigned long)data->acc.updated_temp_mask[ic],
                 (unsigned long)data->acc.usable_temp_mask[ic],
                 (unsigned long)data->acc.invalid_temp_mask[ic]);
        ret |= cli_printline(cli, outline);
        snprintf(outline, CLI_LINESZ,
                 "    visit scheduled:0x%06lx attempted:0x%06lx step_ms:%lu/%lu",
                 (unsigned long)smb->temp_scheduled_mask[ic],
                 (unsigned long)smb->temp_attempted_mask[ic],
                 (unsigned long)data->acc.temp_step_last_ms,
                 (unsigned long)data->acc.temp_step_max_ms);
        ret |= cli_printline(cli, outline);
        snprintf(outline, CLI_LINESZ, "    diag open:0x%06lx short:0x%06lx jump:0x%06lx rate:0x%06lx",
                 (unsigned long)data->acc.temp_open_mask[ic],
                 (unsigned long)data->acc.temp_short_mask[ic],
                 (unsigned long)data->acc.temp_jump_mask[ic],
                 (unsigned long)data->acc.temp_rate_rise_mask[ic]);
        ret |= cli_printline(cli, outline);

        for (int sensor = 0; sensor < NTEMPS; sensor++)
        {
            float volt = 0.0f;
            float T = 0.0f;
            int16_t raw = smb->ics[ic].temp.raw[sensor];

            if(cli_raw_temp_to_values(raw, &volt, &T))
            {
                int whole   = (int)volt;
                int decimal = (int)((volt - (float)whole) * 10000.0f);
                int T_whole   = (int)T;
                int T_decimal = (int)roundf((T - (float)T_whole) * 10.0f);

                snprintf(outline, CLI_LINESZ, "SMB %d | Sensor %d: %-2d.%04d V, %d.%d C %s", ic, sensor, whole, decimal, T_whole, T_decimal,
                         accumulator_temp_sensor_usable(&data->acc, ic, (uint8_t)sensor) ? "usable" : "not_usable");
            }
            else
            {
                snprintf(outline, CLI_LINESZ, "SMB %d | Sensor %d: raw %d invalid", ic, sensor, raw);
            }

            ret |= cli_printline(cli, outline);
        }
    }
    return ret;
}

/* Passive polling should not take the ADBMS transport mutex. Reuse the
 * coherent publication already used by volt/temp and the supervisor. The
 * masks are publication-time data; age is supplied for freshness checks. */
int cli_spi_health(void)
{
    if(!ams_measurement_store_copy_latest(&data->measurement_store,&cli_measurement_report))
        return cli_result(CLI_RESULT_UNAVAILABLE,"SPI health snapshot unavailable");

    uint32_t now=osKernelGetTickCount();
    snprintf(outline,CLI_LINESZ,
             "SPI health sequence:%lu age_ms:%lu volt_age_ms:%lu flags:0x%08lX",
             (unsigned long)cli_measurement_report.sequence,
             (unsigned long)(now-cli_measurement_report.publication_tick),
             (unsigned long)(now-cli_measurement_report.voltage_complete_tick),
             (unsigned long)cli_measurement_report.validity_flags);
    int ret=cli_printline(cli,outline);
    for(unsigned ic=0u; ic<NSMBS; ic++)
    {
        snprintf(outline,CLI_LINESZ,"SPI health SMB%u cells:0x%04X temps:0x%08lX",
                 ic,(unsigned)cli_measurement_report.cell_usable_mask[ic],
                 (unsigned long)cli_measurement_report.temp_usable_mask[ic]);
        ret|=cli_printline(cli,outline);
    }
    return ret;
}

static int cli_measurement_command(bool temperature, int argc, char *argv[])
{
    bool detail=argc==3 && !strcmp(argv[1],"detail");
    uint16_t segment=0u;
    if(argc==2 && !strcmp(argv[1],"raw"))
    {
        if(!cli_service_inhibited())return cli_result(CLI_RESULT_REFUSED, "REFUSED: raw mutable report requires START/inhibit");
        cli_printline(cli,"RAW diagnostic: mutable data; not one coherent measurement generation");
        return temperature?get_temperature_raw(1,argv):get_voltage_raw(1,argv);
    }
    if((argc!=1 && !detail) || (detail && !cli_parse_u16_range(argv[2],0u,NSMBS-1u,&segment)))
        return cli_result(CLI_RESULT_BAD_ARGS,temperature?"Usage: temp [detail <SMB index>|raw]":"Usage: volt [detail <SMB index>|raw]");
    if(!ams_measurement_store_copy_latest(&data->measurement_store,&cli_measurement_report))
        return cli_result(CLI_RESULT_UNAVAILABLE,"Measurement snapshot unavailable; use raw only in inhibited service mode");
    uint32_t now=osKernelGetTickCount();
    uint32_t elapsed=now-(temperature?cli_measurement_report.publication_tick:
                                     cli_measurement_report.voltage_complete_tick);
    snprintf(outline,CLI_LINESZ,"%s snapshot sequence:%lu asof_tick:%lu reference_tick:%lu",
             temperature?"TEMP":"VOLT",(unsigned long)cli_measurement_report.sequence,
             (unsigned long)now,(unsigned long)(temperature?cli_measurement_report.publication_tick:
                                                        cli_measurement_report.voltage_complete_tick));
    int ret=cli_printline(cli,outline);
    uint16_t count=0u;int32_t minimum=INT32_MAX,maximum=INT32_MIN;
    for(uint8_t ic=0u;ic<NSMBS;ic++)
    {
        uint8_t n=temperature?NTEMPS:NCELLS;
        uint32_t mask=temperature?cli_measurement_report.temp_usable_mask[ic]:
                                  cli_measurement_report.cell_usable_mask[ic];
        for(uint8_t ch=0u;ch<n;ch++)
        {
            uint32_t age=temperature?cli_measurement_report.temp_age_ms[ic][ch]:
                                      cli_measurement_report.cell_age_ms[ic][ch];
            bool fresh=temperature?ams_temperature_age_fresh(age,elapsed):
                (age<=ACCUMULATOR_CELL_STALE_TIMEOUT_MS && elapsed<=ACCUMULATOR_CELL_STALE_TIMEOUT_MS-age);
            bool usable=(mask&(1UL<<ch)) && fresh;
            int32_t value=temperature?cli_measurement_report.temp_deci_c[ic][ch]:
                                       cli_measurement_report.cell_mv[ic][ch];
            if(usable){count++;if(value<minimum)minimum=value;if(value>maximum)maximum=value;}
            if(detail && ic==segment)
            {
                if(usable)snprintf(outline,CLI_LINESZ,"SMB%u %s%u value:%ld %s age_ms:%lu",ic,
                    temperature?"Sensor":"C",temperature?ch:ch+1u,(long)value,
                    temperature?"deci_C":"mV",(unsigned long)(age+elapsed));
                else snprintf(outline,CLI_LINESZ,"SMB%u %s%u unavailable",ic,temperature?"Sensor":"C",temperature?ch:ch+1u);
                ret|=cli_printline(cli,outline);
            }
        }
    }
    if(count)snprintf(outline,CLI_LINESZ,"usable:%u min:%ld max:%ld unit:%s; detail pages use zero-based SMB index",
                     count,(long)minimum,(long)maximum,temperature?"deci_C":"mV");
    else snprintf(outline,CLI_LINESZ,"No usable readings at report reference time");
    ret|=cli_printline(cli,outline);
    return count==0u && ret==HAL_OK ? CLI_RESULT_UNAVAILABLE : ret;
}

int get_voltage(int argc,char *argv[]){return cli_measurement_command(false,argc,argv);}

int get_temperature(int argc,char *argv[]){return cli_measurement_command(true,argc,argv);}

int balance_control(int argc, char *argv[])
{
    if(argc > 2)
        return cli_result(CLI_RESULT_BAD_ARGS, "Usage: balance [status|shadow|inhibit|release|clear]");

    int ret = 0;
    int outcome = HAL_OK;

    if((argc >= 2) && (argv[1] != NULL))
    {
        if(!strcmp(argv[1], "shadow"))
        {
            uint32_t now = osKernelGetTickCount();
            snprintf(outline, CLI_LINESZ,
                     "balance shadow tick:%lu age:%lu actual_apply:%s temp_valid:%d voltage_valid:%d",
                     (unsigned long)data->adbms_balance_shadow_plan_tick,
                     (unsigned long)((data->adbms_balance_shadow_plan_tick == 0u) ?
                                     0u : (now - data->adbms_balance_shadow_plan_tick)),
                     data->balance_inhibit ? "INHIBITED" : "gated_by_policy",
                     data->temp_valid,
                     data->voltage_valid);
            ret |= cli_printline(cli, outline);
            for(uint8_t seg = 0u; seg < NSMBS; seg++)
            {
                uint16_t mask = data->adbms_balance_shadow_plan[seg];
                uint8_t planned_count = 0u;
                for(uint8_t cell = 0u; cell < data->acc.smb.monitored_cell_count; cell++)
                {
                    if((mask & (uint16_t)(1u << cell)) != 0u)
                    {
                        planned_count++;
                    }
                }
                snprintf(outline, CLI_LINESZ,
                         "SMB%u shadow mask:0x%04X planned_cells:%u",
                         (unsigned)seg,
                         mask,
                         (unsigned)planned_count);
                ret |= cli_printline(cli, outline);
                for(uint8_t cell = 0u; cell < data->acc.smb.monitored_cell_count; cell++)
                {
                    if((mask & (uint16_t)(1u << cell)) != 0u)
                    {
                        snprintf(outline, CLI_LINESZ,
                                 "  SMB%u C%u would_balance:1 hardware_write:0",
                                 (unsigned)seg,
                                 (unsigned)(cell + 1u));
                        ret |= cli_printline(cli, outline);
                    }
                }
            }
            ret |= cli_printline(cli,
                "Shadow mode uses the production selection policy but never writes DCC/PWM bits");
            return ret;
        }
        if(!strcmp(argv[1], "inhibit") || !strcmp(argv[1], "disable"))
        {
            data->balance_inhibit = true;
            outcome = cli_clear_balance_recorded();
            ret |= cli_printline(cli,
                                 (outcome == HAL_OK) ?
                                 "Balancing inhibited and PWM/DCC cleared" :
                                 "Balancing inhibited; PWM/DCC clear unverified");
        }
        else if(!strcmp(argv[1], "release") || !strcmp(argv[1], "enable"))
        {
#if !AMS_PROFILE_BALANCE_RUNTIME_AUTHORITY_ALLOWED
            data->balance_inhibit = true;
            (void)cli_clear_balance_recorded();
            outcome = cli_result(CLI_RESULT_REFUSED,
                "Balancing release REFUSED: build-profile source lock is immutable");
#elif AMS_ENABLE_SERVICE_CLI
            data->balance_inhibit = false;
            ret |= cli_printline(cli, "Balancing release enabled; safety gates still apply");
#else
            outcome = cli_result(CLI_RESULT_REFUSED, "Balancing release refused: service CLI is compiled out");
#endif
        }
        else if(!strcmp(argv[1], "clear"))
        {
            outcome = cli_clear_balance_recorded();
            ret |= cli_printline(cli,
                                 (outcome == HAL_OK) ?
                                 "Balancing PWM/DCC cleared" :
                                 "PWM/DCC clear unverified");
        }
        else if(strcmp(argv[1], "status"))
        {
            return cli_result(CLI_RESULT_BAD_ARGS, "Usage: balance [status|shadow|inhibit|release|clear]");
        }
    }

    snprintf(outline, CLI_LINESZ,
             "balance inhibit:%d state:%s note:%s",
             data->balance_inhibit,
             ams_state_to_str(data->state),
             data->balance_inhibit ? "set for resistor-ladder/bench bring-up" : "charge-state safety gates control PWM");
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ, "balance last_pwm_dcc_zero_verified:%d", data->adbms_balance_durable_zero_verified);
    ret |= cli_printline(cli, outline);
    return ret == HAL_OK ? outcome : ret;
}
