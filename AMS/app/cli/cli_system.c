/**
* @file cli_system.c
* @author Mahad Faisal* (current implementation, 2026)
* @note First version by Cole Bardin (cab572@drexel.edu)
* @brief imd, air, fan, wdg, perf, rtos and recorder commands
* @version 0.1
* @date 2023-10-24
*
* @copyright Copyright (c) 2023
*
*/

#include "app/cli/cli_internal.h"
#include "app/diagnostics/ams_flight_recorder.h"
#include "app/diagnostics/ams_perf.h"
#include "app/diagnostics/ams_rtos_diag.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int get_fan_diag(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
#if !AMS_ENABLE_FAN_TASK
    return cli_printline(cli, "Fans disabled: no fan task, PWM startup, or required fan heartbeat");
#else

    int ret = 0;
    snprintf(outline, CLI_LINESZ,
             "Fan cmd:%.1f%% reason:%s state:%d fault:%d set_fail:%lu last_tick:%lu",
             (double)data->fan_command_percent,
             fan_control_reason_str(data->fan_control_reason),
             data->fan_state,
             data->fan_fault,
             (unsigned long)data->fan_set_fail_count,
             (unsigned long)data->fan_last_update_tick);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "Fan temp raw_max:%.1fC filt_max:%.1fC fanmax:%d temp_fault:%d valid:%d",
             (double)data->max_temp,
             (double)data->temp_filtered_max,
             data->temp_fan_max,
             data->temp_fault,
             data->temp_valid);
    ret |= cli_printline(cli, outline);

    for(int i = 0; i < NFANS; i++)
    {
		const fan_t *fan = &data->board.fans[i];
		snprintf(outline, CLI_LINESZ,
				 "  fan%-2d duty:%.1f%% initialized:%d status:%s",
				 i,
				 (double)fan->duty_cycle,
				 fan->initialized,
				 cli_hal_status_str(fan->init_status));
        ret |= cli_printline(cli, outline);
    }

    return ret;
#endif
}

int recorder_control(int argc, char *argv[])
{
#if AMS_ENABLE_FLIGHT_RECORDER
    const char *mode;
    ams_flight_recorder_status_t status;
    ams_flight_recorder_header_t header;
    int ret = 0;

    if((data == NULL) || (cli == NULL))
    {
        return -1;
    }

    mode = ((argc >= 2) && (argv != NULL) && (argv[1] != NULL)) ?
        argv[1] : "status";
    ams_flight_recorder_t *live = ams_app_recorder(data);

    if(!strcmp(mode, "status"))
    {
        taskENTER_CRITICAL();
        ams_flight_recorder_get_status(live, &status);
        taskEXIT_CRITICAL();
        snprintf(outline, CLI_LINESZ,
                 "Recorder en:1 retained:%d schema:%u records:%lu/%u seq:%lu trig:%d frozen:%d post:%lu",
                 AMS_FLIGHT_RECORDER_RETAINED,
                 (unsigned)AMS_FLIGHT_RECORDER_SCHEMA_VERSION,
                 (unsigned long)status.valid_count,
                 (unsigned)AMS_FLIGHT_RECORDER_CAPACITY,
                 (unsigned long)status.write_sequence,
                 status.triggered,
                 status.frozen,
                 (unsigned long)status.post_trigger_remaining);
        ret |= cli_printline(cli, outline);
        snprintf(outline, CLI_LINESZ,
                 "Trigger seq:%lu tick:%lu event:%u reason:0x%04X record_size:%u ram_bytes:%lu",
                 (unsigned long)status.trigger_sequence,
                 (unsigned long)status.trigger_tick_ms,
                 (unsigned)status.trigger_event,
                 (unsigned)status.trigger_reason,
                 (unsigned)sizeof(ams_flight_record_v1_t),
                 (unsigned long)sizeof(*live));
        ret |= cli_printline(cli, outline);
        return ret;
    }

    if(!strcmp(mode, "header"))
    {
        taskENTER_CRITICAL();
        header = live->header;
        taskEXIT_CRITICAL();
        snprintf(outline, CLI_LINESZ,
                 "Recorder hdr magic:%08lX schema:%u size:%u boot:%lu idx:%lu valid:%lu ok:%d",
                 (unsigned long)header.magic,
                 (unsigned)header.schema_version,
                 (unsigned)header.record_size,
                 (unsigned long)header.boot_sequence,
                 (unsigned long)header.write_index,
                 (unsigned long)header.valid_count,
                 ams_flight_recorder_header_valid(&header));
        ret |= cli_printline(cli, outline);
        snprintf(outline, CLI_LINESZ,
                 "Recorder hdr crc:%08lX commit:%08lX manifest_crc:%08lX flags:%08lX",
                 (unsigned long)header.header_crc32,
                 (unsigned long)header.commit,
                 (unsigned long)header.runtime_manifest_crc,
                 (unsigned long)header.flags);
        ret |= cli_printline(cli, outline);
        return ret;
    }

#if AMS_ENABLE_SERVICE_RECORDER_DUMP
    if(!strcmp(mode, "clear"))
    {
        taskENTER_CRITICAL();
        ams_flight_recorder_clear(live);
        taskEXIT_CRITICAL();
        return cli_printline(cli, "flight recorder cleared/re-armed");
    }

    if(!strcmp(mode, "trigger-test"))
    {
        bool accepted;
        uint32_t now = osKernelGetTickCount();
        taskENTER_CRITICAL();
        accepted = ams_flight_recorder_trigger(
            live,
            (uint16_t)AMS_FLIGHT_EVENT_MANUAL,
            0u,
            now);
        taskEXIT_CRITICAL();
        return cli_printline(cli,
            accepted ? "flight recorder manual trigger accepted" :
                       "flight recorder already triggered/frozen");
    }

    if(!strcmp(mode, "dump") || !strcmp(mode, "previous"))
    {
        uint32_t count = 25u;
        uint32_t valid_count;
        uint32_t first;
        char *end = NULL;
        const ams_flight_recorder_t *source = !strcmp(mode,"previous") ?
            ams_app_previous_recorder() : live;
        if(source == NULL)
            return cli_result(CLI_RESULT_UNAVAILABLE,"No retained previous boot recorder");

        if((argc >= 3) && (argv[2] != NULL))
        {
            unsigned long parsed = strtoul(argv[2], &end, 0);
            if((end == argv[2]) || (*end != '\0') ||
               (parsed == 0ul) ||
               (parsed > AMS_FLIGHT_RECORDER_CAPACITY))
            {
                return cli_printline(cli,
                    "Usage: recorder dump [1..110]");
            }
            count = (uint32_t)parsed;
        }

        taskENTER_CRITICAL();
        header = source->header;
        taskEXIT_CRITICAL();
        valid_count = header.valid_count;
        if(count > valid_count)
        {
            count = valid_count;
        }
        first = valid_count - count;

        if(source != live)
        {
            snprintf(outline,CLI_LINESZ,"recorder previous boot:%lu manifest_crc:%08lX rows:%lu",
                     (unsigned long)header.boot_sequence,
                     (unsigned long)header.runtime_manifest_crc,(unsigned long)count);
            ret |= cli_printline(cli,outline);
        }
        ret |= cli_printline(cli,
            "r1,seq,tick_ms,meas_seq,pack_mV,current_mA,min_mV,min_idx,max_mV,max_idx,max_temp_dC,temp_idx,soc_permille");
        ret |= cli_printline(cli,
            "r2,seq,dcl_W,ccl_W,valid,fault,adbms,can,hb,state,bms,auth,busoff,bal,est");
        for(uint32_t n = 0u; n < count; n++)
        {
            ams_flight_record_v1_t rec;
            bool ok;
            taskENTER_CRITICAL();
            ok = ams_flight_recorder_copy_chronological(
                source, first + n, &rec);
            taskEXIT_CRITICAL();
            if(!ok)
            {
                return cli_result(CLI_RESULT_UNAVAILABLE,"recorder dump stopped: invalid/torn record");
            }
            snprintf(outline, CLI_LINESZ,
                     "r1,%lu,%lu,%lu,%lu,%ld,%u,%u,%u,%u,%d,%u,%u",
                     (unsigned long)rec.sequence,
                     (unsigned long)rec.tick_ms,
                     (unsigned long)rec.measurement_sequence,
                     (unsigned long)rec.pack_voltage_mV,
                     (long)rec.pack_current_mA,
                     (unsigned)rec.min_cell_mV,
                     (unsigned)rec.min_cell_index,
                     (unsigned)rec.max_cell_mV,
                     (unsigned)rec.max_cell_index,
                     (int)rec.max_temp_deci_C,
                     (unsigned)rec.max_temp_index,
                     (unsigned)rec.soc_permille);
            ret |= cli_printline(cli, outline);
            snprintf(outline, CLI_LINESZ,
                     "r2,%lu,%ld,%ld,%08lX,%08lX,%08lX,%08lX,%04X,%u,%u,%u,%u,%u,%u",
                     (unsigned long)rec.sequence,
                     (long)rec.discharge_power_limit_W,
                     (long)rec.charge_power_limit_W,
                     (unsigned long)rec.measurement_validity_flags,
                     (unsigned long)rec.safety_fault_mask,
                     (unsigned long)rec.adbms_fault_mask,
                     (unsigned long)rec.can_status_flags,
                     (unsigned)rec.heartbeat_stale_mask,
                     (unsigned)rec.ams_state,
                     (unsigned)rec.bms_ok,
                     (unsigned)rec.can_authority,
                     (unsigned)rec.can_busoff_active,
                     (unsigned)rec.balancing_active,
                     (unsigned)rec.estimator_valid);
            ret |= cli_printline(cli, outline);
        }
        return ret;
    }
#else
    if(!strcmp(mode, "clear") || !strcmp(mode, "trigger-test") ||
       !strcmp(mode, "dump") || !strcmp(mode, "previous"))
    {
        return cli_printline(cli,
            "recorder mutation/dump unavailable in this build profile");
    }
#endif

    return cli_printline(cli,
        "Usage: recorder [status|header|dump [n]|previous [n]|clear|trigger-test]");
#else
    (void)argc;
    (void)argv;
    return cli_printline(cli, "flight recorder compiled out");
#endif
}

/* These commands observe the existing supervisor/ISR publications only.
 * They never perform an IMD capture, assert BMS_OK, or actuate contactors. */

#if AMS_ENABLE_IMD
static const char *cli_imd_status_str(imd_status_t status)
{
    switch(status)
    {
    case IMD_SHORT_TO_CHASSIS_GROUND: return "short_to_chassis";
    case IMD_NORMAL: return "normal";
    case IMD_UNDERVOLT: return "undervoltage";
    case IMD_SPEED_START: return "speed_start";
    case IMD_DEVICE_ERROR: return "device_error";
    case IMD_GROUND_FAULT: return "ground_fault";
    default: return "unknown";
    }
}

#endif

int get_imd_diag(int argc, char *argv[])
{
    if((argc > 2) || ((argc == 2) && strcmp(argv[1], "status")))
        return cli_printline(cli, "usage: imd [status]");
#if AMS_ENABLE_IMD
    imd_t snapshot;
    imd_status_t published_status;
    bool valid, ok, fault;
    uint32_t last_valid;
    uint32_t now;
    /* TIM2 and the IMD task use RTOS-compatible interrupt priorities. Copy
     * their bounded publication while masked, then print after unmasking. */
    taskENTER_CRITICAL();
    snapshot = data->board.imd;
    valid = data->imd_valid;
    published_status = data->imd_status;
    ok = data->imd_ok;
    fault = data->imd_fault;
    last_valid = data->imd_last_valid_tick;
    now = osKernelGetTickCount();
    taskEXIT_CRITICAL();
    uint32_t age = snapshot.capture_seen ? now - snapshot.last_capture_tick : UINT32_MAX;
    bool fresh = snapshot.capture_seen && age <= AMS_IMD_CAPTURE_TIMEOUT_MS;
    int ret = 0;
    int freq_whole, freq_dec, duty_whole, duty_dec;
    /* Derive signal telemetry from the coherent ISR tuple, not partially
     * processed driver fields if this CLI preempted the IMD task. */
    float freq = snapshot.captured_total_count ?
        (float)snapshot.clock_freq / (float)snapshot.captured_total_count : 0.0f;
    float duty = snapshot.captured_total_count ?
        100.0f * (float)snapshot.captured_high_count / (float)snapshot.captured_total_count : 0.0f;
    cli_fixed1(freq, &freq_whole, &freq_dec);
    cli_fixed1(duty, &duty_whole, &duty_dec);
    snprintf(outline, CLI_LINESZ,
             "IMD enabled:1 published_valid:%d ok:%d fault:%d status:%s raw_OK_HS:%d",
             valid, ok, fault, cli_imd_status_str(published_status),
             HAL_GPIO_ReadPin(IMD_STAT_GPIO_Port, IMD_STAT_Pin) == GPIO_PIN_SET);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "IMD map status:PC5 PWM:PA5 TIM2_CH1 period/CH2 high init:%s started:%d",
             cli_hal_status_str(snapshot.init_status), snapshot.capture_started);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "IMD latest signal freq:%d.%01dHz duty:%d.%01d%% clock:%luHz period:%lu high:%lu",
             freq_whole, freq_dec, duty_whole, duty_dec,
             (unsigned long)snapshot.clock_freq, (unsigned long)snapshot.captured_total_count,
             (unsigned long)snapshot.captured_high_count);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "IMD latest capture count:%lu seen:%d fresh:%d age:%lums timeout:%ums period:%lu high:%lu",
             (unsigned long)snapshot.capture_count, snapshot.capture_seen, fresh,
             (unsigned long)age, (unsigned)AMS_IMD_CAPTURE_TIMEOUT_MS,
             (unsigned long)snapshot.captured_total_count,
             (unsigned long)snapshot.captured_high_count);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ, "IMD last_valid_tick:%lu now:%lu ret:%d",
             (unsigned long)last_valid, (unsigned long)now, snapshot.ret);
    ret |= cli_printline(cli, outline);
    return ret;
#else
    return cli_printline(cli, "IMD disabled in this build");
#endif
}

int get_air_diag(int argc, char *argv[])
{
    if((argc > 2) || ((argc == 2) && strcmp(argv[1], "status")))
        return cli_printline(cli, "usage: air [status]");
    bool inhibited, bms, control;
    taskENTER_CRITICAL();
    inhibited = data->bms_output_inhibit;
    bms = data->bms_state;
    control = data->air_state;
    taskEXIT_CRITICAL();
    int ret = 0;
    snprintf(outline, CLI_LINESZ,
             "RTM HV_PRESENT raw PF9:%d AIR_CONTROL raw PF11:%d sampled:%d legacy_TSAL raw PE13:%d",
             HAL_GPIO_ReadPin(HV_ACTIVE_GPIO_Port, HV_ACTIVE_Pin) == GPIO_PIN_SET,
             HAL_GPIO_ReadPin(AIR_CTRL_GPIO_Port, AIR_CTRL_Pin) == GPIO_PIN_SET,
             control, HAL_GPIO_ReadPin(TSAL_GPIO_Port, TSAL_Pin) == GPIO_PIN_SET);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "BMS_OK PE0 raw:%d state:%d inhibit:%d aux_feedback_enabled:%d",
             HAL_GPIO_ReadPin(BMS_OK_GPIO_Port, BMS_OK_Pin) == GPIO_PIN_SET,
             bms, inhibited, AMS_ENABLE_AIR_AUX_FEEDBACK);
    ret |= cli_printline(cli, outline);
    ret |= cli_printline(cli, "HV_PRESENT is a digital indication; AIR_CONTROL is coil/control voltage, not contact position");
    ret |= cli_printline(cli, "Precharge completion is hardware-controlled; no independent load voltage or contact feedback is measured here");
    return ret;
}

int watchdog_control(int argc, char *argv[])
{
    int ret = 0;

    if((argc >= 2) && (argv[1] != NULL))
    {
        if(!strcmp(argv[1], "enable"))
        {
#if AMS_ENABLE_SERVICE_CLI
#if AMS_ENABLE_IWDG
            ams_safety_watchdog_enable_runtime(data, true);
            ret |= cli_printline(cli, "watchdog runtime feed gate enabled");
#else
            ret |= cli_printline(cli, "watchdog compile flag disabled; rebuild with AMS_ENABLE_IWDG=1");
#endif
#else
            ret |= cli_service_action_refused("watchdog runtime enable");
#endif
        }
#if AMS_FAULT_INJECTION_CLI && AMS_ENABLE_SERVICE_CLI
        else if(!strcmp(argv[1], "stopfeed"))
        {
            ams_safety_watchdog_stop_feed_for_test(true);
            ret |= cli_printline(cli, "watchdog feed intentionally stopped for fault injection");
        }
        else if(!strcmp(argv[1], "feedok"))
        {
            ams_safety_watchdog_stop_feed_for_test(false);
            ret |= cli_printline(cli, "watchdog feed stop injection cleared");
        }
#endif
        else if(strcmp(argv[1], "status"))
        {
            ret |= cli_printline(cli, "Usage: wdg [status|enable]");
            return ret;
        }
    }

    snprintf(outline, CLI_LINESZ,
             "WDG compile:%d runtime:%d hw:%d ok_now:%d feeds:%lu blocks:%lu last_feed:%lu last_block:%s(%lu)",
             AMS_ENABLE_IWDG,
             data->watchdog_runtime_enabled,
             data->watchdog_hw_started,
             ams_safety_watchdog_ok(data),
             (unsigned long)data->watchdog_feed_count,
             (unsigned long)data->watchdog_block_count,
             (unsigned long)data->watchdog_last_feed_tick,
             ams_safety_watchdog_block_reason_str(data->watchdog_last_block_reason),
             (unsigned long)data->watchdog_last_block_reason);
    ret |= cli_printline(cli, outline);

    return ret;
}

#define CLI_U64_DECIMAL_SIZE 21u

static const char *cli_u64_decimal(uint64_t value, char buffer[static CLI_U64_DECIMAL_SIZE])
{
    char *digit = &buffer[CLI_U64_DECIMAL_SIZE - 1u];
    *digit = '\0';
    do
    {
        *--digit = (char)('0' + (value % 10u));
        value /= 10u;
    } while(value != 0u);
    return digit;
}

int get_perf_diag(int argc, char *argv[])
{
    if(argc==2 && !strcmp(argv[1],"clear")) ams_perf_clear();
    else if(argc!=1) return cli_printline(cli,"Usage: perf [clear]");
    int ret=cli_printline(cli,"PERF cycles: task context excludes instrumented IRQ bodies; includes residual kernel/profiler overhead");
    uint32_t cache_ccr=0;
#if !(defined(AMS_HOST_TEST) && AMS_HOST_TEST)
    cache_ccr=SCB->CCR;
#endif
    snprintf(outline,CLI_LINESZ,"core_hz:%lu cache_I:%u cache_D:%u",
        (unsigned long)SystemCoreClock,(unsigned)((cache_ccr & SCB_CCR_IC_Msk)!=0),
        (unsigned)((cache_ccr & SCB_CCR_DC_Msk)!=0));
    ret |= cli_printline(cli,outline);
    uint32_t mhz=SystemCoreClock/1000000u;
    if(!mhz) return ret;
    /* newlib-nano printf omits long long formatting. Convert the totals
     * first so the counters after each total stay aligned and full width. */
    char total_us[CLI_U64_DECIMAL_SIZE];
    for(unsigned i=0;i<AMS_PERF_TASKS;i++) {
        ams_perf_row_t row;
        if(!ams_perf_get(i,&row)) continue;
        snprintf(outline,CLI_LINESZ,"%s us:%s slices:%lu max_slice_us:%lu max_unblock_us:%lu",
            row.name,cli_u64_decimal(row.cycles/mhz,total_us),(unsigned long)row.slices,
            (unsigned long)(row.max_slice_cycles/mhz),(unsigned long)(row.max_unblock_cycles/mhz));
        ret |= cli_printline(cli,outline);
    }
    snprintf(outline,CLI_LINESZ,"IRQ_us:%s profiler_slots_overflow:%lu",
        cli_u64_decimal(ams_perf_irq_cycles()/mhz,total_us),(unsigned long)ams_perf_overflow());
    return ret | cli_printline(cli,outline);
}

int get_rtos_diag(int argc, char *argv[])
{
    int ret = 0;
    (void)argc;
    (void)argv;

    ams_rtos_diag_update(data);

    snprintf(outline, CLI_LINESZ,
             "RTOS heap free:%lu min:%lu warn<%u fault:%d stack_warn:%d stack_crit:%d heap_warn:%d",
             (unsigned long)data->rtos_heap_free_bytes,
             (unsigned long)data->rtos_heap_min_ever_free_bytes,
             AMS_RTOS_HEAP_WARN_BYTES,
             data->rtos_fault,
             data->rtos_stack_warning,
             data->rtos_stack_critical,
             data->rtos_heap_warning);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "RTOS flags:0x%04X last:%s task:%u tick:%lu",
             data->rtos_fault_flags,
             ams_rtos_fault_reason_str(data->rtos_last_fault_reason),
             data->rtos_last_fault_task,
             (unsigned long)data->rtos_last_fault_tick);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "RTOS counts malloc:%lu stack_ovf:%lu assert:%lu assert_line:%lu",
             (unsigned long)data->rtos_malloc_fail_count,
             (unsigned long)data->rtos_stack_overflow_count,
             (unsigned long)data->rtos_assert_fail_count,
             (unsigned long)data->rtos_last_assert_line);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "RTOS min stack high-water:%u words warn_mask:0x%04X crit_mask:0x%04X",
             data->rtos_min_stack_high_water_words,
             data->rtos_stack_warn_mask,
             data->rtos_stack_critical_mask);
    ret |= cli_printline(cli, outline);

    for(uint8_t i = 0u; i < (uint8_t)AMS_RTOS_TASK_COUNT; i++)
    {
        ams_rtos_task_id_t id = (ams_rtos_task_id_t)i;
        snprintf(outline, CLI_LINESZ,
                 "  %u %-9s prio:%u stack:%u highwater:%u warn<%u crit<%u words",
                 (unsigned)i,
                 ams_rtos_task_name(id),
                 ams_rtos_task_priority(id),
                 data->rtos_stack_config_words[i],
                 data->rtos_stack_high_water_words[i],
                 ams_rtos_task_stack_warn_words(id),
                 ams_rtos_task_stack_critical_words(id));
        ret |= cli_printline(cli, outline);
    }

    return ret;
}
