/**
* @file cli_status.c
* @author Mahad Faisal* (current implementation, 2026)
* @note First version by Cole Bardin (cab572@drexel.edu)
* @brief status, fault, ver, bmsok, shutdown and cause_fault commands
* @version 0.1
* @date 2023-10-24
*
* @copyright Copyright (c) 2023
*
*/

#include "app/cli/cli_internal.h"
#include "logic/faults/reg_check.h"
#include "app/tasks/error_task.h"
#include <stdio.h>
#include <string.h>

int get_status(int argc, char *argv[])
{
    int ret = 0;
    int max_temp_whole;
    int max_temp_decimal;
    SPI_HandleTypeDef *hspi = data->acc.smb.hspi;
    ams_air_monitor_t air_monitor;

    taskENTER_CRITICAL();
    air_monitor = data->air_monitor;
    taskEXIT_CRITICAL();

    cli_fixed1(data->max_temp, &max_temp_whole, &max_temp_decimal);

	snprintf(outline, CLI_LINESZ,
	             "FW v%d.%d.%d build:%s service:%d hil:%d state:%s BMS_OK:%d inhibit:%d ready:%d",
	             VER_MAJOR,
	             VER_MINOR,
	             VER_BUG,
	             AMS_BUILD_PROFILE_NAME,
	             AMS_ENABLE_SERVICE_CLI,
	             AMS_ENABLE_HIL_CAN,
	             ams_state_to_str(data->state),
	             data->bms_state,
	             data->bms_output_inhibit,
	             data->bms_supervisor_ready);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,"balance_inhibit:%d blocked:%lu",
             data->balance_inhibit,(unsigned long)data->bms_output_block_count);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "Voltage authority:%s degraded:%d S_policy:%s",
             cli_voltage_mode_str(),
             data->adbms_voltage_redundancy_degraded,
             data->adbms_voltage_redundancy_degraded ? "diagnostic_only" : "required");
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "ADBMS faults active:0x%04X latched:0x%04X attempted:%d last_scan_ok:%d comm_fail:%lu",
             data->adbms_fault_active_mask,
             data->adbms_fault_latched_mask,
             data->adbms_voltage_scan_attempted,
             data->adbms_last_voltage_scan_ok,
             (unsigned long)data->adbms_comm_failure_count);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "Safety current valid:%d fault:%d voltage valid:%d fault:%d temp valid:%d fault:%d imd valid:%d ok:%d fault:%d hard:%d",
             data->current_valid,
             data->current_fault,
             data->voltage_valid,
             data->voltage_fault,
             data->temp_valid,
             data->temp_fault,
             data->imd_valid,
             data->imd_ok,
             data->imd_fault,
             data->hard_fault);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "AIR control_sense:%d aux_feature:%d cfg:%d command:%d input:%d",
             data->air_state,
             AMS_ENABLE_AIR_AUX_FEEDBACK,
             air_monitor.configuration_valid,
             air_monitor.command_valid,
             air_monitor.feedback_valid);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "AIR phase:%s permit:%d steady:%d pending:%d boot_open:%d",
             ams_air_phase_str(air_monitor.phase),
             air_monitor.permit,
             air_monitor.steady_state_valid,
             air_monitor.transition_pending,
             air_monitor.boot_open_verified);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "AIR AUX pos:%s neg:%s precharge:%s precharge_done:%d",
             ams_air_contact_state_str(air_monitor.pos_aux),
             ams_air_contact_state_str(air_monitor.neg_aux),
             ams_air_contact_state_str(air_monitor.precharge_aux),
             air_monitor.precharge_complete);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "AIR fault:%d latched:%d reason:%s active:0x%04lX latched_mask:0x%04lX",
             air_monitor.fault,
             air_monitor.fault_latched,
             ams_air_fault_reason_str(air_monitor.reason),
             (unsigned long)air_monitor.active_fault_mask,
             (unsigned long)air_monitor.latched_fault_mask);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "Cells usable:%u updated:%u stale:%u fan:%d max_temp:%d.%01dC",
             (unsigned)data->voltage_usable_cell_count,
             (unsigned)data->voltage_updated_cell_count,
             (unsigned)data->voltage_stale_cell_count,
             data->fan_state,
             max_temp_whole,
             max_temp_decimal);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "Temps usable:%u updated:%u stale:%u invalid:%u warn:%d fanmax:%d chargestop:%d pending:%s %lums reason:%s",
             (unsigned)data->temp_usable_sensor_count,
             (unsigned)data->temp_updated_sensor_count,
             (unsigned)data->temp_stale_sensor_count,
             (unsigned)data->temp_invalid_sensor_count,
             data->temp_warning,
             data->temp_fan_max,
             data->temp_charge_stop,
             temperature_fault_reason_str(data->temp_fault_pending_reason),
             (unsigned long)data->temp_fault_pending_ms,
             temperature_fault_reason_str(data->temp_fault_reason));
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "Main fuse/HV path authority:%d suspect:%d confirmed:%d reason:%s",
             data->main_fuse_monitor.authority_valid,
             data->main_fuse_monitor.suspect_open,
             data->main_fuse_monitor.confirmed_open,
             ams_main_fuse_monitor_reason_str(data->main_fuse_monitor.reason));
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "Parallel connection advisory valid:%d target_validated:%d suspect:%d steps:%lu reason:%s",
             data->parallel_connection_observer.advisory_valid,
             data->parallel_connection_observer.target_validated,
             data->parallel_connection_observer.suspect,
             (unsigned long)data->parallel_connection_observer.accepted_step_count,
             ams_parallel_observer_reason_str(data->parallel_connection_observer.reason));
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "Heartbeat seen:0x%04X stale:0x%04X safety:0x%04X logger:0x%04X fault:%d logger_fault:%d",
             data->heartbeat.seen_mask,
             data->heartbeat.stale_mask,
             data->heartbeat.safety_stale_mask,
             data->heartbeat.logger_stale_mask,
             data->task_heartbeat_fault,
             data->logger_heartbeat_fault);
    ret |= cli_printline(cli, outline);

    if(hspi != NULL)
    {
        snprintf(outline, CLI_LINESZ,
                 "SPI6 CPOL:%s CPHA:%s prescaler:%lu APM2950:%d",
                 cli_spi_polarity_str(hspi->Init.CLKPolarity),
                 cli_spi_phase_str(hspi->Init.CLKPhase),
                 (unsigned long)hspi->Init.BaudRatePrescaler,
                 AMS_ENABLE_APM_2950);
        ret |= cli_printline(cli, outline);
    }
    else
    {
        ret |= cli_printline(cli, "SPI6 handle unavailable");
    }

    ret |= cli_printline(cli, "Bring-up order: spi clear -> spi preset normal -> spi scope -> spi probe -> spi status -> volt -> current -> bmsok release");
    return ret;
}

int get_faults(int argc, char *argv[])
{
	int ret = 0;

    if((argc >= 2) && (argv[1] != NULL))
    {
        if(!strcmp(argv[1], "resetcause"))
        {
            char flags[96];
            ams_safety_format_reset_flags(data->reset_flags, flags, sizeof(flags));
            snprintf(outline, CLI_LINESZ, "reset: %s, brown-out %s", flags,
                     reg_brownout_name(reg_brownout_code(FLASH->OPTCR)));
            return cli_printline(cli, outline);
        }

        if(!strcmp(argv[1], "panic"))
        {
            const ams_panic_record_t *panic = ams_safety_panic_record();
            snprintf(outline, CLI_LINESZ,
                     "panic: reason:%s(%lu) count:%lu boot:%lu",
                     ams_safety_panic_reason_str(panic->panic_reason),
                     (unsigned long)panic->panic_reason,
                     (unsigned long)panic->reset_count,
                     (unsigned long)panic->boot_sequence);
            ret |= cli_printline(cli, outline);
            snprintf(outline, CLI_LINESZ,
                     "panic regs cfsr:0x%08lX hfsr:0x%08lX mmfar:0x%08lX bfar:0x%08lX",
                     (unsigned long)panic->cfsr,
                     (unsigned long)panic->hfsr,
                     (unsigned long)panic->mmfar,
                     (unsigned long)panic->bfar);
            ret |= cli_printline(cli, outline);
            snprintf(outline, CLI_LINESZ,
                     "panic frame valid:%lu sp:0x%08lX exc_return:0x%08lX",
                     (unsigned long)panic->frame_valid,
                     (unsigned long)panic->exception_sp,
                     (unsigned long)panic->exception_return);
            ret |= cli_printline(cli, outline);
            if(panic->frame_valid)
            {
                snprintf(outline, CLI_LINESZ,
                         "panic core pc:0x%08lX lr:0x%08lX xpsr:0x%08lX",
                         (unsigned long)panic->stacked_pc,
                         (unsigned long)panic->stacked_lr,
                         (unsigned long)panic->stacked_xpsr);
                ret |= cli_printline(cli, outline);
            }
            return ret;
        }

        if(!strcmp(argv[1], "crashes"))
        {
            crash_record_t r;
            uint32_t shown = 0u;
            for(; (shown < CRASH_LOG_SHOWN) && crash_log_read(crash_flash(), shown, &r); shown++)
            {
                snprintf(outline, CLI_LINESZ,
                         "#%lu run %lu after %lu ms: %s %s, stuck 0x%03lX, detail 0x%lX",
                         (unsigned long)r.sequence, (unsigned long)r.boot,
                         (unsigned long)r.uptime_ms, (r.kind == CRASH_PANIC) ? "panic" : "watchdog",
                         (r.kind == CRASH_PANIC) ? ams_safety_panic_reason_str(r.reason) :
                                                   ams_safety_watchdog_block_reason_str(r.reason),
                         (unsigned long)r.stuck_tasks, (unsigned long)r.detail);
                ret |= cli_printline(cli, outline);
                snprintf(outline, CLI_LINESZ,
                         "   pc 0x%08lX lr 0x%08lX cfsr 0x%08lX firmware %08lX",
                         (unsigned long)r.pc, (unsigned long)r.lr, (unsigned long)r.cfsr,
                         (unsigned long)r.firmware_crc);
                ret |= cli_printline(cli, outline);
                crash_calls_t calls;
                if(crash_calls_read(crash_flash(), r.sequence, &calls))
                {
                    int used = snprintf(outline, CLI_LINESZ, "   called from");
                    for(uint32_t i = 0u; (i < calls.count) && (used > 0) && (used < CLI_LINESZ); i++)
                    {
                        used += snprintf(&outline[used], CLI_LINESZ - (size_t)used, " %lX",
                                         (unsigned long)calls.address[i]);
                    }
                    ret |= cli_printline(cli, outline);
                }
            }
            if(shown == 0u)
            {
                ret |= cli_printline(cli, (crash_flash() != NULL) ? "no crash saved" :
                                     "no crash log: this build has no bootloader");
            }
            return ret;
        }

        if(!strcmp(argv[1], "fuse"))
        {
            if((argc >= 3) && (argv[2] != NULL) && !strcmp(argv[2], "clear"))
            {
#if AMS_ENABLE_SERVICE_CLI
                bool cleared;
                uint32_t now = osKernelGetTickCount();

                if(!data->bms_output_inhibit || data->bms_state)
                {
                    return cli_printline(cli,
                        "main-fuse/HV-path clear refused: require BMS_OK inhibited and physically low");
                }

                taskENTER_CRITICAL();
                cleared = ams_main_fuse_monitor_request_clear(
                    &data->main_fuse_monitor,
                    &data->air_monitor_inputs,
                    data->current,
                    data->current_valid,
                    now);
                if(cleared)
                {
                    data->fuse_fault = false;
                }
                taskEXIT_CRITICAL();

                return cli_printline(cli,
                    cleared ?
                        "main-fuse/HV-path plausibility latch cleared under safe OFF/discharged conditions" :
                        "main-fuse/HV-path clear refused: require fresh OFF/SHUTDOWN command, discharged load bus and near-zero current");
#else
                return cli_service_action_refused("main-fuse/HV-path clear");
#endif
            }

            snprintf(outline, CLI_LINESZ,
                     "main-fuse/HV-path authority:%d suspect:%d confirmed:%d latched:%d reason:%s pack:%lumV load:%lumV current:%.2fA",
                     data->main_fuse_monitor.authority_valid,
                     data->main_fuse_monitor.suspect_open,
                     data->main_fuse_monitor.confirmed_open,
                     data->main_fuse_monitor.latched,
                     ams_main_fuse_monitor_reason_str(
                         data->main_fuse_monitor.reason),
                     (unsigned long)data->main_fuse_monitor.pack_mv,
                     (unsigned long)data->main_fuse_monitor.load_mv,
                     (double)data->main_fuse_monitor.current_a);
            ret |= cli_printline(cli, outline);
            ret |= cli_printline(cli,
                "Current hardware has no authoritative AIR auxiliary/load-side voltage adapter; unavailable means no fuse_fault assertion");
            return ret;
        }

        if(!strcmp(argv[1], "log"))
        {
            if((argc >= 3) && (argv[2] != NULL) && !strcmp(argv[2], "clear"))
            {
#if AMS_ENABLE_SERVICE_CLI
                ams_fault_log_clear();
                return cli_printline(cli, "fault log cleared");
#else
                return cli_service_action_refused("fault log clear");
#endif
            }

            const ams_fault_log_t *log = ams_fault_log_get();
            snprintf(outline, CLI_LINESZ,
                     "fault log schema:%u boot:%lu count:%lu write:%lu next:%lu",
                     (unsigned)log->version,
                     (unsigned long)log->boot_sequence,
                     (unsigned long)log->count,
                     (unsigned long)log->write_index,
                     (unsigned long)log->next_sequence);
            ret |= cli_printline(cli, outline);

            for(uint32_t i = 0u; i < log->count; i++)
            {
                uint32_t idx = (log->write_index + AMS_FAULT_LOG_DEPTH - log->count + i) % AMS_FAULT_LOG_DEPTH;
                const ams_fault_log_entry_t *e = &log->entry[idx];
                snprintf(outline, CLI_LINESZ,
                         "%02lu boot:%lu seq:%lu tick:%lu event:%s reason:%u arg0:0x%08lX arg1:0x%08lX",
                         (unsigned long)i,
                         (unsigned long)e->boot_sequence,
                         (unsigned long)e->sequence,
                         (unsigned long)e->tick,
                         ams_fault_log_event_str(e->event),
                         (unsigned)e->reason,
                         (unsigned long)e->arg0,
                         (unsigned long)e->arg1);
                ret |= cli_printline(cli, outline);
            }
            return ret;
        }

#if AMS_FAULT_INJECTION_CLI && AMS_ENABLE_SERVICE_CLI
        if(!strcmp(argv[1], "inject") && (argc >= 3) && (argv[2] != NULL))
        {
            if(!strcmp(argv[2], "hardfault"))
            {
                ams_safety_fault_inject_hardfault();
                return cli_printline(cli, "fault injection hardfault panic recorded; BMS_OK forced low");
            }
            if(!strcmp(argv[2], "busfault"))
            {
                ams_safety_fault_inject_busfault();
                return cli_printline(cli, "fault injection busfault panic recorded; BMS_OK forced low");
            }
            if(!strcmp(argv[2], "canbusoff"))
            {
                canbus_device_t *canbus = &data->board.canbus;
                uint32_t event_tick = osKernelGetTickCount();

                /* Inject the same physical-equivalent event consumed by the
                 * real HAL BOFF callback. Task polling performs normal count,
                 * logging, and recovery settlement on the next CAN cycle. */
                /* Keep the injected event atomic with physical SCE handling.
                 * CAN1 SCE uses a FreeRTOS-compatible IRQ priority, so this
                 * task critical section prevents a real BOFF from interleaving
                 * the shared sequence/sliding-window update. */
                taskENTER_CRITICAL();
                canbus->error_isr_code |= HAL_CAN_ERROR_BOF;
                canbus->error_isr_pending = true;
                canbus_record_busoff_event(canbus, data, event_tick,
                                           (uint8_t)data->state);
                taskEXIT_CRITICAL();
                return cli_printline(cli, "fault injection CAN bus-off recorded");
            }
        }
#endif

        ret |= cli_printline(cli, "Usage: fault [resetcause|panic|crashes|fuse|fuse clear|log|log clear]");
        return ret;
    }

	ret |= cli_printline(cli, "System faults:");
	snprintf(outline, CLI_LINESZ, "hard:   %d", data->hard_fault);
	ret |= cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, "soft:   %d", data->soft_fault);
	ret |= cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, "  cli:    %d", data->cli_fault);
	ret |= cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, " bms:    %d", data->bms_state);
	ret |= cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, "  fan:    %d", data->fan_fault);
	ret |= cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, "  canbus: %d", data->canbus_fault);
	ret |= cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, "  charger: %d", data->charger_fault);
	ret |= cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
             "  adbms: diag:%d cfg:%d status:%d openwire:%d balance_write:%d failures:%lu",
             data->adbms_diag_fault,
             data->adbms_config_fault,
             data->adbms_status_fault,
             data->adbms_open_wire_fault,
             data->adbms_balance_write_fault,
             (unsigned long)data->adbms_balance_write_fail_count);
	ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "  adbms classes active:0x%04X latched:0x%04X mode:%s degraded:%d scan_attempted:%d last_scan_ok:%d comm_fail:%lu",
             data->adbms_fault_active_mask, data->adbms_fault_latched_mask,
             cli_voltage_mode_str(), data->adbms_voltage_redundancy_degraded,
             data->adbms_voltage_scan_attempted,
             data->adbms_last_voltage_scan_ok,
             (unsigned long)data->adbms_comm_failure_count);
    ret |= cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ, "  heartbeat: critical:%d logger:%d seen:0x%04X stale:0x%04X",
             data->task_heartbeat_fault,
             data->logger_heartbeat_fault,
             data->heartbeat_seen_mask,
             data->heartbeat_stale_mask);
	ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ, "  voltage: fault:%d valid:%d warn:%d stop:%d complete:%d reason:%s",
             data->voltage_fault,
             data->voltage_valid,
             data->voltage_warning,
             data->charge_voltage_stop,
             data->charge_complete_latched,
             voltage_fault_reason_str(data->voltage_fault_reason));
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ, "  temp: fault:%d valid:%d warn:%d fanmax:%d stop:%d pending:%s %lums reason:%s latched:%s",
             data->temp_fault,
             data->temp_valid,
             data->temp_warning,
             data->temp_fan_max,
             data->temp_charge_stop,
             temperature_fault_reason_str(data->temp_fault_pending_reason),
             (unsigned long)data->temp_fault_pending_ms,
             temperature_fault_reason_str(data->temp_fault_reason),
             temperature_fault_reason_str(data->temp_fault_latched_reason));
    ret |= cli_printline(cli, outline);
    ret |= cli_print_stuck_thermistor();
	return ret;
}

int get_version(int argc, char *argv[])
{
	int ret = 0;
	snprintf(outline, CLI_LINESZ,
	         "v%d.%d.%d profile:%s service_cli:%d hil_can:%d features:0x%04x",
	         VER_MAJOR,
	         VER_MINOR,
	         VER_BUG,
	         AMS_BUILD_PROFILE_NAME,
	         AMS_ENABLE_SERVICE_CLI,
	         AMS_ENABLE_HIL_CAN,
	         (unsigned)AMS_BUILD_FEATURE_FLAGS_VALUE);
	ret |= cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "manifest schema:%u commit:%s cfg:0x%08lX",
	         (unsigned)AMS_BUILD_MANIFEST_SCHEMA,
	         AMS_BUILD_GIT_COMMIT,
	         (unsigned long)AMS_BUILD_CONFIG_FINGERPRINT);
	ret |= cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "manifest current:%s CAN:%s",
	         AMS_CURRENT_CALIBRATION_REVISION,
	         AMS_CAN_CONTRACT_REVISION);
	ret |= cli_printline(cli, outline);
	snprintf(outline, CLI_LINESZ,
	         "manifest thresholds:%s estimator:%s",
	         AMS_THRESHOLD_REVISION,
	         AMS_ESTIMATOR_MODEL_REVISION);
	ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "build date:%s time:%s voltage_mode:%s topology:%u SMB cells:%u string:%u",
             ams_build_manifest.build_date, ams_build_manifest.build_time, cli_voltage_mode_str(),
             (unsigned)NSMBS,
             (unsigned)data->acc.smb.monitored_cell_count,
             (unsigned)data->acc.smb.string);
    ret |= cli_printline(cli, outline);
    const ams_fault_log_t *boot_log=ams_fault_log_get();
    snprintf(outline,CLI_LINESZ,"boot sequence:%lu uptime_ms:%lu",
             (unsigned long)(boot_log ? boot_log->boot_sequence : 0u),
             (unsigned long)(osKernelGetTickCount()-data->heartbeat.boot_tick));
    ret |= cli_printline(cli,outline);
#if defined(AMS_BUILD_INPUT_SHA256) && defined(AMS_BUILD_TYPE_NAME)
    ret |= cli_printline(cli,"build " AMS_BUILD_TYPE_NAME " input_sha256:" AMS_BUILD_INPUT_SHA256);
#endif
    snprintf(outline, CLI_LINESZ,
             "runtime manifest crc:%08lX source:%08lX cal:%08lX valid:%d",
             (unsigned long)data->runtime_manifest.manifest_crc,
             (unsigned long)data->runtime_manifest.source_identity_crc,
             (unsigned long)data->runtime_manifest.current_calibration_crc,
             ams_runtime_manifest_valid(&data->runtime_manifest));
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "runtime models est:%08lX sop:%08lX soh:%08lX fuse:%08lX",
             (unsigned long)data->runtime_manifest.estimator_model_crc,
             (unsigned long)data->runtime_manifest.sop_model_crc,
             (unsigned long)data->runtime_manifest.soh_model_crc,
             (unsigned long)data->runtime_manifest.fuse_model_crc);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "runtime contracts thresholds:%08lX can:%08lX topo:%08lX cal_id:%lu",
             (unsigned long)data->runtime_manifest.thresholds_crc,
             (unsigned long)data->runtime_manifest.can_contract_crc,
             (unsigned long)data->runtime_manifest.topology_crc,
             (unsigned long)data->runtime_manifest.current_calibration_id);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "diagnostics service_cli:%d adbms_injection:%d auto_temp_scan:%d HIL_replace:%d discharge_timer:%d",
             AMS_ENABLE_SERVICE_CLI,
             AMS_ENABLE_ADBMS_FAULT_INJECTION,
             AMS_ENABLE_AUTO_TEMP_MUX_SCAN,
             AMS_HIL_REPLACE_ADBMS,
             AMS_ENABLE_ADBMS_DISCHARGE_TIMER);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "config fingerprints expected:0x%08lX readback:0x%08lX match:%d",
             (unsigned long)data->adbms_config_expected_fingerprint,
             (unsigned long)data->adbms_config_readback_fingerprint,
             (data->adbms_config_expected_fingerprint != 0u) &&
             (data->adbms_config_expected_fingerprint ==
              data->adbms_config_readback_fingerprint));
    ret |= cli_printline(cli, outline);
	return ret;
}

static int bmsok_why(void)
{
    static const struct { uint32_t mask; const char *name; } reasons[] = {
        {AMS_BMS_BLOCK_MODE, "mode"}, {AMS_BMS_BLOCK_TRANSITION, "transition"},
        {AMS_BMS_BLOCK_CAN_RECOVERY, "can_recovery"}, {AMS_BMS_BLOCK_CURRENT_POLICY, "current_policy"},
        {AMS_BMS_BLOCK_VOLTAGE, "voltage"}, {AMS_BMS_BLOCK_VOLTAGE_FRESH, "voltage_freshness"},
        {AMS_BMS_BLOCK_CURRENT, "current"}, {AMS_BMS_BLOCK_CURRENT_FRESH, "current_freshness"},
        {AMS_BMS_BLOCK_TEMP, "temperature"}, {AMS_BMS_BLOCK_ADBMS, "adbms"},
        {AMS_BMS_BLOCK_BALANCE, "balance_state"}, {AMS_BMS_BLOCK_HEARTBEAT, "heartbeat"},
        {AMS_BMS_BLOCK_FUSE, "fuse"}, {AMS_BMS_BLOCK_CHARGER, "charger"},
        {AMS_BMS_BLOCK_AIR_FEEDBACK, "air_feedback"}, {AMS_BMS_BLOCK_IMD, "imd"},
        {AMS_BMS_BLOCK_HARD_FAULT, "hard_fault"}, {AMS_BMS_BLOCK_WATCHDOG, "watchdog"},
        {AMS_BMS_BLOCK_TEMP_STOP, "temp_charge_stop"}, {AMS_BMS_BLOCK_VOLTAGE_STOP, "voltage_charge_stop"},
        {AMS_BMS_BLOCK_CHARGE_DIAG, "charge_diagnostic"},
    };
    uint32_t mask, tick, voltage_age, current_age, temp_age, sample_age;
    unsigned cells, updated, current_mode, mode;
    bool ready, sampled, inhibit, commanded, pin, panic, owner;
    bool charger_ready_seen, charger_fresh, charger_inhibiting, charger_rx_seen, shutdown_pending;

    taskENTER_CRITICAL();
    tick = osKernelGetTickCount();
    mask = data->bms_supervisor_blockers;
    sample_age = tick - data->bms_supervisor_tick;
    sampled = data->bms_supervisor_sampled;
    ready = data->bms_supervisor_ready;
    inhibit = data->bms_output_inhibit;
    commanded = data->bms_state;
    pin = HAL_GPIO_ReadPin(BMS_OK_GPIO_Port, BMS_OK_Pin) == GPIO_PIN_SET;
    panic = ams_safety_panic_active();
    owner = data->error_task != NULL;
    mode = (unsigned)data->state;
    cells = data->voltage_usable_cell_count;
    updated = data->voltage_updated_cell_count;
    current_mode = (unsigned)data->current_fault_mode;
    voltage_age = tick - data->adbms_c_last_valid_tick;
    current_age = tick - data->current_sample_tick;
    temp_age = tick - data->temp_authority_oldest_tick;
    const charger_t *ccs = &data->board.charger;
    charger_ready_seen = ccs->charge_ready_seen;
    charger_rx_seen = ccs->last_rx_tick != 0u;
    charger_fresh = charger_rx_fresh(ccs, tick);
    charger_inhibiting = charger_status_inhibit(ccs);
    shutdown_pending = ccs->shutdown_pending;
    taskEXIT_CRITICAL();

    snprintf(outline, CLI_LINESZ, "BMSWHY schema:1 tick:%lu mode:%s sampled:%d sample_age_ms:%lu ready:%d",
             (unsigned long)tick, ams_state_to_str((state_t)mode), sampled,
             (unsigned long)(sampled ? sample_age : 0u), ready);
    int ret = cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ, "BMSWHY output inhibit:%d cmd:%d pe0:%d profile_lock:%d panic:%d owner_present:%d",
             inhibit, commanded, pin, !AMS_PROFILE_BMS_RUNTIME_AUTHORITY_ALLOWED, panic, owner);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ, "BMSWHY inputs cells:%u/%u updated:%u v_age:%lu i_age:%lu t_age:%lu current_mode:%u",
             cells, (unsigned)AMS_PACK_SERIES_CELLS, updated, (unsigned long)voltage_age,
             (unsigned long)current_age, (unsigned long)temp_age, current_mode);
    ret |= cli_printline(cli, outline);
    const char *phase = "inactive";
    if(mode == STATE_CHARGE)
    {
        if(charger_ready_seen)
        {
            if(!charger_fresh) phase = "status_lost_after_ready";
            else phase = charger_inhibiting ? "status_inhibit_after_ready" : "ready_seen";
        }
        else phase = charger_rx_seen ? "waiting_for_ready_status" : "waiting_for_first_status";
    }
    snprintf(outline, CLI_LINESZ, "BMSWHY charger phase:%s fresh:%d status_inhibit:%d shutdown_pending:%d",
             phase, charger_fresh, charger_inhibiting, shutdown_pending);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ, "BMSWHY supervisor_mask:0x%08lX", (unsigned long)mask);
    ret |= cli_printline(cli, outline);
    for(size_t i = 0u; i < sizeof(reasons) / sizeof(reasons[0]) &&
                       ret == HAL_OK && !cli->report_cancel; ++i)
    {
        if(sampled && (mask & reasons[i].mask) != 0u)
        {
            snprintf(outline, CLI_LINESZ, "BMSWHY blocker:%s", reasons[i].name);
            ret = cli_printline(cli, outline);
        }
    }
    return cli->report_cancel ? CLI_RESULT_BUSY : ret;
}

static bool shutdown_log_event(uint16_t event)
{
    switch(event)
    {
    case AMS_FAULT_LOG_BOOT:
    case AMS_FAULT_LOG_PANIC:
    case AMS_FAULT_LOG_BMS_OK_ASSERTED:
    case AMS_FAULT_LOG_BMS_OK_DROPPED:
    case AMS_FAULT_LOG_VOLTAGE_LATCH:
    case AMS_FAULT_LOG_TEMP_LATCH:
    case AMS_FAULT_LOG_CURRENT_LATCH:
    case AMS_FAULT_LOG_ADBMS_DIAG_FAIL:
    case AMS_FAULT_LOG_AIR_FAULT_LATCH:
    case AMS_FAULT_LOG_WATCHDOG_FEED_STOPPED:
    case AMS_FAULT_LOG_CAN_BUS_OFF:
    case AMS_FAULT_LOG_CAN_RECOVERED:
    case AMS_FAULT_LOG_STATE_TRANSITION:
    case AMS_FAULT_LOG_BMS_INHIBIT:
    case AMS_FAULT_LOG_BMS_RELEASE:
    case AMS_FAULT_LOG_BMS_STOP:
    case AMS_FAULT_LOG_BMS_SUPERVISOR_DROP:
    case AMS_FAULT_LOG_BMS_CAN_ISR_DROP:
    case AMS_FAULT_LOG_BMS_CHARGER_RX_DROP:
    case AMS_FAULT_LOG_BMS_CHARGER_TX_DROP:
    case AMS_FAULT_LOG_BMS_CHARGER_POLICY_DROP:
        return true;
    default:
        return false;
    }
}

int get_shutdown_log(int argc, char *argv[])
{
    int limit = 16;
    if(argc < 2 || argc > 3 || argv[1] == NULL || strcmp(argv[1], "log") ||
       (argc == 3 && !cli_parse_int_range(argv[2], 1, AMS_FAULT_LOG_DEPTH, &limit)))
        return cli_result(CLI_RESULT_BAD_ARGS, "Usage: shutdown log [count:1-32]");

    static ams_fault_log_t snapshot;
    if(!ams_fault_log_snapshot(&snapshot)) return CLI_RESULT_HW_ERROR;
    const uint32_t oldest = (snapshot.write_index + AMS_FAULT_LOG_DEPTH - snapshot.count) % AMS_FAULT_LOG_DEPTH;
    uint32_t matching = 0u;
    for(uint32_t i = 0u; i < snapshot.count; ++i)
        if(shutdown_log_event(snapshot.entry[(oldest + i) % AMS_FAULT_LOG_DEPTH].event)) ++matching;

    const uint32_t skip = matching > (uint32_t)limit ? matching - (uint32_t)limit : 0u;
    snprintf(outline, CLI_LINESZ, "SHUTLOG schema:1 clock:hal_ms boot:%lu matching:%lu shown:%lu partial:%d",
             (unsigned long)snapshot.boot_sequence, (unsigned long)matching,
             (unsigned long)(matching - skip), skip != 0u || snapshot.next_sequence != snapshot.count + 1u);
    int ret = cli_printline(cli, outline);
    matching = 0u;
    for(uint32_t i = 0u; i < snapshot.count && ret == HAL_OK && !cli->report_cancel; ++i)
    {
        const ams_fault_log_entry_t *e = &snapshot.entry[(oldest + i) % AMS_FAULT_LOG_DEPTH];
        if(!shutdown_log_event(e->event) || matching++ < skip) continue;
        snprintf(outline, CLI_LINESZ, "SHUTLOG boot:%lu seq:%lu tick:%lu %s r:%u %s:%08lX a1:%08lX",
                 (unsigned long)e->boot_sequence, (unsigned long)e->sequence, (unsigned long)e->tick,
                 ams_fault_log_event_str(e->event), (unsigned)e->reason,
                 e->event == AMS_FAULT_LOG_BMS_SUPERVISOR_DROP ? "mask" : "a0",
                 (unsigned long)e->arg0, (unsigned long)e->arg1);
        ret = cli_printline(cli, outline);
    }
    return cli->report_cancel ? CLI_RESULT_BUSY : ret;
}

int bmsok_control(int argc, char *argv[])
{
    if(argc > 2)
        return cli_result(CLI_RESULT_BAD_ARGS, "Usage: bmsok [status|release|inhibit]");
    int ret = 0;
    int outcome = 0;

    if((argc >= 2) && (argv[1] != NULL))
    {
        if(!strcmp(argv[1], "why"))
        {
            if(argc != 2) return cli_result(CLI_RESULT_BAD_ARGS, "Usage: bmsok why");
            return bmsok_why();
        }
        if(!strcmp(argv[1], "release") || !strcmp(argv[1], "enable"))
        {
#if !AMS_PROFILE_BMS_RUNTIME_AUTHORITY_ALLOWED
            data->bms_output_inhibit = true;
            set_bms(0);
            outcome = cli_result(CLI_RESULT_REFUSED,
                "BMS_OK release REFUSED: build-profile source lock is immutable");
#elif AMS_ENABLE_SERVICE_CLI
            taskENTER_CRITICAL();
            if(cli->stop_requested || cli->command_stop_count!=cli->stop_count)
            {taskEXIT_CRITICAL();return CLI_RESULT_REFUSED;}
            const bool was_inhibited = data->bms_output_inhibit;
            data->bms_output_inhibit = false;
            taskEXIT_CRITICAL();
            if(was_inhibited) ams_fault_log_event(AMS_FAULT_LOG_BMS_RELEASE, 0u, 0u, 0u);
            ret |= cli_printline(cli, "BMS_OK output release enabled; safety gates still apply");
#else
            ret |= cli_service_action_refused("BMS_OK release");
#endif
        }
        else if(!strcmp(argv[1], "inhibit") || !strcmp(argv[1], "disable"))
        {
            const bool already_low = data->bms_output_inhibit && !data->bms_state;
            data->bms_output_inhibit = true;
            set_bms(0);
            if(!already_low) ams_fault_log_event(AMS_FAULT_LOG_BMS_INHIBIT, 0u, 0u, 0u);
            ret |= cli_printline(cli, "BMS_OK output inhibited and forced low");
        }
        else if(strcmp(argv[1], "status"))
        {
            return cli_result(CLI_RESULT_BAD_ARGS, "Usage: bmsok [status|release|inhibit]");
        }
    }

    snprintf(outline, CLI_LINESZ,
             "BMS_OK state:%d inhibit:%d supervisor_ready:%d blocked_assertions:%lu",
             data->bms_state,
             data->bms_output_inhibit,
             data->bms_supervisor_ready,
             (unsigned long)data->bms_output_block_count);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "ready gates voltage:%d current:%d temp:%d imd:%d adbms:%d heartbeat:%d charger:%d hard:%d",
             data->voltage_valid && !data->voltage_fault,
             data->current_valid && !data->current_fault,
             data->temp_valid && !data->temp_fault &&
                 ((data->state != STATE_CHARGE) || !data->temp_charge_stop),
             data->imd_valid && data->imd_ok && !data->imd_fault,
             !data->adbms_diag_fault,
             !data->task_heartbeat_fault,
             !data->charger_fault,
             !data->hard_fault);
    ret |= cli_printline(cli, outline);

    return ret == HAL_OK ? outcome : ret;
}

int cause_fault(int argc, char *argv[])
{
	int ret = 0;

#if AMS_ENABLE_SERVICE_CLI
	set_bms(0);
	ret |= cli_printline(cli, "BMS_OK forced low by service command");
#else
	ret |= cli_service_action_refused("cause_fault");
#endif

	return ret;
};
