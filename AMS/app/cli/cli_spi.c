/**
* @file cli_spi.c
* @author Mahad Faisal* (current implementation, 2026)
* @note First version by Cole Bardin (cab572@drexel.edu)
* @brief spi command: one function for each sub-command, and the list of them at the end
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

static int status_summary(void)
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
                 cli_cell_result_str((cell_result_t)frame->status), (unsigned)frame->coherent, progress);
        result = cli_printline(cli, outline);
    }
    return result;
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

static int details_bus(void)
{
    const adbms6830_driver_t *const smb = &data->acc.smb;
    const adbms6830_spi_debug_t *const dbg = adbms6830_spi_debug_get(smb);
    const SPI_HandleTypeDef *const hspi = cell_board_spi(smb);
    int ret = 0;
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
             cli_cell_result_str(dbg->last_status),
             (unsigned long)dbg->tx_count,
             (unsigned long)dbg->rx_count,
             (unsigned long)dbg->error_count);
    ret |= cli_printline(cli, outline);
    return ret;
}

static int details_scan(void)
{
    const adbms6830_driver_t *const smb = &data->acc.smb;
    int ret = 0;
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
             cli_cell_result_str(data->adbms_last_diag_status));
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
    return ret;
}

static int details_tasks(void)
{
    int ret = 0;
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
    return ret;
}

static int details_balance(void)
{
    int ret = 0;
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
    return ret;
}

static int details_self_tests(void)
{
    const adbms6830_driver_t *const smb = &data->acc.smb;
    int ret = 0;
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
    return ret;
}

static int details_setup(void)
{
    const adbms6830_driver_t *const smb = &data->acc.smb;
    int ret = 0;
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
             cli_cell_result_str(data->acc.smb_init_status),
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
    return ret;
}

static int details_last_frame(void)
{
    const adbms6830_spi_debug_t *const dbg = adbms6830_spi_debug_get(&data->acc.smb);
    int ret = 0;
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
             cli_cell_result_str(dbg->last_tx_status),
             cli_cell_result_str(dbg->last_rx_status),
             cli_cell_result_str(dbg->last_xfer_status),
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
    return ret;
}

static int details_health(const adbms6830_diag_health_t *health)
{
    const adbms6830_driver_t *const smb = &data->acc.smb;
    int ret = 0;
    snprintf(outline, CLI_LINESZ,
             "diag op:%s status:%s cfgA:0x%04X cfgB:0x%04X cfg:0x%04X",
             adbms6830_spi_op_str(health->last_op),
             cli_cell_result_str(health->last_status),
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
    return ret;
}

static int details_chip(const adbms6830_diag_health_t *health, uint8_t ic)
{
    const adbms6830_ic_diag_t *const diag = &data->acc.smb.diag[ic];
    int ret = 0;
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
    return ret;
}

/* ret: what the command printed before. */
static int show_details(int ret)
{
    adbms6830_driver_t *const smb = &data->acc.smb;
    const adbms6830_spi_debug_t *const dbg = adbms6830_spi_debug_get(smb);
    if(dbg == NULL) return ret | cli_printline(cli, "ADBMS SPI debug unavailable");
    ret |= details_bus();
    ret |= details_scan();
    ret |= details_tasks();
    ret |= details_balance();
    ret |= details_self_tests();
    ret |= details_setup();
    ret |= details_last_frame();
    const adbms6830_diag_health_t *const health = adbms6830_diag_health_get(smb);
    if(health != NULL) ret |= details_health(health);
    const uint8_t ic_count = smb_ic_count(smb);
    for(uint8_t ic = 0u; ic < ic_count; ic++) ret |= details_chip(health, ic);
    ret |= cli_print_hex_preview("TX:", dbg->last_tx_preview, ADBMS6830_SPI_DEBUG_PREVIEW_BYTES);
    ret |= cli_print_hex_preview("RX:", dbg->last_rx_preview, ADBMS6830_SPI_DEBUG_PREVIEW_BYTES);
    return ret;
}

static int all_details(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    return show_details(0);
}

/* The commands that talk to the chips or need them quiet: one at a time with the scan. */
static int with_bus(int (*run)(int argc, char *argv[]), int argc, char *argv[])
{
    if(!adbms_spi_cli_try_lock())
        return cli_result(CLI_RESULT_BUSY, "ADBMS SPI busy; retry after scan");
    cli_spi_report_begin();
    int result = run(argc, argv);
    adbms_spi_unlock();
    return cli_spi_report_finish(result);
}

static int spi_health(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    return cli_spi_health();
}

static int spi_faults(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    return cli_print_adbms_fault_classes(data);
}

static int spi_ages(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    return cli_print_adbms_ages(data);
}

static int spi_onboard(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    return cli_print_onboard_6822(&data->acc.smb);
}

static int spi_lockdiag(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    return cli_print_adbms_lockdiag(data);
}

static int spi_csoak(int argc, char *argv[])
{
    uint16_t repeat_count = 1000u;
    if(argc >= 3 && !cli_parse_u16_range(argv[2], 1u, 1000u, &repeat_count))
        return cli_result(CLI_RESULT_BAD_ARGS, "Usage: spi csoak [1-1000]");
    return cli_run_cadc_soak(&data->acc.smb, repeat_count);
}

static int spi_status(int argc, char *argv[])
{
    if(argc < 3) return status_summary();
    if(strcmp(argv[2], "detail")) return cli_result(CLI_RESULT_BAD_ARGS, "Usage: spi status [detail]");
    return with_bus(all_details, argc, argv);
}

/* From here on the command holds the bus, see with_bus(). Most of them print all details at the end. */

static int spi_lifecycle(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    return show_details(cli_print_adbms_lifecycle(data));
}

static int spi_authority(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    return show_details(cli_print_adbms_authority(data));
}

static int spi_events(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    return show_details(cli_print_adbms_events());
}

static int spi_tempemu(int argc, char *argv[])
{
    return show_details(cli_run_temperature_emulator(argc, argv));
}

static int spi_inject(int argc, char *argv[])
{
    return show_details(cli_handle_adbms_injection(argc, argv));
}

static int spi_pins(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    return show_details(cli_print_adbms_pin_report(&data->acc.smb));
}

static int spi_clear(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    adbms6830_spi_debug_clear(&data->acc.smb);
    return show_details(cli_printline(cli, "ADBMS SPI debug counters cleared"));
}

static int spi_enable(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    adbms6830_spi_debug_enable(&data->acc.smb, true);
    return show_details(cli_printline(cli, "ADBMS SPI debug enabled"));
}

static int spi_disable(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    adbms6830_spi_debug_enable(&data->acc.smb, false);
    return show_details(cli_printline(cli, "ADBMS SPI debug disabled"));
}

static int spi_cspins(int argc, char *argv[])
{
    if(cli_adbms_refuse_active_scan("spi cspins")) return CLI_RESULT_BUSY;
    return show_details(cli_handle_spi_candidate_pins(argc, argv, cell_board_spi(&data->acc.smb)));
}

static int spi_cs(int argc, char *argv[])
{
    if(cli_adbms_refuse_active_scan("spi cs")) return CLI_RESULT_BUSY;
    return show_details(cli_handle_spi_cs(argc, argv, &data->acc.smb));
}

static int spi_toggle(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    cli_adbms_scope_apply_preset((uint8_t)(cli_adbms_scope_preset_index + 1u));
    return show_details(cli_print_adbms_scope_preset());
}

static int spi_preset(int argc, char *argv[])
{
    const char *const name = (argc < 3) ? "status" : argv[2];
    if(!strcmp(name, "normal")) cli_adbms_scope_apply_preset(0u);
    else if(!strcmp(name, "cmd")) cli_adbms_scope_apply_preset(1u);
    else if(!strcmp(name, "pattern")) cli_adbms_scope_apply_preset(2u);
    else if(!strcmp(name, "b")) cli_adbms_scope_apply_preset(3u);
    else if(!strcmp(name, "toggle")) cli_adbms_scope_apply_preset((uint8_t)(cli_adbms_scope_preset_index + 1u));
    else if(!strcmp(name, "a"))
    {
        cli_adbms_scope_preset_index = 0u;
        cli_adbms_scope_default_string = STRING_A;
        cli_adbms_scope_default_mode = ADBMS6830_SCOPE_READ;
        cli_adbms_scope_default_repeat = 20u;
    }
    else if(!strcmp(name, "repeat") || !strcmp(name, "count"))
    {
        if((argc < 4) || !cli_parse_scope_repeat(argv[3], &cli_adbms_scope_default_repeat))
            return cli_printline(cli, "ERROR: repeat must be 1-100");
    }
    else if(strcmp(name, "status"))
    {
        return cli_printline(cli, "Usage: spi preset [status|normal|cmd|pattern|a|b|toggle|repeat <1-100>]");
    }
    return show_details(cli_print_adbms_scope_preset());
}

static int spi_probe(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    if(cli_adbms_refuse_active_scan("spi probe")) return CLI_RESULT_BUSY;
    const cell_result_t status = adbms6830_spi_probe_rdcfga(&data->acc.smb);
    adbms6830_resync_command_counter_tracking(&data->acc.smb);
    snprintf(outline, CLI_LINESZ, "RDCFGA probe status: %s", cli_cell_result_str(status));
    return show_details(cli_printline(cli, outline));
}

static int spi_probea(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    if(cli_adbms_refuse_active_scan("spi probea")) return CLI_RESULT_BUSY;
    const cell_result_t status = adbms6830_spi_probe_rdcfga_on_string(&data->acc.smb, STRING_A);
    adbms6830_resync_command_counter_tracking(&data->acc.smb);
    snprintf(outline, CLI_LINESZ, "RDCFGA CS_A/stringA probe status: %s", cli_cell_result_str(status));
    return show_details(cli_printline(cli, outline));
}

static int spi_probeb(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    if(cli_adbms_refuse_active_scan("spi probeb")) return CLI_RESULT_BUSY;
    adbms6830_driver_t *const smb = &data->acc.smb;
    if(AMS_ENABLE_APM_2950 && !AMS_APM_STANDALONE_EVAL_BENCH)
    {
        const HAL_StatusTypeDef probe_status = adbms2950_spi_probe_sid(&data->acc.apm);
        snprintf(outline, CLI_LINESZ,
                 "ADBMS2950 RDSID CS_B/stringB probe status: %s",
                 cli_hal_status_str(probe_status));
    }
    else
    {
        const cell_result_t probe_status = adbms6830_spi_probe_rdcfga_on_string(smb, STRING_B);
        snprintf(outline, CLI_LINESZ,
                 "RDCFGA CS_B/stringB probe status: %s",
                 cli_cell_result_str(probe_status));
    }
    adbms6830_resync_command_counter_tracking(smb);
    return show_details(cli_printline(cli, outline));
}

static int spi_sid(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    if(cli_adbms_refuse_active_scan("spi sid")) return CLI_RESULT_BUSY;
    const cell_result_t status = adbms6830_read_sid(&data->acc.smb);
    snprintf(outline, CLI_LINESZ, "RDSID status: %s", cli_cell_result_str(status));
    return show_details(cli_printline(cli, outline));
}

static int spi_stat(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    if(cli_adbms_refuse_active_scan("spi stat")) return CLI_RESULT_BUSY;
    adbms6830_driver_t *const smb = &data->acc.smb;
    const cell_result_t probe_status = adbms6830_refresh_diagnostics(smb);
    const adbms6830_diag_health_t *const health = adbms6830_diag_health_get(smb);
    const bool transport_ok = adbms6830_diagnostic_transport_ok(smb);
    const bool non_cs_ok = adbms6830_non_cs_diagnostics_ok(smb);
    const bool s_ok = (health != NULL) && (health->cs_fault_ic_mask == 0u);
    snprintf(outline, CLI_LINESZ,
             "ADAX + RDSTATA-E api:%s transport:%s non_cs:%s S_redundancy:%s",
             cli_cell_result_str(probe_status),
             transport_ok ? "OK" : "ERROR",
             non_cs_ok ? "OK" : "ERROR",
             s_ok ? "OK" : "ERROR");
    return show_details(cli_printline(cli, outline));
}

static int spi_staterr(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    if(cli_adbms_refuse_active_scan("spi staterr")) return CLI_RESULT_BUSY;
    const cell_result_t status = adbms6830_read_status(&data->acc.smb, true);
    snprintf(outline, CLI_LINESZ, "RDSTATCERR/D/E status: %s", cli_cell_result_str(status));
    return show_details(cli_printline(cli, outline));
}

static int spi_wake(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    if(cli_adbms_refuse_active_scan("spi wake")) return CLI_RESULT_BUSY;
    adbms6830_driver_t *const smb = &data->acc.smb;
    if(smb->spi_debug.enabled) smb->spi_debug.last_op = ADBMS6830_SPI_OP_WAKE;
    adbms6830_wakeup(smb);
    return show_details(cli_printline(cli, "ADBMS wake pulses sent"));
}

static int spi_coldwake(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    if(cli_adbms_refuse_active_scan("spi coldwake")) return CLI_RESULT_BUSY;
    adbms6830_wakeup_cold(&data->acc.smb);
    return show_details(cli_printline(cli, "ADBMS cold wake pulse train sent"));
}

static int spi_clrflag(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    if(cli_adbms_refuse_active_scan("spi clrflag")) return CLI_RESULT_BUSY;
    const cell_result_t status = adbms6830_clear_all_flags(&data->acc.smb);
    snprintf(outline, CLI_LINESZ, "CLRFLAG all status: %s", cli_cell_result_str(status));
    return show_details(cli_printline(cli, outline));
}

static int spi_diagclear(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    if(cli_adbms_refuse_active_scan("spi diagclear")) return CLI_RESULT_BUSY;
    adbms6830_diag_health_clear(&data->acc.smb);
    return show_details(cli_printline(cli, "ADBMS diagnostic counters cleared; safety latches require reset"));
}

static int spi_cfgchk(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    if(cli_adbms_refuse_active_scan("spi cfgchk")) return CLI_RESULT_BUSY;
    adbms6830_driver_t *const smb = &data->acc.smb;
    int ret = 0;
    const cell_result_t probe_status = adbms6830_verify_config_readback(smb);
    snprintf(outline, CLI_LINESZ, "CFGA/CFGB readback check status: %s", cli_cell_result_str(probe_status));
    ret |= cli_printline(cli, outline);
    const adbms6830_diag_health_t *config_health = adbms6830_diag_health_get(smb);
    snprintf(outline, CLI_LINESZ,
             "diag op:config_check status:%s cfgA:0x%04X cfgB:0x%04X cfg:0x%04X",
             cli_cell_result_str(probe_status),
             config_health->configa_mismatch_mask, config_health->configb_mismatch_mask,
             config_health->config_mismatch_mask);
    ret |= cli_printline(cli, outline);
    for(uint8_t ic = 0u; ic < smb_ic_count(smb); ic++)
    {
        ret |= cli_print_adbms_ic_health(config_health, ic);
    }
    if(ret != HAL_OK || probe_status == CELL_OK)
    {
        return ret;
    }
    return cli_hardware_outcome(cli_from_cell(probe_status));
}

static int spi_csdump(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    if(cli_adbms_refuse_active_scan("spi csdump")) return CLI_RESULT_BUSY;
    adbms6830_driver_t *const smb = &data->acc.smb;
    int ret = 0;
    const cell_result_t probe_status = adbms6830_capture_cs_comparison(smb);
    snprintf(outline, CLI_LINESZ,
             "Fresh startup-style C/S capture status: %s",
             cli_cell_result_str(probe_status));
    ret |= cli_printline(cli, outline);

    for(uint8_t ic = 0u; ic < smb_ic_count(smb); ic++)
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
    return show_details(ret);
}

static int spi_sdump(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    if(cli_adbms_refuse_active_scan("spi sdump")) return CLI_RESULT_BUSY;
    adbms6830_driver_t *const smb = &data->acc.smb;
    return show_details(cli_print_sadc_dump(smb, adbms6830_capture_s_adc(smb)));
}

static int spi_cdump(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    if(cli_adbms_refuse_active_scan("spi cdump")) return CLI_RESULT_BUSY;
    adbms6830_driver_t *const smb = &data->acc.smb;
    return show_details(cli_print_cadc_dump(smb, adbms6830_capture_c_adc(smb)));
}

static int spi_mapcheck(int argc, char *argv[])
{
    if(cli_adbms_refuse_active_scan("spi mapcheck")) return CLI_RESULT_BUSY;
    return show_details(cli_handle_mapcheck(&data->acc.smb, argc, argv));
}

static int spi_owc(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    if(cli_adbms_refuse_active_scan("spi owc")) return CLI_RESULT_BUSY;
    adbms6830_driver_t *const smb = &data->acc.smb;
    adbms6830_open_wire_result_t ow = {0};
    int ret = 0;

    if(!cli_adbms_open_wire_state_allowed())
    {
        (void)cli_printline(cli,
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
    const int ow_rc = accumulator_run_c_open_wire_diagnostic(&data->acc, &ow);
    cell_result_t probe_status = (ow_rc == 0) ? CELL_OK : CELL_ERROR;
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
    if(probe_status == CELL_OK && ow.complete && ow.restored_normal_c_image &&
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
        probe_status = CELL_ERROR;
    data->adbms_last_diag_status = probe_status;
#endif
    if(probe_status != CELL_OK)
    {
        data->adbms_open_wire_fault = true;
        data->adbms_diag_fault = true;
    }
    taskEXIT_CRITICAL();
    if(probe_status != CELL_OK)
    {
        set_bms(false);
    }

    snprintf(outline, CLI_LINESZ,
             "C-path sense-open diag:%s restore:%s complete:%d incompleteIC:0x%04X faultIC:0x%04X",
             cli_cell_result_str(ow.diagnostic_status),
             cli_cell_result_str(ow.restore_status),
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
        if(probe_status != CELL_OK) ret = CLI_RESULT_HW_ERROR;
    }
    return show_details(ret);
}

static const struct
{
    const char *name;
    int (*run)(int argc, char *argv[]);     /* NULL: retired */
    bool service;                           /* only in START with BMS_OK inhibited */
    bool holds_bus;
    uint8_t max_args;
    const char *usage_suffix;               /* NULL: not in the help */
} commands[] =
{
    {"health", spi_health, false, false, 0u, ""},
    {"status", spi_status, false, false, 1u, " [detail]"},
    {"pins", spi_pins, false, true, 0u, ""},
    {"onboard", spi_onboard, false, false, 0u, ""},
    {"faults", spi_faults, false, false, 0u, ""},
    {"lifecycle", spi_lifecycle, false, true, 0u, ""},
    {"ages", spi_ages, false, false, 0u, ""},
    {"authority", spi_authority, false, true, 0u, ""},
    {"events", spi_events, false, true, 0u, ""},
    {"trace", cli_spi_trace, false, false, 1u, " [count 1-32]"},
    {"lockdiag", spi_lockdiag, false, false, 0u, ""},
    {"tempemu", spi_tempemu, false, true, 1u, " [temperature_C]"},
    {"scope", cli_scope_bounded, true, false, 3u, " [a|b] [wake|cmd|read|pattern] [count]"},
    {"cstream", cli_run_cadc_stream, true, false, 2u, " [samples] [interval_ms]"},
    {"csoak", spi_csoak, true, false, 1u, " [count]"},
    {"clear", spi_clear, true, true, 0u, ""},
    {"enable", spi_enable, true, true, 0u, ""},
    {"disable", spi_disable, true, true, 0u, ""},
    {"cspins", spi_cspins, true, true, 2u, " [alt|both|pe4|pf4] [count]"},
    {"cs", spi_cs, true, true, 3u, " [a|b|all] [low|high|pulse] [count]"},
    {"preset", spi_preset, true, true, 2u, " [status|normal|a|b|cmd|pattern|toggle|repeat] [count]"},
    {"toggle", spi_toggle, true, true, 0u, ""},
    {"probe", spi_probe, true, true, 0u, ""},
    {"probea", spi_probea, true, true, 0u, ""},
    {"probeb", spi_probeb, true, true, 0u, ""},
    {"sid", spi_sid, true, true, 0u, ""},
    {"stat", spi_stat, true, true, 0u, ""},
    {"staterr", spi_staterr, true, true, 0u, ""},
    {"wake", spi_wake, true, true, 0u, ""},
    {"coldwake", spi_coldwake, true, true, 0u, ""},
    {"clrflag", spi_clrflag, true, true, 0u, ""},
    {"diagclear", spi_diagclear, true, true, 0u, ""},
    {"cfgchk", spi_cfgchk, true, true, 0u, ""},
    {"csdump", spi_csdump, true, true, 0u, ""},
    {"sdump", spi_sdump, true, true, 0u, ""},
    {"cdump", spi_cdump, true, true, 0u, ""},
    {"inject", spi_inject, true, true, 2u, " [fault|status|clear] [cell]"},
    {"mapcheck", spi_mapcheck, true, true, 3u, " [baseline|verify|clear] [cell] [min_delta_mV]"},
    {"owc", spi_owc, true, true, 0u, ""},
    {"owcheck", spi_owc, true, true, 0u, NULL},
    {"recovery", NULL, true, false, 0u, NULL},
    {"sessiongap", NULL, true, false, 0u, NULL},
    {"cfgrepeat", NULL, true, false, 0u, NULL},
    {"srepeat", NULL, true, false, 0u, NULL},
    {"timing", NULL, true, false, 0u, NULL},
    {"rawdump", NULL, true, false, 0u, NULL},
    {"snapshot", NULL, true, false, 0u, NULL},
    {"ows", NULL, true, false, 0u, NULL},
    {"oweven", NULL, true, false, 0u, NULL},
    {"owodd", NULL, true, false, 0u, NULL},
    {"auxdiag", NULL, true, false, 0u, NULL},
    {"cellst", NULL, true, false, 0u, NULL},
};

static int cli_spi_help(void)
{
    int result = cli_printline(cli, "SPI commands (service actions require START and BMS_OK inhibit):");
    for(size_t i = 0u; i < sizeof(commands) / sizeof(commands[0]); i++)
    {
        if(commands[i].usage_suffix == NULL ||
           (commands[i].service && !AMS_ENABLE_SERVICE_CLI) ||
           (commands[i].run == spi_inject && !AMS_ENABLE_ADBMS_FAULT_INJECTION))
            continue;
        snprintf(outline, CLI_LINESZ, "spi %s%s", commands[i].name,
                 commands[i].usage_suffix);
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

    const size_t count = sizeof(commands) / sizeof(commands[0]);
    size_t i = 0u;
    while(i < count && strcmp(name, commands[i].name)) i++;
    if(i == count)
        return cli_result(CLI_RESULT_NOT_FOUND, "Unknown SPI action; use spi help");
    if(commands[i].run == NULL || (commands[i].run == spi_owc && !AMS_CHARGER_ONLY_BUILD))
        return cli_result(CLI_RESULT_REFUSED, "REFUSED: compound diagnostic needs parked acquisition; use single-shot/status");
    if(argc > 2 + commands[i].max_args)
        return cli_result(CLI_RESULT_BAD_ARGS, "Too many SPI arguments; use spi help");
    if(commands[i].run == spi_inject && !AMS_ENABLE_ADBMS_FAULT_INJECTION)
        return cli_result(CLI_RESULT_UNAVAILABLE, "ADBMS fault injection is disabled in this build");
    if(commands[i].service && (!AMS_ENABLE_SERVICE_CLI || !cli_service_inhibited()))
        return cli_result(CLI_RESULT_REFUSED, "REFUSED: hardware diagnostics require START and BMS_OK inhibit");
    return commands[i].holds_bus ? with_bus(commands[i].run, argc, argv) : commands[i].run(argc, argv);
}
