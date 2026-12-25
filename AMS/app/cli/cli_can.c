/**
* @file cli_can.c
* @author Mahad Faisal* (current implementation, 2026)
* @note First version by Cole Bardin (cab572@drexel.edu)
* @brief can and uart commands
* @version 0.1
* @date 2023-10-24
*
* @copyright Copyright (c) 2023
*
*/

#include "app/cli/cli_internal.h"
#include <stdio.h>
#include <string.h>

int get_can_diag(int argc, char *argv[])
{
    int ret = 0;

    if((argc >= 2) && (argv[1] != NULL) && !strcmp(argv[1], "recover"))
    {
        if(AMS_ENABLE_SERVICE_CLI)
        {
            /* canbus_recover() owns the atomic transport + application safety
             * commit. The CLI must not clear CAN fault/latch fields after return:
             * a physical BOFF could arrive in that gap and be erased. */
            HAL_StatusTypeDef status =
                canbus_recover(&data->board.canbus, data);
            snprintf(outline, CLI_LINESZ, "CAN recover: %s", cli_hal_status_str(status));
            ret |= cli_printline(cli, outline);
        }
        else
        {
            ret |= cli_service_action_refused("manual CAN recovery");
        }
    }
    else if((argc >= 2) && (argv[1] != NULL) && strcmp(argv[1], "diag"))
    {
        ret |= cli_printline(cli, "Usage: can [diag|recover]");
        return ret;
    }

    snprintf(outline, CLI_LINESZ,
             "CAN err:0x%08lX %s busoff:%d pending:%d auth:%d recovery:%d refresh:%d hard_latch:%d reason:%u",
             (unsigned long)data->can_error_code,
             canbus_error_str(data->can_error_code),
             data->can_busoff_fault,
             data->can_recover_pending,
             data->can_authority_ready,
             data->can_busoff_recovery_active,
             data->can_authority_refresh_pending,
             data->can_busoff_hard_fault_latched,
             (unsigned)data->can_busoff_policy_latch_reason);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "CAN counts err:%lu busoff:%lu recover:%lu last_tick:%lu recovery_start:%lu",
             (unsigned long)data->can_error_count,
             (unsigned long)data->can_busoff_count,
             (unsigned long)data->can_recover_count,
             (unsigned long)data->can_last_error_tick,
             (unsigned long)data->can_busoff_recovery_start_tick);
    ret |= cli_printline(cli, outline);

    canbus_device_t *cdev = &data->board.canbus;
    const ams_can_tx_scheduler_t *sched = &cdev->tx_scheduler;
    uint16_t rx_queued = canbus_rx_queue_count(cdev);
    uint32_t now = osKernelGetTickCount();
    uint32_t feedback_age = (cdev->rx_feedback_count != 0u) ?
        (uint32_t)(now - cdev->ecu_feedback_last_tick) : UINT32_MAX;

    snprintf(outline, CLI_LINESZ,
             "CAN RX isr:%lu proc:%lu filt:%lu q:%u high:%u drop:%lu hal:%lu",
             (unsigned long)cdev->rx_isr_count,
             (unsigned long)cdev->rx_processed_count,
             (unsigned long)cdev->rx_filtered_count,
             (unsigned)rx_queued,
             (unsigned)cdev->rx_queue_high_water,
             (unsigned long)cdev->rx_queue_drop_count,
             (unsigned long)cdev->rx_hal_error_count);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "CAN RX reject rtr:%lu malformed:%lu fifo_ovr:%lu feedback:%lu age:%lu",
             (unsigned long)cdev->rx_remote_reject_count,
             (unsigned long)cdev->rx_malformed_count,
             (unsigned long)cdev->rx_fifo_overrun_count,
             (unsigned long)cdev->rx_feedback_count,
             (unsigned long)feedback_age);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "CAN TX publish critical:%lu/%lu protected:%lu/%lu detail:%lu/%lu",
             (unsigned long)data->can_tx_critical_attempt_count,
             (unsigned long)data->can_tx_critical_fail_count,
             (unsigned long)data->can_tx_compact_bundle_count,
             (unsigned long)data->can_tx_compact_bundle_fail_count,
             (unsigned long)data->can_tx_detail_phase_count,
             (unsigned long)data->can_tx_detail_phase_fail_count);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "CAN sched prot gen:%lu sup:%lu deadline:%lu detail gen:%lu done:%lu sup:%lu",
             (unsigned long)sched->protected_generated,
             (unsigned long)sched->protected_superseded,
             (unsigned long)sched->protected_deadline_miss,
             (unsigned long)sched->detail_generated,
             (unsigned long)sched->detail_completed,
             (unsigned long)sched->detail_superseded);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ, "CAN tuning shed:%lu recovery_wait:%d refresh_wait:%d",
             (unsigned long)sched->detail_tuning_shed,
             cdev->tx_phase == CANBUS_TX_SETTLING, cdev->tx_phase == CANBUS_TX_REFRESH);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "CAN protected required complete:%lu gen:%lu auth_base:%lu",
             (unsigned long)sched->protected_required_complete_count,
             (unsigned long)sched->protected_required_last_complete_generation,
             (unsigned long)data->can_authority_complete_generation_baseline);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "CAN protected required latency_ms last:%lu max:%lu over50:%lu",
             (unsigned long)sched->protected_required_latency_last_ms,
             (unsigned long)sched->protected_required_latency_max_ms,
             (unsigned long)sched->protected_required_latency_over_50ms);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "CAN TX load err total:%lu c:%lu p:%lu d:%lu tme:%lu",
             (unsigned long)cdev->tx_hal_load_error_count,
             (unsigned long)cdev->tx_hal_load_error_critical_count,
             (unsigned long)cdev->tx_hal_load_error_protected_count,
             (unsigned long)cdev->tx_hal_load_error_detail_count,
             (unsigned long)cdev->tx_irq_mask_error_count);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "CAN build reject overflow:%lu detail:%lu class:%lu commit:%lu",
             (unsigned long)cdev->tx_build_overflow_count,
             (unsigned long)cdev->tx_build_detail_overflow_count,
             (unsigned long)cdev->tx_build_class_reject_count,
             (unsigned long)cdev->tx_build_commit_reject_count);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "CAN TX complete:%lu abort req:%lu done:%lu race:%lu fail:%lu unexpected:%lu",
             (unsigned long)cdev->tx_complete_count,
             (unsigned long)cdev->tx_abort_request_count,
             (unsigned long)cdev->tx_abort_complete_count,
             (unsigned long)cdev->tx_abort_race_complete_count,
             (unsigned long)cdev->tx_abort_request_fail_count,
             (unsigned long)cdev->tx_unexpected_callback_count);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "CAN pump kick:%lu defer:%lu epoch:%lu suspended:%d tx_latch:%d",
             (unsigned long)cdev->tx_pump_kick_count,
             (unsigned long)cdev->tx_pump_deferred_kick_count,
             (unsigned long)sched->controller_epoch,
             cdev->tx_phase != CANBUS_TX_RUNNING,
             cdev->tx_latched_inhibit);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ, "CAN stall:%lu service:%d settlement_timeout:%lu max_mb_ms:%lu",
             (unsigned long)cdev->tx_stall_count, data->can_busoff_hard_fault_latched,
             (unsigned long)cdev->tx_settlement_timeout_count,
             (unsigned long)cdev->tx_max_residence_ms);
    ret |= cli_printline(cli, outline);

    taskENTER_CRITICAL();
    uint16_t required = ams_can_tx_pending_count(sched, AMS_CAN_TX_CLASS_PROTECTED_REQUIRED);
    uint16_t advisory = ams_can_tx_pending_count(sched, AMS_CAN_TX_CLASS_PROTECTED_ADVISORY);
    uint16_t detail = ams_can_tx_pending_count(sched, AMS_CAN_TX_CLASS_DETAIL);
    uint16_t critical = ams_can_tx_pending_count(sched, AMS_CAN_TX_CLASS_CRITICAL);
    taskEXIT_CRITICAL();
    snprintf(outline, CLI_LINESZ, "CAN pending req:%u adv:%u detail:%u detail_recovery_drop:%lu",
             (unsigned)required, (unsigned)advisory, (unsigned)detail,
             (unsigned long)sched->detail_discarded_on_recovery);
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ, "CAN critical_pending:%u expired:%lu detail_failed:%lu",
             (unsigned)critical, (unsigned long)cdev->tx_authority_expiry_count,
             (unsigned long)sched->detail_failed);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "CAN link local_ready:%u peer_recent:%u peer_fresh:%u peer_power:%u",
             (unsigned)data->can_authority_ready,
             (unsigned)(feedback_age <= 1500u && cdev->ecu_feedback_version == AMS_ECU_DIAG_FEEDBACK_VERSION),
             (unsigned)(feedback_age <= 1500u && cdev->ecu_feedback_version == AMS_ECU_DIAG_FEEDBACK_VERSION &&
                        (cdev->ecu_feedback_flags & 1u)),
             (unsigned)(feedback_age <= 1500u && cdev->ecu_feedback_version == AMS_ECU_DIAG_FEEDBACK_VERSION &&
                        (cdev->ecu_feedback_flags & 2u)));
    ret |= cli_printline(cli, outline);
    snprintf(outline, CLI_LINESZ,
             "CAN ECUfb ver:%u prot_seq:%u snap:%u flags:0x%02X rxdiag:%u",
             (unsigned)cdev->ecu_feedback_version,
             (unsigned)cdev->ecu_feedback_protected_sequence,
             (unsigned)cdev->ecu_feedback_snapshot_sequence,
             (unsigned)cdev->ecu_feedback_flags,
             (unsigned)cdev->ecu_feedback_rx_diag);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "CAN task cycles:%lu deadline:%lu duration_ms last:%lu max:%lu budget:%u",
             (unsigned long)data->can_task_cycle_count,
             (unsigned long)data->can_task_deadline_miss_count,
             (unsigned long)data->can_task_last_duration_ms,
             (unsigned long)data->can_task_max_duration_ms,
             (unsigned)AMS_CAN_ECU_FAST_PERIOD_MS);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "CAN %s %uk init:%s start:%s notify:%s active:%d",
             DER26_CAN_CONTRACT_NAME,
             (unsigned)DER26_CAN_BITRATE_KBPS,
             cli_hal_status_str(cdev->init_status),
             cli_hal_status_str(cdev->start_status),
             cli_hal_status_str(cdev->notification_status),
             cdev->notification_active);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "CAN fault:%d charger:%d busoff_window:%u/3 ABOM:1 app_tx_latch:%d",
             data->canbus_fault,
             data->charger_fault,
             (unsigned)cdev->busoff_window_count,
             cdev->tx_latched_inhibit);
    ret |= cli_printline(cli, outline);

	return ret;
}

int get_uart_diag(int argc, char *argv[])
{
    if(argc > 2)
        return cli_result(CLI_RESULT_BAD_ARGS, "Usage: uart [status|recover|clear]");
    int ret = 0;
    int outcome = HAL_OK;
    UART_HandleTypeDef *huart = cli->huart;

    if((argc >= 2) && (argv[1] != NULL))
    {
        if(!strcmp(argv[1], "recover"))
        {
            HAL_StatusTypeDef status = cli_uart_force_recover(cli);
            outcome = cli_hardware_outcome(status);
            snprintf(outline, CLI_LINESZ, "UART RX recovery: %s", cli_hal_status_str(status));
            ret |= cli_printline(cli, outline);
        }
        else if(!strcmp(argv[1], "clear"))
        {
            cli_uart_diag_clear(cli);
            ret |= cli_printline(cli, "UART diagnostics cleared");
        }
        else if(strcmp(argv[1], "status"))
        {
            return cli_result(CLI_RESULT_BAD_ARGS, "Usage: uart [status|recover|clear]");
        }
    }

    if((huart == NULL) || (huart->Instance == NULL))
    {
        return cli_result(CLI_RESULT_UNAVAILABLE, "UART3 handle unavailable");
    }

    snprintf(outline, CLI_LINESZ,
             "UART3 gstate:0x%02lX rxstate:0x%02lX error:0x%08lX last:0x%08lX",
             (unsigned long)huart->gState,
             (unsigned long)huart->RxState,
             (unsigned long)HAL_UART_GetError(huart),
             (unsigned long)cli->uart_last_error);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "UART3 ISR:0x%08lX CR1:0x%08lX CR3:0x%08lX last_rx:%s",
             (unsigned long)huart->Instance->ISR,
             (unsigned long)huart->Instance->CR1,
             (unsigned long)huart->Instance->CR3,
             cli_hal_status_str(cli->rx_last_status));
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "UART errors total:%lu ORE:%lu FE:%lu NE:%lu PE:%lu RTO:%lu DMA:%lu",
             (unsigned long)cli->uart_error_count,
             (unsigned long)cli->uart_ore_count,
             (unsigned long)cli->uart_fe_count,
             (unsigned long)cli->uart_ne_count,
             (unsigned long)cli->uart_pe_count,
             (unsigned long)cli->uart_rto_count,
             (unsigned long)cli->uart_dma_count);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "UART RX arm:%lu recover:%lu fail:%lu busy:%lu dropped:%lu",
             (unsigned long)cli->rx_arm_count,
             (unsigned long)cli->rx_recovery_count,
             (unsigned long)cli->rx_rearm_fail_count,
             (unsigned long)cli->rx_busy_count,
             (unsigned long)cli->rx_drop_count);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "CLI msg count:%u processed:%u valid:%u pending:%d index:%u",
             cli->msg_count,
             cli->msg_proc,
             cli->msg_valid,
             cli->msg_pending,
             cli->index);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,"CLI RX queued:%u overflow:%lu long:%lu stop:%lu",
             cli->rx_count,(unsigned long)cli->rx_queue_overflow,
             (unsigned long)cli->rx_line_overflow,(unsigned long)cli->stop_count);
    ret |= cli_printline(cli,outline);
    snprintf(outline, CLI_LINESZ,"CLI TX queued:%u peak:%lu drop:%lu err:%lu abort:%lu",
             cli->tx_used,(unsigned long)cli->tx_high_water,(unsigned long)cli->tx_dropped,
             (unsigned long)cli->tx_errors,(unsigned long)cli->tx_aborts);
    ret |= cli_printline(cli,outline);
    snprintf(outline,CLI_LINESZ,"CLI DMA:%u RX events/overruns:%lu/%lu recover_pending:%u ADC paired_start:%u",
        (unsigned)AMS_CLI_UART_DMA,(unsigned long)cli->rx_dma_events,
        (unsigned long)cli->rx_dma_overruns,(unsigned)cli->rx_dma_recover_pending,
        (unsigned)AMS_CURRENT_PAIRED_START);
    ret |= cli_printline(cli,outline);
    snprintf(outline, CLI_LINESZ,"CLI command last/max:%lu/%lums stop_tick:%lu",
             (unsigned long)cli->command_last_ms,(unsigned long)cli->command_max_ms,
             (unsigned long)cli->stop_applied_tick);
    ret |= cli_printline(cli,outline);
    return ret == HAL_OK ? outcome : ret;
}
