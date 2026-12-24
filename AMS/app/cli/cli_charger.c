/**
* @file cli_charger.c
* @author Mahad Faisal* (current implementation, 2026)
* @note First version by Cole Bardin (cab572@drexel.edu)
* @brief charger, charge, chargerpower and state commands
* @version 0.1
* @date 2023-10-24
*
* @copyright Copyright (c) 2023
*
*/

#include "app/cli/cli_internal.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static int charger_watch(int argc, char *argv[])
{
    int seconds = 5;
    if(argc > 3 || (argc == 3 && !cli_parse_int_range(argv[2], 1, 30, &seconds)))
        return cli_result(CLI_RESULT_BAD_ARGS, "Usage: charger watch [seconds:1-30]");

    const int samples = seconds * 5;
    int ret = cli_printline(cli, "CHGW schema:1 period_ms:200 rx_none:4294967295 mailbox_values:dV,dA");
    for(int sample = 0; sample < samples && ret == HAL_OK && !cli->report_cancel; ++sample)
    {
        uint32_t now, age, rx_count, tx_count, tx_fail_count;
        uint16_t disable_mask;
        uint8_t flags;
        bool rx_fail, tx_fail, starting, remote_timeout;
        float voltage, current;
        charger_mailbox_sample_t mailbox;
        const charger_t *ccs = &data->board.charger;

        taskENTER_CRITICAL();
        now = osKernelGetTickCount();
        age = (ccs->last_rx_tick == 0u) ? UINT32_MAX : now - ccs->last_rx_tick;
        rx_count = ccs->rx_count;
        tx_count = ccs->tx_count;
        tx_fail_count = ccs->tx_fail_count;
        disable_mask = ccs->disable_reason_mask;
        flags = ccs->flags;
        rx_fail = ccs->communication_fail;
        tx_fail = ccs->tx_fail;
        starting = ccs->voltage_sense_fail;
        remote_timeout = ccs->remote_communication_fail;
        voltage = ccs->read_voltage;
        current = ccs->read_current;
        mailbox = ccs->mailbox_sample;
        taskEXIT_CRITICAL();

        int volts, volts_tenth, amps, amps_tenth;
        cli_fixed1(voltage, &volts, &volts_tenth);
        cli_fixed1(current, &amps, &amps_tenth);
        snprintf(outline, CLI_LINESZ, "CHGW rx n:%d tick:%lu count:%lu age_ms:%lu flags:0x%02X rx_fail:%d V:%d.%01d A:%d.%01d",
                 sample, (unsigned long)now, (unsigned long)rx_count,
                 (unsigned long)age, flags, rx_fail, volts, volts_tenth, amps, amps_tenth);
        ret = cli_printline(cli, outline);
        if(ret != HAL_OK || cli->report_cancel) break;
        snprintf(outline, CLI_LINESZ, "CHGW tx n:%d completed:%lu failed:%lu tx_fail:%d disable:0x%04X start:%d remote:%d",
                 sample, (unsigned long)tx_count, (unsigned long)tx_fail_count, tx_fail, disable_mask,
                 starting, remote_timeout);
        ret = cli_printline(cli, outline);
        if(ret != HAL_OK || cli->report_cancel) break;
        snprintf(outline, CLI_LINESZ, "CHGW load n:%d valid:%d tick:%lu epoch:%lu cmd:%u dV:%u dA:%u",
                 sample, mailbox.valid, (unsigned long)mailbox.tick,
                 (unsigned long)mailbox.controller_epoch, (unsigned)mailbox.command,
                 (unsigned)mailbox.voltage_deciv, (unsigned)mailbox.current_decia);
        ret = cli_printline(cli, outline);

        /* Give STOP a chance to cancel during an interval, without holding a
         * lock or waiting on a peripheral. */
        if(sample + 1 < samples && ret == HAL_OK)
        {
            while(!cli->report_cancel && (uint32_t)(osKernelGetTickCount() - now) < 200u)
                osDelay(20u);
        }
    }
    if(cli->report_cancel) return CLI_RESULT_BUSY;
    return ret == HAL_OK ? cli_printline(cli, "CHGW end") : ret;
}

#if AMS_BUILD_PROFILE == AMS_PROFILE_CHARGE_REVIEW
int set_charge_output(int argc, char *argv[])
{
    if(argc != 3 || strcmp(argv[1], "output"))
        return cli_result(CLI_RESULT_BAD_ARGS, "Usage: charge output [status|enable|disable]");

    if(!strcmp(argv[2], "status"))
        return cli_printline(cli, data->charger_output_enabled ?
                             "Charge output permission: enabled" :
                             "Charge output permission: disabled");

    if(!strcmp(argv[2], "disable"))
    {
        taskENTER_CRITICAL();
        data->charger_output_enabled = false;
        taskEXIT_CRITICAL();
        return cli_printline(cli, "Charge output disabled; disable frame on next charger CAN cycle");
    }

    if(strcmp(argv[2], "enable"))
        return cli_result(CLI_RESULT_BAD_ARGS, "Usage: charge output [status|enable|disable]");

    taskENTER_CRITICAL();
    const charger_t *ccs = &data->board.charger;
    const uint32_t now = osKernelGetTickCount();
    const bool ready = !cli->stop_requested && cli->command_stop_count == cli->stop_count &&
                       data->state == STATE_CHARGE && !data->state_transition_in_progress &&
                       data->bms_state && !data->bms_output_inhibit &&
                       data->bms_supervisor_ready && !data->hard_fault &&
                       !ams_safety_panic_active() &&
                       HAL_GPIO_ReadPin(BMS_OK_GPIO_Port, BMS_OK_Pin) == GPIO_PIN_SET &&
                       ccs->charge_ready_seen && charger_rx_fresh(ccs, now) &&
                       !charger_status_inhibit(ccs) && !ccs->shutdown_pending;
    if(ready)
        data->charger_output_enabled = true;
    taskEXIT_CRITICAL();

    if(!ready)
        return cli_result(CLI_RESULT_REFUSED, "Charge output refused; see bmsok why and charger");
    return cli_printline(cli, "Charge output permission enabled; existing safety gates apply");
}
#endif

int get_charger(int argc, char *argv[])
{
    if(argc >= 2 && argv[1] != NULL && !strcmp(argv[1], "watch"))
        return charger_watch(argc, argv);

    int ret = 0;
    int whole = 0;
    int decimal = 0;
    charger_t *ccs = &data->board.charger;
    uint32_t now = osKernelGetTickCount();
    uint32_t age_ms = (ccs->last_rx_tick == 0u) ? 0xFFFFFFFFu : (now - ccs->last_rx_tick);

    (void)argc;
    (void)argv;

    cli_fixed1(ccs->target_voltage, &whole, &decimal);
    snprintf(outline, CLI_LINESZ, "Charger target: %d.%01d V", whole, decimal);
    ret |= cli_printline(cli, outline);

    cli_fixed1(ccs->target_current, &whole, &decimal);
    snprintf(outline, CLI_LINESZ, "Charger current: %d.%01d A", whole, decimal);
    ret |= cli_printline(cli, outline);

    cli_fixed1(ccs->read_voltage, &whole, &decimal);
    snprintf(outline, CLI_LINESZ, "Charger read V: %d.%01d V", whole, decimal);
    ret |= cli_printline(cli, outline);

    cli_fixed1(ccs->read_current, &whole, &decimal);
    snprintf(outline, CLI_LINESZ, "Charger read I: %d.%01d A", whole, decimal);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "Charger flags raw:0x%02X hw:%d ot:%d input:%d starting:%d remote_comm:%d rx_comm:%d tx_fail:%d",
             ccs->flags,
             ccs->hardware_fail,
             ccs->overtemp_fail,
             ccs->input_volt_fail,
             ccs->voltage_sense_fail,
             ccs->remote_communication_fail,
             ccs->communication_fail,
             ccs->tx_fail);
    ret |= cli_printline(cli, outline);

#if AMS_BUILD_PROFILE == AMS_PROFILE_CHARGE_REVIEW
    snprintf(outline, CLI_LINESZ, "Pre-charge OW pass:%d entry_ready:%d",
             data->charge_open_wire_passed,
             ams_charge_open_wire_entry_ready(data, now));
    ret |= cli_printline(cli, outline);
    if(charger_rx_fresh(ccs, now) && data->voltage_valid && !data->voltage_read_fault &&
       data->voltage_usable_cell_count == AMS_PACK_SERIES_CELLS && isfinite(data->observed_sum_voltage))
    {
        cli_fixed1(fabsf(ccs->read_voltage - data->observed_sum_voltage), &whole, &decimal);
        snprintf(outline, CLI_LINESZ, "Abs charger/cell-sum delta: %d.%01d V (diagnostic; connection dependent)", whole, decimal);
        ret |= cli_printline(cli, outline);
    }
    if(charger_rx_fresh(ccs, now) && data->current_valid && isfinite(data->current))
    {
        cli_fixed1(fabsf(ccs->read_current - fabsf(data->current)), &whole, &decimal);
        snprintf(outline, CLI_LINESZ, "Abs charger/DHAB magnitude delta: %d.%01d A (diagnostic)", whole, decimal);
        ret |= cli_printline(cli, outline);
    }
#endif
    snprintf(outline, CLI_LINESZ,
             "Charger counts tx:%lu rx:%lu txfail:%lu last_tx:%d rx_age_ms:%lu",
             (unsigned long)ccs->tx_count,
             (unsigned long)ccs->rx_count,
             (unsigned long)ccs->tx_fail_count,
             (int)ccs->last_tx_status,
             (unsigned long)age_ms);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "Charger disable_mask:0x%04X cmd_period:%ums rx_timeout:%ums",
             ccs->disable_reason_mask,
             CHARGER_COMMAND_PERIOD_MS,
             CHARGER_RX_TIMEOUT_MS);
    ret |= cli_printline(cli, outline);

    snprintf(outline, CLI_LINESZ,
             "Charger CAN tx:0x%08lX rx:0x%08lX BYTE5/data[4] enable:%u disable:%u",
             (unsigned long)CCS_CANBUS_ID,
             (unsigned long)CHARGER_RX_ID,
             CHARGER_CMD_ENABLE,
             CHARGER_CMD_DISABLE);
    ret |= cli_printline(cli, outline);

    return ret;
}

int charger_power_control(int argc, char *argv[])
{
    if((argc == 2) && !strcmp(argv[1], "off"))
    {
        /* UART input normally takes the supervisor STOP bypass. Direct
         * dispatch also inhibits immediately and requests the same stop. */
        taskENTER_CRITICAL();
        data->bms_output_inhibit = true;
        data->charger_service_power_requested = false;
        data->charger_service_power_expires_tick = 0u;
        set_bms(false);
        cli->stop_requested = true;
        cli->report_cancel = true;
        cli->tx_discard_pending = true;
        cli->rx_head = cli->rx_tail = cli->rx_count = 0u;
        cli->msg_pending = false;
        taskEXIT_CRITICAL();
        return 0; /* Supervisor acknowledges STOP. */
    }
    if((argc == 1) || ((argc == 2) && !strcmp(argv[1], "status")))
        return cli_printline(cli, "Cart power override unavailable; use supervised state charge");
    return cli_result(CLI_RESULT_REFUSED, "REFUSED: cart power override removed");
}

int set_state(int argc, char *argv[])
{
    int ret = 0;

    if(argc == 1)
    {
        snprintf(outline, CLI_LINESZ, "AMS State: %s", ams_state_to_str(data->state));
        ret |= cli_printline(cli, outline);
        snprintf(outline, CLI_LINESZ,
                 "previous:%s reason:%s count:%lu last_tick:%lu transition:%d charger_shutdown:%d/%u",
                 ams_state_to_str(data->state_previous),
                 ams_state_transition_reason_str(data->state_transition_reason),
                 (unsigned long)data->state_transition_count,
                 (unsigned long)data->state_transition_last_tick,
                 data->state_transition_in_progress,
                 data->board.charger.shutdown_pending,
                 (unsigned)data->board.charger.shutdown_frames_remaining);
        ret |= cli_printline(cli, outline);
    }
    else if(argc == 2)
    {
#if !AMS_ENABLE_SERVICE_CLI
        return cli_service_action_refused("AMS state change");
#else
        state_t requested_state;

        if(!strcmp(argv[1], "charge"))
        {
#if AMS_VEHICLE_ONLY_BUILD
            cli_printline(cli,"REFUSED: non-charging vehicle project");return 1;
#endif
            requested_state = STATE_CHARGE;
        }
        else if(!strcmp(argv[1], "discharge"))
        {
#if AMS_CHARGER_ONLY_BUILD
            cli_printline(cli, "REFUSED: charger-only project; use state stop");
            return 1;
#else
            requested_state = STATE_DISCARGE;
#endif
        }
#if AMS_CHARGER_ONLY_BUILD || AMS_VEHICLE_ONLY_BUILD
        else if(!strcmp(argv[1], "stop"))
        {
            requested_state = STATE_START;
        }
#endif
        else
        {
            snprintf(outline, CLI_LINESZ, "ERROR: unrecognized state: %s", argv[1]);
            cli_printline(cli, outline);
            cli_printline(cli, "Usage: state [charge|stop]");
            return 1;
        }

        ams_state_transition_result_t transition_result;

        /* Publish the new policy and the in-progress gate atomically with the
         * BMS_OK drop.  The gate remains set across the synchronous ADBMS
         * cleanup, so the higher-priority supervisor cannot reassert BMS_OK
         * while bleed outputs are still being cleared. */
        taskENTER_CRITICAL();
        uint32_t transition_tick = osKernelGetTickCount();
#if AMS_BUILD_PROFILE == AMS_PROFILE_CHARGE_REVIEW
        data->charger_service_power_requested = false;
        data->charger_service_power_expires_tick = 0u;
#endif
        if(cli->stop_requested || cli->command_stop_count!=cli->stop_count)
        {
            taskEXIT_CRITICAL();
            return 1;
        }
#if AMS_BUILD_PROFILE == AMS_PROFILE_CHARGE_REVIEW
        if(requested_state == STATE_CHARGE && data->state != STATE_CHARGE &&
           !ams_charge_open_wire_entry_ready(data, transition_tick))
        {
            taskEXIT_CRITICAL();
            return cli_result(CLI_RESULT_REFUSED, AMS_CHARGE_REQUIRE_OPEN_WIRE ? "Charge refused: run spi owc in START; require PASS and fresh normal voltage scan within 60 s" : "Charge refused: voltage not valid/healthy");
        }
#endif
        set_bms(false);
        transition_result = ams_state_transition_begin(
            data,
            requested_state,
            AMS_STATE_TRANSITION_SERVICE_COMMAND,
            transition_tick);

        if((transition_result == AMS_STATE_TRANSITION_APPLIED) &&
           (requested_state == STATE_CHARGE))
        {
            /* A CLI state change must not fabricate charger freshness.  Force
             * the charge path to wait for a real charger status frame. */
            data->board.charger.last_rx_tick = 0u;
            data->board.charger.communication_fail = true;
#if AMS_BUILD_PROFILE == AMS_PROFILE_CHARGE_REVIEW
            data->board.charger.charge_ready_seen = false;
            data->charger_fault =
                charger_charge_air_inhibit(&data->board.charger, transition_tick);
#else
            data->charger_fault = true;
#endif
        }
        taskEXIT_CRITICAL();

        /* Waiting for the next periodic ADBMS scan leaves a window where
         * bleed resistors can remain active in the new state. */
        int clear_result = cli_clear_balance_recorded();

        taskENTER_CRITICAL();
        ams_state_transition_finish(data);
        taskEXIT_CRITICAL();

        if(transition_result == AMS_STATE_TRANSITION_REJECTED)
        {
            ret |= cli_printline(cli,
                                 "ERROR state transition rejected; reset required from NULL/ERROR state");
            return 1;
        }

        if(transition_result == AMS_STATE_TRANSITION_APPLIED)
        {
            ams_fault_log_event(AMS_FAULT_LOG_STATE_TRANSITION,
                                (uint16_t)data->state_transition_reason,
                                (((uint32_t)(uint16_t)data->state_previous) << 16u) |
                                    (uint32_t)(uint16_t)data->state,
                                data->state_transition_count);
        }

        if(clear_result != 0)
        {
            ret |= cli_printline(cli, "WARNING state changed with balance-clear write failure; BMS_OK held low");
        }

        snprintf(outline, CLI_LINESZ, "AMS State: %s", ams_state_to_str(data->state));
        ret |= cli_printline(cli, outline);

        /* State changes do not reach into the CAN HAL.  CAN start,
         * notifications and recovery remain owned by the CAN service, which
         * already records and retries transport failures. */
#endif
    }
    else
    {
        cli_printline(cli, "ERROR: too many arguments");
        cli_printline(cli, "Usage: state [charge|stop]");
        return 1;
    }

    return ret;
}
