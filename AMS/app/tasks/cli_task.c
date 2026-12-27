#include "app/update/can_dfu_app.h"
#include <math.h>
#include "shared/diag/task_wait.h"
/**
* @file cli_task.c
* @author Mahad Faisal* (current implementation, 2026)
* @note First version by Cole Bardin (cab572@drexel.edu)
* @brief
* @version 0.1
* @date 2023-10-24
*
* @copyright Copyright (c) 2023
*
*/

#include "app/tasks/cli_task.h"
#include "app/cli/cli_internal.h"
#include <stdio.h>
#include <string.h>

/**
* @brief Actual CLI task function
*
* @param arg App_data struct pointer converted to void pointer
*/
void cli_task_fn(void *arg);
static StaticTask_t cli_task_tcb;
static StackType_t cli_task_stack[AMS_STACK_CLI_WORDS];
static TaskHandle_t cli_task_handle = NULL;

int cli_handle_cmd(int argc, char *argv[]);
int cmd_not_found(int argc, char *argv[]);
int help(int argc, char *argv[]);
static int dfu_command(int argc, char *argv[]);

char outline[CLI_LINESZ];
app_data_t *data;
cli_device_t *cli;

static const char *cli_result_name(int result)
{
    switch(result)
    {
        case 0: return "OK";
        case CLI_RESULT_REFUSED: return "REFUSED";
        case CLI_RESULT_BUSY: return "BUSY";
        case CLI_RESULT_BAD_ARGS: return "BAD_ARGS";
        case CLI_RESULT_NOT_FOUND: return "NOT_FOUND";
        case CLI_RESULT_UNAVAILABLE: return "UNAVAILABLE";
        case CLI_RESULT_TRUNCATED: return "TRUNCATED";
        case CLI_RESULT_HW_ERROR: return "HW_ERROR";
        default: return "ERROR";
    }
}

command_t cmds[] =
{
	{"help", &help, "print help menu"},
	{"status", &get_status, "compact bring-up status banner"},
	{"fault", &get_faults, "gets the faults of the system"},
	{"ver", &get_version, "gets the firmware version"},
	{"dfu", &dfu_command, "update over this USB port (Tools/flash/derflash.py): dfu [id]"},
	{"volt", &get_voltage, "snapshot summary: volt [detail <SMB index>|raw]"},
	{"temp", &get_temperature, "snapshot summary: temp [detail <SMB index>|raw]"},
	{"tempsns", &get_temperature_sensor, "one explicit mux attempt: tempsns <ic> <sensor 0-23>"},
	{"tempbus", &get_temp_bus_debug, "temperature bus debug: tempbus [idle|scan]"},
#if AMS_ENABLE_FAN_TASK
	{"fan", &get_fan_diag, "fan control telemetry: fan"},
#endif
	{"current", &get_current, "gets current sensor raw counts/voltages/status"},
	{"imd", &get_imd_diag, "IMD telemetry: imd [status]"},
	{"air", &get_air_diag, "RTM/AIR inputs, read only: air [status]"},
		{"estimator", &get_estimator_diag, "estimator timing and advisory R0/SoH confidence"},
		{"power", &get_power_diag, "predictive SoP/SoH limits, bindings and freshness"},
	{"charger", &get_charger, "charger CAN status: charger [watch [seconds]]"},
#if AMS_BUILD_PROFILE == AMS_PROFILE_CHARGE_REVIEW
	{"charge", &set_charge_output, "charge output [status|enable|disable]"},
#endif
	{"shutdown", &get_shutdown_log, "shutdown history: shutdown log [count]"},
	{"can", &get_can_diag, "CAN diagnostics: can [diag|recover]"},
	{"wdg", &watchdog_control, "watchdog diagnostics/control: wdg [status|enable]"},
	{"perf", &get_perf_diag, "passive task cycles/IRQ/unblock latency: perf [clear]"},
	{"rtos", &get_rtos_diag, "RTOS stack/heap diagnostics: rtos"},
	{"uart", &get_uart_diag, "CLI UART diagnostics/recovery: uart [status|recover|clear]"},
	{"recorder", &recorder_control, "flight recorder: recorder [status|header|dump [n]|previous [n]|clear|trigger-test]"},
	{"spi", &get_spi_debug, "ADBMS6830 diagnostics: spi help"},
#if AMS_ENABLE_APM_2950
	{"apm", &get_apm_debug, "ADBMS2950 diagnostics: apm help"},
#endif
	{"bringup", &get_bringup, "bench bring-up summaries: bringup [help|board|adbms6830|apm2950|charger-lv|charger-battery|ready|snapshot|evidence]"},
	{"bmsok", &bmsok_control, "BMS_OK control: bmsok [status|why|release|inhibit]"},
	{"chargerpower", &charger_power_control, "cart power unavailable: chargerpower [status|off]"},
	{"balance", &balance_control, "balancing control: balance [status|shadow|inhibit|release|clear]"},
	{"state", &set_state, "charger CAN state [charge|stop]; pack charging inhibited"},
	{"cause_fault", &cause_fault, "cause BMS fault for tech"},
};

TaskHandle_t cli_task_start(app_data_t *data)
{
    if(data == NULL)
    {
        return NULL;
    }

    if(cli_task_handle == NULL)
    {
        cli_task_handle = xTaskCreateStatic(cli_task_fn,
                                            "CLI task",
                                            AMS_STACK_CLI_WORDS,
                                            (void *)data,
                                            CLI_PRIO,
                                            cli_task_stack,
                                            &cli_task_tcb);
    }

    return cli_task_handle;
}

void cli_task_fn(void *arg)
{
    data = (app_data_t *)arg;
    if(data == NULL)
    {
        vTaskDelete(NULL);
        return;
    }

    cli_device_t *local_cli = &data->board.cli;
    cli = local_cli;

    char buf[CLI_LINESZ] = {0};
    char *tokens[MAXTOKS];
    int n;
    int ret = 0;

    snprintf(outline, CLI_LINESZ, "~~~~~~~~~~ DER AMS FW V%d.%d.%d ~~~~~~~~~~", VER_MAJOR, VER_MINOR, VER_BUG);
	cli_printline(local_cli, outline);
    snprintf(outline, CLI_LINESZ,
             "Build:%s estimator_topology:%u service_cli:%d hil_can:%d APM2950:%d inhibit:%d",
             AMS_BUILD_PROFILE_NAME,
             AMS_ESTIMATOR_DEFAULT_TOPOLOGY,
             AMS_ENABLE_SERVICE_CLI,
             AMS_ENABLE_HIL_CAN,
             AMS_ENABLE_APM_2950,
             data->bms_output_inhibit);
    cli_printline(local_cli, outline);
    if(AMS_ENABLE_BENCH_PASSIVE_RING_ESTIMATOR)
    {
        cli_printline(local_cli,
            "PASSIVE RING OBSERVER: open-ring zero-current/25C fallback; SoH/SoP authority disabled");
    }
    snprintf(outline, CLI_LINESZ, "Topology SMBs:%u physical:%u path:%s scan:%uHz CLI_prio:%u",
             (unsigned)NSMBS, (unsigned)ACCUMULATOR_PHYSICAL_CHAIN_COUNT,
             ACCUMULATOR_SMB_STRING == STRING_A ? "A/J1" : "B/J2",
             (unsigned)ADBMS_FREQ, (unsigned)CLI_PRIO);
    cli_printline(local_cli, outline);
    /* Keep provenance fields on bounded independent lines.  Revision strings
     * are build inputs and may grow; combining all of them in one 128-byte CLI
     * buffer silently truncated exactly the metadata needed to identify a
     * flashed image. */
    snprintf(outline, CLI_LINESZ,
             "Manifest schema:%u commit:%s",
             (unsigned)AMS_BUILD_MANIFEST_SCHEMA,
             AMS_BUILD_GIT_COMMIT);
    cli_printline(local_cli, outline);
    snprintf(outline, CLI_LINESZ,
             "Manifest current:%s CAN:%s",
             AMS_CURRENT_CALIBRATION_REVISION,
             AMS_CAN_CONTRACT_REVISION);
    cli_printline(local_cli, outline);
    snprintf(outline, CLI_LINESZ,
             "Manifest thresholds:%s estimator:%s",
             AMS_THRESHOLD_REVISION,
             AMS_ESTIMATOR_MODEL_REVISION);
    cli_printline(local_cli, outline);
    cli_printline(local_cli, "ADBMS6822 SPI6 expected: mode3 CPOL HIGH CPHA 2EDGE");
    if(AMS_SPI_LINK_DIAGNOSTIC_ONLY)
    {
        cli_printline(local_cli, "SPI LINK ONLY LV: scan off; BMS_OK inhibited; SMB on CS_B");
    }
	cli_printline(local_cli, "Type 'help' for list of commands");

    uint32_t last_transport_failures=0u;
	for(;;)
	{

        /* Self-heal USART3 RX if an overrun, debugger halt, transient power
         * disturbance, or failed HAL re-arm left reception disabled. */
        (void)cli_uart_service_rx(local_cli);
        uint32_t failures=local_cli->transport_failures;
        if(failures!=last_transport_failures)data->cli_fault=true;
        last_transport_failures=failures;

        taskENTER_CRITICAL();
        bool acknowledge_stop=local_cli->stop_ack_pending &&
            !local_cli->tx_discard_pending && !local_cli->stop_requested;
        uint32_t stop_to_ack=local_cli->stop_count;
        if(acknowledge_stop)
        {
            local_cli->report_cancel=false;
        }
        taskEXIT_CRITICAL();
        if(acknowledge_stop &&
           cli_printline(local_cli,"\r\nSTOP applied; BMS_OK inhibited; queued commands discarded")==HAL_OK)
        {
            taskENTER_CRITICAL();
            if(local_cli->stop_count==stop_to_ack && !local_cli->stop_requested)
                local_cli->stop_ack_pending=false;
            taskEXIT_CRITICAL();
        }
        bool have_line=false;
        if(!local_cli->stop_requested)
        {
            taskENTER_CRITICAL();
            have_line=local_cli->msg_pending && cli_take_line(local_cli,buf);
#if AMS_CAN_BOOT
            local_cli->can_session=!have_line && can_link_take_line(buf);
            have_line=have_line || local_cli->can_session;
#endif
            if(have_line)
            {
                local_cli->report_cancel=false;
                local_cli->command_stop_count=local_cli->stop_count;
            }
			taskEXIT_CRITICAL();
        }
		if(have_line)
		{
            int accepted=cli_printline(local_cli,"\r\nCMD accepted");
            if(accepted==HAL_OK)
            {
                /* A bounded echo also makes opposing host/manual activity
                 * visible without replacing the existing framing markers. */
                snprintf(outline,CLI_LINESZ,"CMD input:%.110s",buf);
                accepted=cli_printline(local_cli,outline);
            }
            n = tokenize(buf, tokens, MAXTOKS, " \t");
            uint32_t command_start=osKernelGetTickCount();
			ret = cli_handle_cmd(n, tokens);
            local_cli->command_last_ms=osKernelGetTickCount()-command_start;
            if(local_cli->command_last_ms>local_cli->command_max_ms)
                local_cli->command_max_ms=local_cli->command_last_ms;
            snprintf(outline,CLI_LINESZ,"CMD outcome:%s",cli_result_name(ret));
            int outcome=cli_printline(local_cli,outline);
            snprintf(outline,CLI_LINESZ,"CMD done rc:%d",ret);
            int complete=cli_printline(local_cli,outline);
            uint32_t after=local_cli->transport_failures;
            if(after!=last_transport_failures)data->cli_fault=true;
            else if(accepted==HAL_OK && outcome==HAL_OK && complete==HAL_OK)data->cli_fault=false;
            last_transport_failures=after;
            local_cli->can_session=false;
		}
		else
		{
            /* Until a line, a UART error or an applied STOP wakes it. Another line may wait
             * already, so this comes only after a pass without one. */
            const bool busy=local_cli->stop_requested || local_cli->stop_ack_pending ||
                local_cli->tx_used!=0u;
            (void)task_wait_wake(pdMS_TO_TICKS(busy ? (1000u / CLI_FREQ) : CLI_IDLE_MS));
		}
	}
}

static int dfu_command(int argc, char *argv[])
{
    return can_dfu_cli(data, argc, argv);
}

/* Read-only vehicle build: nothing typed may change the car. `dfu` stays, and
 * refuses by itself while the pack carries current. */
static bool cli_blocked_read_only(int argc, char *argv[])
{
    if((AMS_BUILD_PROFILE == AMS_PROFILE_VEHICLE) && !AMS_ENABLE_SERVICE_CLI)
    {
        static const char *const verbs[] = {"inhibit", "disable", "enable", "release", "clear",
            "recover", "stop", "off", "charge", "discharge", "scan", "trigger-test"};
        if(!strcmp(argv[0], "tempsns") || !strcmp(argv[0], "cause_fault"))
        {
            return true;
        }
        for(size_t i = 0u; (argc >= 2) && (i < (sizeof(verbs) / sizeof(verbs[0]))); i++)
        {
            if(!strcmp(argv[1], verbs[i]))
            {
                return true;
            }
        }
    }
    else
    {
        (void)argc; (void)argv;
    }
    return false;
}

/* With the car powered, commands that take the cell-measurement bus can make
 * BMS_OK drop. Allow them only while the pack carries no real current. The
 * `spi` service actions already demand `bmsok inhibit`. */
static bool cli_disturbs_measurement(int argc, char *argv[])
{
#if (AMS_BUILD_PROFILE == AMS_PROFILE_VEHICLE) && AMS_ENABLE_SERVICE_CLI
    const bool takes_bus = !strcmp(argv[0], "tempsns") ||
        (!strcmp(argv[0], "tempbus") && (argc >= 2) && !strcmp(argv[1], "scan")) ||
        (!strcmp(argv[0], "apm") && (argc >= 2) && strcmp(argv[1], "help") &&
         strcmp(argv[1], "status")) ||
        (!strcmp(argv[0], "balance") && (argc >= 2) && strcmp(argv[1], "status") &&
         strcmp(argv[1], "shadow")) ||
        (!strcmp(argv[0], "state") && (argc >= 2) && strcmp(argv[1], "stop"));
    return takes_bus && !cli_service_inhibited() &&
           (!data->current_valid || (fabsf(data->current) > 5.0f));
#else
    (void)argc; (void)argv;
    return false;
#endif
}

int cli_handle_cmd(int argc, char *argv[])
{
	int i;
	int ret = 0;
	bool cmd_found = false;
	int num_cmds = sizeof(cmds) / sizeof(command_t);

    if((argc <= 0) || (argv[0] == NULL))
    {
        return CLI_RESULT_BAD_ARGS;
    }
    if(cli_blocked_read_only(argc, argv))
    {
        return cli_result(CLI_RESULT_REFUSED, "REFUSED: this build's CLI is read-only");
    }
    if(cli_disturbs_measurement(argc, argv))
    {
        return cli_result(CLI_RESULT_REFUSED,
            "REFUSED: could open the AIRs while pack current is above 5 A or unknown");
    }

	for(i = 0; i < num_cmds; i++)
	{
		if(!strncmp(cmds[i].name, argv[0], CLI_LINESZ))
		{
			ret = cmds[i].func(argc, argv);
			cli->msg_valid++;
			cmd_found = true;
			break;
		}
	}
	if(!cmd_found) return cmd_not_found(argc, argv);
	cli->ret = ret;
	return ret;
}

int cmd_not_found(int argc, char *argv[])
{
	int ret = 0;
	snprintf(outline, CLI_LINESZ, "Command not found: \'%s\'", argv[0]);
	ret |= cli_printline(cli, outline);
	ret |= cli_printline(cli, "Type 'help' for list of commands");
	return ret == HAL_OK ? CLI_RESULT_NOT_FOUND : ret;
}

int help(int argc, char *argv[])
{
	int num_cmds;
	int i;
	int ret = 0;

	ret |= cli_printline(cli, "---------- Help Menu ----------");
	num_cmds = sizeof(cmds) / sizeof(command_t);
	for(i = 0; i < num_cmds; i++)
	{
		snprintf(outline, CLI_LINESZ, "%s - %s", cmds[i].name, cmds[i].desc);
		ret |= cli_printline(cli, outline);
	}
	return ret;
}
