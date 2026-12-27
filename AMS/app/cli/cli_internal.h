/* Shared by app/tasks/cli_task.c and the files in app/cli/ only: task state, helpers and command handlers.
 * Author: Mahad Faisal* (2026) */
#ifndef APP_CLI_CLI_INTERNAL_H_
#define APP_CLI_CLI_INTERNAL_H_

#include "app/app.h"
#include "drivers/cell_monitor/cell_debug.h"
#include "app/cli.h"

/* cli_task.c */
extern char outline[CLI_LINESZ];
extern app_data_t *data;
extern cli_device_t *cli;

/* cli_common.c */
int cli_result(int result, const char *message);
int cli_hardware_outcome(HAL_StatusTypeDef status);
void cli_spi_report_begin(void);
int cli_spi_report_finish(int result);
int cli_service_action_refused(const char *action);
const char *ams_state_to_str(state_t state);
uint8_t smb_ic_count(const adbms6830_driver_t *smb);
bool cli_parse_int_range(const char *arg, int min_value, int max_value, int *value_out);
int cli_scaled_int(float value, int scale);
void cli_fixed1(float value, int *whole, int *decimal);
void cli_fixed3(float value, int *whole, int *decimal);
const char *cli_hal_status_str(HAL_StatusTypeDef status);
/* The results of the cell monitor library have the same names and numbers. */
_Static_assert((int)CELL_OK == (int)HAL_OK && (int)CELL_ERROR == (int)HAL_ERROR &&
               (int)CELL_BUSY == (int)HAL_BUSY && (int)CELL_TIMEOUT == (int)HAL_TIMEOUT,
               "cell_result_t and HAL_StatusTypeDef");
static inline HAL_StatusTypeDef cli_from_cell(cell_result_t result)
{
    return (HAL_StatusTypeDef)result;
}
#define cli_cell_result_str(result) cli_hal_status_str(cli_from_cell(result))
const char *cli_spi_polarity_str(uint32_t polarity);
const char *cli_spi_phase_str(uint32_t phase);
int cli_print_hex_preview(const char *label, const uint8_t *buf, uint16_t len);
void cli_microvolts_mv_string(int32_t microvolts,
                                 char *buffer,
                                 size_t buffer_size);
bool cli_adbms_refuse_active_scan(const char *name);
bool cli_parse_adbms_string(const char *arg, adbms_string *string_out);
const char *cli_adbms_string_str(adbms_string string);
bool cli_parse_scope_repeat(const char *arg, uint16_t *repeat_out);
bool cli_parse_u16_range(const char *arg, uint16_t minimum,
                         uint16_t maximum, uint16_t *value_out);
const char *cli_voltage_mode_str(void);
bool cli_service_inhibited(void);

/* cli_status.c */
int get_status(int argc, char *argv[]);
int get_faults(int argc, char *argv[]);
int get_version(int argc, char *argv[]);
int get_shutdown_log(int argc, char *argv[]);
int bmsok_control(int argc, char *argv[]);
int cause_fault(int argc, char *argv[]);

/* cli_bringup.c */
int get_bringup(int argc, char *argv[]);

/* cli_cells.c */
int cli_clear_balance_recorded(void);
int cli_spi_health(void);
int get_voltage(int argc,char *argv[]);
int get_temperature(int argc,char *argv[]);
int balance_control(int argc, char *argv[]);

/* cli_temps.c */
bool cli_raw_temp_to_values(int16_t raw, float *voltage_out, float *temp_out);
int cli_print_stuck_thermistor(void);
int get_temperature_sensor(int argc, char *argv[]);
int get_temp_bus_debug(int argc, char *argv[]);
int cli_run_temperature_emulator(int argc, char *argv[]);

/* cli_spi.c */
int get_spi_debug(int argc, char *argv[]);

/* cli_spi_pins.c */
int cli_print_adbms_pin_report(const adbms6830_driver_t *smb);
int cli_print_onboard_6822(const adbms6830_driver_t *smb);
int cli_handle_spi_candidate_pins(int argc, char *argv[], SPI_HandleTypeDef *handle);
int cli_handle_spi_cs(int argc, char *argv[], adbms6830_driver_t *smb);

/* cli_adbms.c */
extern adbms_string cli_adbms_scope_default_string;
extern adbms6830_scope_mode_t cli_adbms_scope_default_mode;
extern uint16_t cli_adbms_scope_default_repeat;
extern uint8_t cli_adbms_scope_preset_index;
void cli_adbms_scope_apply_preset(uint8_t preset);
int cli_print_adbms_scope_preset(void);
int cli_print_adbms_fault_classes(const app_data_t *app);
int cli_print_adbms_lifecycle(const app_data_t *app);
int cli_print_adbms_ages(const app_data_t *app);
int cli_print_adbms_authority(const app_data_t *app);
int cli_print_adbms_events(void);
int cli_print_adbms_lockdiag(const app_data_t *app);
int cli_handle_adbms_injection(int argc, char *argv[]);
int cli_scope_bounded(int argc, char *argv[]);

/* cli_adc.c */
int cli_print_sadc_dump(adbms6830_driver_t *smb,
                         cell_result_t capture_status);
int cli_print_cadc_dump(adbms6830_driver_t *smb,
                         cell_result_t capture_status);
int cli_run_cadc_soak(adbms6830_driver_t *smb, uint16_t repeat_count);
int cli_handle_mapcheck(adbms6830_driver_t *smb, int argc, char *argv[]);
int cli_run_cadc_stream(int argc, char *argv[]);

/* cli_apm.c */
int get_apm_debug(int argc, char *argv[]);

/* cli_current.c */
int get_current(int argc, char *argv[]);
int get_estimator_diag(int argc, char *argv[]);
int get_power_diag(int argc, char *argv[]);

/* cli_can.c */
int get_can_diag(int argc, char *argv[]);
int get_uart_diag(int argc, char *argv[]);

/* cli_system.c */
int get_fan_diag(int argc, char *argv[]);
int recorder_control(int argc, char *argv[]);
int get_imd_diag(int argc, char *argv[]);
int get_air_diag(int argc, char *argv[]);
int watchdog_control(int argc, char *argv[]);
int get_perf_diag(int argc, char *argv[]);
int get_rtos_diag(int argc, char *argv[]);

/* cli_charger.c */
#if AMS_BUILD_PROFILE == AMS_PROFILE_CHARGE_REVIEW
int set_charge_output(int argc, char *argv[]);
#endif
int get_charger(int argc, char *argv[]);
int charger_power_control(int argc, char *argv[]);
int set_state(int argc, char *argv[]);

#endif
