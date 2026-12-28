/* Shared by app/tasks/canbus_task.c and the files in app/can/ only: measurement view, helpers and send functions.
 * Author: Mahad Faisal* (2026) */
#ifndef APP_CAN_CAN_FRAMES_INTERNAL_H_
#define APP_CAN_CAN_FRAMES_INTERNAL_H_

#include "app/app.h"
#include "config/ams_task_schedule.h"
#include "drivers/can/canbus.h"
#include "drivers/charger.h"

#define CAN_ECU_FAST_PERIOD_MS AMS_CAN_ECU_FAST_PERIOD_MS
#define CAN_CHARGER_DIV ((CHARGER_COMMAND_PERIOD_MS + CAN_ECU_FAST_PERIOD_MS - 1u) / CAN_ECU_FAST_PERIOD_MS)

typedef struct
{
    const ams_measurement_snapshot_t *snapshot;
    uint32_t measurement_sequence;
    uint16_t cell_usable_mask[NSMBS];
    uint32_t temp_usable_mask[NSMBS];
    bool voltage_valid;
    bool temperature_valid;
    bool current_valid;
    float pack_voltage_V;
    float current_A;
    uint16_t min_cell_mv;
    uint16_t max_cell_mv;
    int16_t min_temp_deci_c;
    int16_t max_temp_deci_c;
    int16_t avg_temp_deci_c;
    uint16_t usable_cell_count;
    uint16_t usable_temp_count;
    uint8_t min_cell_seg;
    uint8_t min_cell_index;
    uint8_t max_cell_seg;
    uint8_t max_cell_index;
    uint8_t min_temp_seg;
    uint8_t min_temp_index;
    uint8_t max_temp_seg;
    uint8_t max_temp_index;
} can_measurement_view_t;

/* can_frames_common.c */
bool can_temperature_fresh(const app_data_t *data);
HAL_StatusTypeDef canbus_send(canbus_device_t *canbus,
                              uint32_t ide,
                              uint32_t id,
                              const uint8_t payload[8]);
void canbus_saturating_increment(uint32_t *value);
void canbus_record_tx_class(uint32_t *attempt_count,
                            uint32_t *failure_count,
                            HAL_StatusTypeDef status);
uint16_t sat_u16_scaled(float x, float scale);
int16_t sat_i16_scaled(float x, float scale);
uint8_t sat_u8_u32(uint32_t x);

/* can_ecu_frames.c */
void can_measurement_view_build(const app_data_t *data,
                                const ams_measurement_snapshot_t *snapshot,
                                can_measurement_view_t *view);
HAL_StatusTypeDef send_ecu_compact_telemetry(canbus_device_t *canbus,
                                              const app_data_t *data,
                                              const can_measurement_view_t *view,
                                              uint8_t sequence);
HAL_StatusTypeDef send_ecu_power_bundle(canbus_device_t *canbus,
                                        const app_data_t *data,
                                        uint8_t sequence,
                                        uint32_t now_ms);
HAL_StatusTypeDef send_ecu_ams_phase(canbus_device_t *canbus,
                                      const app_data_t *data,
                                      const can_measurement_view_t *view,
                                      uint8_t phase);

/* can_log_frames.c */
void logger_put_u16(uint8_t payload[8], uint8_t offset, uint16_t value);
void logger_put_i16(uint8_t payload[8], uint8_t offset, int16_t value);
void logger_put_u32(uint8_t payload[8], uint8_t offset, uint32_t value);
HAL_StatusTypeDef send_logger_frame(canbus_device_t *canbus, uint32_t id, const uint8_t payload[8]);
HAL_StatusTypeDef canbus_publish_detail_snapshot(
    canbus_device_t *canbus,
    const app_data_t *data,
    const can_measurement_view_t *view,
    uint8_t snapshot_sequence,
    uint32_t publish_tick
#if AMS_ENABLE_TUNING_CAN
    , const ams_tuning_snapshot_t *tuning
#endif
    );
#if !AMS_CHARGER_ONLY_BUILD
/* can_log_health.c */
void canbus_send_cell_info(canbus_device_t *canbus,
                           const app_data_t *data,
                           uint8_t sequence);
#if AMS_VEHICLE_60S
void canbus_send_status_reason(canbus_device_t *canbus, app_data_t *data, uint32_t now);
void canbus_send_noise(canbus_device_t *canbus, const app_data_t *data);
void canbus_send_supply(canbus_device_t *canbus, const app_data_t *data, uint32_t now);
void canbus_send_run_stats(canbus_device_t *canbus, const app_data_t *data, uint32_t now);
void canbus_send_race_energy(canbus_device_t *canbus, const app_data_t *data, uint32_t now);
void canbus_send_rtos(canbus_device_t *canbus, const app_data_t *data, uint32_t now);
#if AMS_CURRENT_STREAM
void canbus_send_spectrum(canbus_device_t *canbus, const app_data_t *data);
void canbus_send_snapshot(canbus_device_t *canbus, uint32_t now);
#endif
/* now: since the start of the task. */
void canbus_send_crash(canbus_device_t *canbus, uint32_t now, uint32_t tick);
#endif
bool canbus_send_chip_reset(canbus_device_t *canbus,
                            const app_data_t *data,
                            uint8_t *sequence);
#endif
/* can_log_estimator.c */
HAL_StatusTypeDef send_estimator_status(canbus_device_t *canbus, const app_data_t *data);
HAL_StatusTypeDef send_estimator_voltage_compare(canbus_device_t *canbus, const app_data_t *data);
#if AMS_ENABLE_TUNING_CAN
HAL_StatusTypeDef send_tuning_ekf_slow(canbus_device_t *canbus, const ams_tuning_snapshot_t *snapshot);
bool canbus_copy_tuning_snapshot(app_data_t *data,
                                 ams_tuning_snapshot_t *out);
HAL_StatusTypeDef canbus_publish_tuning_fast(
    canbus_device_t *canbus,
    const ams_tuning_snapshot_t *tuning,
    bool include_sop,
    bool include_acquisition,
    uint32_t publish_tick);
void canbus_tuning_health_guard(app_data_t *data,
                                const canbus_device_t *canbus);
#endif

/* can_charger.c */
bool logger_disable_charge(const app_data_t *data, bool charger_hw_fault);
HAL_StatusTypeDef canbus_publish_charger_command(
    canbus_device_t *canbus,
    uint32_t request_id,
    uint16_t source_tag,
    uint16_t voltage10x,
    uint16_t current10x,
    bool disable);
HAL_StatusTypeDef canbus_run_periodic_charger_command(
    app_data_t *data,
    canbus_device_t *canbus,
    charger_t *ccs,
    uint16_t *charger_div,
    bool charger_shutdown_attempted,
    uint16_t voltage10x,
    uint16_t current10x);

#endif
