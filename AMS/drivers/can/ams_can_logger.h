/*
 * ams_can_logger.h
 * Author: Mahad Faisal* (2026)
 *
 * Passive in-car AMS dashboard/logger CAN contract.
 *
 * These frames are intended for a read-only ESP32 dashboard/logger node. The
 * ESP32 must not be required for BMS_OK, charger control, ADBMS communication,
 * or any other safety output.
 */

#ifndef INC_EXT_DRIVERS_AMS_CAN_LOGGER_H_
#define INC_EXT_DRIVERS_AMS_CAN_LOGGER_H_

#include <stdint.h>

#include "shared/can/ams_ecu_messages.h"

#define AMS_LOGGER_PROTOCOL_VERSION       4u

/* Test/tuning telemetry is observational and is intentionally absent from a
 * 250-kbit/s image. AMS_ENABLE_TUNING_CAN is defined centrally in app.h so
 * the estimator producer and CAN consumer cannot diverge at compile time. */

#define AMS_TUNING_CAN_FAST_PERIOD_MS 100u
#define AMS_TUNING_CAN_SOP_PERIOD_MS  200u
#define AMS_TUNING_CAN_ACQ_PERIOD_MS 1000u

#define AMS_TUNING_SUPPRESS_PROTECTED_DEADLINE (1u << 0u)
#define AMS_TUNING_SUPPRESS_PROTECTED_LATENCY  (1u << 1u)
#define AMS_TUNING_SUPPRESS_PROTECTED_HAL      (1u << 2u)
#define AMS_TUNING_SUPPRESS_CAN_TASK_DEADLINE  (1u << 3u)
#define AMS_TUNING_SUPPRESS_BUS_HEALTH         (1u << 4u)
#define AMS_TUNING_SUPPRESS_BUILD_INTEGRITY    (1u << 5u)

#define AMS_LOGGER_SNAPSHOT_VERSION       2u
#define AMS_LOGGER_PHASE_BITS              3u
#define AMS_LOGGER_PHASE_MASK              0x07u
#define AMS_LOGGER_FRAGMENT_SEQ_MASK       0x1Fu

/* V4 detail fragments carry the low five snapshot-sequence bits in the upper
 * bits of byte 0 and the SMB/phase in the lower three bits. This allows the
 * ECU to associate out-of-order detail fragments with their snapshot without
 * sacrificing any voltage/temperature payload bytes. */
static inline uint8_t ams_logger_phase_tag(uint8_t sequence, uint8_t phase)
{
    return (uint8_t)(((sequence & AMS_LOGGER_FRAGMENT_SEQ_MASK) <<
                      AMS_LOGGER_PHASE_BITS) |
                     (phase & AMS_LOGGER_PHASE_MASK));
}
static inline uint8_t ams_logger_phase_from_tag(uint8_t tag)
{
    return (uint8_t)(tag & AMS_LOGGER_PHASE_MASK);
}
static inline uint8_t ams_logger_seq5_from_tag(uint8_t tag)
{
    return (uint8_t)((tag >> AMS_LOGGER_PHASE_BITS) &
                     AMS_LOGGER_FRAGMENT_SEQ_MASK);
}

#define AMS_LOGGER_TEMP_INVALID_DECI_C    ((uint16_t)0x8000u)

typedef enum
{
    AMS_LOGGER_HEARTBEAT_FLAG_BMS_OK = 0,
    AMS_LOGGER_HEARTBEAT_FLAG_AIR_STATE,
    AMS_LOGGER_HEARTBEAT_FLAG_IMD_OK,
    AMS_LOGGER_HEARTBEAT_FLAG_HARD_FAULT,
    AMS_LOGGER_HEARTBEAT_FLAG_SOFT_FAULT,
    AMS_LOGGER_HEARTBEAT_FLAG_CHARGER_FAULT,
    AMS_LOGGER_HEARTBEAT_FLAG_CANBUS_FAULT,
    AMS_LOGGER_HEARTBEAT_FLAG_BMS_OUTPUT_INHIBIT
} ams_logger_heartbeat_flag_t;

typedef enum
{
    AMS_LOGGER_VALID_FLAG_VOLTAGE_VALID = 0,
    AMS_LOGGER_VALID_FLAG_CURRENT_VALID,
    AMS_LOGGER_VALID_FLAG_TEMP_VALID,
    AMS_LOGGER_VALID_FLAG_VOLTAGE_READ_FAULT,
    AMS_LOGGER_VALID_FLAG_TEMP_READ_FAULT,
    AMS_LOGGER_VALID_FLAG_CURRENT_SENSOR_FAULT,
    AMS_LOGGER_VALID_FLAG_VOLTAGE_LATCHED,
    AMS_LOGGER_VALID_FLAG_TEMP_LATCHED
} ams_logger_valid_flag_t;

typedef enum
{
    AMS_LOGGER_CURRENT_FLAG_FAULT = 0,
    AMS_LOGGER_CURRENT_FLAG_SENSOR_FAULT,
    AMS_LOGGER_CURRENT_FLAG_WARNING,
    AMS_LOGGER_CURRENT_FLAG_PENDING,
    AMS_LOGGER_CURRENT_FLAG_CONFIRMED,
    AMS_LOGGER_CURRENT_FLAG_LATCHED,
    AMS_LOGGER_CURRENT_FLAG_FUSE_FAULT,
    AMS_LOGGER_CURRENT_FLAG_ESTIMATOR_FAULT
} ams_logger_current_flag_t;


typedef enum
{
    AMS_LOGGER_SAFETY_FLAG_PANIC_ACTIVE = 0,
    AMS_LOGGER_SAFETY_FLAG_BMS_OUTPUT_INHIBIT,
    AMS_LOGGER_SAFETY_FLAG_BALANCE_INHIBIT,
    AMS_LOGGER_SAFETY_FLAG_BMS_STATE,
    AMS_LOGGER_SAFETY_FLAG_HARD_FAULT,
    AMS_LOGGER_SAFETY_FLAG_TASK_HEARTBEAT_FAULT,
    AMS_LOGGER_SAFETY_FLAG_LOGGER_HEARTBEAT_FAULT
} ams_logger_safety_flag_t;

typedef enum
{
    AMS_LOGGER_WATCHDOG_FLAG_RUNTIME_ENABLED = 0,
    AMS_LOGGER_WATCHDOG_FLAG_HW_STARTED,
    AMS_LOGGER_WATCHDOG_FLAG_FEED_GATE_OK
} ams_logger_watchdog_flag_t;

typedef enum
{
    AMS_LOGGER_ADBMS_DIAG_FLAG_DIAG_FAULT = 0,
    AMS_LOGGER_ADBMS_DIAG_FLAG_CONFIG_FAULT,
    AMS_LOGGER_ADBMS_DIAG_FLAG_STATUS_FAULT,
    AMS_LOGGER_ADBMS_DIAG_FLAG_OPEN_WIRE_FAULT,
    AMS_LOGGER_ADBMS_DIAG_FLAG_SCAN_ACTIVE,
    AMS_LOGGER_ADBMS_DIAG_FLAG_HIL_REPLACE,
    AMS_LOGGER_ADBMS_DIAG_FLAG_BALANCE_WRITE_FAULT,
    AMS_LOGGER_ADBMS_DIAG_FLAG_VOLTAGE_DEGRADED
} ams_logger_adbms_diag_flag_t;


typedef enum
{
    AMS_LOGGER_TEMP_DIAG_FLAG_OPEN = 0,
    AMS_LOGGER_TEMP_DIAG_FLAG_SHORT,
    AMS_LOGGER_TEMP_DIAG_FLAG_JUMP,
    AMS_LOGGER_TEMP_DIAG_FLAG_RATE_RISE,
    AMS_LOGGER_TEMP_DIAG_FLAG_FILTER_VALID
} ams_logger_temp_diag_flag_t;

typedef enum
{
    AMS_LOGGER_FAN_DIAG_FLAG_FAN_ON = 0,
    AMS_LOGGER_FAN_DIAG_FLAG_DRIVER_FAULT,
    AMS_LOGGER_FAN_DIAG_FLAG_TEMP_INVALID,
    AMS_LOGGER_FAN_DIAG_FLAG_TEMP_FAULT,
    AMS_LOGGER_FAN_DIAG_FLAG_TEMP_FAN_MAX
} ams_logger_fan_diag_flag_t;

typedef enum
{
    AMS_LOGGER_VOLTAGE_DIAG_FLAG_JUMP = 0,
    AMS_LOGGER_VOLTAGE_DIAG_FLAG_STUCK
} ams_logger_voltage_diag_flag_t;

typedef enum
{
    AMS_LOGGER_RTOS_FLAG_FAULT = 0,
    AMS_LOGGER_RTOS_FLAG_STACK_WARN,
    AMS_LOGGER_RTOS_FLAG_HEAP_WARN,
    AMS_LOGGER_RTOS_FLAG_STACK_OVERFLOW,
    AMS_LOGGER_RTOS_FLAG_MALLOC_FAILED,
    AMS_LOGGER_RTOS_FLAG_ASSERT_FAILED,
    AMS_LOGGER_RTOS_FLAG_STACK_CRITICAL
} ams_logger_rtos_diag_flag_t;

typedef enum
{
    AMS_LOGGER_HIL_FLAG_MEAS_FRESH = 0,
    AMS_LOGGER_HIL_FLAG_TRUTH_FRESH,
    AMS_LOGGER_HIL_FLAG_SUMMARY_FRESH,
    /* The upper five bits of ADBMS_DIAG byte 7 remain useful in physical-SPI
     * builds and make degraded measurement authority unambiguous. */
    AMS_LOGGER_ADBMS_STATE_FLAG_TEMP_UNAVAILABLE,
    AMS_LOGGER_ADBMS_STATE_FLAG_SMB_READY,
    AMS_LOGGER_ADBMS_STATE_FLAG_LAST_VOLTAGE_SCAN_OK,
    AMS_LOGGER_ADBMS_STATE_FLAG_C_ONLY_MODE,
    AMS_LOGGER_ADBMS_STATE_FLAG_S_REDUNDANCY_FAULT
} ams_logger_hil_flag_t;


typedef enum
{
    AMS_LOGGER_CURRENT_ADC_FLAG_HIGH_FRESH = 0,
    AMS_LOGGER_CURRENT_ADC_FLAG_LOW_FRESH,
    AMS_LOGGER_CURRENT_ADC_FLAG_LAST_READ_OK,
    AMS_LOGGER_CURRENT_ADC_FLAG_CURRENT_VALID,
    AMS_LOGGER_CURRENT_ADC_FLAG_SENSOR_FAULT,
    AMS_LOGGER_CURRENT_ADC_FLAG_ZERO_CALIBRATED
} ams_logger_current_adc_flag_t;

typedef enum
{
    AMS_LOGGER_CHARGER_FLAG_HW_FAIL = 0,
    AMS_LOGGER_CHARGER_FLAG_OVERTEMP_FAIL,
    AMS_LOGGER_CHARGER_FLAG_INPUT_VOLT_FAIL,
    AMS_LOGGER_CHARGER_FLAG_VOLTAGE_SENSE_FAIL,
    AMS_LOGGER_CHARGER_FLAG_COMM_FAIL,
    AMS_LOGGER_CHARGER_FLAG_TEMP_CHARGE_STOP,
    AMS_LOGGER_CHARGER_FLAG_VOLTAGE_CHARGE_STOP,
    AMS_LOGGER_CHARGER_FLAG_DISABLE_CHARGE
} ams_logger_charger_flag_t;

#endif /* INC_EXT_DRIVERS_AMS_CAN_LOGGER_H_ */
