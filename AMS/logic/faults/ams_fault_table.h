/*
 * ams_fault_table.h
 * Author: Mahad Faisal* (2026)
 *
 * What the AMS does for each fault, and what keeps BMS_OK low. The ERROR task takes
 * it from here and has no lists of its own. Whether a fault is present is decided
 * where its flag is set. Any task may drop BMS_OK at once, only the ERROR task may
 * raise it.
 *
 * TEST_CAR(a, b): a in the normal build, b in the test car (AMS_TEST_RELAXED).
 */
#ifndef AMS_FAULT_TABLE_H
#define AMS_FAULT_TABLE_H

#include "config/ams_build_profile.h"

#if AMS_TEST_RELAXED
#define TEST_CAR(normal, test) test
#else
#define TEST_CAR(normal, test) normal
#endif
#if AMS_IMD_PWM_IGNORED
#define IMD_PWM(used) NO
#else
#define IMD_PWM(used) used
#endif
#if AMS_BUILD_PROFILE == AMS_PROFILE_VEHICLE
#define NOT_IN_CAR(other) NO
#else
#define NOT_IN_CAR(other) other
#endif

/* Reasons for BMS_OK low, in the order of the bits in the log and on CAN: add new
 * ones at the end. What makes them true is in error_task.c, and in the second table.
 *   test car, while driving with BMS_OK high:
 *   SAME   as in the normal build
 *   LATER  only after AMS_READING_LOSS_MAX_MS. Never later when a fault below says TRIP
 *   NEVER  the ECU cuts torque by itself */
#define AMS_BMS_BLOCK_TABLE(B) \
/*  reason         name in `bmsok why`    test car */ \
B(MODE,           "mode",                SAME)  /* the state does not allow BMS_OK */ \
B(TRANSITION,     "transition",          SAME)  \
B(CAN_RECOVERY,   "can_recovery",        NEVER) /* the messages the ECU needs do not go out */ \
B(CURRENT_POLICY, "current_policy",      SAME)  /* the current limits are not those of the state */ \
B(VOLTAGE,        "voltage",             LATER) \
B(VOLTAGE_FRESH,  "voltage_freshness",   SAME)  \
B(CURRENT,        "current",             LATER) \
B(CURRENT_FRESH,  "current_freshness",   SAME)  \
B(TEMP,           "temperature",         LATER) \
B(ADBMS,          "adbms",               LATER) /* cell chips */ \
B(BALANCE,        "balance_state",       LATER) /* balancing is not proven off */ \
B(HEARTBEAT,      "heartbeat",           SAME)  \
B(FUSE,           "fuse",                SAME)  \
B(CHARGER,        "charger",             SAME)  \
B(AIR_FEEDBACK,   "air_feedback",        SAME)  \
B(IMD,            "imd",                 SAME)  \
B(HARD_FAULT,     "hard_fault",          SAME)  \
B(WATCHDOG,       "watchdog",            SAME)  \
B(TEMP_STOP,      "temp_charge_stop",    SAME)  \
B(VOLTAGE_STOP,   "voltage_charge_stop", SAME)  \
B(CHARGE_DIAG,    "charge_diagnostic",   SAME)

/* kind    HARD   hard_fault: BMS_OK low        SOFT  soft_fault: shown and logged
 *         LATER  hard_fault, but not while the test car accepts missing readings
 * blocks  the reason for BMS_OK low that it gives, besides HARD_FAULT
 * TRIP    a real fault and not a missing reading: this reason is never LATER */
#define AMS_FAULT_TABLE(F) \
/*  flag in app_data_t                    kind                    blocks         TRIP */ \
F(fuse_fault,                           HARD,                   FUSE,          NO)      \
F(voltage_fault,                        HARD,                   VOLTAGE,       NO)      \
F(temp_fault,                           HARD,                   TEMP,          NO)      \
F(current_fault,                        NO,                     CURRENT,       NO)      \
F(adbms_diag_fault,                     TEST_CAR(HARD, LATER),  ADBMS,         NO)      \
F(charger_fault,                        HARD,                   CHARGER,       NO)      \
F(task_heartbeat_fault,                 HARD,                   HEARTBEAT,     NO)      \
F(imd_fault,                            IMD_PWM(HARD),          IMD_PWM(IMD),  NO)      \
F(can_busoff_hard_fault_latched,        HARD,                   NO,            NO)      \
F(current_overcurrent_fault,            HARD,                   NO,            CURRENT) \
F(current_fault_latched,                HARD,                   NO,            CURRENT) \
F(rtos_fault,                           HARD,                   NO,            NO)      \
F(rtos_stack_critical,                  HARD,                   NO,            NO)      \
F(overvoltage_fault,                    NO,                     NO,            VOLTAGE) \
F(undervoltage_fault,                   NO,                     NO,            VOLTAGE) \
F(voltage_fault_latched,                NO,                     NO,            VOLTAGE) \
F(overtemp_fault,                       NO,                     NO,            TEMP)    \
F(temp_fault_latched,                   NO,                     NO,            TEMP)    \
F(adbms_open_wire_fault,                NO,                     NO,            CHIPS)   \
F(adbms_open_wire_restore_fault,        NO,                     NO,            CHIPS)   \
F(adbms_balance_write_fault,            NO,                     NO,            CHIPS)   \
F(cli_fault,                            NOT_IN_CAR(SOFT),       NO,            NO)      /* an unplugged USB cable is not a car fault */ \
F(canbus_fault,                         SOFT,                   NO,            NO)      \
F(logger_heartbeat_fault,               SOFT,                   NO,            NO)      \
F(current_sensor_fault,                 SOFT,                   NO,            NO)      \
F(current_overcurrent_warning,          SOFT,                   NO,            NO)      \
F(current_overcurrent_pending,          SOFT,                   NO,            NO)      \
F(temp_warning,                         SOFT,                   NO,            NO)      \
F(temp_overtemp_pending,                SOFT,                   NO,            NO)      \
F(estimator.segment_soc_spread_warning, SOFT,                   NO,            NO)      \
F(stuck_thermistor.warning,             SOFT,                   NO,            NO)      \
F(fan_fault,                            SOFT,                   NO,            NO)      \
F(rtos_stack_warning,                   SOFT,                   NO,            NO)      \
F(rtos_heap_warning,                    SOFT,                   NO,            NO)
/* AIR feedback, where fitted, is a HARD fault too: error_task_air_feedback_fault(). */

/* ---- From here on nothing to change. ---- */
#define AMS_BLOCK_NUMBER(name, text, test) AMS_BLOCK_NUMBER_##name,
enum { AMS_BMS_BLOCK_TABLE(AMS_BLOCK_NUMBER) AMS_BMS_BLOCK_COUNT };
#define AMS_BLOCK_BIT(name, text, test) AMS_BMS_BLOCK_##name = 1u << AMS_BLOCK_NUMBER_##name,
enum
{
    AMS_BMS_BLOCK_TABLE(AMS_BLOCK_BIT)
    AMS_BMS_BLOCK_NO = 0u,
    AMS_BMS_BLOCK_CHIPS = AMS_BMS_BLOCK_ADBMS | AMS_BMS_BLOCK_BALANCE,
};
enum { AMS_IS_NO, AMS_IS_HARD, AMS_IS_SOFT, AMS_IS_LATER, AMS_IS_SAME, AMS_IS_NEVER };
#define AMS_BLOCK_LATER(name, text, test) (AMS_IS_##test == AMS_IS_LATER ? AMS_BMS_BLOCK_##name : 0u) |
#define AMS_BLOCK_NEVER(name, text, test) (AMS_IS_##test == AMS_IS_NEVER ? AMS_BMS_BLOCK_##name : 0u) |
enum
{
    AMS_BMS_BLOCKS_LATER = AMS_BMS_BLOCK_TABLE(AMS_BLOCK_LATER) 0u,
    AMS_BMS_BLOCKS_NEVER = AMS_BMS_BLOCK_TABLE(AMS_BLOCK_NEVER) 0u,
};

/* For a pointer `data` to app_data_t. TEST_CAR() and the others come first, then the names. */
#define AMS_ROW_IS(kind, what) AMS_ROW_IS2(kind, what)
#define AMS_ROW_IS2(kind, what) (AMS_IS_##kind == AMS_IS_##what)
#define AMS_ROW_BLOCK(reason) AMS_ROW_BLOCK2(reason)
#define AMS_ROW_BLOCK2(reason) AMS_BMS_BLOCK_##reason
#define AMS_ROW_HARD(flag, kind, blocks, trip)   (AMS_ROW_IS(kind, HARD) && data->flag) ||
#define AMS_ROW_LATER(flag, kind, blocks, trip)  (AMS_ROW_IS(kind, LATER) && data->flag) ||
#define AMS_ROW_SOFT(flag, kind, blocks, trip)   (AMS_ROW_IS(kind, SOFT) && data->flag) ||
#define AMS_ROW_BLOCKS(flag, kind, blocks, trip) (((AMS_ROW_BLOCK(blocks) != 0u) && data->flag) ? AMS_ROW_BLOCK(blocks) : 0u) |
#define AMS_ROW_TRIPS(flag, kind, blocks, trip)  (((AMS_ROW_BLOCK(trip) != 0u) && data->flag) ? AMS_ROW_BLOCK(trip) : 0u) |
#define AMS_ANY_HARD(data)  (AMS_FAULT_TABLE(AMS_ROW_HARD) false)
#define AMS_ANY_LATER(data) (AMS_FAULT_TABLE(AMS_ROW_LATER) false)
#define AMS_ANY_SOFT(data)  (AMS_FAULT_TABLE(AMS_ROW_SOFT) false)
#define AMS_FAULT_BLOCKS(data) ((uint32_t)(AMS_FAULT_TABLE(AMS_ROW_BLOCKS) 0u))
#define AMS_FAULT_TRIPS(data)  ((uint32_t)(AMS_FAULT_TABLE(AMS_ROW_TRIPS) 0u))

#endif
