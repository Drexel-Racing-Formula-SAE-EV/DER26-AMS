/*
 * app.h
 *
 *  Created on: Jan 29, 2024
 *      Author: Mahad Faisal* (current implementation, 2026)
 *      First version by: Cole Bardin
 */

#ifndef INC_APP_H_
#define INC_APP_H_

#include <stdbool.h>
#include <stdint.h>

#include "config/ams_build_profile.h"
#include "stm32f7xx_hal.h"
#include "main.h"
#include "app/board.h"
#include "drivers/call_stack.h"
#include "drivers/late_timer.h"
#include "drivers/lock_wait.h"
#include "drivers/timeline.h"
#include "app/update/timeline_flash.h"
#include "logic/current/noise_spectrum.h"
#include "logic/cells/accumulator.h"
#include "logic/estimator/ams_soc_ekf.h"
#include "logic/current/current_fault.h"
#include "logic/cells/voltage_fault.h"
#include "logic/cells/temperature_fault.h"
#include "logic/contactors/air_monitor.h"
#include "logic/current/main_fuse_monitor.h"
#include "logic/cells/ams_cell_info.h"
#include "logic/cells/parallel_connection_observer.h"
#include "logic/cells/stuck_thermistor.h"
#include "logic/faults/ams_safety.h"
#include "logic/faults/ams_problem_log.h"
#include "app/diagnostics/ams_tuning_telemetry.h"
#include "logic/cells/ams_measurement.h"
#include "logic/estimator/ams_thermal_observer.h"
#include "app/diagnostics/ams_flight_recorder.h"
#include "app/diagnostics/ams_runtime_manifest.h"
#include "logic/power_limit/ams_power_state.h"

#define VER_MAJOR AMS_VERSION_MAJOR
#define VER_MINOR AMS_VERSION_MINOR
#define VER_BUG   AMS_VERSION_PATCH

/* DER26-CAN-V4 nominal vehicle bitrate. The asynchronous scheduler must remain
 * safety-correct at 250 kbps; 1 Mbit/s is the DER26 vehicle configuration. The
 * STM32F767 clock tree derives CAN1 from the 54-MHz HSE/PLL path. */
#ifndef DER26_CAN_BITRATE_KBPS
#define DER26_CAN_BITRATE_KBPS 250u
#endif

/* Tuning/validation telemetry is a system-wide build feature used by both
 * the estimator producer and CAN consumer. Keep the definition here rather
 * than in a CAN-only header so all translation units compile the same path. */
#ifndef AMS_ENABLE_TUNING_CAN
#define AMS_ENABLE_TUNING_CAN \
    ((DER26_CAN_BITRATE_KBPS == 1000u) || (DER26_CAN_BITRATE_KBPS == 500u))
#endif
#if (AMS_ENABLE_TUNING_CAN != 0) && (AMS_ENABLE_TUNING_CAN != 1)
#error "AMS_ENABLE_TUNING_CAN must be 0 or 1"
#endif
#if (DER26_CAN_BITRATE_KBPS == 250u) && AMS_ENABLE_TUNING_CAN
#error "AMS tuning CAN is prohibited at 250 kbit/s"
#endif

#if DER26_CAN_BITRATE_KBPS == 1000u
#define DER26_CAN_PRESCALER 3u
#elif DER26_CAN_BITRATE_KBPS == 500u
#define DER26_CAN_PRESCALER 6u
#elif DER26_CAN_BITRATE_KBPS == 250u
#define DER26_CAN_PRESCALER 12u
#else
#error "DER26 CAN supports only 250, 500, or 1000 kbps timing"
#endif
#define DER26_CAN_SJW CAN_SJW_2TQ
#define DER26_CAN_BS1 CAN_BS1_15TQ
#define DER26_CAN_BS2 CAN_BS2_2TQ
#define DER26_CAN_CONTRACT_NAME "DER26-CAN-V4"


#define AMS_BUILD_MANIFEST_MAGIC 0x414D5342u /* 'AMSB' */
#define AMS_BUILD_MANIFEST_SCHEMA 7u

#define AMS_BUILD_FEATURE_HIL_CAN      (1u << 0u)
#define AMS_BUILD_FEATURE_HIL_ADBMS    (1u << 1u)
#define AMS_BUILD_FEATURE_SERVICE_CLI  (1u << 2u)
#define AMS_BUILD_FEATURE_IMD          (1u << 3u)
#define AMS_BUILD_FEATURE_IWDG         (1u << 4u)
#define AMS_BUILD_FEATURE_AIR_AUX      (1u << 5u)
#define AMS_BUILD_FEATURE_APM_2950     (1u << 6u)
#define AMS_BUILD_FEATURE_HW_BRINGUP   (1u << 7u)
#define AMS_BUILD_FEATURE_MISSION_CAN  (1u << 8u)
#define AMS_BUILD_FEATURE_FUSE_MODEL   (1u << 9u)
#define AMS_BUILD_FEATURE_CLI          (1u << 10u)
#define AMS_BUILD_FEATURE_FLIGHT_RECORDER (1u << 11u)

#define AMS_BUILD_FEATURE_FLAGS_VALUE ( \
    (AMS_ENABLE_HIL_CAN ? AMS_BUILD_FEATURE_HIL_CAN : 0u) | \
    (AMS_HIL_REPLACE_ADBMS ? AMS_BUILD_FEATURE_HIL_ADBMS : 0u) | \
    (AMS_ENABLE_SERVICE_CLI ? AMS_BUILD_FEATURE_SERVICE_CLI : 0u) | \
    (AMS_ENABLE_IMD ? AMS_BUILD_FEATURE_IMD : 0u) | \
    (AMS_ENABLE_IWDG ? AMS_BUILD_FEATURE_IWDG : 0u) | \
    (AMS_ENABLE_AIR_AUX_FEEDBACK ? AMS_BUILD_FEATURE_AIR_AUX : 0u) | \
    (AMS_ENABLE_APM_2950 ? AMS_BUILD_FEATURE_APM_2950 : 0u) | \
    (AMS_HW_BRINGUP ? AMS_BUILD_FEATURE_HW_BRINGUP : 0u) | \
    (AMS_ENABLE_MISSION_CAN ? AMS_BUILD_FEATURE_MISSION_CAN : 0u) | \
    (AMS_FUSE_MODEL_VALIDATED ? AMS_BUILD_FEATURE_FUSE_MODEL : 0u) | \
    (AMS_ENABLE_CLI ? AMS_BUILD_FEATURE_CLI : 0u) | \
    (AMS_ENABLE_FLIGHT_RECORDER ? AMS_BUILD_FEATURE_FLIGHT_RECORDER : 0u))

#ifndef AMS_HW_BRINGUP
#define AMS_HW_BRINGUP 0
#endif

#ifndef AMS_HW_BRINGUP_BMS_OK_RELEASED_DEFAULT
#define AMS_HW_BRINGUP_BMS_OK_RELEASED_DEFAULT 0
#endif

#ifndef AMS_HW_BRINGUP_BALANCE_INHIBIT_DEFAULT
#define AMS_HW_BRINGUP_BALANCE_INHIBIT_DEFAULT \
    (AMS_HW_BRINGUP || AMS_PROFILE_BALANCE_INHIBIT_DEFAULT)
#endif

#ifndef AMS_HIL_REPLACE_ADBMS
#define AMS_HIL_REPLACE_ADBMS 0
#endif

/* HIL CAN injection is excluded from normal/production firmware unless an
 * explicit HIL build enables it.  This prevents standard CAN frames from
 * overwriting authoritative accumulator measurements in vehicle firmware. */
#ifndef AMS_ENABLE_HIL_CAN
#define AMS_ENABLE_HIL_CAN 0
#endif

/* Service CLI actions are disabled in normal/production firmware.  The
 * dedicated hardware-bring-up profile enables them by default, and a build
 * may still override this macro explicitly when required on a controlled
 * bench. */
#ifndef AMS_ENABLE_SERVICE_CLI
#define AMS_ENABLE_SERVICE_CLI AMS_HW_BRINGUP
#endif

/* The PCB/Cube configuration routes IMD_PWM to TIM2_CH1.  Keep the feature
 * opt-in until that external PWM/status wiring and polarity have been checked
 * on the target.  With it disabled, the supervisor deliberately retains the
 * initialized IMD fault and cannot assert BMS_OK. */
#ifndef AMS_ENABLE_IMD
#define AMS_ENABLE_IMD 0
#endif

/*
 * Future AIR+/AIR-/precharge auxiliary-contact supervision.  The current PCB
 * only provides AIR_CONTROL_MCU, which senses voltage on the common control net
 * and is not physical contactor feedback.  Keep this gate disabled until the
 * protected auxiliary inputs, pin mappings, polarities, line supervision and
 * manufacturer timing limits have been reviewed and physically validated.
 *
 * Enabling this flag before one board adapter supplies fresh classified inputs
 * to ams_air_monitor_step() is deliberately fail-closed: BMS_OK remains low.
 * The target profile must also supply reviewed ams_air_monitor_config_t values;
 * there are intentionally no generic timing or voltage defaults.
 */
#ifndef AMS_ENABLE_AIR_AUX_FEEDBACK
#define AMS_ENABLE_AIR_AUX_FEEDBACK 0
#endif

/* A target build must explicitly assert that the board adapter, schematic,
 * pin polarity and monitor period have been reviewed. Host/SIL builds may
 * enable the logic gate without claiming that physical inputs exist. */
#ifndef AMS_AIR_AUX_BOARD_ADAPTER_READY
#define AMS_AIR_AUX_BOARD_ADAPTER_READY 0
#endif

#ifndef AMS_AIR_MONITOR_PERIOD_MS
#define AMS_AIR_MONITOR_PERIOD_MS 0u
#endif

#ifndef AMS_AIR_MONITOR_PUBLICATION_TIMEOUT_MS
#define AMS_AIR_MONITOR_PUBLICATION_TIMEOUT_MS 0u
#endif

#if AMS_ENABLE_AIR_AUX_FEEDBACK && !defined(AMS_HOST_TEST)
#if !AMS_AIR_AUX_BOARD_ADAPTER_READY
#error "AIR auxiliary feedback requires a reviewed board adapter"
#endif
#if AMS_AIR_MONITOR_PERIOD_MS == 0u
#error "AIR auxiliary feedback requires a reviewed nonzero monitor period"
#endif
#if AMS_AIR_MONITOR_PUBLICATION_TIMEOUT_MS < AMS_AIR_MONITOR_PERIOD_MS
#error "AIR publication timeout must be at least one monitor period"
#endif
#if AMS_AIR_MONITOR_PUBLICATION_TIMEOUT_MS > 0x7FFFFFFFu
#error "AIR publication timeout must be tick-wrap safe"
#endif
#endif

#if AMS_HIL_REPLACE_ADBMS && !AMS_ENABLE_HIL_CAN
#error "AMS_HIL_REPLACE_ADBMS requires AMS_ENABLE_HIL_CAN=1"
#endif

#define AMS_HIL_ADBMS_IMAGE_TIMEOUT_MS 500u

#define ERR_FREQ 20
#define CLI_FREQ 20
#define AIR_FREQ 2 /* legacy control-sense path; future monitor uses its period macro */
#define CURRENT_FREQ 50

/* ADBMS acquisition profile.  The 1 Hz setting is intentionally limited to
 * hardware bring-up, where BMS_OK and balancing are inhibited by default.
 * Normal firmware restores the original 10 Hz acquisition intent.  A build
 * may override AMS_ADBMS_SCAN_HZ, but it must remain a whole-Hz rate that can
 * be represented by the 1 ms RTOS tick. */
#ifndef AMS_ADBMS_SCAN_HZ
#if AMS_HW_BRINGUP
#define AMS_ADBMS_SCAN_HZ 1u
#else
#define AMS_ADBMS_SCAN_HZ 10u
#endif
#endif

#if (AMS_ADBMS_SCAN_HZ == 0u) || (AMS_ADBMS_SCAN_HZ > 1000u)
#error "AMS_ADBMS_SCAN_HZ must be between 1 and 1000 Hz"
#endif

#define ADBMS_FREQ AMS_ADBMS_SCAN_HZ
#define AMS_ADBMS_TASK_PERIOD_MS ((1000u + ADBMS_FREQ - 1u) / ADBMS_FREQ)

/* Passive balancing is disabled before a measurement so the cell inputs can
 * recover from bleed load.  When balancing is re-applied, hold it on for a
 * real, measurable interval before beginning the next recovery/scan cycle.
 * Both values are deliberately overrideable for target characterization. */
#ifndef AMS_ADBMS_BALANCE_RECOVERY_MS
#define AMS_ADBMS_BALANCE_RECOVERY_MS 100u
#endif
#ifndef AMS_ADBMS_BALANCE_MIN_ON_MS
#define AMS_ADBMS_BALANCE_MIN_ON_MS 100u
#endif

#if (AMS_ADBMS_BALANCE_RECOVERY_MS == 0u) || \
    (AMS_ADBMS_BALANCE_RECOVERY_MS > 0x7FFFFFFFu)
#error "AMS_ADBMS_BALANCE_RECOVERY_MS must be nonzero and tick-wrap safe"
#endif
#if (AMS_ADBMS_BALANCE_MIN_ON_MS == 0u) || \
    (AMS_ADBMS_BALANCE_MIN_ON_MS > 0x7FFFFFFFu)
#error "AMS_ADBMS_BALANCE_MIN_ON_MS must be nonzero and tick-wrap safe"
#endif
#define IMD_FREQ 10
#define FAN_FREQ 5
#define CAN_FREQ 2
#define ESTIMATOR_FREQ 10
/* The ADBMS task wakes the estimator when a measurement is published. This is
 * the longest it sleeps without one; it must cover a late scan and stay well
 * below AMS_HEARTBEAT_ESTIMATOR_TIMEOUT_MS. */
#define ESTIMATOR_BACKUP_PERIOD_MS 150u

/* Cell chips unusable this long with BMS_OK low: start them again, then
 * once per retry time. */
/* One cell chip reset while driving: BMS_OK stays up at most this long after the
 * chip's last valid voltage. The supervisor runs every 1000 / ERR_FREQ ms, so it
 * stops one period early. */
#define AMS_CHIP_RECOVERY_MAX_MS 400u
#define AMS_CHIP_RECOVERY_REPEAT_MS 10000u
#define AMS_CHIP_RECOVERY_TEMP_STEP_MS 20u   /* about 12 ms, with margin */
#define AMS_ADBMS_RESTART_AFTER_MS 1000u
#define AMS_ADBMS_RESTART_RETRY_MS 2000u
#define AMS_HEARTBEAT_STARTUP_GRACE_MS 3000u
#define AMS_HEARTBEAT_ADBMS_TIMEOUT_MS 3000u
#define AMS_HEARTBEAT_CURRENT_TIMEOUT_MS 400u
#define AMS_HEARTBEAT_TEMP_TIMEOUT_MS 3000u
#define AMS_HEARTBEAT_CAN_TIMEOUT_MS 2000u
#define AMS_HEARTBEAT_LOGGER_TIMEOUT_MS 2000u
#define AMS_HEARTBEAT_IMD_TIMEOUT_MS 1000u
#define AMS_HEARTBEAT_FAN_TIMEOUT_MS 1000u
#define AMS_HEARTBEAT_ESTIMATOR_TIMEOUT_MS 1000u

/* CMSIS-RTOS mutex timeouts are expressed in kernel ticks.  The generated
 * FreeRTOS configuration uses a 1 kHz kernel tick, so this is 500 ms on the
 * target.  A bounded wait is essential here: the caller's panic path drops
 * BMS_OK, whereas osWaitForever could leave it asserted after a deadlock. */
#define AMS_ADBMS_MUTEX_TIMEOUT_TICKS 500u
#define AMS_ADBMS_MUTE_FAST_RETRIES 3u
#define AMS_ADBMS_MUTE_BACKOFF_MS 1000u
#define AMS_ADBMS_CLI_MUTEX_TIMEOUT_TICKS 50u
#define AMS_CURRENT_WINDOW_MUTEX_TIMEOUT_TICKS 100u /* a timeout is a panic */
/* Cell-chip status and configuration checks: this many failed checks in a row
 * are a fault. A failed check is repeated after AMS_ADBMS_DIAG_RETRY_MS. */
#define AMS_ADBMS_DIAG_CONFIRM_FAILS 5u
#define AMS_ADBMS_DIAG_RETRY_MS 200u
/* Invalid DHAB samples are ridden through for this long. */
#define AMS_CURRENT_INVALID_GRACE_MS 400u

/* Isolate the onboard 6822/one-SMB link for an LV-only CLI bench test.
 * No periodic ADBMS traffic or measurement authority is published. */
#ifndef AMS_SPI_LINK_DIAGNOSTIC_ONLY
#define AMS_SPI_LINK_DIAGNOSTIC_ONLY 0
#endif
#if AMS_SPI_LINK_DIAGNOSTIC_ONLY && \
    ((AMS_BUILD_PROFILE != AMS_PROFILE_BENCH_VALIDATION) || \
     !AMS_BENCH_VALIDATION_SINGLE_SMB || AMS_ENABLE_APM_2950)
#error "SPI link diagnostic requires one-SMB bench validation with APM disabled"
#endif

/* Larger number means higher priority. CLI yields below safety, acquisition,
 * CAN, estimator and IMD in every profile. */
#define ERR_PRIO    17
#define CUR_PRIO    12
#define ADBMS_PRIO  11
#define CAN_PRIO    10
#define EST_PRIO     8
#define FAN_PRIO     7
#define AIR_PRIO     7
#define IMD_PRIO     6
#define CLI_PRIO     4

/* Static FreeRTOS task stack sizes are in StackType_t words, not bytes.
 * Cortex-M7 uses 32-bit StackType_t, so multiply by 4 for bytes.
 */
#define AMS_STACK_ERROR_WORDS       512u
#define AMS_STACK_CURRENT_WORDS     512u /* sends CAN */
#define AMS_STACK_ADBMS_WORDS      1536u
#define AMS_STACK_CAN_WORDS        1536u
#define AMS_STACK_ESTIMATOR_WORDS  1536u
#define AMS_STACK_FAN_WORDS         384u
#define AMS_STACK_AIR_WORDS         384u
#define AMS_STACK_IMD_WORDS         384u
#define AMS_STACK_CLI_WORDS         1536u /* float reports need ~2.3 KB; low stack is a hard fault */

/* Stack margin policy. Warn early enough to investigate on bench, and
 * fail-low before a task is close to corrupting adjacent RTOS state.
 * Thresholds are the larger of a fixed floor and a percentage of each task's
 * configured stack, so large CAN/ADBMS/estimator stacks get proportional
 * headroom while small control tasks retain a conservative absolute floor. */
#define AMS_RTOS_STACK_WARN_FLOOR_WORDS      96u
#define AMS_RTOS_STACK_WARN_PERCENT          25u
#define AMS_RTOS_STACK_CRITICAL_FLOOR_WORDS  64u
#define AMS_RTOS_STACK_CRITICAL_PERCENT      15u
#define AMS_RTOS_HEAP_WARN_BYTES           2048u

/* Retired DER25/early-DER26 paged telemetry. If explicitly enabled in a
 * non-vehicle compatibility build it lives below the V4 detail region, not
 * at historical 0x069 where it would outrank protected authority. */
#define AMS_LEGACY_TELEM_CAN_ID 0x6B1u

/* Compact AMS -> ECU safety/status contract. These frames are intentionally
 * separate from the legacy paged compatibility telemetry stream and the passive logger
 * 0x690+ stream. ECU should use these for runtime gating; full cell/temp data
 * can stay slow/logger-side during staged bench bring-up. */
#define AMS_ECU_CAN_ID_STATUS      0x680u
#define AMS_ECU_CAN_ID_ELECTRICAL  0x681u
#define AMS_ECU_CAN_ID_THERMAL     0x682u
#define AMS_ECU_CAN_ID_HEALTH      0x683u
#define AMS_ECU_CAN_ID_SOP_DCL     0x684u
#define AMS_ECU_CAN_ID_SOP_CCL     0x685u
#define AMS_ECU_CAN_ID_SOH         0x686u
#define AMS_ECU_CAN_ID_SOP_ENVELOPE 0x687u
#define AMS_ECU_CAN_ID_MISSION_REQUEST 0x688u
#define AMS_ECU_CAN_ID_STRATEGY_STATUS 0x689u
#define AMS_ECU_CAN_ID_SOP_BINDINGS  0x68Au
#define AMS_ECU_CAN_ID_CURRENT_DIAG  0x68Bu
/* Pack current after every DHAB sample (CURRENT_FREQ). Adds to 0x681, which
 * keeps its 100 ms average. */
#define AMS_ECU_CAN_ID_FAST_CURRENT  0x68Cu
#define AMS_CAN_ECU_FAST_FREQ_HZ   10u
#define AMS_CAN_ECU_FAST_PERIOD_MS (1000u / AMS_CAN_ECU_FAST_FREQ_HZ)

/* CAN safety-policy timing. ECU torque authority must expire before the AMS
 * opens the shutdown loop for a persistent drive-state bus-off, so the remote
 * controller has time to command zero torque first. The AMS itself cannot
 * enforce the ECU timeout; 1000 ms is the cross-controller contract. */
#define AMS_CAN_ECU_HEARTBEAT_TIMEOUT_MS       1000u
#define AMS_CAN_DISCHARGE_BUSOFF_HARD_FAULT_MS 2000u
#define AMS_CAN_BUSOFF_REPEAT_WINDOW_MS        1500u
/* Bus-offs closer together than this are retries inside one outage. */
#define AMS_CAN_BUSOFF_SAME_OUTAGE_MS          250u
#define AMS_CAN_BUSOFF_REPEAT_LIMIT            3u

#if AMS_CAN_ECU_HEARTBEAT_TIMEOUT_MS >= AMS_CAN_DISCHARGE_BUSOFF_HARD_FAULT_MS
#error "ECU CAN authority timeout must precede AMS discharge bus-off hard fault"
#endif

#define TO_LSB16(x) ((uint16_t)x & 0xff)
#define TO_MSB16(x) ((((uint16_t)x & 0xff00) >> 8) & 0xff)

// TODO: confirm temp thresholds against accumulator design/rules.
#define TEMP_THRESH_H TEMP_HOT_HARD_C
#define TEMP_THRESH_L TEMP_FAN_RAMP_START_C
/* Voltage thresholds are defined in logic/cells/voltage_fault.h in mV. */

typedef enum
{
	STATE_NULL,
	STATE_START,
	STATE_CHARGE,
	STATE_DISCARGE,
	STATE_BALANCE,
	STATE_ERROR
} state_t;

typedef enum
{
    AMS_CAN_POLICY_LATCH_NONE = 0,
    AMS_CAN_POLICY_LATCH_CHARGE_BUSOFF,
    AMS_CAN_POLICY_LATCH_BALANCE_BUSOFF,
    AMS_CAN_POLICY_LATCH_DISCHARGE_TIMEOUT,
    AMS_CAN_POLICY_LATCH_REPEATED_BUSOFF,
    AMS_CAN_POLICY_LATCH_TX_INHIBIT,
    AMS_CAN_POLICY_LATCH_HIL_MEASUREMENT_LOSS
} ams_can_policy_latch_reason_t;

typedef struct
{
    uint32_t magic;
    uint16_t schema;
    uint8_t profile;
    uint16_t feature_flags;
    uint8_t estimator_topology;
    uint32_t config_fingerprint;
    const char *profile_name;
    const char *git_commit;
    const char *build_date;
    const char *build_time;
	const char *estimator_model_revision;
	const char *sop_model_revision;
	const char *soh_model_revision;
    const char *current_calibration_revision;
    const char *can_contract_revision;
    const char *threshold_revision;
} ams_build_manifest_t;

extern const ams_build_manifest_t ams_build_manifest;

typedef enum
{
	AMS_STATE_TRANSITION_BOOT = 0,
	AMS_STATE_TRANSITION_STARTUP_READY,
	AMS_STATE_TRANSITION_SERVICE_COMMAND,
	AMS_STATE_TRANSITION_CORRUPT_CURRENT_STATE,
	AMS_STATE_TRANSITION_INVALID_REQUEST
} ams_state_transition_reason_t;

typedef enum
{
	AMS_STATE_TRANSITION_REJECTED = 0,
	AMS_STATE_TRANSITION_NO_CHANGE,
	AMS_STATE_TRANSITION_APPLIED
} ams_state_transition_result_t;

static inline bool ams_state_is_valid(state_t state)
{
	/* STATE_NULL is zero. Cast to unsigned so negative/corrupt values also
	 * fail the single upper-bound check without triggering -Wtype-limits on
	 * toolchains that represent this enum with an unsigned narrow type. */
	return (unsigned)state <= (unsigned)STATE_ERROR;
}

static inline bool ams_state_allows_bms_ok(state_t state)
{
#if AMS_VEHICLE_ONLY_BUILD
    return state == STATE_DISCARGE || state == STATE_BALANCE;
#elif AMS_CHARGER_ONLY_BUILD
    return state == STATE_CHARGE;
#else
	switch(state)
	{
	case STATE_CHARGE:
	case STATE_DISCARGE:
	case STATE_BALANCE:
		return true;
	case STATE_START:
	case STATE_NULL:
	case STATE_ERROR:
	default:
		return false;
	}
#endif
}

static inline bool ams_state_transition_allowed(
	state_t previous,
	state_t target,
	ams_state_transition_reason_t reason)
{
	if(!ams_state_is_valid(previous) || !ams_state_is_valid(target))
	{
		return false;
	}

#if AMS_VEHICLE_ONLY_BUILD
    if(target == STATE_CHARGE)return false;
#endif
#if AMS_CHARGER_ONLY_BUILD
    if((target == STATE_DISCARGE) || (target == STATE_BALANCE))
    {
        return false;
    }
#endif

	switch(reason)
	{
	case AMS_STATE_TRANSITION_STARTUP_READY:
		return (previous == STATE_START) && (target == STATE_DISCARGE);

	case AMS_STATE_TRANSITION_SERVICE_COMMAND:
#if AMS_CHARGER_ONLY_BUILD
        return ((previous == STATE_START) || (previous == STATE_CHARGE)) &&
               ((target == STATE_CHARGE) || (target == STATE_START));
#elif AMS_VEHICLE_ONLY_BUILD
        return ((previous == STATE_START) || (previous == STATE_DISCARGE) ||
                (previous == STATE_BALANCE)) &&
               ((target == STATE_START) || (target == STATE_DISCARGE));
#else
		return ((previous == STATE_START) ||
		        (previous == STATE_CHARGE) ||
		        (previous == STATE_DISCARGE) ||
		        (previous == STATE_BALANCE)) &&
		       ((target == STATE_CHARGE) ||
		        (target == STATE_DISCARGE));
#endif

	case AMS_STATE_TRANSITION_CORRUPT_CURRENT_STATE:
	case AMS_STATE_TRANSITION_INVALID_REQUEST:
		return target == STATE_ERROR;

	case AMS_STATE_TRANSITION_BOOT:
	default:
		return false;
	}
}

typedef enum
{
	AMS_HEARTBEAT_ADBMS = 0,
	AMS_HEARTBEAT_CURRENT,
	AMS_HEARTBEAT_TEMP,
	AMS_HEARTBEAT_CAN,
	AMS_HEARTBEAT_LOGGER,
	AMS_HEARTBEAT_IMD,
	AMS_HEARTBEAT_FAN,
	AMS_HEARTBEAT_ESTIMATOR,
	AMS_HEARTBEAT_COUNT
} ams_heartbeat_id_t;


/* Persistent ADBMS fault classification.  The legacy boolean fields remain
 * for compatibility, while these masks make the exact active and historical
 * causes visible to CLI/CAN diagnostics. */
#define AMS_ADBMS_FAULT_COMMUNICATION      (1u << 0u)
#define AMS_ADBMS_FAULT_PEC                (1u << 1u)
#define AMS_ADBMS_FAULT_COMMAND_COUNTER    (1u << 2u)
#define AMS_ADBMS_FAULT_CONFIG_READBACK    (1u << 3u)
#define AMS_ADBMS_FAULT_REFERENCE          (1u << 4u)
#define AMS_ADBMS_FAULT_S_REDUNDANCY       (1u << 5u)
#define AMS_ADBMS_FAULT_TEMP_UNAVAILABLE   (1u << 6u)
#define AMS_ADBMS_FAULT_CELL_DATA_STALE    (1u << 7u)
#define AMS_ADBMS_FAULT_OPEN_WIRE          (1u << 8u)
#define AMS_ADBMS_FAULT_BALANCE_WRITE      (1u << 9u)
#define AMS_ADBMS_FAULT_STATUS             (1u << 10u)
#define AMS_ADBMS_FAULT_IDENTITY           (1u << 11u)
#define AMS_ADBMS_FAULT_C_DATA_INVALID     (1u << 12u)
#define AMS_ADBMS_FAULT_TOPOLOGY           (1u << 13u)
#define AMS_ADBMS_FAULT_VOLTAGE_DEGRADED   (1u << 14u)
#define AMS_ADBMS_FAULT_DEVICE_RESET       (1u << 15u)

/* Explicit C-channel authority proof.  This is intentionally separate from
 * generic voltage_valid so a consumer can distinguish "fresh primary data"
 * from "independent C/S redundancy passed". */
#define AMS_ADBMS_C_AUTH_TRANSPORT          (1u << 0u)
#define AMS_ADBMS_C_AUTH_PEC                (1u << 1u)
#define AMS_ADBMS_C_AUTH_COUNTER            (1u << 2u)
#define AMS_ADBMS_C_AUTH_CODES              (1u << 3u)
#define AMS_ADBMS_C_AUTH_RANGE              (1u << 4u)
#define AMS_ADBMS_C_AUTH_SLEW               (1u << 5u)
#define AMS_ADBMS_C_AUTH_FRESH              (1u << 6u)
#define AMS_ADBMS_C_AUTH_CONFIG             (1u << 7u)
#define AMS_ADBMS_C_AUTH_REFERENCE          (1u << 8u)
#define AMS_ADBMS_C_AUTH_IDENTITY           (1u << 9u)
#define AMS_ADBMS_C_AUTH_TOPOLOGY           (1u << 10u)
#define AMS_ADBMS_C_AUTH_REQUIRED_MASK      ((1u << 11u) - 1u)

typedef enum
{
    AMS_ADBMS_STATE_OFFLINE = 0,
    AMS_ADBMS_STATE_WAKING,
    AMS_ADBMS_STATE_IDENTIFIED,
    AMS_ADBMS_STATE_CONFIGURING,
    AMS_ADBMS_STATE_MEASURING,
    AMS_ADBMS_STATE_READY_REDUNDANT,
    AMS_ADBMS_STATE_READY_C_ONLY_DEGRADED,
    AMS_ADBMS_STATE_FAULTED,
    AMS_ADBMS_STATE_RECOVERING
} ams_adbms_state_t;

typedef enum
{
    AMS_ADBMS_STATE_REASON_BOOT = 0,
    AMS_ADBMS_STATE_REASON_SCAN_BEGIN,
    AMS_ADBMS_STATE_REASON_IDENTITY_OK,
    AMS_ADBMS_STATE_REASON_CONFIG_OK,
    AMS_ADBMS_STATE_REASON_MEASUREMENT_OK,
    AMS_ADBMS_STATE_REASON_FAULT_ACTIVE,
    AMS_ADBMS_STATE_REASON_RECOVERY_REQUEST,
    AMS_ADBMS_STATE_REASON_RECOVERY_RESULT
} ams_adbms_state_reason_t;

typedef enum
{
    AMS_RTOS_TASK_ERROR = 0,
    AMS_RTOS_TASK_CURRENT,
    AMS_RTOS_TASK_ADBMS,
    AMS_RTOS_TASK_CAN,
    AMS_RTOS_TASK_ESTIMATOR,
    AMS_RTOS_TASK_FAN,
    AMS_RTOS_TASK_AIR,
    AMS_RTOS_TASK_IMD,
    AMS_RTOS_TASK_CLI,
    AMS_RTOS_TASK_COUNT
} ams_rtos_task_id_t;

#define AMS_RTOS_TASK_BIT(id) ((uint16_t)(1u << (uint16_t)(id)))

typedef enum
{
    AMS_RTOS_FAULT_NONE = 0,
    AMS_RTOS_FAULT_STACK_OVERFLOW,
    AMS_RTOS_FAULT_MALLOC_FAILED,
    AMS_RTOS_FAULT_ASSERT_FAILED
} ams_rtos_fault_reason_t;

#define AMS_RTOS_FAULT_FLAG_STACK_OVERFLOW (1u << 0u)
#define AMS_RTOS_FAULT_FLAG_MALLOC_FAILED  (1u << 1u)
#define AMS_RTOS_FAULT_FLAG_ASSERT_FAILED  (1u << 2u)
#define AMS_RTOS_FAULT_FLAG_LOW_STACK_WARN (1u << 3u)
#define AMS_RTOS_FAULT_FLAG_LOW_HEAP_WARN  (1u << 4u)
#define AMS_RTOS_FAULT_FLAG_LOW_STACK_CRITICAL (1u << 5u)

#define AMS_HEARTBEAT_BIT(id) ((uint16_t)(1u << (uint16_t)(id)))
#define AMS_HEARTBEAT_SAFETY_MASK (AMS_HEARTBEAT_BIT(AMS_HEARTBEAT_ADBMS) | \
                                   AMS_HEARTBEAT_BIT(AMS_HEARTBEAT_CURRENT) | \
                                   AMS_HEARTBEAT_BIT(AMS_HEARTBEAT_TEMP) | \
                                   AMS_HEARTBEAT_BIT(AMS_HEARTBEAT_CAN) | \
                                   (AMS_ENABLE_FAN_TASK ? AMS_HEARTBEAT_BIT(AMS_HEARTBEAT_FAN) : 0u) | \
                                   (AMS_SOP_AUTHORITY_REQUIRED ? AMS_HEARTBEAT_BIT(AMS_HEARTBEAT_ESTIMATOR) : 0u) | \
                                   (AMS_ENABLE_IMD ? AMS_HEARTBEAT_BIT(AMS_HEARTBEAT_IMD) : 0u))
/* No CAN logger is present on the standalone charger bus. */
#define AMS_HEARTBEAT_LOGGER_MASK 0u

/* A cell chip that reset by itself, see adbms_recovery.c. */
typedef struct
{
	bool active;            /* quiet recovery running */
	bool settings_ok;
	bool unclassified;      /* quiet one, not seen by the fault classification yet */
	bool full_running;
	bool bms_dropped;
	bool started_high;      /* BMS_OK was on when the full restart began */
	bool no_answer;         /* a suspect did not answer in this scan */
	uint32_t no_answer_scan;
	uint8_t chip_mask;
	uint32_t last_valid_tick;
	bool reset_seen[NSMBS];
	uint32_t reset_tick[NSMBS];
	ams_chip_reset_event_t event;
} ams_chip_recovery_t;

/* AMS_TEST_RELAXED: readings missing while driving open the shutdown circuit only
 * after this long. */
#define AMS_READING_LOSS_MAX_MS 5000u
typedef struct
{
    bool active;
    uint32_t since;             /* last good reading */
} ams_reading_loss_t;

typedef struct
{
	uint32_t boot_tick;
	uint32_t last_tick[AMS_HEARTBEAT_COUNT];
	uint32_t last_gap_ms[AMS_HEARTBEAT_COUNT];
	uint32_t max_gap_ms[AMS_HEARTBEAT_COUNT];
	uint32_t count[AMS_HEARTBEAT_COUNT];
	uint16_t seen_mask;
	uint16_t stale_mask;
	uint16_t safety_stale_mask;
	uint16_t logger_stale_mask;
} ams_heartbeat_monitor_t;

struct app_data_t
{
	float total_voltage;
	float observed_sum_voltage;
	float max_voltage;
	float min_voltage;
	float max_temp;
	float avg_temp;
	float current;
	bool current_valid;
	uint32_t current_sample_tick;
	uint32_t current_last_valid_tick;
	bool current_seen_valid;
	uint32_t current_sample_sequence;
	current_sensor_range_t current_selected_range;
	current_sensor_reason_t current_meas_reason;

	bool hard_fault;
	bool soft_fault;

	uint32_t reset_flags;
	uint32_t last_panic_reason;
	uint32_t safety_panic_count;

	bool watchdog_runtime_enabled;
	bool watchdog_hw_started;
	uint32_t watchdog_feed_count;
	uint32_t watchdog_block_count;
	uint32_t watchdog_last_feed_tick;
	uint32_t watchdog_last_block_reason;
	uint32_t watchdog_last_logged_block_reason;

	uint32_t can_error_code;
	uint32_t can_busoff_count;
#if AMS_CURRENT_STREAM
	noise_spectrum_t spectrum;	/* for the log */
	uint32_t spectrum_runs;
#endif
	/* Information only, ams_reg_table.c. */
	uint8_t reg_changed;	/* the last setup register that changed, from 1 */
	uint8_t brownout_code;	/* reg_brownout_code() */
	uint32_t can_error_count;
	uint32_t can_recover_count;
	uint32_t can_last_error_tick;
    /* SCE bus-off handling revokes these safety states directly in ISR context;
     * task/supervisor readers must observe those scalar writes immediately. */
	volatile bool can_busoff_fault;
	volatile bool can_recover_pending;
    /* CAN authority is established only after every required frame in a fresh
     * protected generation has completed on the wire. Queue/commit acceptance
     * and bxCAN electrical recovery are deliberately insufficient. */
    volatile bool can_authority_ready;
    uint32_t can_authority_complete_generation_baseline;
    /* Physical bus-off recovery has the discharge 500 ms safety deadline.
     * Service authority refresh is deliberately separate: it waits for a
     * fresh on-wire protected generation but is not itself a new bus-off. */
    volatile bool can_busoff_recovery_active;
    volatile uint32_t can_busoff_recovery_start_tick;
    volatile uint8_t can_busoff_recovery_state;
    bool can_authority_refresh_pending;
    volatile bool can_busoff_hard_fault_latched;
    volatile ams_can_policy_latch_reason_t can_busoff_policy_latch_reason;
	/* Single-writer CAN-task diagnostics.  Keep safety/charger command,
	 * compact ECU heartbeat, and best-effort detail failures distinguishable. */
	uint32_t can_tx_critical_attempt_count;
	uint32_t can_tx_critical_fail_count;
	uint32_t can_tx_compact_bundle_count;
	uint32_t can_tx_compact_bundle_fail_count;
	uint32_t can_tx_detail_phase_count;
	uint32_t can_tx_detail_phase_fail_count;
	uint32_t can_tx_detail_suppressed_count;
	uint32_t can_tuning_suppression_count;
	uint32_t can_tuning_suppression_reason_mask;
	bool can_tuning_suppressed;
	uint32_t can_task_cycle_count;
	uint32_t can_task_deadline_miss_count;
	uint32_t can_task_last_duration_ms;
	uint32_t can_task_max_duration_ms;

    uint32_t rtos_heap_free_bytes;
    uint32_t rtos_heap_min_ever_free_bytes;
    uint32_t rtos_malloc_fail_count;
    uint32_t rtos_stack_overflow_count;
    uint32_t rtos_assert_fail_count;
    uint32_t rtos_last_assert_line;
    uint32_t rtos_last_fault_tick;
    uint16_t rtos_stack_high_water_words[AMS_RTOS_TASK_COUNT];
    uint16_t rtos_stack_config_words[AMS_RTOS_TASK_COUNT];
    uint16_t rtos_min_stack_high_water_words;
    uint16_t rtos_stack_warn_mask;
    uint16_t rtos_stack_critical_mask;
    uint16_t rtos_fault_flags;
    uint8_t rtos_last_fault_reason;
    uint8_t rtos_last_fault_task;
    bool rtos_fault;
    bool rtos_stack_warning;
    bool rtos_stack_critical;
    bool rtos_heap_warning;

	bool fan_fault;
	bool cli_fault;
	volatile bool canbus_fault;
	bool current_fault;
	bool current_sensor_fault;
	bool current_overcurrent_warning;
	bool current_overcurrent_pending;
	bool current_overcurrent_fault;
	bool current_fault_latched;
	current_fault_reason_t current_fault_reason;
	current_fault_reason_t current_fault_latched_reason;
	current_fault_mode_t current_fault_mode;
	current_fault_state_t current_fault_state;
	bool fuse_fault;
	/* Main-fuse/HV-path plausibility remains unavailable on current hardware
	 * until independent load-side voltage and AIR auxiliary feedback exist. */
	ams_main_fuse_monitor_t main_fuse_monitor;
	ams_parallel_connection_observer_t parallel_connection_observer;
	ams_stuck_thermistor_t stuck_thermistor; /* warning only */
	bool temp_fault;
	bool temp_valid;
	bool temp_read_fault;
    bool temp_authority_valid;
    uint32_t temp_authority_oldest_tick;
	bool temp_warning;
	bool temp_fan_max;
	bool temp_charge_stop;
	bool temp_overtemp_pending;
	bool overtemp_fault;
	bool severe_overtemp_fault;
	bool temp_fault_latched;
	temperature_fault_reason_t temp_fault_reason;
	temperature_fault_reason_t temp_fault_pending_reason;
	temperature_fault_reason_t temp_fault_latched_reason;
	temperature_fault_state_t temp_fault_state;
	uint32_t temp_fault_pending_ms;
	uint16_t temp_usable_sensor_count;
	uint16_t temp_updated_sensor_count;
	uint16_t temp_stale_sensor_count;
	uint16_t temp_invalid_sensor_count;
	uint16_t temp_open_sensor_count;
	uint16_t temp_short_sensor_count;
	uint16_t temp_jump_sensor_count;
	uint16_t temp_rate_rise_sensor_count;
	float temp_filtered_max;
	float temp_filtered_avg;
	float temp_max_rate_c_per_s;
	uint8_t max_temp_seg;
	uint8_t max_temp_sensor;
	uint8_t min_temp_seg;
	uint8_t min_temp_sensor;
	uint8_t temp_max_rate_seg;
	uint8_t temp_max_rate_sensor;
	bool voltage_fault;
	bool voltage_valid;
	bool voltage_read_fault;
	bool voltage_read_fault_pending;
	uint8_t voltage_read_fault_streak;
	bool voltage_warning;
	bool charge_voltage_stop;
	bool charge_complete_latched;
    bool charge_open_wire_passed;
    uint32_t charge_open_wire_tick;
    uint32_t charge_open_wire_scan_count;
	bool overvoltage_fault;
	bool undervoltage_fault;
	bool voltage_fault_latched;
	voltage_fault_reason_t voltage_fault_reason;
	voltage_fault_reason_t voltage_fault_latched_reason;
	voltage_fault_state_t voltage_fault_state;
	uint16_t voltage_usable_cell_count;
	uint16_t voltage_updated_cell_count;
	uint16_t voltage_stale_cell_count;
	uint16_t voltage_pec_fail_cell_count;
	uint16_t voltage_jump_cell_count;
	uint16_t voltage_stuck_cell_count;
	uint16_t voltage_max_delta_mv;
	uint8_t max_voltage_seg;
	uint8_t max_voltage_cell;
	uint8_t min_voltage_seg;
	uint8_t min_voltage_cell;
	uint8_t voltage_max_delta_seg;
	uint8_t voltage_max_delta_cell;
	bool estimator_fault;
	bool power_limit_fault;

	/* Legacy telemetry name: this is the conditioned AIR_CONTROL_MCU voltage
	 * sense, not proof of AIR+, AIR- or precharge contact position. */
	bool air_state;
	ams_air_monitor_t air_monitor;
	/* Coherent raw input image retained for diagnostics and the main-fuse
	 * plausibility observer. All valid bits remain false on current hardware. */
	ams_air_monitor_inputs_t air_monitor_inputs;
	bool imd_ok;
	bool imd_valid;
	bool imd_fault;
	imd_status_t imd_status;
	uint32_t imd_last_valid_tick;
    bool fan_state;
    float fan_command_percent;
    uint8_t fan_control_reason;
    uint32_t fan_set_fail_count;
    uint32_t fan_last_update_tick;

	bool charger_fault;
	/* Explicit charger current permission for CHARGE_REVIEW. */
	bool charger_output_enabled;
	/* CHARGE_REVIEW only: bounded permission to energize the cart while every
	 * charger frame remains zero-demand/disabled. The error task owns BMS_OK. */
	bool charger_service_power_requested;
	uint32_t charger_service_power_expires_tick;
	bool adbms_diag_fault;
	bool adbms_config_fault;
	bool adbms_status_fault;
	/* Safety latch: a failed/incomplete open-wire diagnostic remains asserted
	 * until reset. A later pass may restore measurement freshness, but cannot
	 * silently restore BMS permission in the same boot. */
	bool adbms_open_wire_fault;
	bool adbms_open_wire_restore_fault;
	adbms6830_open_wire_path_t adbms_open_wire_last_path;
	uint16_t adbms_sense_path_open_mask[NSMBS];
	uint16_t adbms_sense_path_open_sticky_mask[NSMBS];
	bool adbms_balance_write_fault;
	volatile bool adbms_urgent_mute_requested;
	volatile bool adbms_urgent_mute_edge;
	uint32_t adbms_urgent_mute_generation;
	uint32_t adbms_urgent_mute_fail_streak;
	uint32_t adbms_urgent_mute_retry_tick;
	uint32_t adbms_urgent_mute_deferred_count;
	bool adbms_mute_asserted;
	bool adbms_balance_durable_zero_verified;
	accumulator_balance_inhibit_reason_t adbms_balance_inhibit_reason;
	uint32_t adbms_urgent_mute_request_count;
	uint32_t adbms_urgent_mute_service_count;
	uint32_t adbms_urgent_mute_fail_count;
    uint32_t adbms_diag_scan_start, adbms_diag_coverage_start;
    bool adbms_diag_coverage_started;
    uint32_t adbms_diag_cost_ms[2], adbms_diag_deferred[2], adbms_diag_forced[2];
    uint32_t adbms_therm_compact_cost_ms;
    uint8_t adbms_diag_retry[2];
    uint32_t adbms_aux2_attempt_tick[24], adbms_aux2_success_tick[24];
    uint32_t adbms_therm_attempt_tick[24], adbms_therm_success_tick[24];
    uint32_t adbms_aux2_completed_mask, adbms_therm_completed_mask;
	uint32_t adbms_aux2_diag_count;
	uint32_t adbms_aux2_diag_fail_count;
	uint32_t adbms_aux2_next_due_tick;
	uint8_t adbms_aux2_next_sensor;
	bool adbms_aux2_schedule_initialized;
	uint32_t adbms_therm_ow_diag_count;
	uint32_t adbms_therm_ow_diag_fail_count;
	uint32_t adbms_therm_ow_last_tick;
	uint8_t adbms_therm_ow_next_sensor;
	uint32_t adbms_s_diag_last_tick;
	uint32_t adbms_post_fail_count;
	/* Detailed active/latched reasons supplement the legacy aggregate flags. */
	uint16_t adbms_fault_active_mask;
	uint16_t adbms_fault_latched_mask;
	uint16_t adbms_first_fault_mask;
	uint16_t adbms_fault_injection_mask;
	uint16_t adbms_c_authority_mask;
	uint8_t adbms_fault_injection_cell;
	bool adbms_c_authority_valid;
	bool adbms_voltage_scan_attempted;
	bool adbms_last_voltage_scan_ok;
	bool adbms_voltage_redundancy_degraded;
	ams_adbms_state_t adbms_lifecycle_state;
	ams_adbms_state_t adbms_lifecycle_previous_state;
	ams_adbms_state_reason_t adbms_lifecycle_reason;
	uint32_t adbms_lifecycle_transition_count;
	uint32_t adbms_lifecycle_last_transition_tick;
	uint32_t adbms_first_fault_tick;
	uint32_t adbms_last_fault_tick;
	uint32_t adbms_last_recovery_tick;
	uint32_t adbms_fault_transition_count;
	uint32_t adbms_chain_restart_count;
	bool adbms_chain_restart_needed; /* a cell chip restarted by itself */
	ams_chip_recovery_t chip_recovery;
	ams_reading_loss_t reading_loss;
	uint32_t adbms_device_reset_count;
	uint32_t adbms_device_reset_driver_count_seen;
	uint16_t adbms_last_device_reset_mask;
	uint32_t adbms_c_last_valid_tick;
	uint32_t adbms_s_last_valid_tick;
	uint32_t adbms_temp_last_valid_tick;
	uint32_t adbms_status_last_valid_tick;
	uint32_t adbms_status_next_due_tick;
	uint32_t adbms_config_next_due_tick;
	uint32_t adbms_open_wire_next_due_tick;
	bool adbms_diag_schedule_initialized;
	uint32_t adbms_config_last_valid_tick;
	uint32_t adbms_identity_last_valid_tick;
	uint32_t adbms_config_expected_fingerprint;
	uint32_t adbms_config_readback_fingerprint;
	uint16_t adbms_balance_shadow_plan[NSMBS];
	uint32_t adbms_balance_shadow_plan_tick;
	uint32_t adbms_comm_failure_count;
	bool adbms_scan_active;
	bool adbms_balance_active;
	uint32_t adbms_scan_count;
	uint32_t adbms_status_diag_count;
	uint32_t adbms_config_diag_count;
	uint32_t adbms_open_wire_diag_count;
	uint32_t adbms_balance_write_fail_count;
	uint32_t adbms_balance_recovery_count;
	uint32_t adbms_scan_deadline_miss_count;
	uint32_t adbms_last_scan_duration_ms;
	uint32_t adbms_max_scan_duration_ms;
    uint32_t adbms_phase_last_us[8];
    uint32_t adbms_phase_max_us[8];
	uint32_t adbms_last_scan_cpu_us;
	uint32_t adbms_max_scan_cpu_us;
	uint32_t adbms_last_scan_yield_us;
	uint32_t adbms_max_scan_yield_us;
	uint32_t adbms_last_schedule_interval_ms;
	uint32_t adbms_last_balance_on_ms;
	uint32_t adbms_last_balance_off_ms;
	uint32_t adbms_balance_apply_tick;
	uint32_t adbms_spi_lock_acquire_count;
	uint32_t adbms_spi_lock_contention_count;
	uint32_t adbms_spi_cli_busy_count;
	lock_wait_t adbms_spi_wait;
	lock_wait_t current_window_wait;
	uint32_t adbms_spi_lock_max_wait_ticks;
	uint32_t adbms_spi_lock_max_hold_ticks;
	uint32_t adbms_spi_lock_violation_count;
	HAL_StatusTypeDef adbms_last_diag_status;
	bool task_heartbeat_fault;
	bool logger_heartbeat_fault;
	uint16_t heartbeat_stale_mask;
	uint16_t heartbeat_seen_mask;
    volatile bool bms_state;
    bool bms_output_inhibit;
    bool bms_supervisor_ready;
    bool bms_supervisor_sampled;
    uint32_t bms_supervisor_blockers;
    uint32_t bms_blockers_seen;     /* since the last 0x6C3 */
    uint32_t bms_supervisor_tick;
    volatile bool bms_can_drop_pending;
    volatile uint32_t bms_can_drop_tick;
    volatile uint16_t bms_can_drop_reason;
    uint32_t bms_output_block_count;
	bool balance_inhibit;

    /* SCE bus-off classification samples the operating state in ISR context.
     * State transitions are task-critical-section owned; volatile provides the
     * corresponding ISR/task scalar visibility for the event-time snapshot. */
    volatile state_t state;
	state_t state_previous;
	ams_state_transition_reason_t state_transition_reason;
	uint32_t state_transition_count;
	uint32_t state_transition_last_tick;
	bool state_transition_in_progress;

	board_t board;
	accumulator_t acc;
	ams_estimator_t estimator;
    ams_thermal_config_t thermal_config;
    ams_thermal_observer_t thermal_shadow[AMS_THERMAL_SEGMENTS];
	ams_power_state_t power_state;
	ams_power_can_snapshot_t power_can_snapshot;
	ams_tuning_store_t tuning_store;
	ams_weak_cell_t weak_cell; /* Estimator task writes, CAN task reads. */
	ams_mission_request_state_t mission_request;
	ams_current_window_accumulator_t current_window;
#if AMS_VEHICLE_60S
    /* Same DHAB samples, separate CAN and estimator publication clocks. */
    ams_current_window_accumulator_t can_current_window;
#endif
	ams_measurement_store_t measurement_store;
    ams_runtime_manifest_t runtime_manifest;
#if AMS_ENABLE_FLIGHT_RECORDER && !AMS_FLIGHT_RECORDER_RETAINED
    ams_flight_recorder_t flight_recorder;
#endif
	ams_hil_input_t hil;
	ams_heartbeat_monitor_t heartbeat;

	TaskHandle_t fan_task;
	TaskHandle_t cli_task;
	TaskHandle_t error_task;
	TaskHandle_t canbus_task;
	TaskHandle_t air_task;
	TaskHandle_t imd_task;
	TaskHandle_t current_task;
	TaskHandle_t adbms_task;
	TaskHandle_t estimator_task;
};

#if AMS_ENABLE_FLIGHT_RECORDER
#if AMS_FLIGHT_RECORDER_RETAINED
ams_flight_recorder_t *ams_app_recorder(app_data_t *data);
const ams_flight_recorder_t *ams_app_previous_recorder(void);
#else
static inline ams_flight_recorder_t *ams_app_recorder(app_data_t *data)
{
    return &data->flight_recorder;
}

static inline const ams_flight_recorder_t *ams_app_previous_recorder(void)
{
    return NULL;
}
#endif
#endif

/* Pre-charge open-wire evidence is one-session only. A normal complete
 * voltage scan after the diagnostic must be published before entry. */
#define AMS_CHARGE_OPEN_WIRE_ARM_WINDOW_MS 60000u
/* Set to 1 to require a passing "spi owc" before charge entry/BMS_OK. */
#ifndef AMS_CHARGE_REQUIRE_OPEN_WIRE
#define AMS_CHARGE_REQUIRE_OPEN_WIRE 0
#endif
#define AMS_CHARGE_OWC_OK(d) (!AMS_CHARGE_REQUIRE_OPEN_WIRE || (d)->charge_open_wire_passed)
static inline bool ams_charge_open_wire_entry_ready(const app_data_t *data,
                                                     uint32_t now)
{
    return (!AMS_CHARGE_REQUIRE_OPEN_WIRE ||
            (data->charge_open_wire_passed &&
             (uint32_t)(now - data->charge_open_wire_tick) <= AMS_CHARGE_OPEN_WIRE_ARM_WINDOW_MS &&
             data->adbms_scan_count != data->charge_open_wire_scan_count &&
             (int32_t)(data->adbms_c_last_valid_tick - data->charge_open_wire_tick) > 0)) &&
           data->voltage_valid && !data->voltage_read_fault && !data->voltage_fault &&
           data->voltage_usable_cell_count == AMS_PACK_SERIES_CELLS &&
           !data->adbms_diag_fault && !data->adbms_open_wire_fault &&
           !data->adbms_open_wire_restore_fault;
}

/* Begin a mode transition while the caller owns a short RTOS critical
 * section.  The in-progress gate is intentionally set before any potentially
 * blocking exit cleanup.  The safety supervisor therefore cannot reassert
 * BMS_OK while balancing is being cleared or a charger shutdown is pending.
 *
 * A corrupted current state or invalid target is contained as STATE_ERROR.
 * Leaving charge (or entering ERROR conservatively) schedules repeated
 * zero-demand charger-disable frames through the CAN task, the sole CAN TX
 * owner.  Call ams_state_transition_finish() only after synchronous local
 * cleanup has completed. */
static inline ams_state_transition_result_t
ams_state_transition_begin(app_data_t *data,
                           state_t requested,
                           ams_state_transition_reason_t reason,
                           uint32_t now)
{
	state_t previous;
	state_t target;

	if(data == NULL)
	{
		return AMS_STATE_TRANSITION_REJECTED;
	}

	previous = data->state;
	target = requested;

	if(!ams_state_is_valid(previous))
	{
		target = STATE_ERROR;
		reason = AMS_STATE_TRANSITION_CORRUPT_CURRENT_STATE;
	}
	else if(!ams_state_is_valid(target))
	{
		target = STATE_ERROR;
		reason = AMS_STATE_TRANSITION_INVALID_REQUEST;
	}
	else if(!ams_state_transition_allowed(previous, target, reason))
	{
		return AMS_STATE_TRANSITION_REJECTED;
	}

#if AMS_BUILD_PROFILE == AMS_PROFILE_CHARGE_REVIEW
    if(target == STATE_CHARGE && previous != STATE_CHARGE &&
       !ams_charge_open_wire_entry_ready(data, now))
        return AMS_STATE_TRANSITION_REJECTED;
    if(target != STATE_CHARGE)
        data->charge_open_wire_passed = false;
#endif
	data->state_transition_in_progress = true;
	data->bms_supervisor_ready = false;

	if(previous == target)
	{
		return AMS_STATE_TRANSITION_NO_CHANGE;
	}

	data->state_previous = previous;
	data->state = target;
	if(target != STATE_CHARGE) data->charge_complete_latched = false;
	data->state_transition_reason = reason;
	data->state_transition_last_tick = now;
	if(data->state_transition_count != UINT32_MAX)
	{
		data->state_transition_count++;
	}

	if((previous == STATE_CHARGE) ||
	   (target == STATE_ERROR) ||
	   !ams_state_is_valid(previous))
	{
		charger_t *charger = &data->board.charger;
		charger->shutdown_pending = true;
		charger->shutdown_frames_remaining = CHARGER_EXIT_DISABLE_FRAMES;
		charger->disable_reason_mask |= CHARGER_DISABLE_REASON_STATE_EXIT;
		if(charger->shutdown_request_count != UINT32_MAX)
		{
			charger->shutdown_request_count++;
		}
		/* Keep every BMS_OK-capable destination inhibited until the CAN
		 * owner has queued the complete shutdown burst. */
		data->charger_fault = true;
	}

	return AMS_STATE_TRANSITION_APPLIED;
}

static inline void ams_state_transition_finish(app_data_t *data)
{
	if(data != NULL)
	{
		data->state_transition_in_progress = false;
	}
}

static inline const char *ams_state_transition_reason_str(
	ams_state_transition_reason_t reason)
{
	switch(reason)
	{
	case AMS_STATE_TRANSITION_BOOT: return "boot";
	case AMS_STATE_TRANSITION_STARTUP_READY: return "startup_ready";
	case AMS_STATE_TRANSITION_SERVICE_COMMAND: return "service";
	case AMS_STATE_TRANSITION_CORRUPT_CURRENT_STATE: return "corrupt_state";
	case AMS_STATE_TRANSITION_INVALID_REQUEST: return "invalid_request";
	default: return "unknown";
	}
}

/* Caller holds the safety/transport critical section. Acquisition publishes
 * validity and the oldest required acquisition timestamp in one section. */
/* The readings of the resetting chip may be missing for now. */
static inline bool ams_chip_recovery_holds(const app_data_t *data, uint32_t now)
{
    return data->chip_recovery.active &&
           ((uint32_t)(now - data->chip_recovery.last_valid_tick) <
            (AMS_CHIP_RECOVERY_MAX_MS - (1000u / ERR_FREQ)));
}

/* BMS_OK stays on without some readings. Never true for a reading that is past a
 * limit: callers ask only about missing ones. */
static inline bool ams_reading_loss_tolerated(const app_data_t *data, uint32_t now)
{
    return AMS_TEST_RELAXED && data->bms_state && (data->state == STATE_DISCARGE) &&
           (!data->reading_loss.active ||
            ((uint32_t)(now - data->reading_loss.since) < AMS_READING_LOSS_MAX_MS));
}

/* The chip checks fail with a lost or restarting chain. An open wire or a failed
 * balancing write is not a missing reading. */
static inline bool ams_adbms_fault_tolerated(const app_data_t *data, uint32_t now)
{
    return ams_reading_loss_tolerated(data, now) && !data->adbms_open_wire_fault &&
           !data->adbms_open_wire_restore_fault && !data->adbms_balance_write_fault;
}

static inline bool ams_temperature_authority_fresh(const app_data_t *data,
                                                  uint32_t now)
{
    return data != NULL && data->temp_authority_valid && data->temp_valid &&
           !data->temp_read_fault && !data->temp_fault &&
           ams_temperature_age_fresh(0u, now - data->temp_authority_oldest_tick);
}

/* Charger freshness uses existing measurement age budgets. Call in a
 * safety critical section; unsigned subtraction handles tick wrap. */
static inline bool ams_charge_voltage_fresh(const app_data_t *data, uint32_t now)
{
    return data != NULL && data->voltage_valid && !data->voltage_fault &&
           !data->voltage_read_fault && !data->voltage_read_fault_pending &&
           data->voltage_usable_cell_count == AMS_PACK_SERIES_CELLS &&
           data->voltage_updated_cell_count == AMS_PACK_SERIES_CELLS &&
           (uint32_t)(now - data->adbms_c_last_valid_tick) <=
               ACCUMULATOR_CELL_STALE_TIMEOUT_MS;
}

static inline bool ams_charge_current_fresh(const app_data_t *data, uint32_t now)
{
    return data != NULL && data->current_valid && !data->current_fault &&
           data->current_sample_sequence != 0u &&
           data->current_fault_mode == CURRENT_FAULT_MODE_CHARGE &&
           (uint32_t)(now - data->current_sample_tick) <=
               AMS_CURRENT_WINDOW_MAX_SAMPLE_AGE_MS;
}

void app_create(void);
void set_bms(bool state);
void adbms_spi_lock(void);
bool adbms_spi_cli_try_lock(void);
void adbms_spi_unlock(void);
void ams_current_window_lock(void);
void ams_current_window_unlock(void);
void ams_heartbeat_init(app_data_t *data, uint32_t now);
void ams_heartbeat_kick(app_data_t *data, ams_heartbeat_id_t id, uint32_t now);
uint16_t ams_heartbeat_update(app_data_t *data, uint32_t now);
uint32_t ams_heartbeat_timeout_ms(ams_heartbeat_id_t id);
const char *ams_heartbeat_name(ams_heartbeat_id_t id);
const char *ams_adbms_state_str(ams_adbms_state_t state);
const char *ams_adbms_state_reason_str(ams_adbms_state_reason_t reason);
void ams_adbms_transition_state(app_data_t *data,
                                ams_adbms_state_t next,
                                ams_adbms_state_reason_t reason,
                                uint32_t now);

#endif /* INC_APP_H_ */
