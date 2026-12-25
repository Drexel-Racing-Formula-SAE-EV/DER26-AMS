/*
 * ams_app_config.h
 * Author: Mahad Faisal* (2026)
 *
 * What a build has when ams_build_profile.h does not say so, and the checks that stop
 * a build that does not fit together. Included by app.h.
 */
#ifndef AMS_APP_CONFIG_H
#define AMS_APP_CONFIG_H

#include "config/ams_build_profile.h"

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

#endif
