/* ams_ecu_can_bench_project.h. Author: Mahad Faisal* (2026) */
#ifndef AMS_ECU_CAN_BENCH_PROJECT_H
#define AMS_ECU_CAN_BENCH_PROJECT_H

#include "config/ams_pack_config.h"

/* Four-SMB, LV-only build for a real ECU on the DER26 vehicle bus.
 * Profile 4 owns the immutable BMS_OK and balancing inhibits. */
#ifndef AMS_BUILD_PROFILE
#define AMS_BUILD_PROFILE 4
#endif
#if AMS_BUILD_PROFILE != 4
#error "ECU CAN bench requires the inhibited Profile 4"
#endif

#define AMS_CHARGER_ONLY_BUILD 0
#define AMS_VEHICLE_ONLY_BUILD 1
#ifndef DER26_CAN_BITRATE_KBPS
#define DER26_CAN_BITRATE_KBPS 1000u
#endif
#if DER26_CAN_BITRATE_KBPS != 1000u
#error "ECU CAN bench requires 1 Mbit/s"
#endif

#define AMS_ENABLE_APM_2950 0
#define AMS_ENABLE_MISSION_CAN 1
#define AMS_ENABLE_TUNING_CAN 0
#define AMS_ENABLE_FAN_TASK 0
#define AMS_ENABLE_HIL_CAN 0
#define AMS_HIL_REPLACE_ADBMS 0
#define AMS_ENABLE_ADBMS_FAULT_INJECTION 0
#define AMS_SOURCE_REVISION "DER26-AMS-v0.5.60-60S-ECU-CAN-1M-INHIBITED"

#endif
