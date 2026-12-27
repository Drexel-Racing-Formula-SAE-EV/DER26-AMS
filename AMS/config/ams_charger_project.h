/* Standalone four-segment charger, not a vehicle release. Author: Mahad Faisal* (2026) */
#ifndef AMS_CHARGER_PROJECT_H
#define AMS_CHARGER_PROJECT_H
#include "config/ams_pack_config.h"
#define AMS_CHARGER_ONLY_BUILD 1
#define AMS_VEHICLE_ONLY_BUILD 0
#ifndef AMS_BUILD_PROFILE
#define AMS_BUILD_PROFILE 4
#endif
#if AMS_BUILD_PROFILE != 4 && AMS_BUILD_PROFILE != 6
#error "Select profile 4 (LV diagnostics) or 6 (charging)"
#endif
#ifndef DER26_CAN_BITRATE_KBPS
#define DER26_CAN_BITRATE_KBPS 250u
#endif
#if DER26_CAN_BITRATE_KBPS != 250u
#error "Charger requires 250 kbps CAN"
#endif
#ifndef AMS_ENABLE_APM_2950
#define AMS_ENABLE_APM_2950 0
#endif
#ifndef AMS_ENABLE_MISSION_CAN
#define AMS_ENABLE_MISSION_CAN 0
#endif
#ifndef AMS_ENABLE_TUNING_CAN
#define AMS_ENABLE_TUNING_CAN 0
#endif
#ifndef AMS_ENABLE_FAN_TASK
#define AMS_ENABLE_FAN_TASK 0
#endif
#if AMS_ENABLE_APM_2950 || AMS_ENABLE_MISSION_CAN || AMS_ENABLE_TUNING_CAN || AMS_ENABLE_FAN_TASK
#error "Standalone charging configuration mismatch"
#endif
/* Surviving SMB pull-ups validated on hardware (team confirmation). */
#ifndef AMS_TEMP_PULLUPS_TARGET_VALIDATED
#define AMS_TEMP_PULLUPS_TARGET_VALIDATED 1
#endif
#if !AMS_TEMP_PULLUPS_TARGET_VALIDATED
#error "This charging build requires validated temperature pull-ups"
#endif
#if AMS_BUILD_PROFILE == 6
#define AMS_SOURCE_REVISION "DER26-AMS-v0.5.60-60S-CHARGE-250-TIMING10"
#else
#define AMS_SOURCE_REVISION "DER26-AMS-v0.5.60-60S-LV-250-TIMING10"
#endif
#endif
