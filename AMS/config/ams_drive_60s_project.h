/*
 * ams_drive_60s_project.h
 * Author: Mahad Faisal* (2026)
 *
 * Driving on the ground with the 60S pack. Same car as the wheels-up build, but
 * none of its relaxations except the ones named here.
 */
#ifndef AMS_DRIVE_60S_PROJECT_H
#define AMS_DRIVE_60S_PROJECT_H
#include "config/ams_pack_config.h"

#if AMS_ECU_CAN_BENCH || AMS_BUILD_PROFILE != 3
#error "The driving build requires the standalone vehicle profile"
#endif
#if AMS_PACK_SEGMENTS != 4 || AMS_PACK_SERIES_CELLS != 60 || AMS_PACK_TEMPS_PER_SEGMENT != 24
#error "The driving build requires 60 cells and 96 temperature inputs"
#endif
#if DER26_CAN_BITRATE_KBPS != 1000
#error "The driving build requires 1 Mbit/s vehicle CAN"
#endif
/* C readings only: the SMB S inputs have a known routing defect. Needs
 * AMS_C_ONLY_MVP_RELEASE_REVIEWED. */
#ifndef AMS_VOLTAGE_MODE
#define AMS_VOLTAGE_MODE AMS_VOLTAGE_MODE_C_ONLY_MVP
#endif
/* The IMD PWM signal is measured and shown, and decides nothing. The IMD latch
 * in the shutdown circuit is the protection: AMS_IMD_SHUTDOWN_VALIDATED. */
#ifndef AMS_IMD_PWM_IGNORED
#define AMS_IMD_PWM_IGNORED 1
#endif
#define AMS_VEHICLE_ONLY_BUILD 1
#define AMS_CHARGER_ONLY_BUILD 0
#define AMS_ENABLE_APM_2950 0
#define AMS_ENABLE_TUNING_CAN 0
#define AMS_SOURCE_REVISION "DER26-AMS-60S-DRIVE-1M"
#endif
