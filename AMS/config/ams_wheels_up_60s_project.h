/* ams_wheels_up_60s_project.h. Author: Mahad Faisal* (2026) */
#ifndef AMS_WHEELS_UP_60S_PROJECT_H
#define AMS_WHEELS_UP_60S_PROJECT_H
#include "config/ams_pack_config.h"

/* Vehicle release checks apply unchanged. No bench or charger defaults. */
#if AMS_ECU_CAN_BENCH || AMS_BUILD_PROFILE != 3
#error "Physical wheels-up requires the standalone vehicle profile"
#endif
#if AMS_PACK_SEGMENTS != 4 || AMS_PACK_SERIES_CELLS != 60 || AMS_PACK_TEMPS_PER_SEGMENT != 24
#error "Physical wheels-up requires 60 cells and 96 temperature inputs"
#endif
#if DER26_CAN_BITRATE_KBPS != 1000
#error "Physical wheels-up requires 1 Mbit/s vehicle CAN"
#endif
/* Use C for voltage decisions. Keep S diagnostics and vehicle review gate. */
#ifndef AMS_VOLTAGE_MODE
#define AMS_VOLTAGE_MODE AMS_VOLTAGE_MODE_C_ONLY_MVP
#endif
/* IMD PWM is not used for AMS readiness on the wheels-up build: the IMD task
 * still measures and publishes it, but it no longer blocks START->DISCHARGE,
 * BMS_OK (AIR permission) or raises an AMS hard fault. The hardwired IMD
 * latch in the shutdown circuit is the IMD protection. */
#ifndef AMS_IMD_PWM_IGNORED
#define AMS_IMD_PWM_IGNORED 1
#endif
#define AMS_VEHICLE_ONLY_BUILD 1
#define AMS_CHARGER_ONLY_BUILD 0
#define AMS_ENABLE_APM_2950 0
#define AMS_ENABLE_TUNING_CAN 0
#define AMS_SOURCE_REVISION "DER26-AMS-60S-WHEELS-UP-1M"
#endif
