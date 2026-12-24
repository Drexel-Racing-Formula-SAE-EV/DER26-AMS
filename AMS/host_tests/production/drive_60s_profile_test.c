/*
 * drive_60s_profile_test.c
 * Author: Mahad Faisal* (2026)
 *
 * Compile-only: the settings of the 60S driving build next to the wheels-up one.
 */
#include "config/ams_build_profile.h"
#include "logic/estimator/ams_soc_ekf.h"

/* The same car: needed in both builds. */
_Static_assert(AMS_VEHICLE_60S && AMS_BUILD_PROFILE == AMS_PROFILE_VEHICLE, "60S car");
_Static_assert(AMS_PACK_SERIES_CELLS == 60 && AMS_PACK_SEGMENTS * AMS_PACK_TEMPS_PER_SEGMENT == 96, "60 cells, 96 temperatures");
_Static_assert(AMS_VOLTAGE_MODE == AMS_VOLTAGE_MODE_C_ONLY_MVP, "C readings only");
_Static_assert(!AMS_PROFILE_BALANCE_RUNTIME_AUTHORITY_ALLOWED && AMS_PROFILE_BALANCE_INHIBIT_DEFAULT, "no balancing");
_Static_assert(!AMS_ENABLE_AUTO_C_OPEN_WIRE, "no automatic open-wire check");
_Static_assert(!AMS_ENABLE_AIR_AUX_FEEDBACK, "no contactor feedback inputs");
_Static_assert(AMS_ENABLE_IMD && AMS_IMD_PWM_IGNORED, "IMD PWM is shown and decides nothing");
_Static_assert(AMS_ENABLE_IWDG && AMS_ENABLE_MISSION_CAN && AMS_SOP_AUTHORITY_REQUIRED, "vehicle supervision");

#if AMS_DRIVE_60S
_Static_assert(!AMS_ENABLE_SERVICE_CLI, "nothing can be changed over the CLI");
_Static_assert(AMS_EKF_ACQ_CURRENT_ENTER_A == 0.50f && AMS_EKF_ACQ_CURRENT_ABORT_A == 1.00f, "strict start-up current");
_Static_assert(!AMS_EKF_ACQ_RESTED_FAST_PATH, "no rested-pack fast start");
_Static_assert((AMS_BUILD_CONFIG_FINGERPRINT & 0x40000000u) != 0u, "own fingerprint");
_Static_assert(((AMS_BUILD_CONFIG_FINGERPRINT & 0x80000000u) == 0u) == AMS_DRIVE_60S_TEST, "a test build shows in the fingerprint");
_Static_assert(sizeof(AMS_BUILD_PROFILE_NAME) == (AMS_DRIVE_60S_TEST ? sizeof("drive-60s-TEST") : sizeof("drive-60s")) + (AMS_FUSE_FIRST_DRIVE_REVIEWED ? sizeof("-first") - 1u : 0u), "own name");
_Static_assert(((AMS_BUILD_CONFIG_FINGERPRINT ^ 0xA5055860u) & 0x00100000u) == (AMS_FUSE_FIRST_DRIVE_REVIEWED ? 0x00100000u : 0u), "the first-drive build shows in the fingerprint");
_Static_assert(AMS_FIRST_DRIVE_CAP_A == 70.0f, "first-drive cap");
#if defined(__arm__) && AMS_DRIVE_60S_TEST
_Static_assert(!AMS_PROFILE_BMS_RUNTIME_AUTHORITY_ALLOWED, "a test image can never turn BMS_OK on");
#else
_Static_assert(AMS_PROFILE_BMS_RUNTIME_AUTHORITY_ALLOWED, "BMS_OK allowed");
#endif
#else
_Static_assert(AMS_PROFILE_BMS_RUNTIME_AUTHORITY_ALLOWED, "BMS_OK allowed");
_Static_assert(AMS_EKF_ACQ_CURRENT_ENTER_A == 2.50f && AMS_EKF_ACQ_CURRENT_ABORT_A == 3.50f && AMS_EKF_ACQ_RESTED_FAST_PATH, "wheels-up start-up kept");
#endif
