/*
 * ams_build_profile.h
 * Author: Mahad Faisal* (2026)
 *
 * One explicit build intent owns the safety-relevant feature defaults.  The
 * default image is deliberately a physically inhibited bench image.  A
 * vehicle image is impossible to compile until each target-validation gate is
 * acknowledged by the release build.
 */

#ifndef INC_AMS_BUILD_PROFILE_H_
#define INC_AMS_BUILD_PROFILE_H_

#ifndef AMS_ECU_CAN_BENCH
#define AMS_ECU_CAN_BENCH 0
#endif
#ifndef AMS_WHEELS_UP_60S
#define AMS_WHEELS_UP_60S 0
#endif
/* Driving on the ground with the 60S pack. */
#ifndef AMS_DRIVE_60S
#define AMS_DRIVE_60S 0
#endif
/* CI and the fault rig only: every release flag set without evidence. On the
 * board such an image can never turn BMS_OK on. */
#ifndef AMS_DRIVE_60S_TEST
#define AMS_DRIVE_60S_TEST 0
#endif
#if (AMS_DRIVE_60S != 0 && AMS_DRIVE_60S != 1) || (AMS_DRIVE_60S && AMS_WHEELS_UP_60S)
#error "Select either the 60S driving build or the wheels-up build"
#endif
#if AMS_DRIVE_60S_TEST && !AMS_DRIVE_60S
#error "AMS_DRIVE_60S_TEST belongs to the 60S driving build"
#endif
/* What the car with the 60S pack needs in either build. What only the wheels-up
 * build may relax uses AMS_WHEELS_UP_60S. docs/DRIVING_BUILD_60S.md lists both. */
#define AMS_VEHICLE_60S (AMS_WHEELS_UP_60S || AMS_DRIVE_60S)
/* Test and data-logging car: reading, estimator and CAN problems are logged and
 * lower the current limit, but open the shutdown circuit late or not at all.
 * Trips stay as they are. docs/TEST_RELAXED.md lists every difference. */
#ifndef AMS_TEST_RELAXED
#define AMS_TEST_RELAXED 0
#endif
#if (AMS_TEST_RELAXED != 0 && AMS_TEST_RELAXED != 1) || (AMS_TEST_RELAXED && !AMS_VEHICLE_60S)
#error "AMS_TEST_RELAXED is 0 or 1 and belongs to the 60S car builds"
#endif
/* Measures the longest critical section (drivers/interrupts_off.h). Bench only. */
#ifndef AMS_BENCH_INTERRUPTS_OFF
#define AMS_BENCH_INTERRUPTS_OFF 0
#endif
#if (AMS_BENCH_INTERRUPTS_OFF != 0 && AMS_BENCH_INTERRUPTS_OFF != 1) || (AMS_BENCH_INTERRUPTS_OFF && AMS_DRIVE_60S)
#error "AMS_BENCH_INTERRUPTS_OFF is 0 or 1 and not for the driving build"
#endif
/* All numbers the team may want to change. They are in config/settings.toml. */
#include "config/ams_settings.h"
#if AMS_WHEELS_UP_60S == 1
#include "config/ams_wheels_up_60s_project.h"
#elif AMS_DRIVE_60S == 1
#include "config/ams_drive_60s_project.h"
#elif AMS_WHEELS_UP_60S != 0
#error "Invalid AMS wheels-up selection"
#elif AMS_ECU_CAN_BENCH == 1
#include "config/ams_ecu_can_bench_project.h"
#elif AMS_ECU_CAN_BENCH == 0
#include "config/ams_charger_project.h"
#else
#error "AMS_ECU_CAN_BENCH must be zero or one"
#endif
#include "config/ams_version.h"

#define AMS_PROFILE_BENCH   1
#define AMS_PROFILE_HIL     2
#define AMS_PROFILE_VEHICLE 3
#define AMS_PROFILE_TESTDAY 4
#define AMS_PROFILE_BENCH_VALIDATION 5
#define AMS_PROFILE_CHARGE_REVIEW 6

/* TESTDAY is an observation/bring-up image. Generic service CLI must never
 * turn it into an authority image at runtime. A future evidenced release gets
 * a separately named source profile/configuration instead of overriding these. */
#define AMS_TESTDAY_BMS_RELEASE_ALLOWED      0
#define AMS_TESTDAY_BALANCE_RELEASE_ALLOWED  0
#define AMS_BENCH_VALIDATION_BMS_RELEASE_ALLOWED      0
#define AMS_BENCH_VALIDATION_BALANCE_RELEASE_ALLOWED  0

/* Optional isolated one-SMB hardware-validation variant.  The normal
 * BENCH_VALIDATION image remains the five-SMB String-A topology.  Defining
 * this to 1 selects one logical SMB on String B while retaining the same
 * compile-time BMS_OK/balancing inhibits. */
#ifndef AMS_BENCH_VALIDATION_SINGLE_SMB
#define AMS_BENCH_VALIDATION_SINGLE_SMB 0
#endif

/* Final authority gates used at the hardware-write/application boundary.
 * These are intentionally compile-time expressions, not mutable app flags.
 * TESTDAY and BENCH_VALIDATION are observation/bring-up images and cannot
 * acquire BMS_OK or balancing authority through the service CLI. */
#if AMS_DRIVE_60S_TEST && defined(__arm__)
#define AMS_DRIVE_60S_TEST_ON_BOARD 1
#else
#define AMS_DRIVE_60S_TEST_ON_BOARD 0
#endif
/* Full 60-cell observation; profile 4 remains compile-time inhibited. */
#define AMS_PROFILE_BMS_RUNTIME_AUTHORITY_ALLOWED \
    ((AMS_BUILD_PROFILE == AMS_PROFILE_CHARGE_REVIEW) || \
     (AMS_VEHICLE_60S && AMS_BUILD_PROFILE == AMS_PROFILE_VEHICLE && \
      !AMS_DRIVE_60S_TEST_ON_BOARD))
#define AMS_PROFILE_BALANCE_RUNTIME_AUTHORITY_ALLOWED \
    (((AMS_BUILD_PROFILE != AMS_PROFILE_TESTDAY) || AMS_TESTDAY_BALANCE_RELEASE_ALLOWED) && \
     ((AMS_BUILD_PROFILE != AMS_PROFILE_BENCH_VALIDATION) || AMS_BENCH_VALIDATION_BALANCE_RELEASE_ALLOWED) && \
     (AMS_BUILD_PROFILE != AMS_PROFILE_CHARGE_REVIEW) && !AMS_VEHICLE_60S)
#define AMS_BUILD_CONFIG_FINGERPRINT (0xA5055860u ^ (AMS_TEST_RELAXED ? 0x7E570000u : 0u) ^ ((AMS_ADBMS_SPI_PRESCALER_DIV ^ 256u) << 8u) ^ (AMS_ADBMS_SPI_DMA ? 0x00000080u : 0u) ^ (AMS_CLI_UART_DMA ? 0x01000000u : 0u) ^ (AMS_SPI6_CHECKED ? 0x10000000u : 0u) ^ (AMS_SPI6_REGISTER_POLL ? 0x20000000u : 0u) ^ (AMS_CURRENT_PAIRED_START ? 0x02000000u : 0u) ^ (AMS_CURRENT_TIMER_TRIGGER ? 0x08000000u : 0u) ^ (AMS_ADBMS_READY_POLL ? 0x04000000u : 0u) ^ (AMS_BENCHMARK_ICACHE ? 0x20u : 0u) ^ (AMS_BENCHMARK_DCACHE ? 0x40u : 0u) ^ (AMS_ENABLE_ADBMS_THERM_OPEN_WIRE_DIAG ? 0x10u : 0u) ^ (AMS_ENABLE_ADBMS_AUX2_REDUNDANCY ? 0x08u : 0u) ^ (AMS_DRIVE_60S ? 0x40000000u : 0u) ^ (AMS_DRIVE_60S_TEST ? 0x80000000u : 0u) ^ (AMS_FUSE_FIRST_DRIVE_REVIEWED ? 0x00100000u : 0u) ^ (AMS_CURRENT_STREAM ? 0x00200000u : 0u))

#ifndef AMS_BUILD_PROFILE
#define AMS_BUILD_PROFILE AMS_PROFILE_BENCH
#endif

/* Muad'Dib lessons-transfer diagnostics. Stage A is ordinary SRAM only;
 * retained .noinit placement is deliberately disabled until map/headroom and
 * torn-write reset recovery are target-validated. The recorder is passive and
 * must never participate in BMS authority decisions. */
#ifndef AMS_ENABLE_FLIGHT_RECORDER
#define AMS_ENABLE_FLIGHT_RECORDER 1
#endif
#ifndef AMS_FLIGHT_RECORDER_RETAINED
#define AMS_FLIGHT_RECORDER_RETAINED 0
#endif
#ifndef AMS_ENABLE_SERVICE_RECORDER_DUMP
#define AMS_ENABLE_SERVICE_RECORDER_DUMP AMS_ENABLE_SERVICE_CLI
#endif

/* Passive five-SMB ring observer used for LV bench characterization when the
 * accumulator DHAB and the thermistor mux bus are not connected.  This only
 * permits the segment EKFs to acquire an OCV-based advisory SoC using an
 * explicit zero-current/open-ring assumption and a 25 C temperature fallback.
 * It does not change measurement-valid bits, SoH/SoP authority, BMS_OK, or
 * balancing.  Disable it for any bench setup that can carry pack current. */
#ifndef AMS_ENABLE_BENCH_PASSIVE_RING_ESTIMATOR
#if (AMS_BUILD_PROFILE == AMS_PROFILE_BENCH_VALIDATION) && \
    !AMS_BENCH_VALIDATION_SINGLE_SMB
#define AMS_ENABLE_BENCH_PASSIVE_RING_ESTIMATOR 1
#else
#define AMS_ENABLE_BENCH_PASSIVE_RING_ESTIMATOR 0
#endif
#endif

#define AMS_BENCH_PASSIVE_RING_TEMP_C 25.0f
#define AMS_BENCH_PASSIVE_RING_CURRENT_UNCERTAINTY_A 0.25f

#define AMS_ESTIMATOR_TOPOLOGY_PACK     1
#define AMS_ESTIMATOR_TOPOLOGY_SEGMENTS 2

/* Cell-voltage measurement authority. The normal mode requires the independent
 * C-ADC/S-ADC comparison. C_ONLY_MVP is an explicit, compile-time degraded
 * mode for controlled bring-up while the known SMB S-input routing defect is
 * being repaired. It is never selected automatically after an S-channel fault. */
#define AMS_VOLTAGE_MODE_REDUNDANT_CS 0
#define AMS_VOLTAGE_MODE_C_ONLY_MVP   1

#ifndef AMS_VOLTAGE_MODE
#if (AMS_BUILD_PROFILE == AMS_PROFILE_TESTDAY) || \
    (AMS_BUILD_PROFILE == AMS_PROFILE_CHARGE_REVIEW) || \
    (AMS_BUILD_PROFILE == AMS_PROFILE_BENCH_VALIDATION)
#define AMS_VOLTAGE_MODE AMS_VOLTAGE_MODE_C_ONLY_MVP
#else
#define AMS_VOLTAGE_MODE AMS_VOLTAGE_MODE_REDUNDANT_CS
#endif
#endif

#ifndef AMS_C_ONLY_MVP_RELEASE_REVIEWED
#define AMS_C_ONLY_MVP_RELEASE_REVIEWED 0
#endif

/* The ADBMS6830 discharge timeout is intentionally disabled in every current
 * profile.  Passive balancing uses the explicit DCC/PWM policy and does not
 * require DCTO.  A future design that intentionally uses the device timer must
 * opt in at build time and route writes through the dedicated timer reason;
 * ordinary init, balance, recovery and configuration-stress paths remain
 * forbidden from arming it. */
#ifndef AMS_ENABLE_ADBMS_DISCHARGE_TIMER
#define AMS_ENABLE_ADBMS_DISCHARGE_TIMER 0
#endif

/* ADBMS6830 transport/diagnostic hardening.  The awake-session optimization
 * is transport-only: raw cell authority and the existing three-scan persistent
 * read-fault qualification remain unchanged.  The session guard is deliberately
 * below the 4.3 ms minimum isoSPI idle timeout and is target-calibrated using
 * the timing metrics added with this release. */
#ifndef AMS_ENABLE_ADBMS_AWAKE_SESSION
#define AMS_ENABLE_ADBMS_AWAKE_SESSION 1
#endif
#ifndef AMS_ADBMS_SESSION_GUARD_US
#define AMS_ADBMS_SESSION_GUARD_US 3000u
#endif
#ifndef AMS_ADBMS_COOPERATIVE_WAIT_MIN_US
#define AMS_ADBMS_COOPERATIVE_WAIT_MIN_US 1000u
#endif

/* ADBMS6822 Rev B table 7 and ADBMS6830B Rev 0 tables 7/9:
 * tREADY <=10 us; tWAKE <=500 us; tIDLE >=4300 us; tSLEEP >=1.8 s.
 * A 50 us warm edge interval covers both controller and chain propagation.
 * Cold wake retains the established 1 ms intervals. Warm proof expires at
 * 1 s and is withdrawn on any transport/counter failure or path change. */
#define AMS_ADBMS_WARM_WAKE_EDGE_US 50u
#define AMS_ADBMS_CORE_PROOF_MAX_AGE_MS 1000u
#define AMS_ADBMS_WAKE_EDGE_MAX_US 3000u

/* SPI6 is 108 MHz on the reviewed clock tree.  Keep /256 as the conservative
 * default until /128 or /64 is proven on the complete AMS->6822->6830 chain.
 * The code and CI support all three so the hardware A/B is a build-only change. */
#ifndef AMS_ADBMS_SPI_PRESCALER_DIV
#define AMS_ADBMS_SPI_PRESCALER_DIV 256
#endif

/* SPI6 DMA ran 86,885 transfers without an error on the inhibited bench profile
 * (docs/AMS_SPI6_REDESIGN_PLAN.md). Charge review and the vehicle profile may
 * opt in to the same transport. */
#ifndef AMS_ADBMS_SPI_DMA
#define AMS_ADBMS_SPI_DMA 0
#endif
#if AMS_ADBMS_SPI_DMA != 0 && AMS_ADBMS_SPI_DMA != 1
#error "AMS_ADBMS_SPI_DMA must be 0 or 1"
#endif
/* Opt-in bench candidates. Retain the reference transport by default. */
#ifndef AMS_SPI6_CHECKED
#define AMS_SPI6_CHECKED 0
#endif
#ifndef AMS_SPI6_REGISTER_POLL
#define AMS_SPI6_REGISTER_POLL 0
#endif
#if (AMS_SPI6_CHECKED != 0 && AMS_SPI6_CHECKED != 1) || \
    (AMS_SPI6_REGISTER_POLL != 0 && AMS_SPI6_REGISTER_POLL != 1)
#error "SPI6 candidate options must be zero or one"
#endif
#if AMS_SPI6_CHECKED && !AMS_ADBMS_SPI_DMA
#error "The checked SPI6 transport requires the project DMA backend"
#endif
#if AMS_SPI6_REGISTER_POLL && !AMS_SPI6_CHECKED
#error "Register polling requires the checked SPI6 transport"
#endif

#if AMS_ADBMS_SPI_DMA && (AMS_BUILD_PROFILE != AMS_PROFILE_TESTDAY) && \
    (AMS_BUILD_PROFILE != AMS_PROFILE_CHARGE_REVIEW) && \
    (AMS_BUILD_PROFILE != AMS_PROFILE_VEHICLE)
#error "SPI DMA is supported only in TESTDAY, CHARGE_REVIEW and VEHICLE profiles"
#endif

#ifndef AMS_CURRENT_TIMER_TRIGGER
#define AMS_CURRENT_TIMER_TRIGGER 0
#endif
#if AMS_CURRENT_TIMER_TRIGGER && (!AMS_CURRENT_PAIRED_START || AMS_BUILD_PROFILE != AMS_PROFILE_TESTDAY)
#error "Timer ADC requires inhibited paired-start bench configuration"
#endif
/* Independently selectable, inhibited bench experiments. */
#ifndef AMS_CLI_UART_DMA
#define AMS_CLI_UART_DMA 0
#endif
#ifndef AMS_CURRENT_PAIRED_START
#define AMS_CURRENT_PAIRED_START 0
#endif
#ifndef AMS_ADBMS_READY_POLL
#define AMS_ADBMS_READY_POLL 0
#endif
#if (AMS_CLI_UART_DMA != 0 && AMS_CLI_UART_DMA != 1) || \
    (AMS_CURRENT_PAIRED_START != 0 && AMS_CURRENT_PAIRED_START != 1) || \
    (AMS_ADBMS_READY_POLL != 0 && AMS_ADBMS_READY_POLL != 1)
#error "Stage 4 experiment flags must be 0 or 1"
#endif
#if (AMS_CLI_UART_DMA || AMS_CURRENT_PAIRED_START || AMS_ADBMS_READY_POLL) && AMS_BUILD_PROFILE != AMS_PROFILE_TESTDAY
#error "Stage 4 experiments require inhibited TESTDAY communications profile"
#endif

/* Enable the silicon measurement/diagnostic products without allowing them to
 * replace raw C-voltage safety authority.  FC=3 is the datasheet 21 Hz IIR. */
#ifndef AMS_ADBMS_IIR_FC
#define AMS_ADBMS_IIR_FC 3u
#endif
#ifndef AMS_ENABLE_ADBMS_AVG8_VOLTAGE
#define AMS_ENABLE_ADBMS_AVG8_VOLTAGE 1
#endif
#ifndef AMS_ENABLE_ADBMS_FILTERED_VOLTAGE
#define AMS_ENABLE_ADBMS_FILTERED_VOLTAGE 1
#endif
#ifndef AMS_ENABLE_ADBMS_STARTUP_POST
/* Bench bring-up: omit active POST stimulus; retain identity, config and
 * diagnostic baseline checks. Vehicle profiles keep startup POST enabled. */
#if (AMS_BUILD_PROFILE == AMS_PROFILE_BENCH) || \
    (AMS_BUILD_PROFILE == AMS_PROFILE_BENCH_VALIDATION) || \
    (AMS_BUILD_PROFILE == AMS_PROFILE_TESTDAY) || \
    (AMS_BUILD_PROFILE == AMS_PROFILE_CHARGE_REVIEW)
#define AMS_ENABLE_ADBMS_STARTUP_POST 0
#else
#define AMS_ENABLE_ADBMS_STARTUP_POST 1
#endif
#endif
#ifndef AMS_ENABLE_ADBMS_AUX2_REDUNDANCY
#if (AMS_BUILD_PROFILE == AMS_PROFILE_TESTDAY) || \
    (AMS_BUILD_PROFILE == AMS_PROFILE_CHARGE_REVIEW) || \
    (AMS_BUILD_PROFILE == AMS_PROFILE_BENCH_VALIDATION)
#define AMS_ENABLE_ADBMS_AUX2_REDUNDANCY 0
#else
#define AMS_ENABLE_ADBMS_AUX2_REDUNDANCY 1
#endif
#endif
#ifndef AMS_ENABLE_ADBMS_THERM_OPEN_WIRE_DIAG
#if (AMS_BUILD_PROFILE == AMS_PROFILE_TESTDAY) || \
    (AMS_BUILD_PROFILE == AMS_PROFILE_CHARGE_REVIEW) || \
    (AMS_BUILD_PROFILE == AMS_PROFILE_BENCH_VALIDATION)
#define AMS_ENABLE_ADBMS_THERM_OPEN_WIRE_DIAG 0
#else
#define AMS_ENABLE_ADBMS_THERM_OPEN_WIRE_DIAG 1
#endif
#endif
#ifndef AMS_ADBMS_AUX2_COMPARE_THRESHOLD_MV
#define AMS_ADBMS_AUX2_COMPARE_THRESHOLD_MV 20u
#endif
#ifndef AMS_ADBMS_THERM_OPEN_WIRE_PERIOD_MS
/* One mux position every 2 s gives all 24 positions diagnostic stimulus in
 * about 48 s without turning the intrusive open-wire check into scan-rate
 * traffic.  This remains observational until the real mux/NTC network is
 * characterized. */
#define AMS_ADBMS_THERM_OPEN_WIRE_PERIOD_MS 2000u
#endif
/* Initial observational thresholds for the muxed NTC open-wire stimulus.
 * They are deliberately not BMS_OK gates until hardware characterization
 * freezes the normal/open/series-resistance distributions. */
#ifndef AMS_ADBMS_THERM_OW_MIN_DELTA_MV
#define AMS_ADBMS_THERM_OW_MIN_DELTA_MV 10u
#endif
#ifndef AMS_ADBMS_THERM_OW_RECOVERY_TOL_MV
#define AMS_ADBMS_THERM_OW_RECOVERY_TOL_MV 20u
#endif
#ifndef AMS_ADBMS_AUX2_POSITIONS_PER_SECOND
#define AMS_ADBMS_AUX2_POSITIONS_PER_SECOND 4u
#endif

#define AMS_ESTIMATOR_VOLTAGE_SOURCE_RAW   0
#define AMS_ESTIMATOR_VOLTAGE_SOURCE_AVG8  1
#define AMS_ESTIMATOR_VOLTAGE_SOURCE_IIR   2
#ifndef AMS_ESTIMATOR_VOLTAGE_SOURCE
/* Research-selectable estimator input. Safety, OV/UV, freshness and SoP
 * electrical limits continue to use the raw C-voltage image. */
#define AMS_ESTIMATOR_VOLTAGE_SOURCE AMS_ESTIMATOR_VOLTAGE_SOURCE_RAW
#endif

/* The software implementation for ADI's continuous-C / periodic-S diagnostic
 * sequence is present, but current SMB hardware has the known S2N-S15N routing
 * defect.  It is impossible to enable this path in a release until the ECO is
 * explicitly acknowledged. */
#ifndef AMS_S_PATH_ECO_VALIDATED
#define AMS_S_PATH_ECO_VALIDATED 0
#endif
#ifndef AMS_ENABLE_PERIODIC_S_DIAGNOSTIC
#define AMS_ENABLE_PERIODIC_S_DIAGNOSTIC 0
#endif
#ifndef AMS_ADBMS_S_DIAGNOSTIC_PERIOD_MS
#define AMS_ADBMS_S_DIAGNOSTIC_PERIOD_MS 100u
#endif

/* Revisions identify the compiled contract and models. Vehicle release
 * validation is tracked by separate flags. */
#ifndef AMS_CAN_CONTRACT_REVISION
#define AMS_CAN_CONTRACT_REVISION "DER26-CAN-V4-1M-TXSCHED1-LOGGER3-POWER2-CURRENT2"
#endif
#ifndef AMS_THRESHOLD_REVISION
#define AMS_THRESHOLD_REVISION "DER26-SOP-system-v2"
#endif
#ifndef AMS_ESTIMATOR_MODEL_REVISION
#define AMS_ESTIMATOR_MODEL_REVISION "P42A-HPPC-v1"
#endif
#ifndef AMS_SOP_MODEL_REVISION
#define AMS_SOP_MODEL_REVISION "P42A-robust-FHPE-v3-strategy"
#endif
#ifndef AMS_SOH_MODEL_REVISION
#define AMS_SOH_MODEL_REVISION "rest-anchor-capacity-R0-v3"
#endif

#ifndef AMS_VEHICLE_PROFILE_REVIEWED
#define AMS_VEHICLE_PROFILE_REVIEWED 0
#endif
#ifndef AMS_IMD_PWM_IGNORED
#define AMS_IMD_PWM_IGNORED 0
#endif
#if AMS_IMD_PWM_IGNORED && !AMS_VEHICLE_60S
#error "AMS_IMD_PWM_IGNORED is only allowed on the 60S car builds"
#endif
/* Tested on the car: an isolation fault opens the contactors through the
 * hardwired shutdown circuit. The driving build relies on it. */
#ifndef AMS_IMD_SHUTDOWN_VALIDATED
#define AMS_IMD_SHUTDOWN_VALIDATED 0
#endif
#ifndef AMS_IMD_TARGET_VALIDATED
#define AMS_IMD_TARGET_VALIDATED 0
#endif
#ifndef AMS_IWDG_TARGET_VALIDATED
#define AMS_IWDG_TARGET_VALIDATED 0
#endif
#ifndef AMS_CURRENT_POLARITY_VALIDATED
#define AMS_CURRENT_POLARITY_VALIDATED 0
#endif
#ifndef AMS_CURRENT_CALIBRATION_VALIDATED
#define AMS_CURRENT_CALIBRATION_VALIDATED 0
#endif
#ifndef AMS_BALANCE_TARGET_VALIDATED
#define AMS_BALANCE_TARGET_VALIDATED 0
#endif
#ifndef AMS_CAN_VEHICLE_CONTRACT_VALIDATED
#define AMS_CAN_VEHICLE_CONTRACT_VALIDATED 0
#endif
#ifndef AMS_SOP_MODEL_VALIDATED
#define AMS_SOP_MODEL_VALIDATED 0
#endif
#ifndef AMS_SOP_CALIBRATION_VALIDATED
#define AMS_SOP_CALIBRATION_VALIDATED 0
#endif
#ifndef AMS_SOP_CAN_CONTRACT_VALIDATED
#define AMS_SOP_CAN_CONTRACT_VALIDATED 0
#endif
#ifndef AMS_REGEN_TARGET_VALIDATED
#define AMS_REGEN_TARGET_VALIDATED 0
#endif
#ifndef AMS_MISSION_CAN_CONTRACT_VALIDATED
#define AMS_MISSION_CAN_CONTRACT_VALIDATED 0
#endif
#ifndef AMS_FUSE_MODEL_VALIDATED
#define AMS_FUSE_MODEL_VALIDATED 0
#endif
/* The installed EAC14-80 model currently relies on an explicit low-current
 * continuation below the lowest digitized manufacturer curve point (~154 A).
 * The normal vehicle DCL is below that point, so a vehicle release must
 * separately acknowledge measured/manufacturer evidence for that 80-154 A
 * region rather than silently treating "model validated" as sufficient. */
#ifndef AMS_FUSE_LOW_CURRENT_EXTRAPOLATION_VALIDATED
#define AMS_FUSE_LOW_CURRENT_EXTRAPOLATION_VALIDATED 0
#endif

/* First drives of the 60S car, before the fuse model has evidence from a loaded
 * drive. It may stand in for both fuse flags above, because this build caps every
 * discharge limit at AMS_FIRST_DRIVE_CAP_A and ignores mission requests for more.
 * docs/DRIVING_BUILD_60S.md lists what has to be checked before it is set. */
#ifndef AMS_FUSE_FIRST_DRIVE_REVIEWED
#define AMS_FUSE_FIRST_DRIVE_REVIEWED 0
#endif
#if AMS_FUSE_FIRST_DRIVE_REVIEWED != 0 && AMS_FUSE_FIRST_DRIVE_REVIEWED != 1
#error "AMS_FUSE_FIRST_DRIVE_REVIEWED must be 0 or 1"
#endif
#if AMS_FUSE_FIRST_DRIVE_REVIEWED && !AMS_DRIVE_60S
#error "AMS_FUSE_FIRST_DRIVE_REVIEWED belongs to the 60S driving build"
#endif
#if AMS_FUSE_FIRST_DRIVE_REVIEWED && AMS_FUSE_MODEL_VALIDATED && \
    AMS_FUSE_LOW_CURRENT_EXTRAPOLATION_VALIDATED
#error "Both fuse flags are validated: clear AMS_FUSE_FIRST_DRIVE_REVIEWED"
#endif

/* The open-wire implementation can use the C path while the known S-input
 * routing defect is under repair. Automatic C-path testing is release-gated
 * because it temporarily repurposes the authoritative C conversion registers;
 * the accumulator wrapper must restore and revalidate a normal C image before
 * returning. */
#ifndef AMS_C_OPEN_WIRE_TARGET_VALIDATED
#define AMS_C_OPEN_WIRE_TARGET_VALIDATED 0
#endif
/* Vehicle release evidence for installed SMB pull-ups is tracked separately
 * from the already validated five-SMB bench temperature acquisition. */
#ifndef AMS_TEMP_PULLUPS_TARGET_VALIDATED
#define AMS_TEMP_PULLUPS_TARGET_VALIDATED 0
#endif
/* Temperature thresholds are safety-relevant policy, independent of whether
 * the mux/pull-up hardware works.  The current constants remain deliberately
 * release-gated until they are checked against the installed cells, cooling
 * system and applicable competition requirements. */
#ifndef AMS_TEMP_THRESHOLDS_VALIDATED
#define AMS_TEMP_THRESHOLDS_VALIDATED 0
#endif

/* These observers are diagnostic only until their hardware inputs and
 * calibration are separately validated. */
#ifndef AMS_PARALLEL_CONNECTION_OBSERVER_VALIDATED
#define AMS_PARALLEL_CONNECTION_OBSERVER_VALIDATED 0
#endif
/* Commands that cause a fault on purpose. Tests only. */
#ifndef AMS_FAULT_INJECTION_CLI
#define AMS_FAULT_INJECTION_CLI 0
#endif
#ifndef AMS_APM_STANDALONE_EVAL_BENCH
#define AMS_APM_STANDALONE_EVAL_BENCH 0
#endif
#ifndef AMS_MAIN_FUSE_PLAUSIBILITY_VALIDATED
#define AMS_MAIN_FUSE_PLAUSIBILITY_VALIDATED 0
#endif
#ifndef AMS_MAIN_FUSE_LOAD_VOLTAGE_TARGET_VALIDATED
#define AMS_MAIN_FUSE_LOAD_VOLTAGE_TARGET_VALIDATED 0
#endif
/* Defined here as well as in app.h because standalone driver/profile test
 * translation units include this file without including the application
 * aggregate header. */
#ifndef AMS_ENABLE_AIR_AUX_FEEDBACK
#define AMS_ENABLE_AIR_AUX_FEEDBACK 0
#endif

#if AMS_BUILD_PROFILE == AMS_PROFILE_BENCH

#define AMS_BUILD_PROFILE_NAME "bench"
#ifndef AMS_HW_BRINGUP
#define AMS_HW_BRINGUP 1
#endif
#ifndef AMS_HIL_REPLACE_ADBMS
#define AMS_HIL_REPLACE_ADBMS 0
#endif
#ifndef AMS_ENABLE_HIL_CAN
#define AMS_ENABLE_HIL_CAN 0
#endif
#ifndef AMS_ENABLE_MISSION_CAN
#define AMS_ENABLE_MISSION_CAN 0
#endif
#ifndef AMS_ENABLE_SERVICE_CLI
#define AMS_ENABLE_SERVICE_CLI 1
#endif
#ifndef AMS_ENABLE_CLI
#define AMS_ENABLE_CLI 1
#endif
#ifndef AMS_ENABLE_IMD
#define AMS_ENABLE_IMD 0
#endif
#ifndef AMS_ENABLE_IWDG
#define AMS_ENABLE_IWDG 0
#endif
#ifndef AMS_ENABLE_AUTO_TEMP_MUX_SCAN
#define AMS_ENABLE_AUTO_TEMP_MUX_SCAN 0
#endif
#ifndef AMS_ENABLE_AUTO_C_OPEN_WIRE
#define AMS_ENABLE_AUTO_C_OPEN_WIRE 0
#endif
#ifndef AMS_ENABLE_ADBMS_FAULT_INJECTION
#define AMS_ENABLE_ADBMS_FAULT_INJECTION 1
#endif
#define AMS_PROFILE_BMS_OUTPUT_INHIBIT_DEFAULT 1
#define AMS_PROFILE_BALANCE_INHIBIT_DEFAULT 1
#define AMS_SOP_AUTHORITY_REQUIRED 0

#elif AMS_BUILD_PROFILE == AMS_PROFILE_BENCH_VALIDATION

/* Hardware-validation bench image. Run physical cell and temperature scans
 * at production rate; prior five-SMB temperature validation is retained.
 * BMS_OK and balancing remain compile-time inhibited. Automatic open-wire and
 * thermistor open-wire diagnostics and fault injection remain disabled. */
#define AMS_BUILD_PROFILE_NAME "bench_validation"
#ifndef AMS_HW_BRINGUP
#define AMS_HW_BRINGUP 0
#endif
#ifndef AMS_HIL_REPLACE_ADBMS
#define AMS_HIL_REPLACE_ADBMS 0
#endif
#ifndef AMS_ENABLE_HIL_CAN
#define AMS_ENABLE_HIL_CAN 0
#endif
#ifndef AMS_ENABLE_MISSION_CAN
#define AMS_ENABLE_MISSION_CAN 0
#endif
#ifndef AMS_ENABLE_SERVICE_CLI
#define AMS_ENABLE_SERVICE_CLI 1
#endif
#ifndef AMS_ENABLE_CLI
#define AMS_ENABLE_CLI 1
#endif
#ifndef AMS_ENABLE_IMD
#define AMS_ENABLE_IMD 1
#endif
#ifndef AMS_ENABLE_IWDG
#define AMS_ENABLE_IWDG 0
#endif
#ifndef AMS_ENABLE_AUTO_TEMP_MUX_SCAN
#define AMS_ENABLE_AUTO_TEMP_MUX_SCAN 1
#endif
#ifndef AMS_ENABLE_AUTO_C_OPEN_WIRE
#define AMS_ENABLE_AUTO_C_OPEN_WIRE 0
#endif
#ifndef AMS_ENABLE_ADBMS_FAULT_INJECTION
#define AMS_ENABLE_ADBMS_FAULT_INJECTION 0
#endif
#define AMS_PROFILE_BMS_OUTPUT_INHIBIT_DEFAULT 1
#define AMS_PROFILE_BALANCE_INHIBIT_DEFAULT 1
#define AMS_SOP_AUTHORITY_REQUIRED 0

#elif AMS_BUILD_PROFILE == AMS_PROFILE_TESTDAY

/* Acquisition image for controlled bench testing.
 * All real measurement paths execute at their intended rate, but physical
 * BMS permission and balancing remain source-owned inhibited. */
#if AMS_ECU_CAN_BENCH
#define AMS_BUILD_PROFILE_NAME "ecu-can-bench-60s-1m"
#else
#define AMS_BUILD_PROFILE_NAME "charger-lv-60s-250"
#endif
#ifndef AMS_HW_BRINGUP
#define AMS_HW_BRINGUP 0
#endif
#ifndef AMS_HIL_REPLACE_ADBMS
#define AMS_HIL_REPLACE_ADBMS 0
#endif
#ifndef AMS_ENABLE_HIL_CAN
#define AMS_ENABLE_HIL_CAN 0
#endif
#ifndef AMS_ENABLE_MISSION_CAN
#define AMS_ENABLE_MISSION_CAN 1
#endif
#ifndef AMS_ENABLE_SERVICE_CLI
#define AMS_ENABLE_SERVICE_CLI 1
#endif
#ifndef AMS_ENABLE_CLI
#define AMS_ENABLE_CLI 1
#endif
#ifndef AMS_ENABLE_IMD
#define AMS_ENABLE_IMD 1
#endif
#ifndef AMS_ENABLE_IWDG
#define AMS_ENABLE_IWDG 1
#endif
#ifndef AMS_ENABLE_AUTO_TEMP_MUX_SCAN
#define AMS_ENABLE_AUTO_TEMP_MUX_SCAN 1
#endif
#ifndef AMS_ENABLE_AUTO_C_OPEN_WIRE
#define AMS_ENABLE_AUTO_C_OPEN_WIRE 0
#endif
#ifndef AMS_ENABLE_ADBMS_FAULT_INJECTION
#define AMS_ENABLE_ADBMS_FAULT_INJECTION 0
#endif
#define AMS_PROFILE_BMS_OUTPUT_INHIBIT_DEFAULT 1
#define AMS_PROFILE_BALANCE_INHIBIT_DEFAULT 1
#define AMS_SOP_AUTHORITY_REQUIRED 0

#elif AMS_BUILD_PROFILE == AMS_PROFILE_CHARGE_REVIEW

/* Full-observation standalone charge profile. */
#define AMS_BUILD_PROFILE_NAME "charger-60s-250"
#ifndef AMS_HW_BRINGUP
#define AMS_HW_BRINGUP 0
#endif
#ifndef AMS_HIL_REPLACE_ADBMS
#define AMS_HIL_REPLACE_ADBMS 0
#endif
#ifndef AMS_ENABLE_HIL_CAN
#define AMS_ENABLE_HIL_CAN 0
#endif
#ifndef AMS_ENABLE_MISSION_CAN
#define AMS_ENABLE_MISSION_CAN 0
#endif
#ifndef AMS_ENABLE_SERVICE_CLI
#define AMS_ENABLE_SERVICE_CLI 1
#endif
#ifndef AMS_ENABLE_CLI
#define AMS_ENABLE_CLI 1
#endif
#ifndef AMS_ENABLE_IMD
#define AMS_ENABLE_IMD 1
#endif
#ifndef AMS_ENABLE_IWDG
#define AMS_ENABLE_IWDG 1
#endif
#ifndef AMS_ENABLE_AUTO_TEMP_MUX_SCAN
#define AMS_ENABLE_AUTO_TEMP_MUX_SCAN 1
#endif
#ifndef AMS_ENABLE_AUTO_C_OPEN_WIRE
#define AMS_ENABLE_AUTO_C_OPEN_WIRE 0
#endif
#ifndef AMS_ENABLE_ADBMS_FAULT_INJECTION
#define AMS_ENABLE_ADBMS_FAULT_INJECTION 0
#endif
#define AMS_PROFILE_BMS_OUTPUT_INHIBIT_DEFAULT 1
#define AMS_PROFILE_BALANCE_INHIBIT_DEFAULT 1
#define AMS_SOP_AUTHORITY_REQUIRED 0

#elif AMS_BUILD_PROFILE == AMS_PROFILE_HIL

#define AMS_BUILD_PROFILE_NAME "hil"
#ifndef AMS_HW_BRINGUP
#define AMS_HW_BRINGUP 0
#endif
#ifndef AMS_HIL_REPLACE_ADBMS
#define AMS_HIL_REPLACE_ADBMS 1
#endif
#ifndef AMS_ENABLE_HIL_CAN
#define AMS_ENABLE_HIL_CAN 1
#endif
#ifndef AMS_ENABLE_MISSION_CAN
#define AMS_ENABLE_MISSION_CAN 0
#endif
#ifndef AMS_ENABLE_SERVICE_CLI
#define AMS_ENABLE_SERVICE_CLI 1
#endif
#ifndef AMS_ENABLE_CLI
#define AMS_ENABLE_CLI 1
#endif
#ifndef AMS_ENABLE_IMD
#define AMS_ENABLE_IMD 0
#endif
#ifndef AMS_ENABLE_IWDG
#define AMS_ENABLE_IWDG 0
#endif
#ifndef AMS_ENABLE_AUTO_TEMP_MUX_SCAN
#define AMS_ENABLE_AUTO_TEMP_MUX_SCAN 0
#endif
#ifndef AMS_ENABLE_AUTO_C_OPEN_WIRE
#define AMS_ENABLE_AUTO_C_OPEN_WIRE 0
#endif
#ifndef AMS_ENABLE_ADBMS_FAULT_INJECTION
#define AMS_ENABLE_ADBMS_FAULT_INJECTION 0
#endif
#define AMS_PROFILE_BMS_OUTPUT_INHIBIT_DEFAULT 1
#define AMS_PROFILE_BALANCE_INHIBIT_DEFAULT 1
#define AMS_SOP_AUTHORITY_REQUIRED 0

#elif AMS_BUILD_PROFILE == AMS_PROFILE_VEHICLE

#if AMS_WHEELS_UP_60S
#define AMS_BUILD_PROFILE_NAME "wheels-up-60s-1m"
#elif AMS_FUSE_FIRST_DRIVE_REVIEWED && AMS_DRIVE_60S_TEST
#define AMS_BUILD_PROFILE_NAME "drive-60s-first-TEST"
#elif AMS_FUSE_FIRST_DRIVE_REVIEWED
#define AMS_BUILD_PROFILE_NAME "drive-60s-first"
#elif AMS_DRIVE_60S_TEST
#define AMS_BUILD_PROFILE_NAME "drive-60s-TEST"
#elif AMS_DRIVE_60S
#define AMS_BUILD_PROFILE_NAME "drive-60s"
#else
#define AMS_BUILD_PROFILE_NAME "vehicle"
#endif
#ifndef AMS_HW_BRINGUP
#define AMS_HW_BRINGUP 0
#endif
#ifndef AMS_HIL_REPLACE_ADBMS
#define AMS_HIL_REPLACE_ADBMS 0
#endif
#ifndef AMS_ENABLE_HIL_CAN
#define AMS_ENABLE_HIL_CAN 0
#endif
#ifndef AMS_ENABLE_MISSION_CAN
#define AMS_ENABLE_MISSION_CAN 1
#endif
#ifndef AMS_ENABLE_SERVICE_CLI
#define AMS_ENABLE_SERVICE_CLI 0
#endif
#ifndef AMS_ENABLE_CLI
#define AMS_ENABLE_CLI 0
#endif
#ifndef AMS_ENABLE_IMD
#define AMS_ENABLE_IMD 1
#endif
#ifndef AMS_ENABLE_IWDG
#define AMS_ENABLE_IWDG 1
#endif
#ifndef AMS_ENABLE_AUTO_TEMP_MUX_SCAN
#define AMS_ENABLE_AUTO_TEMP_MUX_SCAN 1
#endif
/* 60S car: automatic C-path open-wire scanning is off (operator decision,
 * 2026-12-13); open-wire is checked manually with `spi owc`.
 * Re-enabling it requires AMS_C_OPEN_WIRE_TARGET_VALIDATED=1 below. */
#ifndef AMS_ENABLE_AUTO_C_OPEN_WIRE
#if AMS_VEHICLE_60S
#define AMS_ENABLE_AUTO_C_OPEN_WIRE 0
#else
#define AMS_ENABLE_AUTO_C_OPEN_WIRE 1
#endif
#endif
#ifndef AMS_ENABLE_ADBMS_FAULT_INJECTION
#define AMS_ENABLE_ADBMS_FAULT_INJECTION 0
#endif
#define AMS_PROFILE_BMS_OUTPUT_INHIBIT_DEFAULT 0
#define AMS_PROFILE_BALANCE_INHIBIT_DEFAULT AMS_VEHICLE_60S
#define AMS_SOP_AUTHORITY_REQUIRED 1

#if !AMS_VEHICLE_PROFILE_REVIEWED
#error "Vehicle profile requires AMS_VEHICLE_PROFILE_REVIEWED=1"
#endif
#if AMS_DRIVE_60S && !AMS_IMD_SHUTDOWN_VALIDATED
#error "Driving build requires the hardwired IMD shutdown tested on the car (AMS_IMD_SHUTDOWN_VALIDATED)"
#endif
#if !AMS_IMD_TARGET_VALIDATED && !(AMS_DRIVE_60S && AMS_IMD_PWM_IGNORED)
#error "Vehicle profile requires physically validated IMD input"
#endif
#if !AMS_IWDG_TARGET_VALIDATED
#error "Vehicle profile requires target watchdog reset validation"
#endif
#if !AMS_CURRENT_POLARITY_VALIDATED
#error "Vehicle profile requires signed DHAB discharge/charge validation"
#endif
#if !AMS_CURRENT_CALIBRATION_VALIDATED
#error "Vehicle profile requires a validated DHAB calibration and uncertainty procedure"
#endif
/* 60S car: the measured DHAB calibration record is compiled in and
 * applied at boot (current_task.c). Without it the current is never
 * "calibrated", SoP returns zero authority and the ECU never gets torque. */
#if AMS_VEHICLE_60S
#if !defined(AMS_DHAB_CAL_ID) || !defined(AMS_DHAB_CAL_CAPTURE_TIME_S) || \
    !defined(AMS_DHAB_CAL_ZERO_OFFSET_50A_MA) || \
    !defined(AMS_DHAB_CAL_ZERO_OFFSET_800A_MA) || \
    !defined(AMS_DHAB_CAL_ADC_VREF_UV) || !defined(AMS_DHAB_CAL_SUPPLY_UV) || \
    !defined(AMS_DHAB_CAL_TEMP_DECI_C) || \
    !defined(AMS_DHAB_CAL_UNCERTAINTY_50A_MA) || \
    !defined(AMS_DHAB_CAL_UNCERTAINTY_800A_MA)
#error "The 60S car requires the measured DHAB calibration record (AMS_DHAB_CAL_*); without it SoP never authorizes discharge"
#elif (AMS_DHAB_CAL_ID) == 0
#error "AMS_DHAB_CAL_ID must be nonzero"
#endif
#endif
#if AMS_VEHICLE_60S && (AMS_PROFILE_BALANCE_RUNTIME_AUTHORITY_ALLOWED || \
    !AMS_PROFILE_BALANCE_INHIBIT_DEFAULT || AMS_ENABLE_ADBMS_DISCHARGE_TIMER)
#error "The 60S car requires balancing inhibited and discharge timer disabled"
#endif
#if AMS_PROFILE_BALANCE_RUNTIME_AUTHORITY_ALLOWED && !AMS_BALANCE_TARGET_VALIDATED
#error "Vehicle profile requires measured balance current/on-time/thermal validation"
#endif
#if !AMS_CAN_VEHICLE_CONTRACT_VALIDATED
#error "Vehicle profile requires reviewed whole-vehicle CAN timing and stale-data policy"
#endif
#if !AMS_SOP_MODEL_VALIDATED
#error "Vehicle profile requires target-validated SoP electrothermal model and WCET evidence"
#endif
#if !AMS_SOP_CALIBRATION_VALIDATED
#error "Vehicle profile requires reviewed SoP uncertainty and hardware-limit calibration"
#endif
#if !AMS_SOP_CAN_CONTRACT_VALIDATED
#error "Vehicle profile requires ECU-tested SoP/SoH CAN freshness and fail-zero contract"
#endif
#if !AMS_MISSION_CAN_CONTRACT_VALIDATED
#error "Vehicle profile requires validated ECU-to-AMS mission request CAN contract"
#endif
#if !AMS_FUSE_MODEL_VALIDATED && !AMS_FUSE_FIRST_DRIVE_REVIEWED
#error "Vehicle profile requires installed EAC14-80 thermal-model calibration"
#endif
#if !AMS_FUSE_LOW_CURRENT_EXTRAPOLATION_VALIDATED && !AMS_FUSE_FIRST_DRIVE_REVIEWED
#error "Vehicle profile requires evidence for EAC14-80 low-current curve extrapolation"
#endif
#if AMS_DRIVE_60S && AMS_ENABLE_AUTO_C_OPEN_WIRE
#error "Driving build: the automatic open-wire check stays off"
#endif
#if AMS_ENABLE_AUTO_C_OPEN_WIRE && !AMS_C_OPEN_WIRE_TARGET_VALIDATED
#error "Vehicle automatic C-path open-wire requires target validation and restore-scan evidence"
#endif
#if AMS_ENABLE_AUTO_TEMP_MUX_SCAN && !AMS_TEMP_PULLUPS_TARGET_VALIDATED
#error "Vehicle automatic temperature scan requires corrected and validated SMB GPIO pull-ups"
#endif
#if !AMS_TEMP_THRESHOLDS_VALIDATED
#error "Vehicle profile requires reviewed accumulator temperature thresholds"
#endif
#ifndef AMS_BUILD_GIT_COMMIT
#error "Vehicle profile requires an explicit immutable source commit in the build manifest"
#endif
#if !defined(AMS_CURRENT_CALIBRATION_REVISION) && !AMS_WHEELS_UP_60S
#error "Vehicle profile requires an explicit current-calibration revision"
#endif
#ifndef AMS_CAN_CONTRACT_REVISION
#error "Vehicle profile requires an explicit CAN contract revision"
#endif
#ifndef AMS_THRESHOLD_REVISION
#error "Vehicle profile requires an explicit threshold revision"
#endif
#ifndef AMS_ESTIMATOR_MODEL_REVISION
#error "Vehicle profile requires an explicit estimator-model revision"
#endif
#ifndef AMS_SOP_MODEL_REVISION
#error "Vehicle profile requires an explicit SoP model revision"
#endif
#ifndef AMS_SOH_MODEL_REVISION
#error "Vehicle profile requires an explicit SoH model revision"
#endif
#if AMS_HW_BRINGUP || AMS_HIL_REPLACE_ADBMS || AMS_ENABLE_HIL_CAN || \
    (AMS_ENABLE_SERVICE_CLI && !AMS_WHEELS_UP_60S)
#error "Vehicle profile forbids bring-up, HIL injection and (except wheels-up) service mutation"
#endif
#if !AMS_ENABLE_IMD || !AMS_ENABLE_IWDG || !AMS_ENABLE_MISSION_CAN
#error "Vehicle profile requires IMD, IWDG and supervised mission CAN"
#endif

#else
#error "AMS_BUILD_PROFILE must be BENCH, HIL, TESTDAY, BENCH_VALIDATION, CHARGE_REVIEW or VEHICLE"
#endif

/* DER26-CAN-V4 publication policy. Safety/status/power authority remains at
 * 10 Hz. The complete passive cell/temp/detail snapshot is generated at 2 Hz
 * and serialized asynchronously by the bxCAN TX-complete service. Measurement,
 * protection and estimator execution rates are unchanged. */
#ifndef AMS_CAN_DETAIL_FULL_PERIOD_MS
#define AMS_CAN_DETAIL_FULL_PERIOD_MS 500u
#endif
#ifndef AMS_CAN_PROTECTED_PERIOD_MS
#define AMS_CAN_PROTECTED_PERIOD_MS 100u
#endif
#ifndef AMS_ENABLE_LEGACY_CAN_TELEMETRY
#define AMS_ENABLE_LEGACY_CAN_TELEMETRY 0
#endif

#if AMS_CAN_DETAIL_FULL_PERIOD_MS < 100u
#error "AMS CAN detail period must be >=100 ms"
#endif
#if AMS_CAN_PROTECTED_PERIOD_MS != 100u
#error "DER26-CAN-V4 protected publication contract is 100 ms / 10 Hz"
#endif
#if (AMS_ENABLE_LEGACY_CAN_TELEMETRY != 0) && (AMS_ENABLE_LEGACY_CAN_TELEMETRY != 1)
#error "AMS_ENABLE_LEGACY_CAN_TELEMETRY must be 0 or 1"
#endif
#if (AMS_BUILD_PROFILE == AMS_PROFILE_VEHICLE) && AMS_ENABLE_LEGACY_CAN_TELEMETRY
#error "DER26-CAN-V4 vehicle build forbids legacy bulk telemetry compatibility frames"
#endif
/* Compatibility alias for older host tests/tools. It is no longer used by the
 * production TX scheduler and must not be used to pace physical transmission. */
#ifndef AMS_CAN_DETAIL_DIVIDER
#define AMS_CAN_DETAIL_DIVIDER 5u
#endif


#if (AMS_ENABLE_ADBMS_AWAKE_SESSION != 0) && (AMS_ENABLE_ADBMS_AWAKE_SESSION != 1)
#error "AMS_ENABLE_ADBMS_AWAKE_SESSION must be 0 or 1"
#endif
#if (AMS_ADBMS_SESSION_GUARD_US >= 4300u)
#error "ADBMS session guard must remain below the 4.3 ms minimum isoSPI idle timeout"
#endif
#if (AMS_ADBMS_SPI_PRESCALER_DIV != 256) && \
    (AMS_ADBMS_SPI_PRESCALER_DIV != 128) && \
    (AMS_ADBMS_SPI_PRESCALER_DIV != 64)
#error "ADBMS SPI prescaler experiment supports only /256, /128, or /64"
#endif
#if (AMS_ADBMS_IIR_FC > 7u)
#error "ADBMS6830 IIR FC field is 3 bits"
#endif
#if (AMS_ADBMS_AUX2_POSITIONS_PER_SECOND == 0u) || \
    (AMS_ADBMS_AUX2_POSITIONS_PER_SECOND > 1000u)
#error "AUX2 diagnostic cadence must be 1..1000 positions/second"
#endif
#if (AMS_ESTIMATOR_VOLTAGE_SOURCE != AMS_ESTIMATOR_VOLTAGE_SOURCE_RAW) && \
    (AMS_ESTIMATOR_VOLTAGE_SOURCE != AMS_ESTIMATOR_VOLTAGE_SOURCE_AVG8) && \
    (AMS_ESTIMATOR_VOLTAGE_SOURCE != AMS_ESTIMATOR_VOLTAGE_SOURCE_IIR)
#error "AMS_ESTIMATOR_VOLTAGE_SOURCE must be RAW, AVG8, or IIR"
#endif
#if AMS_ENABLE_PERIODIC_S_DIAGNOSTIC && !AMS_S_PATH_ECO_VALIDATED
#error "Periodic S diagnostic requires AMS_S_PATH_ECO_VALIDATED=1"
#endif
#if (AMS_ENABLE_ADBMS_AVG8_VOLTAGE != 0) && (AMS_ENABLE_ADBMS_AVG8_VOLTAGE != 1)
#error "AMS_ENABLE_ADBMS_AVG8_VOLTAGE must be 0 or 1"
#endif
#if (AMS_ENABLE_ADBMS_FILTERED_VOLTAGE != 0) && (AMS_ENABLE_ADBMS_FILTERED_VOLTAGE != 1)
#error "AMS_ENABLE_ADBMS_FILTERED_VOLTAGE must be 0 or 1"
#endif
#if (AMS_ENABLE_ADBMS_AUX2_REDUNDANCY != 0) && (AMS_ENABLE_ADBMS_AUX2_REDUNDANCY != 1)
#error "AMS_ENABLE_ADBMS_AUX2_REDUNDANCY must be 0 or 1"
#endif

#if (AMS_ENABLE_AUTO_TEMP_MUX_SCAN != 0) && (AMS_ENABLE_AUTO_TEMP_MUX_SCAN != 1)
#error "AMS_ENABLE_AUTO_TEMP_MUX_SCAN must be 0 or 1"
#endif

#if (AMS_ENABLE_BENCH_PASSIVE_RING_ESTIMATOR != 0) && \
    (AMS_ENABLE_BENCH_PASSIVE_RING_ESTIMATOR != 1)
#error "AMS_ENABLE_BENCH_PASSIVE_RING_ESTIMATOR must be 0 or 1"
#endif

#if AMS_ENABLE_BENCH_PASSIVE_RING_ESTIMATOR && \
    ((AMS_BUILD_PROFILE != AMS_PROFILE_BENCH_VALIDATION) || \
     AMS_BENCH_VALIDATION_SINGLE_SMB)
#error "Passive ring estimator is restricted to the five-SMB BENCH_VALIDATION profile"
#endif

#if (AMS_ENABLE_ADBMS_FAULT_INJECTION != 0) && \
    (AMS_ENABLE_ADBMS_FAULT_INJECTION != 1)
#error "AMS_ENABLE_ADBMS_FAULT_INJECTION must be 0 or 1"
#endif

#if (AMS_ENABLE_ADBMS_DISCHARGE_TIMER != 0) && \
    (AMS_ENABLE_ADBMS_DISCHARGE_TIMER != 1)
#error "AMS_ENABLE_ADBMS_DISCHARGE_TIMER must be 0 or 1"
#endif

#if (AMS_ENABLE_AUTO_C_OPEN_WIRE != 0) && (AMS_ENABLE_AUTO_C_OPEN_WIRE != 1)
#error "AMS_ENABLE_AUTO_C_OPEN_WIRE must be 0 or 1"
#endif

#if (AMS_TEMP_PULLUPS_TARGET_VALIDATED != 0) && \
    (AMS_TEMP_PULLUPS_TARGET_VALIDATED != 1)
#error "AMS_TEMP_PULLUPS_TARGET_VALIDATED must be 0 or 1"
#endif

#if (AMS_TEMP_THRESHOLDS_VALIDATED != 0) && \
    (AMS_TEMP_THRESHOLDS_VALIDATED != 1)
#error "AMS_TEMP_THRESHOLDS_VALIDATED must be 0 or 1"
#endif

#if (AMS_C_OPEN_WIRE_TARGET_VALIDATED != 0) && \
    (AMS_C_OPEN_WIRE_TARGET_VALIDATED != 1)
#error "AMS_C_OPEN_WIRE_TARGET_VALIDATED must be 0 or 1"
#endif

#if (AMS_PARALLEL_CONNECTION_OBSERVER_VALIDATED != 0) && \
    (AMS_PARALLEL_CONNECTION_OBSERVER_VALIDATED != 1)
#error "AMS_PARALLEL_CONNECTION_OBSERVER_VALIDATED must be 0 or 1"
#endif

#if (AMS_MAIN_FUSE_PLAUSIBILITY_VALIDATED != 0) && \
    (AMS_MAIN_FUSE_PLAUSIBILITY_VALIDATED != 1)
#error "AMS_MAIN_FUSE_PLAUSIBILITY_VALIDATED must be 0 or 1"
#endif

#if (AMS_MAIN_FUSE_LOAD_VOLTAGE_TARGET_VALIDATED != 0) && \
    (AMS_MAIN_FUSE_LOAD_VOLTAGE_TARGET_VALIDATED != 1)
#error "AMS_MAIN_FUSE_LOAD_VOLTAGE_TARGET_VALIDATED must be 0 or 1"
#endif

#if AMS_PARALLEL_CONNECTION_OBSERVER_VALIDATED && \
    (!AMS_CURRENT_POLARITY_VALIDATED || !AMS_CURRENT_CALIBRATION_VALIDATED)
#error "Parallel-connection observer validation requires validated current polarity and calibration"
#endif

#if AMS_MAIN_FUSE_PLAUSIBILITY_VALIDATED && \
    (!AMS_ENABLE_AIR_AUX_FEEDBACK || !AMS_CURRENT_CALIBRATION_VALIDATED || \
     !AMS_MAIN_FUSE_LOAD_VOLTAGE_TARGET_VALIDATED)
#error "Main-fuse plausibility validation requires authoritative AIR feedback, calibrated current and independent load-side voltage"
#endif

#if AMS_ENABLE_ADBMS_FAULT_INJECTION && !AMS_ENABLE_SERVICE_CLI
#error "ADBMS fault injection requires the service CLI"
#endif

#if (AMS_ENABLE_CLI != 0) && (AMS_ENABLE_CLI != 1)
#error "AMS_ENABLE_CLI must be 0 or 1"
#endif
#if (AMS_ENABLE_FLIGHT_RECORDER != 0) && (AMS_ENABLE_FLIGHT_RECORDER != 1)
#error "AMS_ENABLE_FLIGHT_RECORDER must be 0 or 1"
#endif
#if (AMS_FLIGHT_RECORDER_RETAINED != 0) && (AMS_FLIGHT_RECORDER_RETAINED != 1)
#error "AMS_FLIGHT_RECORDER_RETAINED must be 0 or 1"
#endif
#if AMS_FLIGHT_RECORDER_RETAINED && !AMS_ENABLE_FLIGHT_RECORDER
#error "Retained flight recorder requires AMS_ENABLE_FLIGHT_RECORDER=1"
#endif
#if AMS_ENABLE_SERVICE_RECORDER_DUMP && !AMS_ENABLE_CLI
#error "Recorder CLI dump requires CLI transport"
#endif
#if AMS_ENABLE_SERVICE_CLI && !AMS_ENABLE_CLI
#error "Service CLI mutation requires the diagnostic CLI task/UART"
#endif
/* Vehicle builds leave the CLI out unless the build asks for it: read-only
 * anywhere, service commands only in the wheels-up build (check above). */

#if (AMS_VOLTAGE_MODE != AMS_VOLTAGE_MODE_REDUNDANT_CS) && \
    (AMS_VOLTAGE_MODE != AMS_VOLTAGE_MODE_C_ONLY_MVP)
#error "AMS_VOLTAGE_MODE must be REDUNDANT_CS or C_ONLY_MVP"
#endif

#if (AMS_BUILD_PROFILE == AMS_PROFILE_VEHICLE) && \
    (AMS_VOLTAGE_MODE == AMS_VOLTAGE_MODE_C_ONLY_MVP) && \
    !AMS_C_ONLY_MVP_RELEASE_REVIEWED
#error "Vehicle C-only voltage mode requires AMS_C_ONLY_MVP_RELEASE_REVIEWED=1"
#endif

#ifndef AMS_ESTIMATOR_DEFAULT_TOPOLOGY
#if (AMS_BUILD_PROFILE == AMS_PROFILE_VEHICLE) || \
    (AMS_BUILD_PROFILE == AMS_PROFILE_TESTDAY) || \
    (AMS_BUILD_PROFILE == AMS_PROFILE_CHARGE_REVIEW) || \
    ((AMS_BUILD_PROFILE == AMS_PROFILE_BENCH_VALIDATION) && !AMS_BENCH_VALIDATION_SINGLE_SMB)
#define AMS_ESTIMATOR_DEFAULT_TOPOLOGY AMS_ESTIMATOR_TOPOLOGY_SEGMENTS
#else
#define AMS_ESTIMATOR_DEFAULT_TOPOLOGY AMS_ESTIMATOR_TOPOLOGY_PACK
#endif
#endif

#if (AMS_ESTIMATOR_DEFAULT_TOPOLOGY != AMS_ESTIMATOR_TOPOLOGY_PACK) && \
    (AMS_ESTIMATOR_DEFAULT_TOPOLOGY != AMS_ESTIMATOR_TOPOLOGY_SEGMENTS)
#error "AMS_ESTIMATOR_DEFAULT_TOPOLOGY must be PACK or SEGMENTS"
#endif

/* The current HIL measurement frame carries one pack voltage and one pack
 * temperature.  It cannot truthfully drive five local segment estimators. */
#if (AMS_BUILD_PROFILE == AMS_PROFILE_HIL) && \
    (AMS_ESTIMATOR_DEFAULT_TOPOLOGY != AMS_ESTIMATOR_TOPOLOGY_PACK)
#error "Current HIL CAN contract supports pack estimator topology only"
#endif

#if (AMS_BUILD_PROFILE == AMS_PROFILE_HIL) && \
    (!AMS_ENABLE_HIL_CAN || !AMS_HIL_REPLACE_ADBMS)
#error "HIL profile requires CAN injection and ADBMS replacement"
#endif

#ifndef AMS_BUILD_GIT_COMMIT
#define AMS_BUILD_GIT_COMMIT AMS_SOURCE_REVISION
#endif
#ifndef AMS_CURRENT_CALIBRATION_REVISION
#if AMS_WHEELS_UP_60S
#define AMS_CURRENT_CALIBRATION_REVISION "unspecified"
#else
#define AMS_CURRENT_CALIBRATION_REVISION "DHAB-unvalidated-v0"
#endif
#endif

/* Fans are absent on the one-SMB bench and this TESTDAY vehicle setup.
 * Omit their task and required heartbeat in those profiles. */
#ifndef AMS_ENABLE_FAN_TASK
#define AMS_ENABLE_FAN_TASK \
    (!((AMS_BUILD_PROFILE == AMS_PROFILE_TESTDAY) || \
       (AMS_BUILD_PROFILE == AMS_PROFILE_CHARGE_REVIEW) || \
       ((AMS_BUILD_PROFILE == AMS_PROFILE_BENCH_VALIDATION) && \
        AMS_BENCH_VALIDATION_SINGLE_SMB)))
#endif

/* Shared acquisition cadence: driver freshness and task scheduling must use
 * the same compile-time period, including hardware-bringup overrides. */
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


/* Pack current sampled in the background, drivers/current_stream.h. */
#ifndef AMS_CURRENT_STREAM
#define AMS_CURRENT_STREAM 0
#endif
#if (AMS_CURRENT_STREAM != 0 && AMS_CURRENT_STREAM != 1) || (AMS_CURRENT_STREAM && !AMS_VEHICLE_60S && !defined(AMS_HOST_TEST))
#error "AMS_CURRENT_STREAM is 0 or 1 and belongs to the 60S car builds"
#endif

/* Independent opt-in benchmark. Never enable D-cache implicitly. */
#ifndef AMS_BENCHMARK_ICACHE
#define AMS_BENCHMARK_ICACHE 0
#endif
#if (AMS_BENCHMARK_ICACHE != 0) && (AMS_BENCHMARK_ICACHE != 1)
#error "AMS_BENCHMARK_ICACHE must be 0 or 1"
#endif

/* Explicit bench-only D-cache experiment; DMA buffers already own full cache lines. */
#ifndef AMS_BENCHMARK_DCACHE
#define AMS_BENCHMARK_DCACHE 0
#endif
#if AMS_BENCHMARK_DCACHE != 0 && AMS_BENCHMARK_DCACHE != 1
#error "AMS_BENCHMARK_DCACHE must be 0 or 1"
#endif
#if AMS_BENCHMARK_DCACHE && AMS_BUILD_PROFILE != AMS_PROFILE_TESTDAY
#error "D-cache benchmark requires inhibited profile 4"
#endif
#if AMS_FLIGHT_RECORDER_RETAINED && AMS_BENCHMARK_DCACHE
#error "Retained flight recorder requires uncached RAM (disable the D-cache benchmark)"
#endif

/* RAW-only telemetry decimation; selected AVG8/IIR estimators remain full-rate. */
#ifndef AMS_ADBMS_OPTIONAL_PRODUCT_DIVISOR
#define AMS_ADBMS_OPTIONAL_PRODUCT_DIVISOR 5u
#endif
#if AMS_ADBMS_OPTIONAL_PRODUCT_DIVISOR < 1 || AMS_ADBMS_OPTIONAL_PRODUCT_DIVISOR > 10
#error "Optional product divisor must be 1..10"
#endif
#endif /* INC_AMS_BUILD_PROFILE_H_ */
