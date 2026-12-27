/*
 * Author: Mahad Faisal* (2026)
 * DER26 AMS host-side plug-in test runner.
 *
 * This is intentionally a host test harness, not firmware code. It compiles a
 * selected subset of the production AMS C files into a desktop executable and
 * supplies fake HAL, FreeRTOS, CAN, GPIO, ADC, UART, and ADBMS shims.
 *
 * The goal is to catch logic regressions in safety/fault handling, CAN packet
 * layout, charger handling, balancing gating, and defensive input behavior
 * before touching the STM32 board. It does not prove real SPI timing, PEC,
 * thermistor calibration, charger polarity, or hardware pin mapping.
 */
#include "host_test_config.h"
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include <assert.h>
#include <setjmp.h>

#ifndef AMS_HOST_LONG_FUZZ_CYCLES
#define AMS_HOST_LONG_FUZZ_CYCLES 10000u
#endif

#ifndef AMS_HOST_CONCURRENT_FUZZ_CYCLES
#define AMS_HOST_CONCURRENT_FUZZ_CYCLES 2500u
#endif

#include "app/app.h"
#include "drivers/pack_monitor/adbms2950.h"
#include "drivers/cell_monitor/adbms6830_functions.h"
#include "logic/cells/thermistor_model.h"

#include "parts/fakes_hal.c"
#include "parts/fakes_cell_monitor.c"
#include "parts/fakes_pack_monitor_adc.c"

// Include actual implementation files so static helpers in canbus_task are testable.
#include "drivers/charger.c"
#include "drivers/fans.c"
#include "drivers/current_sensor.c"
#include "logic/current/current_fault.c"
#include "logic/cells/voltage_fault.c"
#include "logic/cells/temperature_fault.c"
#include "drivers/imd.c"
#include "logic/cells/accumulator.c"
#include "logic/cells/accumulator_stats.c"
#include "logic/cells/accumulator_balance.c"
#include "logic/faults/crash_log.c"
#include "app/update/crash_flash.c"
#include "logic/faults/ams_safety.c"
#include "logic/faults/ams_fault_log.c"
#include "logic/faults/ams_watchdog.c"
#include "ams_safety_host.h"
#include "rtos_diag_host.h"
#include "drivers/can/canbus.c"
#include "drivers/can/canbus_tx.c"
#include "drivers/can/canbus_rx.c"
#include "drivers/can/canbus_errors.c"
#include "logic/cells/ams_measurement.c"
#include "logic/estimator/ams_estimator_lut.c"
#include "logic/estimator/ams_soc_ekf.c"
#include "logic/estimator/ams_thermal_observer.c"

#include "parts/fakes_cli.c"

#include "app/tasks/canbus_task.c"
#include "app/can/can_charger.c"
#include "app/can/can_ecu_frames.c"
#include "app/can/can_frames_common.c"
#include "app/can/can_log_frames.c"
#include "app/can/can_log_estimator.c"
#include "app/can/can_log_health.c"
#include "app/tasks/cli_task.c"
#include "app/cli/cli_adbms.c"
#include "app/cli/cli_adc.c"
#include "app/cli/cli_apm.c"
#include "app/cli/cli_bringup.c"
#include "app/cli/cli_can.c"
#include "app/cli/cli_cells.c"
#include "app/cli/cli_charger.c"
#include "app/cli/cli_common.c"
#include "app/cli/cli_current.c"
#include "app/cli/cli_spi.c"
#include "app/cli/cli_spi_pins.c"
#include "app/cli/cli_status.c"
#include "app/cli/cli_system.c"
#include "app/cli/cli_temps.c"
#include "app/tasks/adbms_task.c"
#include "app/tasks/adbms_diagnostics.c"
#include "app/tasks/adbms_faults.c"
#include "app/tasks/adbms_recovery.c"
#include "app/tasks/error_task.c"
#include "app/tasks/fan_task.c"
#include "app/tasks/current_task.c"
#include "app/tasks/imd_task.c"
#include "app/tasks/estimator_task.c"

#include "parts/helpers.c"
#include "parts/cells_tests.c"
#include "parts/can_tests.c"
#include "parts/system_helpers.c"
#include "parts/current_tests.c"
#include "parts/contactor_tests.c"
#include "parts/safety_tests.c"
#include "parts/can_recovery_tests.c"
#include "parts/system_tests.c"
#include "parts/system_recovery_tests.c"
#include "parts/cli_tests.c"
#include "parts/system_stress_tests.c"
#include "parts/temperature_tests.c"
#include "parts/can_rx_tests.c"
#include "parts/estimator_tests.c"
#include "parts/charger_tests.c"
#include "parts/production_gate_tests.c"
#include "parts/cell_monitor_resilience_tests.c"
#include "parts/build_variant_tests.c"
#include "parts/charger_diagnostics_tests.c"
#include "parts/wheels_up_tests.c"

int main(void){
#if defined(AMS_HOST_WHEELS_UP_SIL)
    run_wheels_up_sil();
    return 0;
#endif
#if defined(AMS_HOST_SSA_DIAGNOSTICS_TEST)
    test_ssa_diagnostics();
    test_ssa_unplugged_charger_setup();
    return 0;
#endif
#if defined(AMS_HOST_THERMAL_INTEGRATION_TEST)
    test_thermal_shadow_adapter(); return 0;
#endif
#if defined(AMS_HOST_DIAG_SCHEDULER_TEST)
    test_phased_diagnostic_admission(); return 0;
#endif
#if defined(AMS_HOST_VEHICLE_VARIANT_TEST)
    test_vehicle_variant();return 0;
#endif
#if defined(AMS_HOST_CHARGE_REVIEW_TEST)
    test_charger_cli_dispatch_outcomes();
    test_charge_review_project();
    puts("PASS 60S full observation, pack sum, charger bounds and supervised charging");
    return 0;
#endif
#if defined(AMS_HOST_CHARGER_ONLY_TEST)
    test_charger_cli_dispatch_outcomes();
    test_charger_only_project();
    puts("PASS charger-only 250k topology, actual CLI charge/stop/rejected drive, shutdown burst, final-load inhibit");
    return 0;
#endif
#if defined(AMS_HOST_TESTDAY_CELL_POLICY_TEST)
    test_testday_known_missing_cell();
    puts("PASS four SMBs, all 60 cell charge-stop/OV/UV positions, incomplete pack invalid");
    return 0;
#endif
#if defined(AMS_HOST_TESTDAY_LOCK_TEST) && AMS_HOST_TESTDAY_LOCK_TEST
    test_testday_source_owned_inhibits();
    puts("PASS immutable observation-profile BMS_OK/balancing inhibit lock");
    return 0;
#elif defined(AMS_HOST_ONLY_CAN_LOGGER_TEST) && AMS_HOST_ONLY_CAN_LOGGER_TEST
    test_can_telemetry_pacing_and_snapshot();
    puts("PASS CAN telemetry pacing/snapshot contract");
    test_logger_can_contract_packets();
    #if AMS_ENABLE_TUNING_CAN
    test_passive_tuning_packet_contract();
    puts("PASS five-segment passive tuning telemetry contract");
    #endif
    #if AMS_ENABLE_APM_2950
    puts("PASS logger CAN contract packetization including ADBMS2950");
#else
    puts("PASS logger CAN contract packetization for single-SMB profile");
#endif
    puts("ALL AMS CAN LOGGER CONTRACT TESTS PASSED");
    return 0;
#else
    test_inhibit_wait_cannot_cancel_itself(); puts("PASS inhibit wait cannot cancel itself");
    test_inhibit_retry_cadence_and_recovery(); puts("PASS bounded inhibit retries and recovery");
    test_inhibit_new_edge_and_cli_busy(); puts("PASS new edge preserved and CLI busy queued");
    test_diagnostics_elapsed_time_not_scan_count(); puts("PASS diagnostic elapsed-time deadlines and wrap");
    test_emergency_mute_before_readiness(); puts("PASS emergency mute bootstrap preserves measurement gates");
    test_system_sil_2950_advisory_sampling_and_cli(); puts("PASS system SIL 2950 advisory sampling/CLI");
    test_system_sil_2950_requires_successful_full_ring_scan(); puts("PASS system SIL 2950 full-ring scan coordination");
    test_system_sil_deterministic_fault_injection_invariants(); puts("PASS system SIL deterministic fault-injection invariants");
    test_current_service_calibration_boundary(); puts("PASS current service calibration ownership boundary");
    test_adbms_periodic_diagnostics_and_safe_open_wire(); puts("PASS ADBMS6830 periodic diagnostics/safe open-wire");
    test_supervisor_rejects_non_operating_and_corrupt_states(); puts("PASS supervisor rejects non-operating/corrupt states");
    test_system_sil_startup_garbage_never_enables_bms(); puts("PASS system SIL startup garbage never enables BMS_OK");
    test_temp_stats(); puts("PASS temp stats");
    test_temp_invalid_and_cold_valid_fault_behavior(); puts("PASS temp invalid/cold-valid fault behavior");
    test_system_sil_temperature_startup_partial_and_stale_fail_closed(); puts("PASS system SIL temperature startup/stale fail-closed");
    test_can_telemetry_pacing_and_snapshot(); puts("PASS CAN telemetry pacing/snapshot contract");
    test_can_tx_pump_handoff_and_mailbox_fsm(); puts("PASS CAN TX pump handoff/mailbox FSM races");
    test_logger_can_contract_packets(); puts("PASS logger CAN contract packetization");
    test_charger_rx_and_tx(); puts("PASS charger RX/TX parse");
    test_measurement_epoch_contract(); puts("PASS measurement epoch/current-window contract");
    test_flight_recorder_error_task_integration(); puts("PASS flight recorder error-task integration");
    test_estimator_ra8m1_architecture_parity(); puts("PASS estimator RA8M1 architecture parity");
    test_estimator_epoch_sequence_and_timing(); puts("PASS estimator epoch sequence/timing");
    test_estimator_rejects_invalid_hardware_inputs(); puts("PASS estimator rejects invalid hardware inputs");
    test_can_rx_isr_queue_ownership_and_overflow(); puts("PASS CAN RX ISR queue ownership/overflow");
    test_current_task_measurement_state(); puts("PASS current task measurement state");
    test_air_feedback_scaffold(); puts("PASS AIR feedback disabled/fail-closed scaffold");
    test_air_monitor_nominal_sequence_and_weld_clear(); puts("PASS AIR monitor nominal sequence/weld clear");
    test_air_monitor_shutdown_rearm_and_live_precharge_proof(); puts("PASS AIR monitor shutdown rearm/live precharge proof");
    test_air_monitor_transition_state_space_and_stale_recovery(); puts("PASS AIR monitor transition state-space/stale recovery");
    test_air_monitor_ready_snapshot_integrity(); puts("PASS AIR monitor ready snapshot integrity");
    test_air_monitor_faults_freshness_and_tick_wrap(); puts("PASS AIR monitor fault/freshness/tick-wrap policy");
    test_air_monitor_seeded_invariants(); puts("PASS AIR monitor seeded invariants");
    test_fan_current_and_null_guards(); puts("PASS fan/current/null guards");
    test_imd_capture_validation(); puts("PASS IMD capture validation");
    test_periods_and_driver_edge_cases(); puts("PASS periods and driver edge cases");
    test_safety_panic_reset_watchdog_and_log(); puts("PASS safety panic/reset/log path");
    test_retained_fault_log_integrity_recovery(); puts("PASS retained fault-log integrity/recovery");
    test_watchdog_feed_gate(); puts("PASS watchdog feed gate");
    test_watchdog_boot_arm_and_startup_grace(); puts("PASS watchdog boot arm/startup grace");
    test_watchdog_start_failure_is_fail_closed(); puts("PASS watchdog start-failure fail-closed gate");
    test_can_busoff_sets_fault_and_recovers(); puts("PASS CAN bus-off fault/recovery");
#if AMS_ECU_CAN_BENCH
    test_system_sil_boot_ready_and_bms_conjunction(); puts("PASS system SIL boot/readiness/BMS conjunction");
    test_system_sil_contradictory_dhab_vs_2950_observable_non_gating(); puts("PASS system SIL DHAB vs 2950 contradiction observable/non-gating");
    test_system_sil_long_run_seeded_fuzz_invariants(); puts("PASS system SIL seeded fuzz invariants");
    test_system_sil_temperature_fan_ramp_warning_and_recovery(); puts("PASS system SIL temperature fan ramp/warning/recovery");
#elif AMS_BUILD_PROFILE == AMS_PROFILE_TESTDAY
    test_system_sil_hard_fault_and_corrupt_smb_config_fail_closed(); puts("PASS system SIL hard-fault/corrupt SMB config fail-closed");
    test_current_sensor_measurement_model(); puts("PASS current sensor measurement model");
    test_current_task_threshold_faults(); puts("PASS current task threshold faults");
#endif
    puts("ALL HOST TESTS PASSED");
    return 0;
#endif
}
