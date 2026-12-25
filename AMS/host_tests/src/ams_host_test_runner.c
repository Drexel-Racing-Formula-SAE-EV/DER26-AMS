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
#include "parts/fault_tests.c"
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
#if defined(AMS_HOST_ONLY_INHIBIT_REGRESSION) && AMS_HOST_ONLY_INHIBIT_REGRESSION
    test_inhibit_retry_cadence_and_recovery();
    test_inhibit_new_edge_and_cli_busy();
    test_diagnostics_elapsed_time_not_scan_count();
    puts("PASS bench inhibit retries, recovery, request race, CLI busy, diagnostic wrap");
    return 0;
#endif
#if defined(AMS_HOST_TESTDAY_LOCK_TEST) && AMS_HOST_TESTDAY_LOCK_TEST
    test_testday_source_owned_inhibits();
    puts("PASS immutable observation-profile BMS_OK/balancing inhibit lock");
    return 0;
#elif AMS_HOST_PRODUCTION_GATE_TEST
    test_production_safety_gates();
    puts("PASS production HIL/service/IMD/AIR/supervisor gates");
    puts("ALL PRODUCTION SAFETY GATE TESTS PASSED");
    return 0;
#elif AMS_HOST_AIR_FEEDBACK_GATE_TEST
    test_air_feedback_future_gate_is_fail_closed();
    puts("PASS future AIR auxiliary-feedback fail-closed gate");
    return 0;
#elif AMS_HOST_ONLY_HIL_ADBMS_TEST
    test_hil_adbms_image_replaces_raw_reads(); puts("PASS HIL ADBMS image replacement");
    test_accumulator_tick_wrap_freshness(); puts("PASS accumulator tick-wrap freshness");
    puts("ALL HIL ADBMS REPLACEMENT TESTS PASSED");
    return 0;
#elif AMS_HOST_ONLY_ADBMS2950_CLI_TEST
    test_system_sil_2950_advisory_sampling_and_cli();
    puts("PASS system SIL ADBMS2950 comprehensive CLI");
    test_system_sil_2950_standalone_init_ownership();
    puts("PASS system SIL ADBMS2950 standalone init/ownership");
    puts("ALL ADBMS2950 STANDALONE CLI/SYSTEM TESTS PASSED");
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
#elif AMS_HOST_ONLY_ADBMS_RESILIENCE_TEST
    test_adbms_resilience_s_validity_masks();
    puts("PASS single-SMB S validity masks");
    test_adbms_resilience_authority_lifecycle_and_ages();
    puts("PASS C authority/lifecycle/age gates");
    test_adbms_resilience_transport_only_scan_bookkeeping();
    puts("PASS transport-only scan bookkeeping/no false balance writes");
    test_adbms_resilience_balance_shadow_is_pure();
    puts("PASS balancing shadow planner purity");
    test_adbms_resilience_software_injection();
    puts("PASS bench-only software fault injection");
    test_adbms_resilience_unexpected_reset_classification();
    puts("PASS unexpected ADBMS reset classification");
    test_adbms_resilience_temperature_emulator_primitives();
    puts("PASS temperature route and ACK emulator primitives");
    test_adbms_temp_bus_address_scan_cli();
    puts("PASS temperature-bus address scan CLI");
    test_adbms_resilience_auto_c_open_wire_policy();
    puts("PASS automatic C-open-wire runtime policy");
    test_adbms_resilience_c_open_wire_restore_failure_invalidates();
    puts("PASS C-open-wire restore failure invalidates voltage authority");
    puts("ALL SINGLE-SMB ADBMS RESILIENCE TESTS PASSED");
    return 0;
#else
    test_accumulator_stats_and_balance(); puts("PASS accumulator stats/balance");
    test_inhibit_wait_cannot_cancel_itself(); puts("PASS inhibit wait cannot cancel itself");
    test_inhibit_retry_cadence_and_recovery(); puts("PASS bounded inhibit retries and recovery");
    test_inhibit_new_edge_and_cli_busy(); puts("PASS new edge preserved and CLI busy queued");
    test_diagnostics_elapsed_time_not_scan_count(); puts("PASS diagnostic elapsed-time deadlines and wrap");
    test_emergency_mute_before_readiness(); puts("PASS emergency mute bootstrap preserves measurement gates");
    test_adbms_voltage_scan_timing_contract(); puts("PASS ADBMS wake/reference/conversion timing contract");
    test_voltage_stats_boundaries_and_fuzz(); puts("PASS voltage boundary/fuzz stats");
    test_voltage_fault_policy_and_strict_scan_freshness(); puts("PASS voltage fault strict scan freshness policy");
    test_system_sil_boot_ready_and_bms_conjunction(); puts("PASS system SIL boot/readiness/BMS conjunction");
    test_system_sil_single_pec_miss_degrades_authority_then_recovers(); puts("PASS system SIL single PEC miss authority-degrade/recovery");
    test_system_sil_persistent_voltage_stale_drops_bms_ok(); puts("PASS system SIL persistent voltage stale fail-closed");
    test_system_sil_charge_stop_allows_balance_before_hard_ov(); puts("PASS system SIL charge-stop balancing vs hard OV");
    test_system_sil_balance_inhibit_ladder_bringup_lockout(); puts("PASS system SIL balance inhibit ladder bring-up lockout");
    test_system_sil_bench_cli_abuse_and_balance_idempotence(); puts("PASS system SIL bench CLI abuse/balance idempotence");
    test_system_sil_bench_state_transition_balance_cleanup(); puts("PASS system SIL bench state-transition balance cleanup");
    test_system_sil_state_transition_guard_and_audit(); puts("PASS system SIL state-transition guard/audit");
    test_system_sil_bench_bmsok_inhibit_survives_ready_tasks(); puts("PASS system SIL bench BMS_OK inhibit survives ready tasks");
    test_system_sil_bench_adbms_write_failures_and_recovery(); puts("PASS system SIL bench ADBMS write failures/recovery");
    test_system_sil_voltage_uv_ov_severe_diagnostics_and_latch(); puts("PASS system SIL voltage severe diagnostics/latch");
    test_system_sil_current_warning_fast_trip_and_latch_persistence(); puts("PASS system SIL current warning/fast-trip/latch");
    test_system_sil_current_stale_adc_pair_fails_safe(); puts("PASS system SIL current stale ADC pair fail-safe");
    test_system_sil_regen_and_charge_current_placeholders(); puts("PASS system SIL regen/charge current placeholder behavior");
    test_system_sil_2950_advisory_sampling_and_cli(); puts("PASS system SIL 2950 advisory sampling/CLI");
    test_system_sil_2950_final_ring_init_ownership(); puts("PASS system SIL 2950 final-ring init/reset ownership");
    test_system_sil_final_ring_topology_corruption_fails_closed(); puts("PASS system SIL final-ring topology corruption fail-closed");
    test_system_sil_2950_requires_successful_full_ring_scan(); puts("PASS system SIL 2950 full-ring scan coordination");
    test_system_sil_combined_fault_precedence_and_reset_path(); puts("PASS system SIL combined fault precedence/reset path");
    test_system_sil_harsh_timeline_no_false_enable(); puts("PASS system SIL harsh timeline/no false enable");
    test_system_sil_current_invalid_immediate_bms_drop_and_recovery(); puts("PASS system SIL current-invalid immediate BMS drop/recovery");
    test_system_sil_hard_fault_and_corrupt_smb_config_fail_closed(); puts("PASS system SIL hard-fault/corrupt SMB config fail-closed");
    test_system_sil_voltage_threshold_exact_edges(); puts("PASS system SIL exact voltage threshold edges");
    test_system_sil_charger_disable_from_dynamic_gates(); puts("PASS system SIL charger disable dynamic gates");
    test_system_sil_deterministic_fault_injection_invariants(); puts("PASS system SIL deterministic fault-injection invariants");
    test_system_sil_task_order_permutations_fail_closed(); puts("PASS system SIL task-order permutations fail closed");
    test_system_sil_recovery_and_latch_reset_paths(); puts("PASS system SIL warning recovery/latch reset paths");
    test_system_sil_current_boundary_timing_edges(); puts("PASS system SIL current debounce boundary timing");
    test_system_sil_cli_can_diagnostic_consistency(); puts("PASS system SIL CLI/CAN diagnostic consistency");
    test_current_service_calibration_boundary(); puts("PASS current service calibration ownership boundary");
    test_cli_numeric_and_telemetry_conversion_guards(); puts("PASS CLI numeric/telemetry conversion guards");
    test_adbms6830_diagnostic_commands_and_cli_health(); puts("PASS ADBMS6830 diagnostic commands/CLI health");
    test_adbms_periodic_diagnostics_and_safe_open_wire(); puts("PASS ADBMS6830 periodic diagnostics/safe open-wire");
    test_adbms_cli_scan_guard_and_cs_probe_commands(); puts("PASS ADBMS CLI scan guard/CS probe commands");
    test_software_heartbeat_monitor_faults_and_recovery(); puts("PASS software heartbeat monitor faults/recovery");
    test_supervisor_rejects_non_operating_and_corrupt_states(); puts("PASS supervisor rejects non-operating/corrupt states");
    test_system_sil_bringup_status_and_bmsok_inhibit(); puts("PASS system SIL bring-up status/BMS_OK inhibit");
    test_bringup_cli_board_ready_and_adbms_summaries(); puts("PASS bring-up CLI board/ready/ADBMS summaries");
    test_bringup_cli_apm_and_charger_phase_split(); puts("PASS bring-up CLI APM/charger phase split");
    test_system_sil_contradictory_dhab_vs_2950_observable_non_gating(); puts("PASS system SIL DHAB vs 2950 contradiction observable/non-gating");
    test_system_sil_startup_garbage_never_enables_bms(); puts("PASS system SIL startup garbage never enables BMS_OK");
    test_system_sil_long_run_seeded_fuzz_invariants(); puts("PASS system SIL seeded fuzz invariants");
    test_system_sil_concurrent_heartbeat_starvation_and_recovery(); puts("PASS system SIL concurrent heartbeat starvation/recovery");
    test_system_sil_charger_enable_revalidated_at_hw_load(); puts("PASS system SIL charger enable revalidated at HW load");
    test_system_sil_concurrent_charger_tx_recovery_ordering(); puts("PASS system SIL concurrent charger TX recovery ordering");
    test_system_sil_concurrent_seeded_scheduler_abuse(); puts("PASS system SIL concurrent seeded scheduler abuse");
    test_temp_stats(); puts("PASS temp stats");
    test_temp_invalid_and_cold_valid_fault_behavior(); puts("PASS temp invalid/cold-valid fault behavior");
    test_system_sil_temperature_mux_cadence_no_false_stale(); puts("PASS system SIL temperature mux cadence no false stale");
    test_system_sil_temperature_invalid_update_overrides_history(); puts("PASS system SIL temperature invalid update overrides history");
    test_system_sil_temperature_startup_partial_and_stale_fail_closed(); puts("PASS system SIL temperature startup/stale fail-closed");
    test_system_sil_temperature_fan_ramp_warning_and_recovery(); puts("PASS system SIL temperature fan ramp/warning/recovery");
    test_system_sil_temperature_charge_stop_thresholds(); puts("PASS system SIL temperature charge-stop thresholds");
    test_system_sil_temperature_hard_latch_and_reset_path(); puts("PASS system SIL temperature hard/severe latch/reset");
    test_system_sil_temperature_cli_can_diagnostics(); puts("PASS system SIL temperature CLI/CAN diagnostics");
    test_can_telemetry_packets(); puts("PASS CAN telemetry packetization");
    test_can_telemetry_pacing_and_snapshot(); puts("PASS CAN telemetry pacing/snapshot contract");
    test_can_priority_metrics_and_deadlines(); puts("PASS CAN priority metrics/deadline accounting");
    test_can_tx_pump_handoff_and_mailbox_fsm(); puts("PASS CAN TX pump handoff/mailbox FSM races");
    test_logger_can_contract_packets(); puts("PASS logger CAN contract packetization");
    test_telemetry_absent_segments_and_invalid_channels(); puts("PASS telemetry absent segments/invalid channels");
    test_charger_rx_and_tx(); puts("PASS charger RX/TX parse");
    test_measurement_epoch_contract(); puts("PASS measurement epoch/current-window contract");
#if AMS_ENABLE_FLIGHT_RECORDER
    test_flight_recorder_error_task_integration(); puts("PASS flight recorder error-task integration");
#endif
    test_estimator_ra8m1_architecture_parity(); puts("PASS estimator RA8M1 architecture parity");
    test_estimator_lut_and_config_matrix(); puts("PASS estimator LUT/config matrix");
    test_estimator_step_faults_and_scalability(); puts("PASS estimator step faults/scalability");
    test_estimator_epoch_sequence_and_timing(); puts("PASS estimator epoch sequence/timing");
    test_estimator_model_domain_flags(); puts("PASS estimator model-domain flags");
    test_hil_parser_edge_cases(); puts("PASS HIL parser edge cases");
    test_hil_parser_and_estimator_core(); puts("PASS HIL parser and estimator core");
    test_hil_adbms_image_replaces_raw_reads(); puts("PASS HIL ADBMS image replacement");
    test_accumulator_tick_wrap_freshness(); puts("PASS accumulator tick-wrap freshness");
    test_estimator_task_hil_and_hardware_paths(); puts("PASS estimator task HIL/hardware paths");
    test_estimator_rejects_invalid_hardware_inputs(); puts("PASS estimator rejects invalid hardware inputs");
    test_estimator_status_packet_edges(); puts("PASS estimator status packet edges");
#if AMS_ENABLE_TUNING_CAN
    test_estimator_tuning_producer_enabled(); puts("PASS estimator tuning CAN producer compile/runtime gate");
#endif
    test_can_rx_filter_matrix(); puts("PASS CAN RX filter matrix");
    test_can_rx_isr_queue_ownership_and_overflow(); puts("PASS CAN RX ISR queue ownership/overflow");
    test_charge_state_disable_matrix(); puts("PASS charge-state disable matrix");
    test_charger_state_exit_shutdown_burst(); puts("PASS charger state-exit shutdown burst/retry");
    test_charger_command_priority_tx_failure_and_cli(); puts("PASS charger command priority/TX failure/CLI diagnostics");
    test_current_sensor_measurement_model(); puts("PASS current sensor measurement model");
    test_current_task_measurement_state(); puts("PASS current task measurement state");
    test_current_task_threshold_faults(); puts("PASS current task threshold faults");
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
    test_task_iterations_with_injected_signals(); puts("PASS one-iteration task injection tests");
    test_safety_panic_reset_watchdog_and_log(); puts("PASS safety panic/reset/log path");
    test_retained_fault_log_integrity_recovery(); puts("PASS retained fault-log integrity/recovery");
    test_watchdog_feed_gate(); puts("PASS watchdog feed gate");
    test_watchdog_boot_arm_and_startup_grace(); puts("PASS watchdog boot arm/startup grace");
    test_watchdog_start_failure_is_fail_closed(); puts("PASS watchdog start-failure fail-closed gate");
    test_rtos_stack_heap_diag_and_faults(); puts("PASS RTOS stack/heap diagnostics");
    test_can_busoff_sets_fault_and_recovers(); puts("PASS CAN bus-off fault/recovery");
    test_can_state_dependent_safety_policy(); puts("PASS CAN state-dependent safety policy");
    test_fault_matrix_extra(); puts("PASS fault matrix extra");
    puts("ALL COMPREHENSIVE HOST INJECTION TESTS PASSED");
    return 0;
#endif
}
