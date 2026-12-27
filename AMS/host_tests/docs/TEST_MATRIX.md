# Test Matrix

This is a catalog across multiple fixtures and firmware variants. Use the [r3 host quickstart](QUICKSTART.md) for the main command and [validation evidence](../../../docs/ams/bench/evidence/README.md) for tests actually executed.


Authored by Mahad Faisal, 2026.
| Test function | Purpose |
|---|---|
| `test_system_sil_boot_ready_and_bms_conjunction` | System-level SIL: verifies BMS_OK cannot assert before both current and voltage are valid, and that either current-invalid or voltage-not-ready keeps BMS_OK low. |
| `test_system_sil_2950_advisory_sampling_and_cli` | System-level SIL: verifies ADBMS2950 sample success/failure, stale-value handling, non-gating behavior, scan exclusion, and the `status`, `sid`, `config`, `sample`, and bounded `scope` CLI paths. |
| `test_system_sil_hard_fault_and_corrupt_smb_config_fail_closed` | System-level SIL: verifies hard_fault cannot be overwritten by the ADBMS task, corrupted/low SMB count cannot reduce the required 75-cell scan, and null SMB driver pointers fall back safely to internal storage instead of crashing. |
| `test_system_sil_deterministic_fault_injection_invariants` | System-level SIL: runs a deterministic 192-case cross-product of state, current, voltage, stale/PEC masks, hard/fuse/charger faults, and ADC failures, asserting that any BMS_OK true state satisfies all safety invariants. |
| `test_current_service_calibration_boundary` | Verifies service calibration clear is refused while BMS_OK may be active and that an authorized calibration mutation invalidates the active current epoch and scalar readiness until a fresh current-task sample is published. |
| `test_system_sil_contradictory_dhab_vs_2950_observable_non_gating` | System-level SIL: injects contradictory DHAB and ADBMS2950/APM current values to verify the final-ring APM path remains observable but non-safety-gating until intentionally validated and promoted. |
| `test_system_sil_startup_garbage_never_enables_bms` | System-level SIL: fuzzes uninitialized-looking current ADC counts and cell codes before the first full voltage scan and verifies BMS_OK never asserts. |
| `test_system_sil_long_run_seeded_fuzz_invariants` | System-level SIL: runs 10,000 deterministic cycles with randomized state, current, ADC failures, PEC/stale masks, OV/UV injections, charge/precharge/regen cases, and task-order permutations while checking safety invariants after every cycle. |
| `test_temp_stats` | Verifies temperature max/average behavior while skipping invalid raw channels. |
| `test_temp_invalid_and_cold_valid_fault_behavior` | Ensures all-invalid temps fault and valid cold temps do not fault. |
| `test_can_telemetry_pacing_and_snapshot` | Verifies slow detail frames are phased instead of burst, compact fields remain frozen when live application state mutates mid-bundle, and all electrical data come from one measurement snapshot. |
| `test_charger_rx_and_tx` | Verifies charger receive parse, charger fault bits, charger command transmit. |
| `test_current_sensor_measurement_model` | Verifies DHAB 0.6-divider reconstruction, zero-current offset, design-file C_SENSE_L=50A / C_SENSE_H=800A mapping, range selection, saturation, mismatch, and implausible ADC handling. |
| `test_current_task_measurement_state` | Verifies current task propagation of `current_valid`, selected range, measurement reason, stale-current hold on ADC read failure, and confirmed sensor-fault timing. |
| `test_current_task_threshold_faults` | Verifies discharge overcurrent debounce/latch behavior and low-current precharge fast-fault behavior using the corrected DHAB mapping. |
| `test_measurement_epoch_contract` | Verifies current integration/invalid-gap accounting, tick-wrap handling, immutable voltage/current/temperature publication, sequence rollover, reader pinning, drop-on-busy behavior and recovery without a long critical-section copy. |
| `test_estimator_epoch_sequence_and_timing` | Verifies one update per measurement sequence, missed/repeated epoch accounting, actual voltage-to-voltage `dt`, tick wrap and invalid timing rejection. |
| `test_fan_current_and_null_guards` | Verifies fan driver edge cases and defensive null handling. |
| `test_periods_and_driver_edge_cases` | Verifies task timing period increments, NaN/Inf fan input handling, CAN send guard behavior. |
| `test_safety_panic_reset_watchdog_and_log` | Verifies panic handling forces BMS_OK low without HAL/RTOS dependency, preserves reset/panic cause state, and records fault-log entries. |
| `test_retained_fault_log_integrity_recovery` | Injects uncommitted records, CRC corruption, corrupt ring metadata, and full-ring rollover; verifies only committed valid entries survive and sequence/order metadata is reconstructed. |
| `test_watchdog_feed_gate` | Verifies watchdog feeding is blocked during startup/stale/fault states and only allowed after voltage, current, temp, and heartbeat health are all valid. |
| `test_can_busoff_sets_fault_and_recovers` | Verifies CAN bus-off sets AMS CAN fault state, schedules recovery, records bus-off/recovery counters, and clears recovery-pending state after successful CAN restart. |

Unit-only additions:

| Unit test | Purpose |
|---|---|
| `test_current_sensor_conversion_zero_and_range_selection` | Verifies explicit DHAB conversion at zero current, 50A-range selection, and 800A fallback when the 50A channel saturates. |
| `test_current_sensor_invalid_conditions` | Verifies sensor saturation, 50A/800A channel mismatch, implausible ADC rails, stale/missing channel data, and reason/range strings. |
| `test_current_sensor_requires_fresh_pair_and_channel_mapping` | Regression test for the stale-channel bug: conversion requires both ADC channels fresh and preserves C_SENSE_L=50A / C_SENSE_H=800A mapping. |
| `test_current_sensor_read_adc_status_path` | Verifies checked ADC status propagation for normal reads, timeout/error reads, and null ADC handles. |
| `test_current_sensor_calibration_record_integrity` | Verifies fixed-width record creation, CRC/schema/range rejection, explicit live-zero proof, fail-closed restore, record-reference-based live/stored offset agreement (including wrong-board rejection), uncertainty-based SoH confidence, provenance clearing and reference-change invalidation. |
| `test_r0_observability_and_accounting` | Verifies R0 update gates/reject accounting, convergence/confidence flags, unit scaling, and removal of advisory-valid status once the last accepted observation becomes stale while retaining historical convergence. |
| `test_current_fault_policy` | Verifies discharge debounce, precharge fast trip, persistent sensor-fault confirmation, and placeholder regen-unexpected warning policy. |
| `test_air_feedback_scaffold` | Verifies the absent-hardware profile never reports auxiliary feedback healthy and that an enabled-but-uninitialized future monitor starts fail-closed. |
| `test_air_monitor_nominal_sequence_and_weld_clear` | Exercises boot-open proof, the complete Off -> Precharge -> Run -> Shutdown sequence, authorized transition permission, voltage-settle checks, simultaneous welded AIR+/AIR- detection, persistent latching, and verified all-open controlled clear. |
| `test_air_monitor_faults_freshness_and_tick_wrap` | Exercises boot into Run rejection, stale command/contact recovery, direct Off -> Run rejection, failed-close deadlines, line-supervision faults, open-state bus-voltage plausibility, multiple fault masks, and 32-bit tick rollover. |
| `test_air_monitor_seeded_invariants` | Runs 10,000 deterministic malformed/stale/transition/contact/voltage combinations and proves permit, readiness, active-fault and latched-fault invariants remain internally consistent. |
| `test_current_fault_threshold_edges_and_recovery` | Verifies warning-only recovery, fast-trip debounce/latch timing, latch reset behavior, charge overcurrent, and regen-disabled placeholder behavior. |
| `test_voltage_fault_thresholds_latch_and_reset` | Verifies voltage threshold boundaries for OV warning, charge stop, hard/severe OV, soft/hard/severe UV, latched reasons, and cell location propagation. |
| `test_voltage_fault_read_failure_precedence_and_strings` | Verifies not-ready, partial/stale/PEC read-fault precedence, strict full-fresh-scan validity, and voltage fault reason strings. |
| `test_adbms_spi_debug_write_and_full_duplex_paths` | Verifies SPI debug state for write and full-duplex read paths, CS wrapping, dummy-byte TX padding, RX extraction, HAL error propagation, and debug counters/previews. |
| `test_adbms_spi_debug_rd48_pec_masks_and_clear` | Verifies `rd48` debug command capture, PEC pass/fail masks across multiple ICs, command-counter capture, debug clear/enable behavior, and SPI op strings. |
| `test_adbms_spi_scope_activity` | Verifies the bench scope traffic helper preserves the selected string, emits the visible MOSI pattern, repeats valid RDCFGA command bursts, and rejects invalid repeat counts. |
| `test_adbms_spi_sid_status_and_counter_mismatch` | Verifies ADBMS6830 RDSID product-ID validation, valid/identity-mismatch masks, RDSTATC/RDSTATD/RDSTATE parsing, and command-counter mismatch detection. |
| `test_adbms_spi_coldwake_and_clear_flags` | Verifies conservative cold-wake pulse generation and CLRFLAG all-flag packing/command dispatch. |
| `test_adbms_periodic_diagnostics_and_safe_open_wire` | Verifies status/config scheduling, config mismatch fail-closed behavior, automatic open-wire is absent in bench/BALANCE, and an evidenced auto-C build is restricted to START/CHARGE at near-zero current with balancing off. |
| `test_adbms_open_wire_full_measurement_and_fault_injection` | Links the real driver and verifies both S-ADC parity commands, conversion waits, five-group reads for 15 populated cells, exact fault-bit mapping, bad PEC/counter rejection, stale-buffer preservation, and stopped-timer failure. |
| `test_adbms2950_spi_debug_write_and_full_duplex_paths` | Verifies ADBMS2950/APM SPI write and full-duplex read debug state, CS wrapping, dummy-byte TX padding, RX extraction, HAL error propagation, and counters/previews. |
| `test_adbms2950_pec_write_is_bounded_and_reference_equal` | Regression for the sanitizer-discovered write-PEC overflow: verifies a six-byte write payload is not mutated or indexed past its end and matches the independent PEC calculation. |
| `test_adbms2950_spi_probe_pec_masks_and_clear` | Verifies ADBMS2950/APM RDCFGA probe debug capture, PEC pass/fail masks, command-counter capture, debug clear/enable behavior, and SPI op strings. |
| `test_adbms2950_mixed_chain_init_identity_and_readback` | Verifies bounded one-device topology, String-B identity before writes, no second chain reset, byte-for-byte config readback, wrong-product rejection, divider-off defaults, and fail-low cleanup after a configuration write failure. |
| `test_adbms2950_sid_probe_and_primary_sample_integrity` | Verifies RDSID identity, RDSTAT calibration, RDIVB1 signed scaling, PEC rejection, coherent command-counter pairs, reset/clear sentinel rejection, and preservation of the last good sample on failure. |
| `test_adbms6830_final_ring_subset_write_owner` | Verifies the five-device String-A subset is exactly 44 bytes and that the same register write from String B is rejected before GPIO/SPI activity. |
| `test_adbms2950_final_ring_subset_write_owner` | Verifies the one-device String-B subset is exactly 12 bytes and that an APM register write from String A is rejected before GPIO/SPI activity. |

Add every hardware-discovered bug as a new host regression case when possible.

Hardware bring-up notes:

| Area | Purpose |
|---|---|
| ADBMS6830 SPI debug CLI | Firmware exposes `spi status`, `spi preset`, `spi toggle`, `spi scope`, `spi probe`, `spi sid`, `spi stat`, `spi staterr`, `spi cfgchk`, `spi cellst`, `spi owc`, `spi ows`, `spi oweven`, `spi owodd`, `spi auxdiag`, `spi wake`, `spi coldwake`, `spi clrflag`, `spi clear`, `spi diagclear`, `spi enable`, and `spi disable`. `spi owc` is the current C-path electrical sense-open command; physical thresholds and mapping still require an injected-open low-voltage fixture. |
| ADBMS2950/APM standalone/final-ring CLI | Firmware exposes `apm status`, `apm sid`, `apm refup`, `apm config`, `apm flags`, `apm raw`, `apm sample`, `apm redundant`, `apm eeprom`, `apm scope sid|sample [1-100]`, `apm recover`, `apm profile`, `apm trace`, and `apm clear`. The v0.3.6 eval release defaults to one standalone ADBMS2950B on String B, with EVAL 50 uOhm scaling, divider controls off, and advisory/non-gating data. |
| Hardware bring-up BMS_OK inhibit | Firmware supports `AMS_HW_BRINGUP=1`, which defaults BMS_OK output inhibited until `bmsok release` is run from CLI. `bmsok inhibit` forces it low again. |
| Staged bring-up CLI summaries | Firmware exposes `bringup board`, `bringup adbms6830`, `bringup apm2950`, `bringup charger-lv`, `bringup charger-battery`, `bringup ready`, `bringup snapshot`, and `bringup evidence` to make bench phase decisions repeatable without mutating safety state. |
| Shared ADBMS SPI lock | ADBMS6830 and ADBMS2950 low-level SPI transfers call shared `adbms_spi_lock()` / `adbms_spi_unlock()` hooks so CLI probing cannot collide with periodic reads on SPI6. |
| Fan fail-safe/ramp | Fan task drives max PWM when temperature data is invalid/stale/unavailable, and ramps PWM between low/high temperature thresholds when temperature data is valid. |
| Software heartbeat monitor | Error task checks ADBMS, current, temperature, CAN, fan, IMD (when enabled), and logger/dashboard heartbeats. ADBMS/current/temp/CAN/fan/IMD stale is safety-critical and drops BMS_OK; logger/dashboard stale is diagnostic-only. |
| CPU panic safety path | HardFault, MemManage, BusFault, UsageFault, NMI, and Error_Handler force BMS_OK low through a direct GPIO reset path before entering the fault loop. |
| Reset/panic record | `.noinit` RAM keeps the last panic reason, ARM fault status registers, reset flags, and a versioned diagnostic event ring with record sequence, CRC, commit-last publication, and recovery from torn/corrupt entries. |
| Deterministic RTOS allocation | All nine application tasks, the ADBMS recursive mutex, idle task, timer task, and timer queue use static storage; `make static-allocation-gate` rejects dynamic application task creation. |
| Watchdog gate | Optional IWDG support is disabled by default and, when compiled in, is fed only by the error task after safety heartbeat and sensor freshness gates pass. |
| CAN bus-off recovery | CAN error polling tracks HAL error code, bus-off count, recovery count, and attempts a delayed peripheral restart after bus-off. |
| Hardware SPI bring-up guide | `docs/HARDWARE_SPI_BRINGUP.md` documents first-flash setup, logic-analyzer channels, expected SPI mode 3 behavior, CLI command order, fault isolation, APM probing, and BMS_OK release criteria. |

## SoP black-box property and characterization tools

| Target / source | Purpose |
|---|---|
| `make power-metamorphic` / `sop/sop_metamorphic_oracle.c` | CI-gating deterministic test over 20,000 drive and 20,000 charge states. Verifies horizon nesting, monotonic response to stricter voltage/resistance/uncertainty/temperature/SoC/current-ceiling conditions, charge blocking below the minimum temperature, and fail-zero behavior for NaN, infinity, and stale data. Reports the first failing seed. |
| `make power-sensitivity` / `sop/sop_sensitivity_probe.c` | Non-gating characterization of 30-second DCL sensitivity to thermal-network, uncertainty, temperature-limit, and R0-prior changes at representative operating points. Used to identify when static current ceilings mask the battery model. |

## Main-fuse independent oracle and replay

| Target / source | Purpose |
|---|---|
| `make fuse-oracle` / `fuse/fuse_oracle_test.c` | CI-gating independent validation of the production fuse observer. Checks an exact `long double` zero-order-hold reference against high-resolution trapezoidal integration, then compares 50,000 randomized production updates for no thermal-state underestimate, no nonconservative current cap, bounded numeric error, conservative latch behavior, and fail-closed invalid inputs. |
| `sim/models/fuse_replay/fuse_replay` | Strict per-sample CSV replay through production and independent reference paths. Reports state/cap deltas, initialization, authority, exhaustion, recovery, reason flags, and reset behavior. |
| `make fuse-replay` | Non-gating generation and characterization of pulse, corner-exit, autocross, endurance, invalid-input, and warm-reset traces over startup/reset, budget-fraction, and cooling-time policies. Does not enable fuse authority or select final calibration. |


## ADBMS sense-path/OVUV and connection-observer coverage (2026-08-04)

| Test / gate | Coverage |
|---|---|
| `test_voltage_fault_hardware_status_crosscheck` | Verifies fresh C values remain authoritative, populated Status-D OV/UV masks are decoded, C16 is ignored, near-threshold non-atomic changes are tolerated, and definite hardware/software disagreement is warning-only. |
| `test_adbms_open_wire_full_measurement_and_fault_injection` | Exercises real C and S open-wire command construction, baseline/even/odd phases, conversion waits, 15-cell register coverage, attenuation/fault masks, PEC/counter rejection, and path tracking. |
| `test_parallel_connection_observer_advisory` | Verifies current-step qualification, per-segment median comparison, repeated-evidence confirmation, balancing/invalid-input reset behavior, and the fact that the result remains advisory. |
| `make stuck-thermistor-test` | Verifies the stuck thermistor selector warning: 10 full sweeps, clear on the first different sweep, retried visits, healthy noisy pack at one temperature, open sensors ignored, and temperatures untouched. |
| `test_main_fuse_monitor_plausibility_and_clear` | Verifies unavailable inputs cannot assert a fuse fault, a fully authoritative persistent open-HV-path signature can latch, and clear requires fresh OFF/SHUTDOWN, discharged load bus, and near-zero current. |

Hardware qualification still requires an approved isolated low-voltage fixture. Do not create an open cell-tap condition on an energized real segment.
