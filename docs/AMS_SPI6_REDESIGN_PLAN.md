# AMS60 SPI6 transport redesign and validation plan

## Goal

Give SPI6 a single hardware owner and give the ADBMS drivers an AMS-owned transport interface that can be reused on another MCU. Preserve the validated STM32F767 DMA path while moving the remaining register, GPIO and timing dependencies into its backend. Make replacement of the HAL short-transfer path a separate decision based on measurements.

The initial target is the four-SMB Profile 4 LV fixture. Keep Profile 6's default polling configuration during development. Qualify an explicit Profile 6 DMA candidate separately on the isolated fixture before any default changes. Keep supervision, charge-entry checks, protection thresholds, balancing policy and Profile 4 output authority in their existing owners.

## Evidence and limits

| Evidence | What it supports |
|---|---|
| The earlier Profile 4 capture contains **22 36-byte timeout observations across 21 sequence IDs**. Twenty records are top-level objects and the last JSONL record contains two further observations under one sequence ID. | Use the same frame class in regressions. Starts cluster near two half-second phases, which makes scheduling interference worth testing. The capture has no matched denominator or paired DMA comparison. [Polling capture](../AMS/build/Release.ch1dMg/SPI_FRAME_FAILURES.jsonl) Â· [Build provenance](../AMS/build/Release.ch1dMg/BUILD_PROVENANCE.txt) |
| The later Profile 4 fixture recorded **30,949 completed DMA transfers**, **12,498 polling operations**, **zero DMA errors/timeouts/quarantine**, and a **75 ms maximum scan** at a **100 ms interval** with **zero misses**. | Preserve the existing mixed policy as the reference. The counters describe that run and topology. The 30 ms scan value was the latest scan at capture. [Extended run](../AMS/build/Release.I7LDzO/BENCH_EXTENDED_20261204T021827Z.log) Â· [Build provenance](../AMS/build/Release.I7LDzO/BUILD_PROVENANCE.txt) |
| Earlier DMA bring-up passed five successive software resets and reported 60/60 voltages and 96/96 temperatures after settling. | Include repeated resets, first-valid measurement latency, and full four-SMB coverage. [Bench release record](bench/evidence/BENCH_PROFILE4_RELEASE.md) |
| The late discharge timer readback previously failed on all four SMBs. A Profile 4-only guarded refresh later passed strict `spi cfgchk` beyond the old failure window. | Preserve strict CFGA/CFGB verification and its audit trail. Repeat the delayed check. This issue concerns ADBMS policy and state as well as transport. [CFGB verification](../AMS/build/Release.ZNEwRC/CFGB_VERIFICATION.log) |
| The fixture reported the Rev5 S-input issue and invalid DHAB inputs. | Use the established Profile 4 C-path and temperature criteria. Record S-path and DHAB status separately from SPI regressions. [Fixture preflight](../AMS/build/Release.I7LDzO/EXTENDED_PREFLIGHT.log) |

The ignored build directories hold local evidence. If a reviewer has a source-only copy, supply the raw logs and provenance separately. Tie comparisons to the source hash, exact ELF SHA-256, hardware revision, and configuration. The later CFGB run also logged 55,936 completed DMA operations with zero DMA errors or timeouts on a different image. The extended-run source input hash is `f8e4801c32ba810489010dfeeeedf973eb6dba16e69d1be5f62d08c86f15a620`.

## Review decisions

**First deliverable.** Preserve the Profile 4 mixed DMA/HAL behavior and nominal rate while extracting the session API, CS and COMM-rate ownership. Before recording reference traces for the new backend, test and close the FIFO and timeout gaps below. Use the existing lock and startup sequence as the behavioral reference.

- **FIFO admission and completion.** The current DMA branch checks peripheral busy/error flags and the remaining DMA counts but omits SPI FIFO occupancy. The bundled HAL receive path can take a timeout exit before its normal end-of-transfer FIFO checks. A stale RX byte shifting a later frame is a failure hypothesis. Require clean FIFO state before starting and before accepting completion. Exercise bounded teardown after failed polling and DMA, including a synthetic stale FIFO, a failed short frame followed by a valid read, and CS/rate restoration. Keep explicit evidence of whether the next transfer is safe or the bus is quarantined. [DMA path](../AMS/drivers/cell_monitor/ams_spi6_transport.c#L71) Â· [Bundled HAL timeout](../AMS/board/Drivers/STM32F7xx_HAL_Driver/Src/stm32f7xx_hal_spi.c#L1524)
- **Two timing measurements.** Preserve a single request deadline that includes setup, wire time, and bounded cleanup. Capture the separate hardware-enable or first-clock timestamp for diagnosis. On a deadline race, check completion flags, both remaining counts and peripheral status in one synchronized decision before aborting. A delayed task wakeup alone does not prove a transfer stalled. Instrument scheduling and physical SCK separately. The pre-kernel path needs a timeout source that advances in its legal interrupt context. Check BASEPRI and TIM7 on target. DWT already has an unlock path. Verify availability and wrap behavior before using it for deadlines. [Timebase setup](../AMS/board/Core/Src/stm32f7xx_hal_timebase_tim.c#L41) Â· [DWT setup](../AMS/app/diagnostics/ams_perf.c#L44)
- **Ownership and result semantics.** Use a session entry point for the data-dependent READY poll and CS-only wake pulses. Make COMM selection explicit. Cover ADBMS6830 CS, SPI service pin/pulse commands, and any ADBMS2950 traffic on the shared bus. The charger excludes ADBMS2950; other configurations can pass the same SPI handle into both drivers. Keep existing supported profiles through feature-gated backends. Keep the clean-up operation available to the owner after quarantine and reject new wire activity. Distinguish confirmed no bus activity from an uncertain partial transfer. Audit the existing voltage-epoch retry and all counter-resync callers. Resync requires valid per-IC evidence and must preserve the difference between a failed read and an ambiguous command or write. [Shared-bus initialization](../AMS/logic/cells/accumulator.c#L485) Â· [Voltage-epoch retry](../AMS/drivers/cell_monitor/adbms6830_cells.c#L479) Â· [CLI CS operations](../AMS/app/tasks/cli_task.c#L2388)

**Separate optimization experiments.**

| Proposal | Decision and evidence gate |
|---|---|
| Faster normal SPI clock | Test /128, then /64 as independent LV candidates with STCOMM at /256. Use bus traces and a paired soak to verify actual SCK, CS setup/hold, inter-frame gap, MISO margin, and rate restoration after failure. The paper wire-time estimate for a 296-byte voltage epoch is 5.6 ms at /256 and 1.4 ms at /64. Scan wall time includes other work. |
| Read-all voltage commands | Keep per-group reads under SNAP/UNSNAP on the four-device chain, including RDSTATC for CCTS. The corrected analysis retracts read-all, although the PDF's execution table still lists it. [ADBMS6830B Rev. 0, Read All and Snapshot Commands](https://www.analog.com/media/en/technical-documentation/data-sheets/adbms6830b.pdf#page=60) |
| Single owner task and frame lists | Prototype startup migration and service admission separately from the transport extraction. Map readiness-generation and watchdog dependencies before moving bring-up. First batch a fixed voltage epoch. Keep supervisor STOP fail-low independent of the queue and measure urgent mute timing during an active list. Prove the task/ISR abort handshake, bounded interrupt time, partial-list disposition, and max gap before expanding to a scan. |
| Cross-scan AUX and three-mux updates | Keep the existing pre-voltage mux-settle overlap as the reference. Treat the proposed 0.8 s sweep as a best-case calculation for eight 100 ms scans. Prototype one change at a time. Track mux position, capture tick, validity and generation per IC and mux. Test first sample, partial ACK or reset, invalid position, stalled scan, and diagnostics or CLI conversions that could overwrite the pending AUX result. Qualify the two-STCOMM packing separately before enabling it. [Current scan overlap](../AMS/app/tasks/adbms_task.c#L1788) |
| Zero-copy buffers, notification, and shared ADBMS core | Measure copy/cache overhead, interrupt cost and lock contention first. Treat DMA arena lifetimes, cache policy and completion signaling as separate experiments. Share protocol helpers only where the 6830/2950 framing, counter and recovery rules agree. Compare retained flash/RAM and source size rather than adopting a line-reduction promise. |

The proposed roughly 5 ms scan, one wake per scan, and line savings are estimates for a redesigned pipeline. Keep those as study targets. Report actual scan/epoch/DMA wire time, task scheduling and setup/cleanup separately so a measured wire-time gain can be attributed correctly.

## Current ownership to unwind

- [SPI6 transport](../AMS/drivers/cell_monitor/ams_spi6_transport.c#L71) programs SPI6 and DMA2 streams, uses a static completion semaphore and aligned buffers in `.spi_dma`, and updates the HAL SPI handle. It polls through HAL before the scheduler and for frames shorter than 16 bytes.
- [ADBMS6830](../AMS/drivers/cell_monitor/adbms6830_bus.c#L1046) reads and writes SPI registers for its temporary STCOMM clock, and owns GPIO chip-select operations and wake/session rules. Audit held-CS command-plus-read sequences, including the byte-at-a-time fallback, before choosing the interface shape.
- [Board startup](../AMS/board/Core/Src/main.c#L411) still initializes SPI6 through HAL. [Interrupt glue](../AMS/board/Core/Src/stm32f7xx_it.c#L336) routes the DMA interrupts. The current [linker script](../AMS/board/STM32F767ZITX_FLASH.ld#L46) separates DMA memory from the general RAM allocation.
- [App SPI locking](../AMS/app/app.c#L418) already separates service acquisition from the safety-owned scan. Audit recursive use and identify every SPI6 caller, including service diagnostics and shared-bus devices. [ADBMS2950](../AMS/drivers/pack_monitor/adbms2950.c#L3203) has a direct HAL transfer path. Determine whether it can reach SPI6 in every supported variant before declaring exclusive ownership.

## Target interface and invariants

| Boundary | Ownership and contract |
|---|---|
| ADBMS protocol | Own device commands, byte ordering, chain mapping, PEC, command counters, wake and session policy, readback, and restoration. A complete MCU-side transfer still needs device-level validation. |
| AMS transport | Expose logical bus and port, an absolute monotonic deadline, named normal and COMM speed profiles, and the chip-select behavior needed by existing frames. Support an explicit bounded held-CS sequence where required. Keep processor types, DMA settings, IRQ numbers and GPIO addresses private. |
| STM32 backend | Own peripheral transitions, physical CS, generated board pin mapping, clock switching, polling and DMA selection, addresses and cache maintenance, IRQ completion, and recovery. Document which layer initializes the pin mux, clocks, and peripheral. |
| Host backend | Script expected transmitted bytes, CS transitions, speed changes, received bytes, and failures. Replay ADBMS transactions through normal protocol entry points and fail the test on unexpected ordering. |

Use explicit results for successful completion, busy, deadline expiry, invalid call/context, hardware failure, and quarantine. Define whether a failure occurred before bus activity or could have left a partial frame on the wire. Treat RX data as valid only on a completed transfer. Keep the original failure observable across cleanup. Leave command-counter resync and any retry decision with the protocol layer. A partial or ambiguous write must never produce an automatic replay. Preserve `spi cfgchk` outcome categories and existing `spi status` and `spi status detail` consumers.

Keep the existing recursive exclusion model initially. Use one owner across a held-CS frame and its temporary clock selection. Document the lock/session boundary before moving it. Use an explicit legal call-context matrix for pre-kernel initialization, normal task calls, service diagnostics and interrupts. Set the time source and budget for each context. A timeout must remain finite when the RTOS has not started or the scheduler tick cannot advance. Include queue or semaphore waits and the tail cleanup in the budget. Instrument actual elapsed time.

On completion, keep separate evidence of DMA completion, peripheral end-of-transfer and successful teardown. Pair RX and TX completion with the current transfer generation, and test split, stale and late IRQs. Preserve buffer ownership until both streams have stopped. Preserve dedicated aligned DMA memory and validate cache behavior with the target linker map. Put CS in its inactive state and restore the scoped speed when safe. If a stream cannot be stopped, quarantine the transport and reject subsequent requests until known-good initialization. Limit recovery to owned resources.

Preserve the STCOMM mux clock rule and restore the normal rate after success or error. Compare SCK, CS continuity and command bytes with the reference trace before adjusting clocks. Review FIFO/flag handling, DMA ordering and shutdown against [STM32 RM0410](https://www.st.com/resource/en/reference_manual/rm0410-stm32f7-series.pdf) and the silicon-revision errata listed in [ST's STM32F7 documentation](https://www.st.com/en/microcontrollers-microprocessors/stm32f7-series/documentation.html). Check wake and COMM timing against the exact populated ADBMS/SMB revision documentation. [Analog Devices ADBMS6830 documentation](https://www.analog.com/en/products/adbms6830.html)

## Delivery phases

| Phase | Change | Evidence to advance |
|---|---|---|
| 0. Pin the comparison | Reproduce the reference Release on the current fixture. Capture the profile, DMA/polling mode, board revision, ELF/source hashes, scan timing, counters and scope traces. Record first valid voltage and temperature behavior after boot. | Baseline runs with comparable fixture inputs, UART load, and cache/configuration flags. Run paired Profile 4 trials from the same source with only transport policy switched. Propose at least three ten-minute runs per candidate at matched normal/COMM rates and UART load. Add task-switch and SCK timing captures with quiet and loaded CLI conditions before attributing polling failures to scheduling. |
| 1. Harden and extract the contract | Add FIFO/timeout regressions and document on-wire outcome rules. Wrap current initialization, polling and DMA behind the new session boundary. Move CS and the temporary COMM clock profile into that boundary in this phase. Port one call family at a time. Keep the default speed and DMA selection. | Both supported profiles build. Existing transport and charger tests pass. Ordered reference traces match for normal read, config read, wake and STCOMM. Verify clean completion and bounded recovery. |
| 2. Finish the owner audit | Remove remaining HAL handle leakage. Route service and other SPI6 callers through the STM32 backend or prove they are excluded in the applicable build. Retain HAL initialization and short-transfer polling as the reference. | Search and map audit find one MCU-level data-path owner. Scope shows unchanged frame boundaries and COMM clock restoration, including after error. SPI statistics remain compatible with the bench tool. |
| 3. Evaluate custom short polling | Add a selectable bounded private polling implementation alongside the reference backend. Retain the verified DMA path. Compare FIFO drain, actual transfer completion, overrun handling, timeout, CS timing and reset behavior. Treat board startup replacement as its own review. | Choose the custom path if it removes conflicting state ownership or measurably improves latency/recovery while matching the reference on all supported short and startup transactions. |
| 4. Qualify and migrate | Run Profile 4 A/B on the isolated hardware. Exercise Profile 6 as separate polling and DMA candidates under the existing inhibited/isolated test setup. Prove portability with the host backend, then with a selected second target when available. | All host and LV checks pass. Review result and rollback artifacts exist for each profile. Hardware verification on a second MCU remains its own deliverable. |

## Test matrix

### Host and build gates

- Run existing `spi6-dma-test`, `bounded-io-gate`, `adbms-v05-contract-gate`, `charger-only-test`, `charge-review-test`, and `cli-async-test` from [host tests](../AMS/host_tests/Makefile). Run the relevant APM tests if a shared-bus path changes. Build symbolized Release for Profiles 4 and 6 with explicit SPI policy.
- Add targeted contract fixtures for write-only RX drain, short transactions, lengths immediately below/at/above the current DMA cutoff, captured 36-byte reads, maximum supported frame, invalid argument/context, and tick wrap. Include full held-CS sequences and STCOMM rate restore on both success and failure.
- Inject busy admission, missing or split completion, stale IRQ/semaphore completion, DMA error with completion flags, nonzero remaining count, persistent SPI busy/overrun/mode fault, stuck DMA enable, and speed-restore failure. Assert bounded return, CS cleanup, preserved original fault, valid-RX rules, and next-transfer behavior or quarantine as appropriate.
- Test startup before the scheduler, repeated wake after idle, a malformed response with valid transport, PEC/command-counter errors, unknown write outcome without automatic replay, and strict readback. Verify the supervisor receives the same fault/validity decisions and STOP still works while a service report is active.

### On-target LV comparison

- Keep the bench isolated with traction and charger outputs disconnected. Confirm the expected profile and BMS_OK state from the build and UART before exercising the suite.
- Start with a repeat of at least five software resets plus cold starts and idle/wake cycles. Record the first valid scan and first complete temperature sweep. Require 60/60 fresh C-path voltages and 96/96 fresh temperatures after settling on the complete fixture.
- Compare baseline and candidate using the same fixture and soak cadence. Capture scan count, deadline misses, scan max and tail latency, phase durations, DMA/poll counts and errors, rate by transaction class, CS/SCK traces, and UART command latency under acquisition load. Use baseline variation and the existing 100 ms budget to set the candidate timing gate. Treat 75 ms as a measured baseline maximum, with its run context.
- Cross the previously observed timer-failure window. Run strict `spi cfgchk` more than once after one minute and again after several minutes, check the WRCFGB refresh history, and verify no balance/discharge authority changed. Include at least the prior successful DMA transfer count for the first candidate soak, with zero unexplained DMA errors, new timeouts or missed scan deadlines.
- Exercise timeout/recovery on the LV fixture or hardware simulator using a controlled, documented fault injection. Verify publication validity and recovery/quarantine behavior. Preserve `ver`, `uart status`, `spi status detail`, logs and exact build identity. Capture reset cause, panic and recorder evidence before clearing or reflashing after a failure.

## Release and rollback

Keep a known-good symbolized ELF, build provenance and raw results for each comparison. Separate API extraction, ownership changes, and polling algorithm changes into independently reversible commits. Record backend selection in build provenance and expose it in diagnostics. Regression in scan completion, false transport success, readback, timing budget, STOP, or supervisor expectations blocks promotion. Restore the last accepted candidate for that profile through the normal flash process. Review any proposed edit to charge authority, safety thresholds, fault policy, or safety test expectations before using it on the target.


## Implementation breakdown

### Checked transport candidate

The working tree includes the first transport candidate. `AMS_SPI6_CHECKED=1` adds FIFO checks at admission and completion, bounded reset on polling failure, separate polling failure counts, and a synchronized final DMA completion check at the timeout boundary. Its failed polling path preserves the caller's RX buffer. Quarantine blocks further STM32 clock changes and ADBMS6830 wake assertions while allowing chip-select release. ADBMS6830 explicitly selects the COMM profile for its production STCOMM transaction, with legacy raw-service compatibility. The controller is still shared with the existing RTOS lock and some service paths.

`AMS_SPI6_REGISTER_POLL=1` selects an opt-in register polling implementation in that checked backend. It uses a bounded DWT cycle deadline and can run before the scheduler. It stages RX until the request succeeds. Both options are off by default. Changing the normal divider uses `AMS_ADBMS_SPI_PRESCALER_DIV=128` or `64` in the headless build; existing default is 256. The divider and candidates are recorded in provenance and reflected in firmware identity. The candidate requires `AMS_ADBMS_SPI_DMA=1` so it runs through the common ownership and recovery logic. Compare the feature flags independently.

Example on the isolated Profile 4 fixture after capturing the reference:

```bash
AMS_BUILD_PROFILE=4 AMS_ADBMS_SPI_DMA=1 AMS_SPI6_CHECKED=1 \
  bash ci/stm32/build_ams_headless_gcc.sh
AMS_BUILD_PROFILE=4 AMS_ADBMS_SPI_DMA=1 AMS_SPI6_CHECKED=1 \
  AMS_SPI6_REGISTER_POLL=1 bash ci/stm32/build_ams_headless_gcc.sh
AMS_BUILD_PROFILE=4 AMS_ADBMS_SPI_DMA=1 AMS_SPI6_CHECKED=1 \
  AMS_SPI6_REGISTER_POLL=1 AMS_ADBMS_SPI_PRESCALER_DIV=128 \
  bash ci/stm32/build_ams_headless_gcc.sh
```

Use the same options with `AMS_BUILD_TYPE=Release` and a fixed `SOURCE_DATE_EPOCH` for symbolized A/B artifacts. Use `spi status` to record checked FIFO and polling counters. Use `spi trace [count 1-32]` to export recent software-timed frames. The CLI snapshots the ring under the SPI mutex and releases it before printing. Scope SCK for measured wire time. A pending completion accepted by the final hardware check proves that the transfer completed cleanly by observation time. Measuring the actual on-wire deadline still requires independent timestamps. The checked HAL-polling candidate retains the legacy HAL tick dependency during boot. The register-polling build is the candidate for removing that dependency.

Local verification of the expanded binding passed the portable session, checked SPI6 quarantine and cleanup, wake and held-CS polling, checked DMA-to-STCOMM, ADBMS2950 and both profile host charger suites. The bounded-I/O, ADBMS contract and charger project checks also passed. The standalone legacy DMA fixture compiled but Windows Application Control blocked its launch. Each Release build matched the ELF, map, HEX and BIN checksums in its manifest.

| Profile | Transport | Local Release directory |
|---|---|---|
| 4 | Checked DMA, HAL short polling, /256 | `Release.UQO38h` |
| 4 | Checked DMA, register polling, /128 | `Release.5o8746` |
| 6 | Reference polling, /256 | `Release.lYANUt` |

The integrated fixture covers simulated register reads and COMM rate restoration through both success and timeout. The register-polling candidate has successful target compilation. Boot, wire timing, and fault recovery still require the LV fixture.

### Session API and driver adoption

ADBMS6830 uses the [portable session interface](../AMS/drivers/cell_monitor/ams_spi_session.h) for normal and COMM frames, segmented READY polling and CS-only wake trains. The [STM32 binding](../AMS/drivers/cell_monitor/ams_spi6_board.h) keeps platform handles and rate changes behind the callbacks. The caller retains the recursive lock, timing profile and timeout policy. The session releases owned CS before restoring the rate, cuts off further segments after a failure and returns the first failure separately from cleanup.

The same board binding handles named CS drives, mapped scope pulses and the PE4/PF4 service probe. Both DMA transport variants reject a new CS assertion while SPI6 is quarantined and allow CS release. ADBMS2950 frames use the common transfer backend while retaining APM setup/hold delays, staging buffers and locks. APM remains excluded from Profiles 4 and 6. A supported mixed-device bench is still required to validate the APM path on shared hardware.

`spi trace` now prints `wire:none` for a rejection before the backend attempted to clock data, `wire:complete` for a successful MCU-side transfer, and `wire:unknown` after a failed clock attempt. A CS edge can still occur on a no-clock frame. A successful wire result still needs ADBMS PEC and counter validation. The failure classification is telemetry in this slice. Existing protocol retry and counter-resync rules still apply.

The held-CS conversion diagnostic now uses an optional session deadline. Its budget starts before the timed service mutex acquisition, limits each stage to the remaining whole milliseconds, and reserves time for CS release. The diagnostic also checks its separate conversion window after each received byte, so a ready bit observed after the window expires cannot yield success. The portable host test covers counter wrap, shared segment budget and late cleanup. The driver fixture covers lock contention and a late ready byte.

1. Extend deadline handling to normal frames, STCOMM, wake and the production acquisition path. Those callers still use their existing timeout policy. HAL polling retains its tick dependency and a backend call or task preemption can run past the requested timeout. Measure actual cleanup and scheduling latency on target before treating the budget as a hard real-time guarantee.
2. On an ambiguous command, reconcile counter state with a PEC-valid observation per IC before proceeding. Review the existing one-retry voltage epoch by command class. Gate any automatically repeated command on explicit idempotence. Treat an interrupted SNAP or write sequence as a protocol recovery case.
3. Compare LV fixture traces for wake trains, scope pulses, normal reads and STCOMM against the reference. Exercise a supported mixed-device fixture separately and check the ADBMS2950 setup/hold windows. Audit startup and service callers before moving SPI6 ownership into a task.

### Startup, ownership, and batching

1. Migrate the ADBMS bring-up to an owner task only after identifying all current pre-scheduler readers of readiness, fault/heartbeat and initialized measurement state. Define which state is published at boot, the watchdog deadline while waiting for a chain, and first-ready publication. Compare reset behavior and first valid C and AUX samples with the reference.
2. Move CLI requests to a bounded owner queue after the transport and profile migration. Keep the supervisor's immediate fail-low STOP behavior independent of the queue. Measure urgent mute latency with a request queued and a transfer in progress. Bound completion, cancellation, backpressure and reuse of the request buffer.
3. Start with a bounded executor for a fixed voltage epoch using per-group reads, RDSTATC and the existing SNAP/UNSNAP ordering. Assign each frame an index and STOP admission point. Return the first failed frame, which frames completed at the wire level, and which operations still require protocol cleanup. Leave data-dependent held-CS sessions available.
4. Only then prototype interrupt chaining and notifications. Measure worst interrupt duration, scheduler response, and edge timing under CAN and UART load. Explicitly test abort races between DMA, SPI error interrupts, timer continuation, and the waiting task. Tune batch size against the bound for urgent mute. Consider a DMA arena after measuring copy/cache cost. Keep arena slices disjoint until the owner has parsed them. Verify the target MPU setup, placement and cache behavior before changing buffer ownership.

### Temperature and code reduction

1. Keep the current mux-before-voltage overlap as the comparison. Prototype capture across scans for one mux first. Give each pending capture its selected mux position, conversion identity, timestamps and per-IC validity. On first scan, missed conversion, reset, or an intervening diagnostic ADC operation, discard the affected generation and measure recovery.
2. Qualify three separate mux writes with three valid ACKs per IC before evaluating two-STCOMM packing. Test partial ACK, COMM error between segments, wrong position, AUX overwrites, and full 96-sensor coverage against stable fixture inputs. Measure update age and sweep time independent of voltage publication. Keep stale data and invalid sensors visible.
3. Extract shared 6830/2950 code only with matching wire and failure semantics. Start with frame construction and PEC and then compare command-counter rules, wake and chip timing, and restoration separately. Recompute any prebuilt command data in a host test. Measure footprint by final ELF and maintained code by owned module.

### Promotion checkpoints

The checked and register-poll candidates must pass repeated boot, mixed clock restoration, injected failure, and long-soak criteria before moving on to the more aggressive scheduling and acquisition changes. Record the exact branch commit, binary fingerprint, fixture and traces. Repeat changes one at a time for attribution. Select a new transport or profile default only after its own target qualification. Deployment and authority remain separate from the implementation commits.
