# AMS60 SPI6 transport redesign and validation plan

## Goal

Give SPI6 a single hardware owner and give the ADBMS drivers an AMS-owned transport interface that can be reused on another MCU. Preserve the validated STM32F767 DMA path while moving the remaining register, GPIO and timing dependencies into its backend. Make replacement of the HAL short-transfer path a separate decision based on measurements.

The initial target is the four-SMB Profile 4 LV fixture. Keep Profile 6's default polling configuration during development. Qualify an explicit Profile 6 DMA candidate separately on the isolated fixture before any default changes. Keep supervision, charge-entry checks, protection thresholds, balancing policy and Profile 4 output authority in their existing owners.

## Evidence and limits

| Evidence | What it supports |
|---|---|
| The earlier Profile 4 polling capture contains **20 timed-out 36-byte frames**. | Use the same frame class in transport regressions. The capture does not establish a general polling failure rate or a single root cause. [Polling capture](../AMS/build/Release.ch1dMg/SPI_FRAME_FAILURES.jsonl) |
| The later Profile 4 fixture recorded **30,949 completed DMA transfers**, **12,498 polling operations**, **zero DMA errors/timeouts/quarantine**, and a **75 ms maximum scan** at a **100 ms interval** with **zero misses**. | Preserve the existing mixed policy as the reference. The counters describe that run and topology. [Extended run](../AMS/build/Release.I7LDzO/BENCH_EXTENDED_20261204T021827Z.log) · [Build provenance](../AMS/build/Release.I7LDzO/BUILD_PROVENANCE.txt) |
| Earlier DMA bring-up passed five successive software resets and reported 60/60 voltages and 96/96 temperatures after settling. | Include repeated resets, first-valid measurement latency, and full four-SMB coverage. [Bench release record](../AMS/validation/BENCH_PROFILE4_RELEASE.md) |
| The late discharge timer readback previously failed on all four SMBs. A Profile 4-only guarded refresh later passed strict `spi cfgchk` beyond the old failure window. | Preserve strict CFGA/CFGB verification and its audit trail. Repeat the delayed check. This issue concerns ADBMS policy and state as well as transport. [CFGB verification](../AMS/build/Release.ZNEwRC/CFGB_VERIFICATION.log) |
| The fixture reported the Rev5 S-input issue and invalid DHAB inputs. | Use the established Profile 4 C-path and temperature criteria. Record S-path and DHAB status separately from SPI regressions. [Fixture preflight](../AMS/build/Release.I7LDzO/EXTENDED_PREFLIGHT.log) |

The ignored build directories hold local evidence. If a reviewer has a source-only copy, supply the raw logs and provenance separately. Tie comparisons to the source hash, exact ELF SHA-256, hardware revision, and configuration. The extended-run source input hash is `f8e4801c32ba810489010dfeeeedf973eb6dba16e69d1be5f62d08c86f15a620`.

## Current ownership to unwind

- [SPI6 transport](../AMS/Core/Src/ext_drivers/ams_spi6_transport.c#L71) programs SPI6 and DMA2 streams, uses a static completion semaphore and aligned buffers in `.spi_dma`, and updates the HAL SPI handle. It polls through HAL before the scheduler and for frames shorter than 16 bytes.
- [ADBMS6830](../AMS/Core/Src/ext_drivers/adbms6830.c#L4335) reads and writes SPI registers for its temporary STCOMM clock, and owns GPIO chip-select operations and wake/session rules. Audit held-CS command-plus-read sequences, including the byte-at-a-time fallback, before choosing the interface shape.
- [Board startup](../AMS/Core/Src/main.c#L411) still initializes SPI6 through HAL. [Interrupt glue](../AMS/Core/Src/stm32f7xx_it.c#L336) routes the DMA interrupts. The current [linker script](../AMS/STM32F767ZITX_FLASH.ld#L46) separates DMA memory from the general RAM allocation.
- [App SPI locking](../AMS/Core/Src/app.c#L418) already separates service acquisition from the safety-owned scan. Audit recursive use and identify every SPI6 caller, including service diagnostics and shared-bus devices. [ADBMS2950](../AMS/Core/Src/ext_drivers/adbms2950.c#L3203) has a direct HAL transfer path. Determine whether it can reach SPI6 in every supported variant before declaring exclusive ownership.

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
| 0. Pin the comparison | Reproduce the reference Release on the current fixture. Capture the profile, DMA/polling mode, board revision, ELF/source hashes, scan timing, counters and scope traces. Record first valid voltage and temperature behavior after boot. | Baseline runs with comparable fixture inputs, UART load, and cache/configuration flags. Collect at least three baseline runs before fixing a timing tolerance. |
| 1. Extract the contract | Add an AMS transport boundary and STM32 adapter around existing code. Port one call family at a time. Keep byte sequences, CS edges, timeout policy and DMA selection equivalent. Add the host fake at this boundary. | Both supported profiles build. The existing transport and charger tests pass. Golden ordered transaction traces match for normal read, config read, wake and STCOMM. |
| 2. Make SPI6 the sole owner | Move the temporary rate change, GPIO ownership and HAL handle inspection/mutation behind the STM32 backend. Keep HAL initialization and short-transfer polling inside the backend if useful. Resolve each other SPI6 caller through the same backend or prove it is excluded. | Search and map audit find one MCU-level data-path owner. Scope shows unchanged frame boundaries and COMM clock restoration, including after error. SPI statistics remain compatible with the bench tool. |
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
