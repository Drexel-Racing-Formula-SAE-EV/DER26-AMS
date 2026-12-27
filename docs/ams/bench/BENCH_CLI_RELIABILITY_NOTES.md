# AMS60 r3 bench CLI reliability changes

These changes were made in a working copy of the supplied r3 archive. They are intended to make diagnostics reliable for both an operator and the future bench runner. The profile 4 BMS_OK lock, protection thresholds, watchdog configuration, and charger authority policy are unchanged.

## Host-facing behavior

- The normal UART framing still uses `CMD accepted` and `CMD done rc:<n>`. There is now a bounded command echo (`CMD input:`) and a `CMD outcome:` line. Unknown commands, selected refusals, SPI mutex contention, absent measurement data, and truncated SPI reports have distinct results. Legacy handlers outside the converted paths may still convey the reason in text. A missing terminal reply is still an unknown outcome, and the echo is not a request ID.
- Use `spi help` for the actions available in this build. Legacy compound actions such as `spi cfgrepeat` return `REFUSED`. `spi cfgchk` distinguishes an active scan or busy mutex from a failed readback. `spi owc` and `spi owcheck` still invoke the same C-path open-wire diagnostic.
- `bringup ready` reports the build profile's BMS_OK authority, the supervisor's latest readiness decision and the output state.
- `balance inhibit` applies software inhibit immediately. It returns `OK` only after PWM/DCC clear is verified. `balance clear` uses the same verification. Both return `BUSY` if clear is deferred and `HW_ERROR` for a failed clear. A profile-locked release returns `REFUSED`.
- A rejected command does not by itself raise `cli_fault`. The CLI task uses a monotonic transport failure counter for reported UART errors, RX rearm failures, and failed or stalled TX. A complete healthy exchange clears the transient health flag. No diagnostic clear command resets the transport generation.
- Use `spi health` for routine no-mutex polling. It reads the existing coherent measurement publication, reports its sequence and age, and includes per-SMB publication masks. The masks are from publication time. Use `volt` and `temp` for freshness-filtered readings. The compact `spi status`, `spi faults`, and `spi ages` also avoid the SPI mutex. Use `spi status detail` for the full service report.
- `ver` adds the retained boot sequence and uptime. Builds using the headless script also report the build type and source input hash. Keep the exact ELF/payload hash in the host evidence separately.
- The STOP acknowledgment is retained until it is accepted by the TX queue. Queue acceptance is not proof of receipt on the wire. Confirm the stop counter and inhibited state after a missing acknowledgment.

## Transport and verification

- A receive-complete callback does not parse its byte or rearm the HAL if the UART error path has already flagged it. This covers corrupt line terminators too. The HAL error callback still owns error recovery.
- TX uses separate deadlines for an active transfer and a queued transfer that could not start. RX DMA is still an optional, unqualified experiment.
- The headless Release configuration keeps the existing optimization and includes debug symbols. The verified profile 4 build with retention is in `AMS/build/Release.u6t1zA/`. Its `SHA256SUMS.txt` matches the ELF, HEX, BIN, and map. `arm-none-eabi-addr2line` resolved the linked HardFault handler to source.
- The supplied r3 archive's FreeRTOS tree was verified file-for-file against the working copy. The [provenance gate](../FREERTOS_PROVENANCE.md) now pins that exact r3 bundle. The earlier freeze pin remains in its historical record.
- ARM object compilation passed for the changed target sources in profiles 4 and 6 using interrupt-driven UART, and for the profile 4 DMA configuration. The bounded-I/O gate and shell syntax check passed. The Windows host regression executable compiled, but Windows Application Control blocked execution. No hardware run has been performed.

## Crash evidence

- The Cortex-M fault handlers preserve the original MSP/PSP and EXC_RETURN before switching to a dedicated emergency stack. The panic path still forces BMS_OK low first. `fault panic` now reports the originating boot, fault registers, frame validity, and stacked PC/LR/xPSR when the frame passes the bounds and stacking-error checks. The frame layout follows [ST PM0253, Figure 11](https://www.st.com/resource/en/programming_manual/DM00237416.pdf#page=45).
- Set `AMS_FLIGHT_RECORDER_RETAINED=1` for the profile 4 headless bench build to enable two recorder banks in the linker's `.noinit` region. The new boot records to the other bank. `recorder previous [n]` dumps the validated immediately preceding boot without losing the current capture. A cold power cycle, a corrupt header, or an invalid record returns unavailable instead of presenting unverifiable data.
- Retention is off by default. Validate a deliberate Cortex-M exception and a watchdog reset on the isolated bench before relying on either feature. If the device loses power, use the host UART evidence; SRAM retention across power loss is not assumed.
- The changed sources compiled to ARM objects for profile 4 with retention both off and on, and for profile 6 with retention off. Disassembly confirmed that the fault entry selects MSP/PSP and switches stacks before branching to C. The profile 4 Release ELF places the 17,712-byte recorder banks in the linked `.noinit` section. The recorder unit suite passed under a WebAssembly host test, including previous-boot selection, cold-reset rejection, damaged headers, and sequence wrap. Target reset testing remains open.
