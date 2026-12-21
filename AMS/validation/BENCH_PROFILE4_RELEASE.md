# Profile 4 bench Release build record

This record identifies a local build of the r3 working copy with the bench CLI, panic-frame, and recorder-retention changes. Artifacts are generated under the ignored `AMS/build/` directory and may not be present in a source-only copy.

| Field | Recorded value |
| --- | --- |
| Build | `AMS/build/Release.u6t1zA/` |
| Profile | `4`, `charger-lv-60s-250` |
| Options | `Release`, `-Os -g3`, `AMS_FLIGHT_RECORDER_RETAINED=1` |
| Compiler | ARM GNU Toolchain 15.3.Rel1 |
| Source date epoch | `1796256000` |
| Source input SHA-256 | `f355249d11a2ddc8075e89b40951e98b35de094eb0d0910d01e85fa97e96c860` |
| Linked totals from `arm-none-eabi-size` | text 259,728 B, data 660 B, bss 190,824 B |

The ELF, map, HEX, and BIN matched `SHA256SUMS.txt`. The ELF contains debug information and `addr2line` resolved the linked HardFault handler to its source. The linked ELF placed the 17,712-byte recorder banks in `.noinit`. This build was subsequently flashed and used to reproduce the startup acquisition issue. Keep `BUILD_PROVENANCE.txt`, `SHA256SUMS.txt`, and the exact ELF with bench evidence.

The later fixture build is `AMS/build/Release.d4Cn6B/`. It uses the same profile and Release options with `AMS_ADBMS_SPI_DMA=1`. Its ELF SHA-256 is `33f0dc7a7fe3ec2d9b61c4e5f39070c5d8d2da96a9d0bcdb9d779256a3f6dc67`. The build directory holds `FLASH.log`, `BOOT_SCAN.log`, and `RESET_AND_SOAK.log`. The polling comparison build is `AMS/build/Release.ch1dMg/`, with `SPI_FRAME_FAILURES.jsonl` containing the captured on-target transfer timeouts.

Five consecutive software resets passed initialization and reported 60/60 cell voltages. After the initial sweep, all 103 periodic temperature polls over 82 seconds reported 96/96. The final status captured 20,488 completed DMA transfers with zero DMA errors, timeouts, or quarantine. BMS_OK stayed inhibited and low. The late configuration check still reports a nonzero discharge timer on all four SMBs after writing zero at startup. The existing configuration check flags the mismatch. The Rev5 S-input routing defect still appears as `CSFLT:0x7FFE`.

The follow-up configuration fix refreshes a verified zero discharge timer on the inhibited profile 4 fixture after 30 seconds, at the next scheduled config diagnostic. It requires clean configuration and PWM/DCC readbacks before writing and repeats the strict config check after the write. The follow-up build `AMS/build/Release.ZNEwRC/` passed `spi cfgchk` at 279 seconds of uptime, with seven successful `bench_timer_refresh` writes in the audit history. The previous image's manual zero-write experiment is in `AMS/build/Release.d4Cn6B/CFGB_REFRESH_EXPERIMENT.log`.

The flashed build with the compact `spi cfgchk` report is `AMS/build/Release.LmhAWA/`. Its ELF SHA-256 is `8f9c09d5a2d74a7aecef3df24d82d3a6457f16b6410b083c568440baa8ae4fac`. All five checks over 78 seconds returned complete replies and zero mismatch masks. The audit showed two successful zero refreshes with no discharge requests. Boot identity stayed constant and BMS_OK stayed inhibited and low. See `CFGB_VERIFICATION.log` beside the ELF.
