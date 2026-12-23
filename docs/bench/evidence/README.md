# Validation evidence — AMS60 r3 / v0.5.60

## Updated profile 4 bench firmware

The [profile 4 Release record](BENCH_PROFILE4_RELEASE.md) identifies the linked symbolized ELF, flash payload, exact settings, and checks.

| Check | Result |
| --- | --- |
| FreeRTOS provenance | The working bundle matches the original r3 ZIP byte for byte. The updated gate passes and rejects a one-file mutation in a disposable copy. |
| Target compilation and link | Profile 4 Release linked with symbols and the retained recorder. The Profile 6 SPI6 DMA candidate also linked and passed artifact hash and DMA handler checks. Its local build is `AMS/build/Release.UmYvg1/`. The candidate awaits isolated hardware testing. |
| Retained recorder and panic | Recorder-core tests passed in a WebAssembly host build. Linked `.noinit` placement and fault-handler symbol resolution were checked. A real fault and warm reset still need target testing. |
| CLI transport regression | The patched Windows test executable compiled. Application Control blocked execution. The bounded-I/O static check passed. |
| Hardware | Profile 4 Release was flashed and tested on four SMBs on String B, with BMS_OK inhibited and low. See the [build and run records](BENCH_PROFILE4_RELEASE.md). Open-wire qualification, hardware fault injection, charger sequencing, and HV operation remain pending. |

## Profile 6 commissioning closeout

Use the reviewed Profile 6 Release at 250 kbps CAN with SPI6 polling at /256. Verify the exact image and BMS_OK low at boot with HV isolated. A charger status frame timestamped before or in the same tick as CHARGE entry is excluded from the fresh-status check. A repeated CHARGE command preserves the last qualified status timestamp.

The local commissioning build is `AMS/build/Release.j74bTG/`. All four artifact hashes matched its manifest. The Profile 6 host regression passed with Clang, including queued charger status at entry and repeated CHARGE. The Profile 4 host executable compiled with Clang, and Windows Application Control blocked its launch.

A later isolated Profile 6 candidate, `AMS/build/Release.25TRFG/`, was built with DMA enabled, normal SPI /64 and STCOMM /256. Its manifest hashes matched and flash verification succeeded. Initial checks reported all four SMB IDs, 60/60 cells, 96/96 temperatures, a passing configuration readback and no PEC or DMA errors. The maximum observed scan was 37 ms with zero misses in the short run. BMS_OK remained low and inhibited. The current sensor inputs were implausible and charging was not exercised. A longer soak, delayed configuration readback, current sensor and shutdown tests remain open. This candidate is selected by explicit build flags; Profile 6 defaults remain polling /256.

- Verify 60/60 fresh cell voltages, 96/96 temperatures, and a valid DHAB current reading against fixture references. On Profile 6, all four SMBs previously read back CFGB byte 3 as `0x37` after a zero write. With the guarded refresh enabled, the local `Release.XFnrc7` image passed strict `spi cfgchk` at 10.1, 75.1, and 125.6 seconds on the isolated fixture. Three successful refresh writes recorded zero timer and balance masks. Each checkpoint reported full cell and temperature coverage and BMS_OK low and inhibited.
- Demonstrate C-path open-wire detection on the isolated fixture, successful restoration, and a complete normal scan before charge entry can qualify. Verify that device reset or a blocking ADBMS fault clears the qualification.
- With the actual charger and physical outputs monitored, show inhibit at startup, correct charger status handling, and fail-low response to STOP, IMD fault and loss of charger CAN status. Check the physical shutdown as well as the zero-demand CAN output. Confirm the installed charger's bit 3 behavior with the intended contactor sequence.

Record the ELF/build identity, UART/CAN evidence and observed physical behavior together. These hardware checks remain open.

## Evidence included in the supplied archive

- [CHARGE_60S_CI.log](../../../AMS/validation/CHARGE_60S_CI.log): supplied baseline `make -j6 charge-only-ci` run, 48 PASS report lines and no reported failures. It predates the bench CLI and crash-capture patches.
- [Historical r2 evidence](../../history/60s-v0.5.59/README.md): earlier CI and native target-branch syntax checks. Earlier 60S and vehicle evidence is historical; no current legacy vehicle CI result is claimed.

Current hardware qualification starts with profile 4 UART smoke, then deliberate fault and watchdog-reset evidence on the isolated LV fixture. Charger and vehicle CAN testing are outside the current bench scope. See the [AMS README](../CHARGER_60S_BENCH.md) for charger firmware limitations.
