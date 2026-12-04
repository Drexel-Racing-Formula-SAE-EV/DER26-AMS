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

## Evidence included in the supplied archive

- [CHARGE_60S_CI.log](CHARGE_60S_CI.log): supplied baseline `make -j6 charge-only-ci` run, 48 PASS report lines and no reported failures. It predates the bench CLI and crash-capture patches.
- [Historical r2 evidence](historical-60s-v0.5.59/README.md): earlier CI and native target-branch syntax checks. Earlier 60S and vehicle evidence is historical; no current legacy vehicle CI result is claimed.

Current hardware qualification starts with profile 4 UART smoke, then deliberate fault and watchdog-reset evidence on the isolated LV fixture. Charger and vehicle CAN testing are outside the current bench scope. See the [AMS README](../README.md) for charger firmware limitations.
