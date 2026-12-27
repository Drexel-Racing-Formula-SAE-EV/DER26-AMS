# DER26 AMS v0.5.60 â€” 60S charger, 250 kbps

> Charger and bench builds (profiles 4 and 6) only. For the car build, see the [main README](../../../README.md).

Standalone STM32F767 charging firmware based on the supplied dev-defactoMain v0.5.57-r11 (commit 3a9d44e63685d16a1a28394b7f82a544867000f6), not the older 75S charging archive. The defective segment and its SMB are physically removed. Four healthy 15S6P segments remain.

For the current AMS-only bench, start with **profile 4 over ST-LINK and USART3**. The smoke suite needs neither an ECU nor a CAN adapter. See the [CLI and crash-capture notes](BENCH_CLI_RELIABILITY_NOTES.md) and [validation evidence](evidence/README.md).

## Configuration

| Setting | Value |
| --- | --- |
| Logical / physical SMBs | 4 / 4 |
| Series groups / temperatures | 60 / 96 |
| Required C-channel mask | 0x7FFF for every SMB |
| Charger demand | 249.6 V / 10 A (0x09C0 / 0x0064) |
| Normal charge-stop | 4.180 V on any cell; session-latched |
| Hard OV | 4.200 V/cell |
| CAN | 250 kbps, 54 MHz / 12 / 18 TQ |
| isoSPI | Existing onboard 6822, SPI6, String B |
| SPI rate | /256 polling; newer C-only acquisition and mux clock fixes retained |
| Temperature pull-ups | AMS_TEMP_PULLUPS_TARGET_VALIDATED=1 (team-confirmed) |
| Temperature acquisition | Enabled, eight mux positions, 10 Hz scan target |
| APM, mission CAN, tuning CAN, fan task, balancing authority | Disabled |
| Estimator | Four segment EKFs, 60 series groups, 27% initial prior; advisory |

The pack target is derived from the topology and 4160 mV/group. The missing-C1 exception and inferred-C1 logic are removed. Charge permission requires complete direct cell coverage and the existing protection gates. This SSA build defaults to `AMS_CHARGE_REQUIRE_OPEN_WIRE=0`; the absence of a passing open-wire result does not block entry, but an active open-wire or restore fault still does. Valid Status-D hardware OV indications are hard latched faults. Charge current limits are applied to absolute current, irrespective of DHAB polarity. Disabled charger frames carry zero demand. The mailbox guard rejects oversized demands and revoked permissions. Charge completion inhibits further enable commands after voltage relaxation; stop and explicitly initiate another session to reset the latch. Acquisition continues after completion. Voltage authority additionally requires the latest complete 60-cell scan within the existing 2,500 ms cell-staleness budget; current authority requires a valid CHARGE-mode sample no more than 100 ms old. Both checks run at supervisor, charger command construction and final mailbox load. Temperature acquisition and its 1,100 ms freshness budget are unchanged.

## CubeIDE

Import the `AMS/board` directory as an Existing Project. Project name: `DER26-AMS-60S-250`.

- `CHARGER LV 60S 250k Debug/Release`: profile 4, diagnostic only, BMS_OK compile-time inhibited.
- `CHARGER 60S 250k Debug/Release`: profile 6, supervised charging, inhibited on boot.

Clean the selected configuration before building; output directories are separate. The board needs the bootloader first, see [Flash](../../../README.md#flash). Debug builds use `-Og`: `-O0` does not fit the application slot. No ECU is required. The old vehicle configurations are not included in the active CubeIDE project. The headless build defaults to profile 4; select `AMS_BUILD_PROFILE=6` explicitly for the charge build.

## Switch between car and charger over USB

The board needs the bootloader (`AMS-first-install.bin`, once by ST-LINK). Then no ST-LINK is needed:

```sh
bash ci/ams/build_release.sh charger-60s out/charger
python Tools/flash/derflash.py out/charger/AMS-image.bin --port COM3
```

`charger-lv-60s` is profile 4. Flash the car image the same way to go back. The USB cable goes in the **AMS**: a charger image does not talk to the ECU. It counts as good after 5 healthy seconds with the charger on CAN. Check the running image with `derflash.py --status` before the pack goes back in the car: the bootloader does not refuse a charger image there.

## Headless profile 4 build

From the repository root with ARM GCC, Python 3, and Bash available:

```sh
AMS_BUILD_PROFILE=4 AMS_BUILD_TYPE=Release \
AMS_FLIGHT_RECORDER_RETAINED=1 SOURCE_DATE_EPOCH=1796256000 \
bash ci/ams/build_ams_headless_gcc.sh
```

The example uses the [recorded Release build](evidence/BENCH_PROFILE4_RELEASE.md) settings. Set `PYTHON3` to your Python executable if Git Bash resolves `python3` to a Windows Store alias. Keep the HEX, exact symbolized ELF, provenance, and checksums from the unique artifact directory printed by the script. The retained recorder defaults to off unless explicitly selected.

The headless Profile 4 build enables SPI6 DMA by default and records `adbms_spi_dma=1` in `BUILD_PROVENANCE.txt`. After flashing, check for `SPI DMA en:1` in `spi status`. Set `AMS_ADBMS_SPI_DMA=0` for a polling comparison.

## Profile 4 bench bring-up

Use the isolated LV fixture with the traction pack, charger output, and contactor actuation disconnected. USART3 is **115200, 8N1**. Check `ver` for the expected profile, build identity and boot. Use `bmsok status` to confirm inhibit. Run `spi health`, `volt`, and `temp` and require advancing snapshots, four SMBs, 60/60 fresh voltage groups, and 96/96 fresh usable temperatures on the complete fixture. Compare readings with fixture references and use detail pages to locate missing channels. The passive `spi health` report avoids the SPI mutex. Its masks describe the published snapshot; use `volt` and `temp` for freshness-filtered counts.

For passive polling use `spi status` for scan timing and DMA counters, `spi faults` for fault masks, and `spi ages` for validity timestamps. `spi status detail` keeps the longer service report and may return `BUSY` while the scan owns SPI.

For a host-side soak, close any terminal using the COM port, then run from the bundle root:

```powershell
python -m pip install pyserial
python Tools/bench/soak.py --port COM4 --log ams-soak.jsonl --samples 1800 --interval 2
```

The tool expects an already running Profile 4 board with BMS_OK low and inhibited. It saves timestamped command replies to a new JSONL file and checks boot identity after each sample. It stops on a missing or failed reply and preserves what it received. Press Ctrl+C to close the port and reopen it in your terminal on the same boot. Use the output counts to assess fixture coverage.

## Separate profile 6 commissioning reference

Profile 6 defaults to polling. For isolated bench qualification of the Profile 4 SPI6 DMA transport, build with `AMS_BUILD_PROFILE=6 AMS_ADBMS_SPI_DMA=1`. Verify the recorded build flags and on-target DMA counters. Keep HV isolated while checking scan freshness, SPI timeout handling, and STOP response. The Profile 4 discharge-timer refresh is separate from the DMA transport.

The supplied supervised charger workflow below is outside the current UART smoke suite. Independently verify wiring, charger behavior and physical interlocks before relying on charge tests.

For the isolated LV SSA latch test, the charger may be disconnected. Confirm full measurement coverage and use `bmsok why` to inspect any blocker. The supervisor can assert BMS_OK before the first charger status frame when the remaining pack checks pass. The charger still requires fresh, non-inhibiting CAN status before nonzero demand is allowed.

The startup phase ends when the first fresh ready status arrives. While waiting, charger bit 3 (battery detection) inhibits charger current but allows the hardware AIR sequence. After ready status, stale or inhibiting status drops BMS_OK. There is no startup timer.

Profile 6 enters `state charge` with charger output permission off. After BMS_OK asserts and fresh charger-ready CAN status arrives, use `charge output enable` to allow nonzero demand through the existing checks. `charge output disable` revokes that permission and sends zero demand on the next periodic charger CAN cycle. This leaves the supervisor in charge mode. `charge output status` shows operator permission. A BMS_OK drop or STOP clears permission, so recovery requires another explicit enable.

The manual `spi owc` diagnostic remains available. When `AMS_CHARGE_REQUIRE_OPEN_WIRE=1` is selected, entry requires a successful check and restoration, followed by a fresh complete normal scan within the 60-second authorization window. A blocking monitor fault, reset, or STOP invalidates the session authorization. Periodic C-path open-wire is disabled.

`charger` preserves received voltage/current outside CHARGE and reports bit 3 (starting/battery detection) and bit 4 (remote command timeout) separately from local RX timeout. Absolute voltage/current differences are diagnostic only, not calibrated trips. `state stop` forces low and requests the repeated disable burst; re-arming is required. `chargerpower off` is an exact alias of the supervisor STOP bypass, including persistent output inhibit, queued-command purge and the shutdown burst when leaving CHARGE. The charger power override remains unavailable. Observe `volt`, `temp`, `charger`, and `bmsok status` during commissioning. Do not treat a host test as HV readiness evidence.

## Scope / deferred items

Retained newer acquisition, C-only RD_OFF/AVG8 timing, wake/session fixes, mux STCOMM rate handling, asynchronous CLI/CAN scheduler and thermal observer. Experimental DMA, cache, common ADC trigger and AUX polling presets are not activated for charging. Existing cell, temperature, current and hardware OV/UV thresholds are unchanged; charge current now uses the same limits for both signs. Hardware UV remains a warning, not a new hard trip. Normal termination still uses immediate fail-low; no contactor sequencing changes. No new mandatory serial-ID provisioning or charger/pack voltage discrepancy threshold: the real serial IDs and charger voltage accuracy/connection behavior are not supplied. C-only is still not redundant C/S measurement. No validation flags beyond the supplied temperature pull-up confirmation have been newly asserted.

## Test

From `AMS/host_tests`:

```sh
make -j4 charge-only-ci
```

The supplied archive contains a passing host CI log for its baseline. That log predates the bench CLI and crash-capture changes. The updated profile 4 Release firmware linked with ARM GCC, and its artifacts and symbols were checked. The patched Windows CLI test executable compiled but was blocked by Application Control. No flash, on-target reset, open-wire qualification, or HV operation has been performed in this working copy. See the [evidence breakdown](evidence/README.md). Inherited vehicle/APM/75S suites are outside the current release gate.
