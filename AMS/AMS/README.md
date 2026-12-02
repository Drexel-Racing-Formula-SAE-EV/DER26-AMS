# DER26 AMS v0.5.60 — 60S charger, 250 kbps

Standalone STM32F767 charging firmware based on the supplied dev-defactoMain v0.5.57-r11 (commit 3a9d44e63685d16a1a28394b7f82a544867000f6), not the older 75S charging archive. The defective segment and its SMB are physically removed. Four healthy 15S6P segments remain.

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

The pack target is derived from the topology and 4160 mV/group. The missing-C1 exception and inferred-C1 logic are removed. Charge permission requires complete direct cell coverage, existing protection gates and a passing one-session C-path open-wire diagnostic. Valid Status-D hardware OV indications are hard latched faults. Charge current limits are applied to absolute current, irrespective of DHAB polarity. Disabled charger frames carry zero demand. The mailbox guard rejects oversized demands and revoked permissions. Charge completion inhibits further enable commands after voltage relaxation; stop and explicitly initiate another session to reset the latch. Acquisition continues after completion. Voltage authority additionally requires the latest complete 60-cell scan within the existing 2,500 ms cell-staleness budget; current authority requires a valid CHARGE-mode sample no more than 100 ms old. Both checks run at supervisor, charger command construction and final mailbox load. Temperature acquisition and its 1,100 ms freshness budget are unchanged.

## CubeIDE

Import the `AMS` directory as an Existing Project. Project name: `DER26-AMS-60S-250`.

- `CHARGER LV 60S 250k Debug/Release`: profile 4, diagnostic only, BMS_OK compile-time inhibited.
- `CHARGER 60S 250k Debug/Release`: profile 6, supervised charging, inhibited on boot.

Clean the selected configuration before building; output directories are separate. No ECU is required. The old vehicle configurations are not included in the active CubeIDE project. The headless build defaults to profile 4; select `AMS_BUILD_PROFILE=6` explicitly for the charge build.

## Bring-up

Use the LV diagnostic configuration first to verify four SMBs, 60/60 voltage groups, 96/96 usable/fresh temperature channels, correct current reading and IMD, safe balance-off readback, and CAN status. Check the physical chain length/order and the charger output voltage against a suitably rated independent measurement. Verify BMS_OK and charger shutdown with the HV supply safely isolated before charging.

Once the charging configuration has been built and its hardware interlocks verified, keep the high-voltage path safely isolated while validating the diagnostic and interlocks. In profile 6, with normal scans healthy and BMS_OK inhibited, the supervised session workflow is:

1. `bmsok inhibit` (in START; the diagnostic must run with BMS_OK low).
2. `spi owc` — require a successful complete C-path baseline/even/odd diagnostic for all four SMBs and successful restoration. If SPI is busy, retry the command, not a protection bypass.
3. Wait for a fresh normal voltage scan. `charger` reports `Pre-charge OW pass` and `entry_ready`. Entry authorization expires 60 seconds after the diagnostic; this is a software session policy, not a validated hardware diagnostic interval.
4. `bmsok release`, then `state charge` within the authorization window. A real fresh charger frame and all existing protection gates are required before BMS_OK can rise.

A monitor lifecycle blocking fault/reset or `state stop` invalidates the session authorization. A new session requires a new passing open-wire check. The open-wire detector itself remains hardware-unvalidated; periodic C-path open-wire is not enabled. Verify its detection and restore behavior on a controlled LV setup before relying on it.

`charger` preserves received voltage/current outside CHARGE and reports bit 3 (starting/battery detection, still inhibits) and bit 4 (remote command timeout) separately from local RX timeout. If bit 3 is asserted with AIRs open, the existing conservative interlock may prevent startup; do not bypass it without confirming the installed charger protocol and physical contactor sequence. Absolute voltage/current differences are diagnostic only, not calibrated trips. `state stop` forces low and requests the repeated disable burst; re-arming is required. `chargerpower off` is an exact alias of the supervisor STOP bypass, including persistent output inhibit, queued-command purge and the shutdown burst when leaving CHARGE. The charger power override remains unavailable. Observe `volt`, `temp`, `charger`, and `bmsok status` during commissioning. Do not treat a host test as HV readiness evidence.

## Scope / deferred items

Retained newer acquisition, C-only RD_OFF/AVG8 timing, wake/session fixes, mux STCOMM rate handling, asynchronous CLI/CAN scheduler and thermal observer. Experimental DMA, cache, common ADC trigger and AUX polling presets are not activated for charging. Existing cell, temperature, current and hardware OV/UV thresholds are unchanged; charge current now uses the same limits for both signs. Hardware UV remains a warning, not a new hard trip. Normal termination still uses immediate fail-low; no contactor sequencing changes. No new mandatory serial-ID provisioning or charger/pack voltage discrepancy threshold: the real serial IDs and charger voltage accuracy/connection behavior are not supplied. C-only is still not redundant C/S measurement. No validation flags beyond the supplied temperature pull-up confirmation have been newly asserted.

## Test

From `AMS/host_tests`:

```sh
make -j4 charge-only-ci
```

The dedicated suite, measurement-integrity, LV lock, CAN transport regressions, runtime manifest and CLI async tests passed. The supported host syntax checks passed; the earlier full native target-branch syntax logs are historical evidence only. See `validation/README.md`. Inherited vehicle/APM/75S tests and analysis tools remain historical/legacy and are not the supported release gate; they were not requalified for this variant. The full vehicle test suite was not run. ARM GCC is not installed here; no target ELF/HEX/BIN or hardware validation is claimed.
