# Validation evidence — v0.5.59

- `CHARGE_60S_CI.log`: expanded `make -j4 charge-only-ci` passed (includes measurement integrity, LV lock, CAN transport regressions, CLI async and runtime manifest). New tests exercise both current signs, all 60 valid hardware OV positions, unused C16 and invalid status, pre-charge diagnostic authorization, subsequent scan, expiry and session reset, separate charger status bits and final load/supervisor gates.
- `CHARGE_60S_NATIVE_SYNTAX.log`: all Core/Src C files parsed with target branches, native GNU11 and real HAL/RTOS headers (host reent shim); profiles 4 and 6 passed. No ARM code generation or link.
- `historical-60s-v0.5.58/` and `historical-vehicle-r11/`: superseded release evidence. Legacy vehicle/APM/profile fixtures are not supported by this charger configuration.

No ARM target build, hardware flash, HV charging or target open-wire validation performed. The host diagnostic tests use fake monitor transport and do not demonstrate physical open-wire coverage or worst-case timing. Charger bit 3 remains fail-safe pending the actual charger/AIR startup test. Measure charger CAN-loss shutdown and 96-temperature revisit time on the LV bench; verify DHAB magnitude calibration, IMD and contactor interrupt capability. No calibration flags fabricated. Normal contactor opening remains immediate; voltage/current comparison is diagnostic only.
