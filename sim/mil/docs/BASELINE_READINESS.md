# DER26 AMS MiL Baseline Readiness

This audit separates implemented MiL infrastructure from external/frozen-input blockers.
A `BLOCKED` item is not a failed host regression; it prevents release-grade qualification evidence.

| Item | Status | Evidence |
|---|---|---|
| Invalid current-zero rejection | **PASS** | `AMS/drivers/current_sensor.c` |
| Car build only accepts 1 Mbit/s CAN | **PASS** | `AMS/config/ams_wheels_up_60s_project.h` |
| CAN manifest declares 1M | **PASS** | `AMS/config/ams_build_profile.h` |
| Tuning contract declares 1 Mbit/s image | **PASS** | `docs/ams/AMS_TUNING_CAN_SD_CONTRACT.md` |
| Exact ECU CAN binary-record source imported | **BLOCKED** | `Required for byte-exact CAN###.BIN generation` |
| Qualification acceptance baseline frozen | **BLOCKED** | `sim/mil/baselines/acceptance/qualification_template.json` |

Implemented: 4/6 frozen-input gates.
