# Repository Layout

The repository is intentionally split into the target firmware project and support infrastructure rather than flattening everything into one directory.

## `AMS/`

The firmware. Our code is in `app/`, `logic/`, `drivers/`, `config/` and `shared/`, described in [`CODE_ORGANIZATION.md`](CODE_ORGANIZATION.md).

- `board/` is the STM32CubeIDE project. Import that folder in CubeIDE; it links the code folders next to it. It also holds the CubeMX files, linker scripts, ST HAL/CMSIS and FreeRTOS.
- `host_tests/` holds host unit, SIL, stress, sanitizer and source-contract tests.

## `sim/`

Everything that simulates the pack or checks the battery math, described in [`sim/README.md`](../../sim/README.md). `plant/` is the shared battery model, `mil/`, `hil/` and `sil/` are the three test setups, and `models/` holds the separate fuse, power-limit and thermistor models. None of it is built into the firmware.

## `Tools/`

Things you run by hand: `flash/` updates a board, `bench/` holds bench scripts, `log_replay/` runs an SD card log through the estimator, and `dashboard_logger/` is the ESP32 logger.

## `ci/`

`ams/` has the headless ARM-GCC target build, the release presets and the lists of the structure checks. `scripts/` has the repo checks and the release packing, the same in DER26-ECU.

## `docs/`

All documentation, indexed in [`README.md`](README.md). Everything about this board is in `docs/ams/`: current contracts and guides at its top level, bench procedures in `bench/`, and finished reviews, patches and plans in `history/`. New one-off patch or review notes go in `history/`, not next to the code.
