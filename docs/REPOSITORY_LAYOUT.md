# Repository Layout

The repository is intentionally split into the target firmware project and support infrastructure rather than flattening everything into one directory.

## `AMS/`

The firmware. Our code is in `app/`, `logic/`, `drivers/`, `config/` and `shared/`, described in [`CODE_ORGANIZATION.md`](CODE_ORGANIZATION.md).

- `board/` is the STM32CubeIDE project. Import that folder in CubeIDE; it links the code folders next to it. It also holds the CubeMX files, linker scripts, ST HAL/CMSIS and FreeRTOS.
- `host_tests/` holds host unit, SIL, stress, sanitizer and source-contract tests.

## `HiL/`

Hardware-in-the-loop plant/support assets. HIL code is kept outside the STM32 project so target firmware and test-plant dependencies remain separated.

## `Tools/`

Reference models and offline utilities used to validate production algorithms or inspect data. These are support tools, not target firmware dependencies unless a test target explicitly references them.

## `ci/`

Repository hygiene checks and the headless ARM-GCC target build.

## `docs/`

All documentation, indexed in [`README.md`](README.md). Current contracts and guides sit at the top level, bench procedures in `bench/`, and finished reviews, patches and plans in `history/`. New one-off patch or review notes go in `history/`, not next to the code.
