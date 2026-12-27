# Simulation and reference models

| Folder | What it does | Needs |
| --- | --- | --- |
| `plant/` | The battery model: P42A cells, 75S6P pack, temperatures. `mil/` and `hil/` both use it | MATLAB, Simulink |
| `mil/` | Model in the loop: runs the AMS battery algorithms against `plant/` on a PC | MATLAB; `make check` needs only Python and gcc |
| `hil/` | Hardware in the loop: an ESP32 plays the pack for a real AMS board, using C code generated from `plant/` | ESP-IDF, bench hardware |
| `sil/` | Software in the loop: AMS and ECU code on an emulated Cortex-M7 | Renode, `arm-none-eabi-gcc` |
| `models/` | Separate fuse, power-limit and thermistor models that check the firmware's math | Python, gcc |

The tests that run on every change are in `AMS/host_tests/`, not here.

The generated plant code lives only in `hil/esp32_plant/components/plant_model/`. The MATLAB package in `plant/` is still called `hil`, because MATLAB code and saved artifacts use that name.

Finished reports are in `docs/ams/history/mil/` and `docs/ams/history/hil/`.
