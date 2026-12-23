# DER26 AMS firmware

Battery management firmware (accumulator management system) for the Drexel Electric Racing DER26 car. It runs on an STM32F767 with FreeRTOS, measures every cell, estimates charge and safe current, and decides when `BMS_OK` may be high.

**Newest release: r18**, preset `wheels-up-60s`. That is a wheels-off-the-ground build for the 60S pack. It is not a driving build.

## Folder map

```text
AMS/            the firmware (STM32CubeIDE project)
  Core/           our code
  Bootloader/     CAN bootloader
  host_tests/     tests that run on a PC, including the fault simulator
  Drivers/, Middlewares/   ST and FreeRTOS code, not ours
MiL/            battery model tests (MATLAB and Python)
HiL/            simulated pack hardware (ESP32 and Simulink)
STM32-SIL/      runs the host tests on an emulated Cortex-M7
Tools/          flashing, logger, fuse and power-limit tools
ci/             build scripts and release presets
docs/           guides and contracts; old notes are in docs/history
```

## Where to look

| To change or check | Start in `AMS/Core/Src/` |
| --- | --- |
| What each task does and how often | `tasks/`, rates in `Core/Inc/app.h` |
| Cell and temperature readings | `tasks/adbms_task.c`, `ext_drivers/adbms6830.c`, `ext_drivers/accumulator.c` |
| Voltage, temperature and current limits | `ext_drivers/voltage_fault.c`, `temperature_fault.c`, `current_fault.c` |
| When `BMS_OK` goes high or drops | `tasks/error_task.c` decides, `set_bms()` in `app.c` writes the pin |
| Pack current sensor | `ext_drivers/current_sensor.c`, `tasks/current_task.c` |
| Charge estimate | `estimator/` |
| Allowed discharge and charge current | `sop/` |
| Battery health | `soh/` |
| CAN messages to the ECU | `tasks/canbus_task.c`, `docs/AMS_ECU_CAN_CONTRACT.md` |
| Pack size and layout | `Core/Inc/ams_pack_config.h` |

## Build

Needs bash, Python 3 and `arm-none-eabi-gcc` (releases use 13.2.1). Commit first, because the image records its commit.

```sh
bash ci/stm32/build_release.sh wheels-up-60s out
```

Add `AMS_VEHICLE_CLI=full` in front for a bench image with the full command line.

## Flash

HV off, serial terminal closed, USB cable in the ECU. The image goes through the ECU over CAN.

```sh
python -m pip install pyserial
python Tools/can_dfu/derflash.py out/AMS-image.bin --port COM3
python Tools/can_dfu/derflash.py --status
python Tools/can_dfu/derflash.py --rollback ams
```

New firmware must run healthy for 5 s to be kept.

## Test

```sh
cd AMS/host_tests
make charge-only-ci     # what CI runs
make ams-fault-rig      # real AMS tasks on simulated cells, sensors and CAN
```

More: [documentation index](docs/README.md), [code organization](docs/CODE_ORGANIZATION.md), [attribution](docs/ATTRIBUTION.md).

---

\* Next to Mahad's name in the code: Mahad abused TF out of AI.
