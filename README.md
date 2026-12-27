# DER26 AMS firmware

Battery management firmware (accumulator management system) for the Drexel Electric Racing DER26 car. It runs on an STM32F767 with FreeRTOS, measures every cell, estimates charge and safe current, and decides when `BMS_OK` may be high.

**Newest release: r18**, preset `wheels-up-60s`. That is a wheels-off-the-ground build for the 60S pack. It is not a driving build. The [driving build](docs/ams/DRIVING_BUILD_60S.md), preset `drive-60s`, is locked until its checks are proven.

## Folder map

```text
AMS/            the firmware
  app/            tasks, app state, serial command line, CAN update
  logic/          the decisions: cells, current, contactors, faults, estimator, power_limit, health
  drivers/        chips and buses: cell and pack monitors, current sensor, CAN, IMD, fans, charger
  config/         pack size, build profile and task rates
  shared/         same files as in DER26-ECU: CAN bootloader MCU helpers, crash and timing records
  board/          STM32CubeIDE project, pins and startup, plus ST and FreeRTOS code
  host_tests/     tests that run on a PC, including the fault simulator
sim/            everything that simulates the pack or checks the battery math
  plant/          the battery model that mil/ and hil/ share (MATLAB, Simulink)
  mil/            battery algorithms against that model on a PC
  hil/            an ESP32 that plays the pack for a real AMS board
  sil/            AMS and ECU code on an emulated Cortex-M7
  models/         separate fuse, power-limit and thermistor models used as a second opinion
Tools/          things you run by hand: flash/, bench/, log_replay/, race_budget/ and dashboard_logger/
ci/             build scripts, release presets and repo checks
docs/           guides and contracts; old notes are in docs/ams/history
```

## Where to look

| To change or check | Start in `AMS/` |
| --- | --- |
| What each task does and how often | `app/tasks/`, rates in `app/app.h` |
| Cell and temperature readings | `app/tasks/adbms_task.c`, `app/tasks/adbms_diagnostics.c`, `drivers/cell_monitor/`, `logic/cells/accumulator.c`, `logic/cells/accumulator_stats.c` |
| Any limit, time or other number | `config/settings.toml`, then `python3 Tools/settings.py` |
| Voltage, temperature and current limits | `logic/cells/voltage_fault.c`, `logic/cells/temperature_fault.c`, `logic/current/current_fault.c` |
| What each fault does, what keeps `BMS_OK` low | `logic/faults/ams_fault_table.h` |
| When `BMS_OK` goes high or drops | `app/tasks/error_task.c` decides, `set_bms()` in `app/app.c` writes the pin |
| Pack current sensor | `drivers/current_sensor.c`, `app/tasks/current_task.c` |
| Charge estimate | `logic/estimator/` |
| Allowed discharge and charge current | `logic/power_limit/` |
| Battery health | `logic/health/` |
| CAN messages to the ECU | `app/can/can_ecu_frames.c`, `app/tasks/canbus_task.c`, `docs/ams/AMS_ECU_CAN_CONTRACT.md` |
| Pack size, layout and cell capacity | `config/ams_pack_config.h` |

## Build

Needs bash, Python 3 and `arm-none-eabi-gcc` (releases use 13.2.1). Commit first, because the image records its commit.

```sh
bash ci/ams/build_release.sh wheels-up-60s out
```

To publish a release, tag a commit on `main` that passed CI: `git tag v1.0.0 && git push origin v1.0.0`. GitHub builds every preset and attaches the images, the CAN list and checksums to a release of that name.

Add `AMS_VEHICLE_CLI=full` in front for a bench image with the full command line.

## Flash

HV off, serial terminal closed, USB cable in the ECU. The image goes through the ECU over CAN.

```sh
python -m pip install pyserial
python Tools/flash/derflash.py out/AMS-image.bin --port COM3
python Tools/flash/derflash.py --both out/AMS-image.bin out/DER26-ECU-image.bin --port COM3
python Tools/flash/derflash.py --status
python Tools/flash/derflash.py --rollback ams
```

`--both` needs the cable in the ECU. It updates the AMS first, through the ECU firmware that already works, and stops if that fails. At the end it checks that each board runs its new image, and exits with an error if one doesn't.

New firmware must run healthy for 5 s to be kept. After that, three crashes in a row within 5 s of the start bring the previous firmware back (bootloader v4).

### ST-LINK and CubeIDE

- A new board needs the bootloader once: write `AMS-first-install.bin` to `0x08000000` with STM32CubeProgrammer. Without it nothing starts. A newer bootloader is installed the same way, which erases the update and crash logs. `derflash.py --status` shows the version on the board.
- After that, Run and Debug in CubeIDE and the `.elf` of a bootloader build write only the application and leave the bootloader alone.
- CubeIDE runs `python` after the link to write the image header into the `.elf`. If the build log shows that step failing, the bootloader refuses the image and restores the backup, or waits for USB.

## Test

```sh
cd AMS/host_tests
make ci                 # what CI runs
make ams-fault-rig      # real AMS tasks on simulated cells, sensors and CAN
```

More: [documentation index](docs/ams/README.md), [code organization](docs/ams/CODE_ORGANIZATION.md), [attribution](docs/ams/ATTRIBUTION.md).

---

\* Next to Mahad's name in the code: Mahad abused TF out of AI.
