# Driving build for the 60S pack

`bash ci/stm32/build_release.sh drive-60s out` builds it. It is locked: every VALIDATED and REVIEWED flag in `ci/stm32/presets/drive-60s.env` is 0, and the build names the ones still at 0. The ECU has a matching `drive-60s` preset.

It is called `drive-60s` in `build` and in the image version, and has its own config fingerprint. Over CAN the AMS sends only the CRC of its image, so `ams fw` and the log on the ECU tell the two builds apart by that CRC. `build_release.sh` prints it. Write it down for each release.

## What differs from wheels-up

`AMS_VEHICLE_60S` marks what the car needs in both builds. `AMS_WHEELS_UP_60S` marks what only wheels-up may relax.

| Setting | Where | Driving |
| --- | --- | --- |
| Four segments, 60 cells, 96 temperatures, 1 Mbit/s | project header, `accumulator.h` | same |
| BMS_OK allowed at all | `ams_build_profile.h` | same |
| BMS_OK only in the drive state, with the supervisor ready | `app.c` | same |
| Current direction for the fitted sensor | `current_sensor.c` | same |
| Sensor zero measured and calibration applied at power-up, BMS_OK waits for it | `current_task.c`, `error_task.c` | same |
| Stale current sample drops BMS_OK | `error_task.c` | same |
| 0x68C fast current | `current_task.c` | same |
| Own current average for CAN | `app.c`, `app.h`, `canbus_task.c`, `current_task.c` | same |
| Fuse heat kept over a reset | `estimator_task.c`, `app.c` | same |
| Discharge timer kept off, heap counter start | `adbms_diagnostics.c`, `error_task.c` | same |
| Balancing off | `ams_build_profile.h` | same, decided |
| Automatic open-wire check off | `ams_build_profile.h` | same, decided. Turning it on stops the build |
| C readings only | project header | same, decided, with its review flag |
| IMD PWM decides nothing | project header | same, decided |
| Contactor monitor off | default | same, no feedback inputs on the board |
| Start-up current limit for the first charge estimate | `ams_soc_ekf.h` | **0.5 A, stop above 1.0 A** (wheels-up 2.5 and 3.5 A) |
| Rested-pack fast start | `ams_soc_ekf.h` | **off**: first power limit after about 21 s, not 5 s |
| CLI that changes things | `ams_build_profile.h` | **refused**, read-only CLI |
| Build without a calibration revision | `ams_build_profile.h` | **refused** |

## Before driving

| Flag | Evidence it needs |
| --- | --- |
| `AMS_IMD_SHUTDOWN_VALIDATED` | On the car: an isolation fault opens the contactors through the hardwired shutdown circuit |
| `AMS_CURRENT_CALIBRATION_VALIDATED` | Both sensor ranges compared with a known current, up to at least 70 A. The scaling today is nominal: only the zero is measured, at every power-up |
| `AMS_CURRENT_POLARITY_VALIDATED` | Discharge reads positive and charge negative, on both ranges |
| `AMS_TEMP_THRESHOLDS_VALIDATED` | Limits checked against the cell data sheet and the rules |
| `AMS_TEMP_PULLUPS_TARGET_VALIDATED` | All 96 readings plausible on this pack. The team confirmed the pull-ups for charging |
| `AMS_FUSE_MODEL_VALIDATED` | Written evidence from a loaded drive, see `FUSE_HEAT_MODEL.md`. There is none yet, and no bench test is planned |
| `AMS_FUSE_LOW_CURRENT_EXTRAPOLATION_VALIDATED` | Fuse data between 80 and 154 A, where the model extends the data sheet curve |
| `AMS_SOP_MODEL_VALIDATED` | Cell voltage and temperature under load match the model. The thermal values are provisional. Worst execution time measured |
| `AMS_SOP_CALIBRATION_VALIDATED` | The uncertainties and hardware limits reviewed for this pack |
| `AMS_IWDG_TARGET_VALIDATED` | A stopped task resets the board and BMS_OK drops |
| `AMS_CAN_VEHICLE_CONTRACT_VALIDATED` | Message rates and time-outs measured on the full bus |
| `AMS_SOP_CAN_CONTRACT_VALIDATED` | The ECU gives zero torque when the limit is old, missing or 0 A |
| `AMS_MISSION_CAN_CONTRACT_VALIDATED` | ECU mission requests accepted, and their loss handled |
| `AMS_C_ONLY_MVP_RELEASE_REVIEWED` | The team accepts driving without the second (S) voltage reading |
| `AMS_VEHICLE_PROFILE_REVIEWED` | Set last, when the rest is done |

A fuse with no bench test cannot get evidence before the first loaded drive, and this build does not compile without it. The team has to decide what evidence is enough for that drive.

Also open, with no flag:

- **Standing current.** The first charge estimate needs about 20 s below 0.5 A with the contactors closed. In the fault rig a steady 0.6 A still starts and 0.9 A never gets a power limit. Measure what the car draws before the pedal is pressed.
- **Limp mode.** The rules are not agreed yet. Today it latches at 30% charge and limits to 35 A.
- **Missing thermistors.** The rules are not agreed yet. The ECU gives no torque unless all 96 temperatures are usable.
- **Open-wire check.** `spi owc` runs only in the charging firmware. Do it there, with the pack at rest, before driving.

## Test build

`AMS_DRIVE_TEST=1 AMS_BUILD_PROFILE=drive-60s bash ci/stm32/build_ams_headless_gcc.sh` sets every flag to check that the code compiles. It is named `drive-60s-TEST`, can never turn BMS_OK on, and leaves no image. `build_release.sh` refuses it.
