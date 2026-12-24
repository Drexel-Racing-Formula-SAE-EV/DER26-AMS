# Driving build for the 60S pack

`bash ci/stm32/build_release.sh drive-60s out` builds it. It is locked until every VALIDATED and REVIEWED flag in `ci/stm32/presets/drive-60s.env` is 1. The build names the ones still at 0. The ECU has a matching `drive-60s` preset.

With `AMS_FUSE_FIRST_DRIVE_REVIEWED=1` it is the first-drive build, `drive-60s-first`, see below.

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
| `AMS_FUSE_MODEL_VALIDATED` | Written evidence from a loaded drive, see `FUSE_HEAT_MODEL.md`. There is none yet, see First drive |
| `AMS_FUSE_LOW_CURRENT_EXTRAPOLATION_VALIDATED` | Fuse data between 80 and 154 A, where the model extends the data sheet curve |
| `AMS_SOP_MODEL_VALIDATED` | Cell voltage and temperature under load match the model. The thermal values are provisional. Worst execution time measured |
| `AMS_SOP_CALIBRATION_VALIDATED` | The uncertainties and hardware limits reviewed for this pack |
| `AMS_IWDG_TARGET_VALIDATED` | A stopped task resets the board and BMS_OK drops |
| `AMS_CAN_VEHICLE_CONTRACT_VALIDATED` | Message rates and time-outs measured on the full bus |
| `AMS_SOP_CAN_CONTRACT_VALIDATED` | The ECU gives zero torque when the limit is old, missing or 0 A |
| `AMS_MISSION_CAN_CONTRACT_VALIDATED` | ECU mission requests accepted, and their loss handled |
| `AMS_C_ONLY_MVP_RELEASE_REVIEWED` | The team accepts driving without the second (S) voltage reading |
| `AMS_VEHICLE_PROFILE_REVIEWED` | Set last, when the rest is done |

Also open, with no flag:

- **Standing current.** Not measured yet. The limits stay at 0.5 A and 1.0 A, and the start-up order below avoids the problem. Measure what the car draws before the pedal is pressed.
- **Limp mode.** It latches when the lowest segment is estimated at 10% charge, limits to 35 A, and stays until the AMS restarts. 10% is for testing. Review it before the competition.
- **Missing thermistors.** The rules are not agreed yet. The ECU gives no torque unless all 96 temperatures are usable.
- **Open-wire check.** `spi owc` runs only in the charging firmware. Do it there, with the pack at rest, before driving.

## First drive

The fuse has no bench test, so its two flags cannot get evidence before a loaded drive. Both stay at 0. For the first drives, `AMS_FUSE_FIRST_DRIVE_REVIEWED` stands in for both. All other flags in the table are still needed.

What it changes:

- Every discharge limit is at most 70 A. The normal build allows up to 118 A in the calculation and 80 A when the ECU asks for Qualify.
- An ECU request for Qualify gives Endurance.
- Today's fuse model limits the current as in the normal build. The code allows this only while all limits are at 70 A or less.
- The image is called `drive-60s-first` and has its own config fingerprint.
- It compiles only as the driving build, and not when both fuse flags are 1.

Set it to 1 only after:

- the label on the fitted fuse reads EAC14-80
- the curve points in `ams_fuse_observer.c` are checked against Eaton's January 2026 data sheet
- the current sensor is checked against a known current up to 70 A
- the overcurrent trips are tested in the fault rig on this build. `make ams-fault-rig` in `AMS/host_tests` runs them: 95 A trips after 0.5 s, 130 A after 0.1 s, 300 A after about 0.05 s, 78 A does not trip

The drive: keep it short, SD logging on, temperature sticker on the fuse. Afterwards replay the log with `python Tools/log_replay/replay.py CAN000.BIN` and compare the two fuse models, see `FUSE_HEAT_MODEL.md`.

The cap is a limit the ECU follows, not a trip. The AMS opens the contactors at 85 A for 0.5 s, as in every build.

`AMS_FUSE_LOW_CURRENT_EXTRAPOLATION_VALIDATED` covers 80 to 154 A. It needs data from Eaton or a test, so the 70 A cap stays until then. A good first drive does not change that.

## Start-up order

The first charge estimate needs about 20 s below 0.5 A. In the fault rig a steady 0.6 A still starts, and 0.9 A never gets a power limit. The car's standing current is not measured yet, so let the estimate finish before the contactors close:

1. Switch the AMS on with the contactors open.
2. Wait at least 25 s. Do not close them earlier.
3. Check that the power limit is not 0: `ams why` on the ECU, line `SoP / DCL`, or `power` on the AMS USB port.
4. Close the contactors.

Do all of it again after any AMS reset. If the limit stays at 0, open the contactors and start again.

BMS_OK has to be high in step 2, or the limit stays 0. Something else, such as the shutdown circuit, has to hold the contactors open.

In the fault rig, 3 A standing current with the contactors closing at 25 s gives the full 70 A. With the contactors closing right away, the same 3 A never gets a limit.

## Test build

`AMS_DRIVE_TEST=1 AMS_BUILD_PROFILE=drive-60s bash ci/stm32/build_ams_headless_gcc.sh` sets every flag to check that the code compiles. Add `AMS_FUSE_FIRST_DRIVE_REVIEWED=1` for the first-drive build. It is named `drive-60s-TEST` or `drive-60s-first-TEST`, can never turn BMS_OK on, and leaves no image. `build_release.sh` refuses it.
