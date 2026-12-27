# Log replay

Feeds a `CAN###.BIN` from the ECU's SD card through the real AMS estimator on a PC. Change the estimator, run it again on the same drive, compare.

```bash
python Tools/log_replay/replay.py CAN000.BIN
python Tools/log_replay/replay.py CAN000.BIN --initial-soc 64    # the log starts mid-run
```

Needs Python 3 and gcc. The CSV from the ECU repo's `decode_can_log.py` works too. Each run compiles `estimator_task.c`, `logic/estimator/`, the current window and the measurement store from this checkout, unmodified, as the 60S wheels-up build (4 segments of 15 cells). `replay_runner.c` only replaces the RTOS and hands over the measurements.

It writes `<log>_replay.csv`, one row per cell scan: SoC, core temperature, R0, innovation, valid and fault flags for each segment, next to the SoC and R0 the AMS sent. The `fuse_` columns show heat and the 1 s limit of today's fuse model (`now`) and the [new one](../../docs/ams/FUSE_HEAT_MODEL.md) (`new`). `time_ms` is the ECU clock, moved back to when the cells were read. It prints the largest and RMS SoC difference, the gaps and the rejected records.

## What it reads

| Frame | Rate | Use |
| --- | --- | --- |
| `0x68C` | 50 Hz | pack current, integrated by the firmware's own current window |
| `0x6A0`, `0x6A2` | 2 Hz | cell voltages, and which were read in that scan |
| `0x6A1` | 2 Hz | cell temperatures |
| `0x6AD` | 2 Hz | scan number, so repeated scans and AMS restarts show |
| `0x68B`, `0x697` | 10, 2 Hz | current calibrated or not, sensor range |
| `0x681` | 10 Hz | finds the age of the scans, see below |
| `0x6B2` | 2 Hz | the AMS's own SoC and R0, segment 1 only, for comparison |

## Limits

- **Rate.** The AMS steps at 10 Hz but logs one scan in five. The replay steps at 2 Hz with the exact charge between scans, so it corrects a fifth as often and will not match the AMS digit for digit. On simulated logs the difference is under 0.1 %.
- **Scan time.** The log does not say when the cells were read. The tool finds it for each minute by matching voltage steps to current steps. With steady current it uses the nearest minute, or 50 ms. `--scan-age-ms` overrides it. An error of a few 10 ms under changing current turns into a wrong R0 and up to 2 % SoC.
- **Current.** 0.1 A steps. Only "calibrated" is logged, not the record: the uncertainty comes from `ci/ams/presets/wheels-up-60s.env`, not from the image that was in the car.
- **Holes in the current.** After more than 100 ms without samples the charge is unknown. The firmware's own handling runs: the step is flagged, SoC holds and the voltages pull it back. Nothing is filled in, so judge the estimator on the part before the first gap.
- **Lost scans with good current.** Bridged every 0.5 s with the firmware's "no voltage" step. These rows have `voltages` 0 and are not valid.
- **Not in the log.** Core temperature and SoC of segments 2 to 4 from the AMS, balancing (taken as off) and per-cell read times. A cell not read in that scan is left out, as in the firmware.
- **Damaged records.** A record with impossible fields or out of order is rejected. A flipped bit inside a valid record cannot be seen: the format has no checksum.
- **Start-up.** The estimator starts as after power-on and needs about 5 s of rest to find the SoC. Without it use `--initial-soc`.

`make log-replay-test` in `AMS/host_tests` checks all this on logs that the fault rig records from the real AMS firmware. Its pack uses the estimator's own cell tables, so it tests the replay, not the cell model. No car log has been replayed yet.
