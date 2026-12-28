# Energy budget for the endurance race (`AMS_RACE_ENERGY`)

Shows the pit how much energy is left for the remaining laps. It is only a display: nothing
on either board acts on it, and torque, power limits, faults and BMS_OK are the same with it.
Off by default.

| Part | Does |
|---|---|
| AMS, `AMS/logic/cells/ams_race_energy.c` | counts Wh and Ah that left and entered the pack since the AMS started, and sends them (`0x6CC`, `0x6CD`) |
| Laptop, `Tools/race_budget/race_budget.py` | has the measured pack, the laps and the start of the race, and works out the budget |

The totals go out again and again, so a lost message or a gap in the WiFi loses no energy. A
new profile needs no flashing.

Build: `AMS_RACE_ENERGY=1 bash ci/ams/build_release.sh drive-60s OUT`

## In the pit

1. Measure the pack first (below). `python3 Tools/race_budget/runs.py profile RUN1.BIN RUN2.BIN > my_profile.toml`
   works out the profile from the logs. Then fill in `laps` and `reserve`, your choice. By hand:
   a copy of `profile_empty.toml`. Without a profile the tool says UNAVAILABLE. It never uses
   the nominal capacity.
2. Charge as in the measured runs, start the AMS, wait for the first readings.
3. `python3 Tools/race_budget/race_budget.py my_profile.toml --live http://raspberrypi.local:8080 --matched-start`
   with the page of the Raspberry Pi (`Tools/telemetry` in DER26-ECU). `--matched-start` is
   your word that charge, temperature and cooling are as in the profile.
4. Press Enter for each finished lap. `u` takes one back.
5. Leave the low voltage on at the driver change. The AMS counts from 0 after a restart, so
   the tool then shows LOST. If the car stood still meanwhile, press `c`: it goes on from the
   last totals, and shows from then on how often that happened and for how long nothing
   was counted.

If the laptop or the tool restarts, start it again without `--new`: laps, RESERVE and LOST
are saved next to the profile.

| Shown | Meaning |
|---|---|
| plan | how much less was used than an even race would have by this lap. Negative: slow down |
| left | what is left above the reserve |
| USE ... PER LAP | the most for each lap from here to the finish. This is the number for the driver |
| like the last laps | the finish, if the rest goes like the last three laps, with what is then left above the reserve. "Into the reserve" still finishes on the measured pack, NO FINISH does not |
| net | used less what came back. Only for information |

| Status | Meaning |
|---|---|
| ACTIVE, COMPLETE | normal, and all laps done |
| RESERVE | energy or charge has reached the reserve. Stays until the next race |
| STALE | no new numbers for 3 s. They are hidden, and come back |
| LOST | the count can't be trusted any more. Stays until the next race, except `c` after a restart |
| UNAVAILABLE | no good profile, or the start is not confirmed |

LOST comes from a restart of the AMS, 10 s without a good reading, or another current
calibration. Cells outside the temperatures of the profile for 10 s are only a warning. It
stays, because the profile says nothing about such a race: colder cells give less.

After the race: `race_budget.py my_profile.toml PI0001.BIN --laps laps.csv --matched-start`
writes the same numbers as CSV, also from the SD card of the ECU. `laps.csv` has one column,
`seconds`. Without it everything that needs the distance stays empty. `--over-restarts` does
the same as `c`.

## After every run

`python3 Tools/race_budget/runs.py check RUN.BIN` compares the counted Ah with the drop of the
AMS charge estimate of the weakest group. More than 10 % apart: check the current sensor, then
the capacity, then the battery tables. It needs a rest at the start and a drop of 20 %. The
estimate uses the same current sensor between its corrections from the voltage, so a small error
of the sensor can stay hidden. Only a separate meter shows that.

## The numbers

- Profile from logs: until the lowest group is at 3.0 V for 1 s (`--empty`), the lowest run
  counts, less what came back. The count of the AMS if the log has it, else the pack voltage
  and current from `0x681`. Gaps in the log count nothing. A run that ends earlier is allowed:
  the pack gives at least that.

- Energy and charge are two budgets, and the first one to run out counts:
  left = lowest measured x (1 - reserve) - used.
- Used is only what left the pack. Regen is no credit, because the measured runs do not show
  that it can be used again.
- Each step is charge from the current sensor's own sum x mean of the pack voltage before
  and after, from all 60 cells.
- Missing cell readings up to 1 s do not matter: the current keeps counting. After that, or
  with a bad current reading, the time counts as estimated, with a full pack and, for the
  current, at least `CURRENT_DISCHARGE_TRIP_A`. So short gaps from noise make the budget a
  little too low, at most 0.024 Ah for each second, and the tool shows how many seconds it
  was. Only 10 s without a good reading in between break the count.
- The AMS does not know a race from a power cycle, and has no distance. So both are in the tool.

## Before anyone paces with it

None of this has run on a board yet.

1. Compare Wh and Ah with a separate meter over at least 30 minutes, with regen and with
   currents that cross from the 50 A to the 800 A channel. The error belongs in the profile.
2. Measure the pack: full runs to the first group at its lower limit, at race power,
   temperature and charge. Take the lowest Wh and Ah, not the mean.
3. On the board: `late cycles` and the most processor time of the estimator and CAN tasks
   (`0x6CA`) with and without the switch.
4. A drive with the Pi: no LOST, and `estimated` near 0. Unplug the WiFi once, and restart
   the AMS once: STALE, and LOST.
