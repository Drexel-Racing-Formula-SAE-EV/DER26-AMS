# Fuse heat model: design and handoff

The AMS estimates how hot the main fuse (Eaton EAC14-80, 80 A) is and lowers the current limit before the fuse gets too hot. This page explains the new model, how it was checked, and what is left to do before it can replace today's model.

**Status, December 2026: watching only.** The new model runs on every cell scan and shows its result in the CLI. Nothing uses its limits. Today's model, `ams_fuse_observer.c`, is still in charge. All numbers here come from a data sheet curve and simulation, not from a real fuse.

The overcurrent trips are separate and unchanged: 85 A for 500 ms, 120 A for 100 ms, 240 A for 40 ms. They are the main protection. The fuse model is the backup for long, moderate overloads.

## Why replace today's model

| | Today | New |
|---|---|---|
| What heats the fuse | Only current above 80 A, after temperature correction | All current, squared |
| Cooling | One time, 5 minutes | Four, from 7 ms to 41 s |
| 100% means | A quarter of the typical melt time is used | As hot as a steady 80 A makes it |
| At 100% | Limit drops to 0 A until the value falls to 50% | Limit settles at the fuse's continuous rating |
| Current used | Average of the scan, so short peaks are hidden | RMS of the scan |
| Bad current reading | Heating and cooling both stop | Keeps counting with the last good current |
| After power-on | Starts at 50% | Starts as if 70 A had been running |

Today's model had a rounding error that cut the limit to 0 A after about 40 minutes at a steady 70 A with a warm pack. That is fixed separately. The drop from full limit to 0 A is still how today's model works.

## The model

Heat is the sum of four stages. A total of 1.0 is the typical melting point. Each stage heats towards `a × I²` and cools with its own time:

```text
x_i  ->  x_i + (1 - exp(-dt / tau_i)) × (a_i × (I_eq)² - x_i)
I_eq  =  (RMS current + sensor uncertainty) / d(T)
```

- `d(T)` is the temperature correction that today's model already uses: 1.00 at 25 °C, 0.93 at 60 °C.
- `T` is the hottest cell plus 15 °C. There is no sensor on the fuse.
- The step is exact for a constant current, so a 10 ms and a 500 ms step give the same heat.
- Charge and regen heat the fuse too.

| Stage | Cooling time `tau` | Weight `a` per A² |
|---|---|---|
| 1 | 0.007029 s | 1.601 × 10⁻⁶ |
| 2 | 0.2593 s | 2.976 × 10⁻⁶ |
| 3 | 3.247 s | 1.066 × 10⁻⁵ |
| 4 | 40.54 s | 2.909 × 10⁻⁵ |

`sim/models/fuse_heat/fit_stages.py` makes this table from the melt curve in `ams_fuse_observer.c`. It matches all 18 curve points within 1.31% in current.

**Heat %** is the total divided by the heat of a steady 80 A. 100% is only 28% of the way to melting. That margin covers an aged fuse and what the curve does not show.

## The current limit

For each time window (0.1, 1, 10 and 30 s) the model works out the current that reaches 100% exactly at the end of the window:

```text
limit = d(T) × sqrt( (H80 - sum(x_i × exp(-h / tau_i))) / sum(a_i × (1 - exp(-h / tau_i))) ) - uncertainty
```

Three rules sit on top:

1. It can never raise the hard limits of 118 / 80 / 70 / 70 A.
2. Up to 150% heat it never goes below the continuous rating, `80 A × d(T) - uncertainty`. That is 75 A with the fuse at 25 °C and 69 A at 60 °C.
3. From 150% to 200% that floor fades to 0 A. From 200% the limit is 0 A until the fuse cools.

## Start-up, bad readings and gaps

| Event | What the model does |
|---|---|
| Any reset | Starts at the heat of a steady 70 A, at the first good current and temperature. It does not use the saved record that today's model keeps through a software reset |
| Bad or missing current | Keeps counting with the last good current. Its limits read 0 A |
| Bad temperature only | Uses the last good temperature and the real current. Its limits read 0 A |
| More than 1 s without a good current, or between two updates | Goes back to at least the start-up heat, and never below the heat it had. Counted as a restart |

## What simulation shows

| Case, 5 A uncertainty | Peak heat | Lowest limits (0.1 / 1 / 10 / 30 s) |
|---|---|---|
| 70 A for 10 hours, fuse at 25 °C | 88% | 118 / 80 / 70 / 70 A |
| 70 A for 10 hours, fuse at 45 °C | 95% | 94 / 79 / 70 / 70 A |
| 70 A for 10 hours, fuse at 60 °C | 102% | 69 / 69 / 69 / 69 A |
| Made-up 30-minute drive, fuse warming from 40 to 60 °C | 99% | 102 / 80 / 70 / 70 A |

**Worst case.** A driver holds or pulses the full limit for 20 minutes, while the real current is 5 A higher than measured:

| Fuse | Hottest point, 100% = melts |
|---|---|
| Healthy, cools as fitted | 32% |
| Healthy, cools slowly (300 s) | 64% |
| 15% weaker, cools slowly | 88% |
| 25% weaker, cools slowly | about 113%, not covered |

The last fuse melts at a steady 77 A, below its own rating. No model that allows the rating can protect it.

## What we do not know yet

- **Slow cooling.** The melt curve stops at 100 s. A fuse whose slowest stage takes 300 s fits the same curve within 2%, but melts at a steady 103 A instead of 150 A. Setting 100% at the 80 A rating keeps the limit safe either way. Only a measurement on the real fuse could settle which is right.
- **Fuse temperature.** Hottest cell plus 15 °C is a guess.
- **The curve.** The points were read from the chart by eye and show a typical fuse, not the weakest one Eaton would ship. Check them against the January 2026 data sheet.

## Where it is

| File | What |
|---|---|
| `AMS/logic/current/ams_fuse_heat.c`, `.h` | The model, the stage table and the limit |
| `AMS/logic/power_limit/ams_power_state.c` | Feeds it every scan, before the power limit solver runs |
| `AMS/app/tasks/estimator_task.c` | Tells it when a measurement did not arrive |
| `AMS/app/cli/cli_current.c` | Prints it in the `power` command |
| `AMS/host_tests/fuse/fuse_heat_test.c` | Tests, with a second version of the math to compare against |
| `sim/models/fuse_heat/fit_stages.py` | Fits the stage table |
| `Tools/log_replay/` | Runs both models on a real SD card log |

Run the tests with `make fuse-oracle` in `AMS/host_tests`. They are also part of `make charge-only-ci`.

## How to look at it

**On the car or bench:** type `power` in the CLI (the values below are an example). The normal `wheels-up-60s` image has no CLI, so build it with `AMS_VEHICLE_CLI=read bash ci/stm32/build_release.sh wheels-up-60s OUT`.

```text
Fuse limits now (0.1/1/10/30s): 118/80/70/70A
New fuse model (not used): 118/80/70/70A lowest 102/80/70/70A valid:1
New fuse heat:76% peak:99% stages:2.1/4.9/18.3/50.7% restarts:0
```

`lowest` and `peak` are since power-on, so one look after a run, before switching off, shows the worst of it.

**From a log:** the model sends nothing over CAN, but its inputs are already in the SD card log. `python Tools/log_replay/replay.py CAN000.BIN` runs both models on the log. The columns `fuse_now_pct`, `fuse_now_1s_A`, `fuse_new_pct` and `fuse_new_1s_A` show heat and the 1 s limit of today's model and the new one.

## What is left to do

No bench test of the fuse is planned: the team has neither the time nor the parts. The model goes into the wheels-up builds, still watching only, and the evidence has to come from the car.

1. **Wheels-up run.** Check that the model runs: `valid:1`, no unexpected restarts, heat falling from its start value. Wheels-up current is far below 80 A, so this says nothing about whether the heat is right.
2. **First loaded drive.** It uses the 70 A build in `DRIVING_BUILD_60S.md`. Replay its SD card log and compare the two models. Look for a 1 s limit below 80 A, restarts, and heat above 100%.
3. **Accept or measure the slow cooling.** Without a bench test, the 41 s slowest stage stays a guess. The 80 A budget is what keeps the limit safe, so do not raise it. A temperature sticker on the fuse body during a loaded drive would be a cheap check of the 15 °C assumption.
4. **Switch over, in one PR.** `ams_power_strategy.c` takes the new limits, the saved record grows to four stages with a new marker, and today's model and its search code are deleted. The CAN heat byte keeps its place and scale but can then go above 100%.
5. **Set the "validated" flags** only when there is written evidence from a loaded drive. `AMS_FUSE_MODEL_VALIDATED` is already 1 in both wheels-up presets, and the repo has no evidence for it.

## Decisions made

| Choice | Why | Other option |
|---|---|---|
| 100% is a steady 80 A | It is the fuse's own rating, and safe even if the fuse cools slowly | A higher budget allows longer bursts with less margin |
| Limit floor at the continuous rating | A warm fuse can carry its rating, so the car keeps driving | Let it fade further, which cuts more torque |
| Start at 70 A heat | A power cycle must not forget a hot fuse | Start cold |
| Watch before using | There is no evidence from a real fuse yet | Switch straight away |

**Changed from the first design:** the stage values come from a repeatable fit, which lowers the worst error over all 18 points from 1.74% to 1.31%. A run of bad readings over 1 s counts as a gap. The CLI also shows the peak heat and lowest limits.

**Not covered:** detecting a blown fuse. That needs contactor feedback and a voltage reading on the load side, which the car does not have.
