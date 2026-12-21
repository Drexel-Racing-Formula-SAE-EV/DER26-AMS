# Fuse cold-start utilization 0.5 (on 2c356b5)

- AMS/Core/Src/sop/ams_fuse_observer.c: cold boot seeds thermal utilization from
  AMS_FUSE_COLD_START_UTILIZATION (default 0.5f, override with -D). The 4.0
  maximum_state_multiple stays as the thermal-state ceiling. At <= 0.5 the
  budget is open from the first fuse update (no ~624 s wait; 0.6 would be ~55 s).
  Invalid/non-finite value falls back to 4.0.
- Warm retention unchanged: software/pin reset with a valid checkpoint restores
  the real state. Power-on, brown-out and WATCHDOG resets reject the checkpoint
  and now start at 0.5 (previously 4.0).
- Tools/fuse_replay/fuse_replay.c: reference oracle is seeded from the firmware's
  cold-start state so the replay checks the thermal model.

Host tests: fuse-oracle PASS; fuse-replay PASS (failed on baseline).
power-core: same pre-existing build error (60S pack config) as baseline.
power-oracle: same 30 pre-existing failures as baseline (stale ctypes struct
layouts in Tools/sop_reference/tests overflow C structs; may segfault).
Not done: ARM build, flash, target test.
