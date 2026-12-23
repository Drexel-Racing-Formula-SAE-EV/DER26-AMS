# Host Test Quickstart

For the active 60S r3 variant, from `AMS/host_tests`:

```bash
make -j4 charge-only-ci
```

Focused validation:

```bash
make cli-async-test
make flight-recorder-test
make bounded-io-gate
make runtime-manifest-test
```

Run `make clean` before packaging if you do not want generated host artifacts. Broader vehicle, sanitizer, and legacy targets are listed in the [host suite README](../README.md). They are not the r3 release gate. See [validation evidence](../../../docs/bench/evidence/README.md) for what was actually run on the baseline and the updated firmware.
