# Host Test Quickstart

From `AMS/host_tests`:

```bash
make ci
```

Focused validation:

```bash
make cli-async-test
make flight-recorder-test
make bounded-io-gate
make runtime-manifest-test
```

Run `make clean` before packaging if you do not want generated host artifacts. More targets are in the [host suite README](../README.md). See [validation evidence](../../../docs/ams/bench/evidence/README.md) for what was actually run on the baseline and the updated firmware.
