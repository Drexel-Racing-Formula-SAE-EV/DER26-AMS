# DER26 60S wheels-up STM32 SIL

The two ARM Cortex-M7 ELFs use a RAM-only linker and a minimal Renode platform. They run the 60S software-in-the-loop scenario with the production Hall conversion, AMS supervisor and CAN encoders, ECU CAN decoder, torque interlock, and simulated inverter packet encoder. Both builds retain their physical-output compile locks and link no board startup or physical output drivers. The scenario uses simulated inputs and replays CAN payloads through RAM. It does not exercise peripheral timing or qualify vehicle operation.

The AMS stages each protected generation through the production scheduler. The fixture simulates three transmit mailboxes, standard-ID arbitration and completion interrupts. Each required set must qualify after eight completions. The ECU then consumes the entire 44-frame capture. The fixture separately verifies that AMS delivery authority expires after a gap.

From the workspace containing `DER26-AMS`, `DER26-ECU` as sibling checkouts, with this directory under DER26-AMS, run the following with GNU Make and `arm-none-eabi-gcc` on `PATH`. On Windows use Git Bash and `mingw32-make`.

```sh
make -C DER26-AMS/AMS/host_tests wheels-up-stm32-sil
make -C DER26-ECU/host_tests wheels-up-stm32-sil
python DER26-AMS/STM32-SIL/run.py
python DER26-AMS/STM32-SIL/run_suites.py
```

The ELFs and symbol maps are in the respective `host_tests/build` directories. The runner accepts `--ams`, `--ecu`, and `--renode` to select their paths. It verifies that both images load entirely into SRAM, runs the AMS image, and copies the captured mailbox into the ECU emulator. The default scenario checks both Hall ranges and both signs, 60 cells and 96 temperatures, two-bundle drive qualification, timeout, and drive inhibition following an IMD fault.

The little-endian mailbox at `0x20000000` is documented in `mailbox.h`. Its authority mask maps bit 0 to cycle 1. AMS `0b0111` indicates healthy BMS authority in cycles 1â€“3. ECU `0b0110` indicates simulated torque authorization in cycles 2â€“3. Cycle 4 injects an IMD fault. The ECU also checks a separate stale-data case during cycle 3. A failed assertion records its source line in the mailbox. These images are intended for direct emulator loading from their ELFs.

## Regression coverage

The paired replay drops each required ID from 0x680 through 0x687 independently and checks all remaining prefixes. It checks missing coverage, malformed health, stale data and recovery. The ECU fixture feeds staggered CM200 feedback with synchronized counter echoes, a changing rotor angle, repeated values, changed clamp inputs, malformed frames, timeout and fault injection. Each virtual cycle starts with a fresh inverter fixture. The torque packet is a fixed simulated demand. The production clamp and residual monitor have separate suites.

The optional run_suites.py uses a dry run of the checked-in Makefile recipes to rebuild individual test programs for the RAM-only Cortex-M7 platform. Pass individual suite names to select tests. For example, use python DER26-AMS/STM32-SIL/run_suites.py unit drivers can-tx-scheduler-test. These suites use simulated hardware and independent timing. They do not measure interrupt latency, physical ACKs, loaded drivetrain behavior or the real RTOS task schedule.
