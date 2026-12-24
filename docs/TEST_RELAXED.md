# AMS_TEST_RELAXED

For the test and data-logging car, not for competition. Set to 1 in the
`wheels-up-60s` and `drive-60s` presets, 0 everywhere else. With 0 the firmware
behaves as before. The charging builds refuse the switch. Bit 3 of `0x6C3` tells
the ECU log that the AMS was built with it.

## What changes while driving

| Problem | Without the switch | With the switch |
|---|---|---|
| Cell, temperature or current readings missing | Limit 0 A after 0.25 s, BMS_OK off after about 0.4 s | Last limit for 1 s, then 0 A. BMS_OK off after 5 s |
| Two cell chips reset, or one twice in 10 s | BMS_OK off for about 1.2 s | The chain restarts with BMS_OK on, for up to 5 s |
| CAN lost | BMS_OK off after 1 s, latched after 2 s | BMS_OK stays on. The ECU cuts torque |
| Thermistors missing in a segment | More than 2 of 24 | More than 12 of 24 |
| No battery estimate | 0 A | 35 A while every cell is above 3.3 V, every working thermistor is below 45 C and the readings are under 1 s old |
| Limit comes back after a dropout | Ramps up from 0 A | Under the same conditions it starts at 35 A, never above the calculated limit |
| Little stack left on the command line or fan task | BMS_OK off, watchdog reset | Logged. An overflow still panics |

The 35 A limit waits 30 s after power-up if there has been no estimate yet: the
estimator needs the pack at rest to start.

BMS_OK comes back by itself once the readings are good. `0x6C3` always lists what
would have blocked it without the switch.

## What does not change

Cell voltage, temperature and overcurrent trips, the fuse, IMD, heartbeat, RTOS and
watchdog faults act at once, as before. A trip needs two readings of the same cell,
and cells of chips that still answer are judged while others are missing.

Cells that cannot be read are not watched for up to 5 s. The current limit is 0 A
after the first second of that.
