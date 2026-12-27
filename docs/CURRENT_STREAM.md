# Background current sampling (`AMS_CURRENT_STREAM`)

Off by default. With it on, the AMS samples both channels of the pack current sensor
100,000 times a second without the CPU, instead of 48 readings in 1.5 ms of every 20.
`AMS/drivers/current_stream.h` says how.

| User | Gets |
|---|---|
| Overcurrent trips, power limits, `0x681`, `0x68C` bytes 0-1 | the newest 2 ms, with the same checks, offsets and limits as before |
| Charge and resistance estimator | the average of the last 20 ms |
| Fuse heat model | the RMS of the last 20 ms, so a real ripple counts and pickup does not |
| SD log, `0x68C` bytes 4-7 | the same average and RMS |

If the ring stops, or noise changed one of its settings, that cycle is polled as before
and the ring starts again. This is counted in the noise counters (`0x6C4`) and in the
fault log (`CURRENT_STREAM`). It never causes a fault.

The processor's own supply voltage and temperature need the same converter. They are read
before the ring starts; after that only the supply dips are counted.

Build: `AMS_CURRENT_STREAM=1 bash ci/stm32/build_release.sh wheels-up-60s OUT`

Once a second a spectrum of the last 20 ms goes to the log (`0x6C7`): the three largest
peaks, each with its verdict, and the noise in three bands. Real current gives 16 times
more voltage on the 50 A channel than on the 800 A channel, pickup about the same.

When BMS_OK drops, the current limit is lost or an overcurrent warning starts, the last
20 ms of readings and the last second at 2,000 values a second go to the log (`0x6CB`),
one event at a time, in about 40 s. Keep the AMS and the ECU powered that long.

## On the bench, before it goes into the car

1. Inverter off, 0 A and one known current: the readings with and without the switch agree
   within 1 count. The ring samples for 112 clocks, the polled reading for 480, and the
   input has about 60 kOhm. If they differ, use 80,000 readings and 144 clocks.
2. `0x68C` byte 2 bit 1 is set, and the fault log has one `CURRENT_STREAM` line with 1.
3. Drop BMS_OK once and wait 40 s. `decode_can_log.py` writes `*_ams_fault_1_20ms.csv`
   without gaps, and its currents agree with `0x68C`.
