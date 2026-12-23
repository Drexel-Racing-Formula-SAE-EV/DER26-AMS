# DER26 ECU–AMS low-voltage CAN bench

Use two real controllers. Power the ECU and AMS from their normal LV supplies and connect the four SMBs to the AMS on String B/J2. Leave the charger, inverter, traction supply, AIR coil circuits, and other vehicle I/O disconnected. The ECU may report missing vehicle inputs, and the AMS may report missing IMD or current sensing. Use the actual CAN receive evidence to judge this bench test.

## Firmware

- **AMS** uses `ecu-can-bench-60s-1m`, a headless Release build of Profile 4. It sends DER26 CAN V4 protected and detail telemetry with live SMB measurements. BMS_OK and balancing are compile-locked inhibited. The charger startup path is unavailable on this bus.
- **ECU** uses the existing DER26 v2.10.10 torque-bench firmware as the reference peer. Its source and CubeMX settings specify 1 Mbit/s, CAN1 prescaler 3, BS1 15 TQ, BS2 2 TQ, and SJW 2 TQ. Verify the running ECU image if it differs from that reference.
- Both controllers use Classical CAN at **1 Mbit/s**. The AMS bench build and the existing 250 kbit/s charger builds have different firmware identities. Use the appropriate stored image when changing benches.

Rebuild the AMS bench image from the repository root using the headless script:

```bash
AMS_BUILD_PROFILE=4 AMS_ECU_CAN_BENCH=1 AMS_BUILD_TYPE=Release \
SOURCE_DATE_EPOCH="$(git log -1 --format=%ct)" \
  ./ci/stm32/build_ams_headless_gcc.sh
```

Use the ELF in the printed artifact directory. `BUILD_PROVENANCE.txt` should list `ecu_can_bench=1` and `can_bitrate_kbps=1000`.

## Wire the two boards

Connect ECU CAN_H to AMS CAN_H, ECU CAN_L to AMS CAN_L, and the LV CAN reference ground between the boards according to the harness pinout. Use one short twisted pair for CAN_H and CAN_L. On **AMS rev5.1 J7**, pin **4** is CAN_H, pin **3** is CAN_L, and pin **1** is GND. Check the actual connector revision and numbering before using these pins. The ECU source archive does not identify the ECU harness connector pins.

Use one 120 Ω termination at each physical end, including any already installed on the boards. With both ends powered off, the complete CAN_H-to-CAN_L pair should measure about 60 Ω. A CAN adapter is optional. Use listen-only mode for any attached capture adapter so the two boards provide the acknowledgments. [TI CAN physical-layer guide](https://www.ti.com/lit/an/slla270/slla270.pdf#page=7)

## Test from the existing UARTs

1. On AMS, run `ver`, `can diag`, `spi health`, and `bmsok status`. Expect `ecu-can-bench-60s-1m`, `1000k` CAN, and BMS_OK low with inhibit set. Once the SMB scans settle, expect 60 cell and 96 temperature channels where populated. No charge or release command is needed.
2. On ECU, run `ams` twice. Verify the compact sequence advances and the reported pack/cell/temperature values match the AMS. The ECU must show `AMS allow:0` on this inhibited bench.
3. On AMS, run `can diag` twice. Verify protected transmit completions advance without bus-off and that the ECU feedback count advances. The returned protected sequence should track the ECU's accepted AMS sequence. A transmit count alone establishes neither ECU decode nor the return path.
4. If a passive capture is available, check standard IDs `0x680..0x687` for the nominal **100 ms protected publication period** and `0x6F0` for ECU feedback. UART counters prove exchange. Use timestamps from the passive capture to measure frame spacing or jitter.
5. For an optional loss/recovery test, reset the AMS with the ECU still powered. Check that ECU receipt stops or goes stale during a long enough gap, then verify it recovers to fresh decoded data. If the reset is shorter than the freshness timeout, record recovery without claiming a stale test. Torque permission should remain off throughout.

For a bring-up failure, record both firmware identities, the AMS `can diag` output and the ECU `ams` output. Rising TX errors or bus-off point first to bitrate, termination, wiring or acknowledgments. Fresh TX completions with no ECU decode or feedback require checking the ECU image and its CAN contract.
