# AMS to ECU CAN Contract

Bytes, units and scaling of these messages and of the ones for a log (0x690 to 0x6CD, 0x6F0) are in
`can/MESSAGES.md`, written from `can/messages.toml` like the DBC file `can/ams_ecu.dbc`. The C code takes
the ids from there too. This page has the rules for using them.

> Vehicle communications reference. The current r3 charger project disables mission CAN and the active bench is UART-only. Future ECU–AMS validation requires the paired real vehicle images and their matching CAN contract.

This document is the bench-test CAN contract for the DER26 AMS compact telemetry frames.
It is written for firmware members who need to understand what the ECU can safely consume
from AMS without parsing the full legacy cell/temperature telemetry stream.

## Scope

These frames are for staged bench testing and early ECU integration.
They summarize AMS measurement health and pack state.
They do **not** claim that full accumulator bring-up is complete.

Out of scope for this contract right now:

- AIR+ / AIR- / precharge sequencing
- firmware-owned IMD PWM decoding
- inverter torque command logic
- charge/discharge current limit calculation
- full HV-ready accumulator state machine

The hardwired shutdown path remains the authority for safety items that are not yet owned
by AMS firmware.

`AIR_CONTROL_MCU` is currently command/control-voltage sense only. Any legacy/logger
field named `AIR_STATE` carries that raw control-net indication; it does not prove AIR+,
AIR- or precharge physical contact state. Future auxiliary-contact supervision is defined
in `AIR_CONTACTOR_MONITORING.md` and must receive a versioned CAN assignment before the
ECU consumes it as physical feedback.

## CAN format

- CAN type: Standard 11-bit identifiers
- DLC: 8 bytes
- Byte order for 16-bit fields: big-endian, MSB first
- Send rate: 10 Hz target
- ECU freshness check: use the rolling sequence byte in frame `0x680`
- ECU safety timeout: if no fresh changing `0x680` sequence is received for **1000 ms**, remove nonzero torque/inverter authority

Firmware freezes all four compact-frame inputs before sending a bundle, so a
mid-bundle task update cannot mix old and new thermal/fan/fault state. Only
`0x680` currently carries the bundle sequence, however. A future SoP contract
must carry a common sequence and source-measurement timestamp in every
multi-frame publication; this bench contract must not be represented as that
future authoritative SoP interface.

The ECU should treat these compact frames as the high-priority AMS heartbeat. The older
paged telemetry and logger frames may still be transmitted, but ECU torque gating should
not require parsing those slower bulk frames.

### Bus-off / heartbeat safety timing

The 1000 ms ECU timeout is part of the cross-controller safety contract, not merely a
diagnostic recommendation. The ECU must command zero torque and remove inverter-enable
authority no later than 1000 ms after the last accepted fresh/changing `0x680` heartbeat.
A repeated copy of the same sequence does not refresh this timer.

AMS v0.5.30 intentionally orders its discharge bus-off policy after that remote action:
a discharge-state bus-off starts one continuous recovery epoch at the physical
BOFF ISR timestamp, and AMS hard-fails BMS_OK at 2000 ms if a fresh required
protected `0x680`–`0x687` generation did not complete on the wire strictly before
that deadline. Task-observation order does not change the 499/500/501 ms result. A completion
marker is eligible only after CAN task-context recovery has settled the old controller
epoch and moved the authority baseline past all pre-bus-off completions; if transport
settlement itself is still pending at 2000 ms, AMS fails low rather than crediting a
late old-epoch callback.
CHARGE, BALANCE, and HIL configurations where CAN replaces ADBMS measurements fail low
immediately on bus-off. In discharge, the first-event outage deadline applies regardless of event count. Electrical controller recovery alone does not
restore AMS CAN authority; queue/commit success is insufficient, and every required frame in a fresh protected `0x680`–`0x687` generation must complete on the wire.

## Frame 0x680: AMS status and fault summary

| Byte | Field | Meaning |
|---:|---|---|
| 0 | Protocol version | Currently `1` |
| 1 | Sequence | Rolling 8-bit counter, increments once per compact frame group |
| 2 | AMS state | Raw `app_state_t` value from AMS firmware |
| 3 | Primary flags | See bit table below |
| 4 | Fault / diagnostic flags | See bit table below |
| 5 | Voltage fault reason | Raw `voltage_fault_reason_t` value |
| 6 | Temperature fault reason | Raw `temp_fault_reason_t` value |
| 7 | Current fault reason | Raw `current_fault_reason_t` value |

### Byte 3 flags

| Bit | Name | ECU use |
|---:|---|---|
| 0 | `BMS_OK` | Required true before ECU allows torque |
| 1 | `BMS_OUTPUT_INHIBIT` | If true, treat AMS safety output as intentionally inhibited |
| 2 | `HARD_FAULT` | If true, block torque |
| 3 | `SOFT_FAULT` | If true, block or derate torque depending on ECU policy |
| 4 | `VOLTAGE_VALID` | Required true before ECU trusts voltage fields |
| 5 | `CURRENT_VALID` | Required true before ECU trusts current fields |
| 6 | `TEMP_VALID` | Required true before ECU trusts thermal fields |
| 7 | `CANBUS_FAULT` | AMS has detected CAN TX/RX health issues |

### Byte 4 flags

| Bit | Name | ECU use |
|---:|---|---|
| 0 | `VOLTAGE_FAULT` | If true, block torque |
| 1 | `TEMP_FAULT` | If true, block torque |
| 2 | `CURRENT_FAULT` | If true, block torque |
| 3 | Reserved / IMD firmware supervision not implemented | Do **not** use as IMD OK |
| 4 | `CHARGER_FAULT` | Charge-path fault indication |
| 5 | `ADBMS_DIAG_FAULT` | ADBMS diagnostic fault indication |
| 6 | `TASK_HEARTBEAT_FAULT` | Internal RTOS task heartbeat fault |
| 7 | `LOGGER_HEARTBEAT_FAULT` | Logger/telemetry heartbeat fault |

Important: byte 4 bit 3 is deliberately held at `0` until AMS firmware actually decodes
and validates the IMD input. During the current bench stage, IMD supervision is offloaded
to the hardwired safety/shutdown path. ECU firmware must not treat this bit as IMD OK.

## Frame 0x681: Electrical summary

| Bytes | Field | Units / encoding |
|---:|---|---|
| 0-1 | Pack voltage | unsigned, 0.1 V/count |
| 2-3 | Pack current | signed, 0.1 A/count |
| 4-5 | Minimum cell voltage | unsigned, mV |
| 6-7 | Maximum cell voltage | unsigned, mV |

ECU rules:

- Only trust pack voltage and min/max cell voltage if `0x680` byte 3 bit 4 is true.
- Only trust pack current if `0x680` byte 3 bit 5 is true.
- Any voltage/current fault bit should block torque even if the numeric fields look normal.

## Frame 0x682: Thermal and fan summary

| Bytes | Field | Units / encoding |
|---:|---|---|
| 0-1 | Maximum temperature | signed, 0.1 deg C/count |
| 2-3 | Minimum temperature | signed, 0.1 deg C/count |
| 4-5 | Filtered average temperature | signed, 0.1 deg C/count |
| 6 | Maximum fan command | unsigned percent, 0-100 |
| 7 | Thermal/fan flags | See bit table below |

### Byte 7 flags

| Bit | Name | ECU use |
|---:|---|---|
| 0 | `TEMP_WARNING` | Thermal warning/early derate candidate |
| 1 | `TEMP_FAN_MAX` | AMS has commanded max fan behavior |
| 2 | `TEMP_CHARGE_STOP` | Charging should be stopped |
| 3 | `TEMP_OVERTEMP_PENDING` | Overtemperature debounce/pending state |
| 4 | `OVERTEMP_FAULT` | Block torque/charge |
| 5 | `SEVERE_OVERTEMP_FAULT` | Hard block torque/charge |
| 6 | `FAN_FAULT` | Cooling actuator/path fault |
| 7 | `TEMP_INVALID_OR_READ_FAULT` | Do not trust thermal fields |

ECU rules:

- Only trust thermal fields if `0x680` byte 3 bit 6 is true and `0x682` byte 7 bit 7 is false.
- Any overtemperature or severe overtemperature fault should block torque.
- Fan information is diagnostic/status data; it is not a substitute for temperature validity.

## Frame 0x683: Measurement health locations

| Byte | Field | Meaning |
|---:|---|---|
| 0 | Max-voltage segment | Segment index containing max cell voltage |
| 1 | Max-voltage cell | Cell index containing max cell voltage |
| 2 | Min-voltage segment | Segment index containing min cell voltage |
| 3 | Min-voltage cell | Cell index containing min cell voltage |
| 4 | Max-temperature segment | Segment index containing max temperature |
| 5 | Max-temperature sensor | Sensor index containing max temperature |
| 6 | Usable cell count | Saturated to 255 |
| 7 | Usable temperature sensor count | Saturated to 255 |

ECU rules:

- Use this frame for debugging, dashboard details, and sanity checks.
- Do not use this frame alone to decide torque enable. Torque gating should primarily use
  `0x680` validity/fault flags plus `0x681` and `0x682` numeric summaries.

## Minimum ECU torque gate from AMS

Before ECU sends nonzero torque or inverter enable, it should require:

- `0x680` is fresh; sequence must be changing at the expected rate, and any 1000 ms gap or lack of sequence advance removes torque/inverter authority.
- `BMS_OK == 1`.
- `HARD_FAULT == 0`.
- `VOLTAGE_VALID == 1`, `CURRENT_VALID == 1`, and `TEMP_VALID == 1`.
- `VOLTAGE_FAULT == 0`, `CURRENT_FAULT == 0`, and `TEMP_FAULT == 0`.
- `ADBMS_DIAG_FAULT == 0`.
- `TASK_HEARTBEAT_FAULT == 0`.
- Thermal fatal flags in `0x682` are clear.

Do not use any reserved bit as a safety-good signal.

## Frame 0x68C: Fast pack current (wheels-up)

Sent by the current task after every 50 Hz sample. Bytes 0-1: signed current,
0.1 A, big-endian, same sign as `0x681`. Byte 2 bit 0: sample valid. Byte 3:
sequence. Bytes 4-7: zero. With `AMS_CURRENT_STREAM`, off by default, bytes 0-1
are the average of the newest 2 ms, byte 2 bit 1 says that bytes 4-7 are valid,
bytes 4-5 are the signed average of the last 20 ms and bytes 6-7 its RMS value
around zero, unsigned, both 0.1 A. Those four are for the log only. It says nothing about the rest of the AMS, so a
receiver must not use it as a heartbeat. `0x681` is unchanged.

## Frame 0x68B: Current source and freshness diagnostic

This fifth compact frame is transmitted with every `0x680-0x683` bundle. It is
observability data and does not independently grant ECU torque authority.

| Byte | Field | Meaning |
|---:|---|---|
| 0 | Current source | `0` unavailable, `1` DHAB/current-sensor path, `2` ADBMS2950/APM path |
| 1 | Current quality | `0` invalid, `1` valid without proven calibration, `2` calibrated primary, `3` calibrated primary plus valid redundant sample |
| 2 | Physical boundary valid | `1` only when the selected source is current-valid and fresh |
| 3 | Source epoch | Boot/source epoch; currently `1` |
| 4-5 | Sample sequence | Unsigned rolling current-window sequence for canonical DHAB data; source-sample sequence for live fallback/APM, big-endian |
| 6-7 | Sample age | Unsigned milliseconds, saturated at 65535, big-endian |

For the standalone ADBMS2950 evaluation image, source `2` is selected only after
the ADBMS2950 health object reports a valid current sample. A stale or invalid
sample is transmitted as source `0`, quality `0`, and boundary-valid `0`.

The ECU records this frame in decoded and raw logs. It must continue to use
`0x680` current validity and the authoritative power bundle for torque gating.

From firmware v0.5.22 / contract suffix CURRENT2, canonical DHAB quality, age and
sequence all come from the same immutable current window as the electrical
frame. Valid DHAB data without a confident calibration record has quality 1.
Canonical data expires when its latest sample exceeds 100 ms, independently
of the slower whole-measurement cache timeout. Live fallback without snapshot
provenance never claims calibration. IDs, payload size and power authority are
unchanged; log decoders should display quality 1 as valid/unproven calibration.

## Frame 0x6C1: Cell information

Sent once a second behind all other traffic, and not by charger-only builds.
For display and logging only: neither board may act on it. An AMS older than
this frame never sends it, and an ECU older than it counts it as ignored.

| Byte | Field | Meaning |
|---:|---|---|
| 0 | Flags | bit 0: bytes 2-3 valid, 1: parallel check has a result, 2: parallel warning, 3: weakest cell valid, 4: weakest cell held, 5-7: zero |
| 1 | Sequence | Rolling, one step per frame |
| 2 | Cell-chip resets | ADBMS6830 resets seen since power-up, stops at 254 |
| 3 | Cell-chain restarts | Times the AMS started the chain again, stops at 254 |
| 4-5 | Weakest cell charge | unsigned, 0.1 %, big-endian |
| 6 | Weakest cell | segment in the high four bits, cell in the low four, both from 0 |
| 7 | Suspect cell | first cell behind the parallel warning, same format |

A value that is not valid is sent as `0xFF`. `ECU/host_tests/power/ams_cell_info_test.c`
in DER26-ECU and `AMS/host_tests/unit/cell_info_test.c` check the same bytes.

A wrong command counter makes a chip a suspect. Its settings are then read back,
and only a chip at its power-up settings counts as reset. Byte 3 counts full
restarts, also those after a lost link. `0x6C2` has the details of each reset.

The weakest cell charge is the lowest segment charge from the estimator minus
how far that segment's lowest cell sits below the segment average on the cell
table. The difference is measured near rest (5 A or less, 20 mV of modelled
polarization or less) and held while driving. It is not sent until every segment
charge has been anchored and the pack has rested once.

## Frame 0x6C2: Cell-chip reset

The last cell chip that reset by itself. Sent at once after an event and again
every second, with the same rules as `0x6C1`: neither board may act on it, an
older AMS never sends it, and an older ECU counts it as ignored.

| Byte | Field | Meaning |
|---:|---|---|
| 0 | Sequence | one step per quiet recovery, two per full restart (start and end) |
| 1 | Chips | bit 0: chip of segment 0, and so on. 0: no reset since power-up |
| 2 | Flags | bit 0: full restart, not quiet, 1: BMS_OK dropped, 2: finished |
| 3-4 | Duration | ms from the last valid voltage to done, big-endian, `0xFFFF` while it runs |
| 5 | Quiet recoveries | total since power-up, stops at 254 |
| 6 | Full restarts | total after a chip reset, stops at 254 |
| 7 | Reserved | 0 |

A quiet recovery writes the settings again, reads them back and measures all
cells and temperatures of that chip, with BMS_OK high. It has 400 ms from the
last valid voltage. The power limit can be 0 A meanwhile. It is used for one chip
while driving, and not twice within 10 s for the same chip. Everything else is a
full restart with BMS_OK low.

A reset that leaves the command counter right by chance (1 in 63) is found by the
status or settings check, which runs once a second.

## Frame 0x6C3: What blocks BMS_OK and lowers the limit

Sent when it changes, at most ten times a second, and again every second. Same
rules as `0x6C1`: for the log only, neither board may act on it.

| Byte | Field | Meaning |
|---:|---|---|
| 0 | Flags, sequence | bit 0: BMS_OK is on, 1: the current limit is held from an earlier scan, 2: 35 A backup limit, 3: built with `AMS_TEST_RELAXED`, 4-7: sequence |
| 1-3 | Blockers | `AMS_BMS_BLOCK_*` bits of `ams_fault_table.h`, big-endian. Also those that came and went since the last frame. With `AMS_TEST_RELAXED`: as without the switch |
| 4 | Limit reason | 0: not lowered, 1: BMS_OK is off, `0x40` + number: limited by that `ams_sop_binding_t`, `0x80` + number: no new limit because of that `AMS_SOP_REASON_*` bit |
| 5 | Place | high four bits 1: cell, 2: thermistor, 3: chip, 0: none. Low four bits: segment from 0 |
| 6 | Cell or thermistor | from 0 |
| 7 | Detail | fault reason number of the first of voltage, temperature, current that blocks |

## Frame 0x6C4: Noise counters

Once a second, for the log only. Each value counts since the last frame and stops
at its largest value.

| Byte | Field |
|---:|---|
| 0 | bits 0-3: CAN bus-offs, 4-7: sequence |
| 1-4 | bad replies of the cell chips of segments 1 to 4 |
| 5 | failed SPI transfers |
| 6 | rejected current samples |
| 7 | bits 0-4: the last setup register that changed, 0 is none, else its place in `ams_reg_table.c` from 1. Bits 5-7: brown-out level of the chip, 0 not known, 1 off, 2 to 4 level 1 to 3 |

## Frame 0x6C5: The last crash

For the log only. Seven frames, or 14 with the calls, sent three times after every start (after 3, 6 and
9 s). The record is the last one the AMS saved, also from before a power-off, and
not sent if there never was one. Words are big-endian.

| Byte | Field |
|---:|---|
| 0 | bits 0-3: part, 4-7: copy |
| 1 | low byte of the record number |
| 2-3 | small value of the part |
| 4-7 | word of the part |

| Part | Small value | Word |
|---:|---|---|
| 0 | kind (1: panic, 2: watchdog), reason (`ams_panic_reason_t` or `ams_watchdog_block_reason_t`) | number of the run that crashed |
| 1 | stuck tasks, `AMS_HEARTBEAT_*` bits | PC, after a watchdog reset the place the stuck task was in |
| 2 | reset cause of the start after it, top byte of `RCC_CSR` | LR |
| 3 | record number, bits 8-23 | CFSR |
| 4 | board, 1 | CRC of the firmware that crashed |
| 5 | 0 | time since the start of that run, ms |
| 6 | 0 | assert line, task whose stack overflowed, or fault address |

Parts 7 to 13 come first and say which functions led to the crash, found on the stack
with CmBacktrace (`shared/diag/call_stack.h`): bytes 2-4 and 5-7 are two return addresses,
newest first, 0: none. Bits 0-22: place; bit 23: code in the fast RAM at 0, else in the
flash at `0x08000000`. `Tools/logs/read_crash.py` of the ECU turns them into lines of code.

A panic sets BMS_OK low, saves the record in RAM and resets the board at once. The
third within 60 s waits for the watchdog instead. The next start copies a new
record to the crash log in flash (`0x08010000`, 64 KB, `shared/log/crash_log.h`)
before the scheduler runs. `fault crashes` lists the last 20.

## Frame 0x6C6: Supplies and chip temperatures

Five times a second, one page each, so every chip once a second. For the log only:
no measurement is corrected with it. Values are big-endian.

| Byte | Pages 0 to 3: cell chip of segment 1 to 4 | Page 4: processor |
|---:|---|---|
| 0 | bits 0-3: page, 4-7: sequence | same |
| 1 | bit 0: valid, read in the last 3 s | bit 0: valid. Bit 1: bytes 2-5 are from the start, because the sample stream (`AMS_CURRENT_STREAM`) keeps the converter busy. Bits 4-6: why it restarted, `chip_reset_t`: 1 power-up, 2 brown-out, 3 watchdog, 4 software, 5 reset pin |
| 2-3 | analog supply, mV | 3.3 V supply, mV |
| 4-5 | chip temperature, signed, 0.1 °C | same |
| 6-7 | digital supply, mV | dips below about 2.9 V since the start, at most 255 |

## Frame 0x6C7: Noise spectrum

Only with `AMS_CURRENT_STREAM`. Four frames a second from 20 ms of pack current samples.
For the log only: neither board acts on it. Values are big-endian; the millivolts are at
the current sensor, the ADC pin has 0.6 of them.

Byte 0 bits 0-1: part, bits 4-7: sequence. Parts 0 to 2 are the three largest peaks
between 100 Hz and 50 kHz, largest first:

| Byte | Meaning |
|---:|---|
| 1-2 | frequency, Hz, 0: no further peak |
| 3-4 | amplitude on the 50 A channel, 0.1 mV |
| 5-6 | amplitude on the 800 A channel, 0.1 mV |
| 7 | bits 0-1: 0 unknown, 1 real current (50 A channel 10 to 25 times the other), 2 pickup (below 4 times). Bit 4: 50 A channel out of range, bit 5: 800 A channel |

Part 3 is the total noise as RMS in the bands to 1 kHz, 1 to 10 kHz and 10 to 50 kHz:
bytes 1-3 on the 50 A channel, bytes 4-6 on the 800 A channel. A value v is
0.01 mV x 10^((v - 1) / 40), 0: less. Byte 7: starts of the sample stream, 1 is normal.

## Frame 0x6CB: Pack current around a fault

Only with `AMS_CURRENT_STREAM`, for the log only. When BMS_OK drops, the current limit is
lost or an overcurrent warning starts, the AMS keeps the last 20 ms and the last second of
the pack current. It sends them at 50 frames a second behind all other messages, about
40 s. An event in that time is only counted. Big-endian.

Byte 0 counts the frames from 0 to 255. Each 0 starts a new block with a header:

| Byte | Block 0, 2, 4, ... | Block 1, 3, 5, ... |
|---:|---|---|
| 1 | bits 4-7: block, bits 0-3: number of the snapshot since the start | same |
| 2-3 | why: bit 0 BMS_OK dropped, bit 1 limit lost, bit 2 overcurrent warning; byte 3: events before this one without a snapshot | 800 A channel: reading at 0 A, 1/16 count |
| 4-5 | pairs in the last second, 2000 if it is complete | 50 A channel: the same |
| 6-7 | byte 6: readings after the last pair of the second; byte 7: 1, the version | A per count of the 50 A channel, 0.000001 A; the 800 A channel has 16 times as much |

The current is (reading at 0 A - reading) x A per count, discharge is positive. The other
frames have 7 bytes of data each, 1785 in a block:

1. 2000 pairs of 3 bytes, oldest first, 10 us apart: 12 bits of the 800 A channel, then
   12 bits of the 50 A channel. The event is somewhere in these 20 ms.
2. The last second, oldest first, 0.5 ms apart: 16 bits for each channel, 1/16 count. The
   filter looks 2 ms to both sides, so its last pair is 2 ms older than the last reading.

`Tools/logs/decode_can_log.py` of the ECU writes both as CSV files.

## Frame 0x6C8: Processor time and math errors of a task

For the log only. One task every 100 ms, so each about once a second. Big-endian.

| Byte | Meaning |
|---:|---|
| 0 | 0 error, 1 current, 2 cell chips, 3 CAN, 4 estimator, 5 fan, 6 IMD, 7 AIR, 8 command line, 9 idle, 10 interrupts |
| 1 | since its last frame it calculated: bit 0 something that is not a number, bit 1 a division by zero, bit 2 a number too large |
| 2-3 | processor time since its last frame, 0.1 % |
| 4-5 | longest time without a break since the start, 10 us |
| 6-7 | stack that was never used, words |

## Frame 0x6C9: CAN errors by type

For the log only, once a second. The AMS looks at the chip's last error in every cycle of
its CAN task, so it counts cycles with an error, not each single one.

| Byte | Meaning |
|---:|---|
| 0 | sequence |
| 1-5 | stuff, form, acknowledge, bit and CRC errors since the last frame, at most 255 |
| 6-7 | the chip's transmit and receive error counters |

The ECU writes the same two contents about itself into its raw log as `0x6F2` and `0x6F3`.
They are never on the bus. There every single error counts.

## Frame 0x6CA: Late cycles, interrupts, mutexes and queues

For the log only, a page every 100 ms, so each comes about every 1.6 s. Big-endian. All
values count from the start; numbers stop at 65535, and those of 8 bits at 255.

| Byte 0 | Byte 1 | Bytes 2-3 | Bytes 4-5 | Bytes 6-7 |
|---:|---|---|---|---|
| 0 task | number as in 0x6C8 | late cycles | periods skipped because of that | most processor time of one cycle, 10 us |
| 1 interrupts | 0 | processor time since the last such page, 0.1 % | longest, 10 us | per second |
| 2 mutex | 0 cell chip bus, 1 current window | longest wait, 10 us | who waited, who had it (tasks, 255 none) | waits, time-outs |
| 3 queue | 0 CAN receive, 1 CAN log frames, 2 command lines, 3 command output in bytes | most ever used | size | lost, for 1: refused and sent later |
| 4 critical sections, bench only | 0 | longest, us | code address of the one who started it, high | low |

0x6C8, 0x6CA, 0x6CC and 0x6CD are only sent when none of these, 0x6C3 and 0x6C5 went out in
the last 50 ms. So all six together take at most 20 frames a second.

The ECU writes the same pages about itself into its raw log as `0x6F4`, each once a second:
mutexes 0 ADC3, 1 SD card; queues 0 torque command, 1 raw CAN log, 2 event rows, 3 text of
the AMS.

## Frames 0x6CC and 0x6CD: Energy for the race

Only with `AMS_RACE_ENERGY`, for the log and the pit only: neither board acts on them. One
every 250 ms in turn. Bytes are in `can/MESSAGES.md`, the meaning in `RACE_ENERGY.md`.

## Passive logger/diagnostic stream 0x690-0x6C0

AMS also publishes a read-only telemetry stream for ECU SD logging and external
dashboard/logger nodes. This stream includes detailed faults, ADBMS link health,
cell/temperature detail, RTOS/CAN/watchdog diagnostics, snapshot metadata, and
ADBMS2950 samples, CAN scheduler diagnostics, passive estimator voltage-product
comparison, and test-day estimator/SoP/fuse tuning. Its payload contracts are
documented in `AMS_LOGGER_CAN_CONTRACT_V1.md` and
`AMS_TUNING_CAN_SD_CONTRACT.md`.

These frames are never required for BMS_OK, charger control, ADBMS operation, or
ECU torque permission. A congested bus suppresses detail traffic after a compact
bundle failure so compact safety/status traffic retains priority.

## Values for a laptop: `0x7D0` to `0x7D3`

A laptop with a USB CAN adapter can ask for values by name: `der list`, `der get` and `der watch` in
DER26-ECU, `Tools/live`. `shared/values/values.h` describes the messages, `app/values_table.c` holds
the AMS table.

| Message | From | To |
|---|---|---|
| `0x7D0`, `0x7D1` | laptop, ECU | request, reply |
| `0x7D2`, `0x7D3` | laptop, AMS | request, reply |

- Read only. The AMS sends nothing extra unless a laptop asks.
- On the same messages a laptop gets the lists of the board: the last 64 starts and ends of what kept BMS_OK
  low or changed the current limit (`der events`), and the last crash (`der crash`). No message ID was added.
- A build with `DER_BENCH_HOLDS=1` (not possible for drive-60s) lets a laptop hold the fans at a value, only
  while BMS_OK is low and the relays are open. See `Tools/live/README.md` in DER26-ECU.
- Requests have their own receive buffer (FIFO1). When it is full, requests are lost and nothing else.
- The CAN task answers up to three every 100 ms, behind all other messages and only while less than
  half of that queue is used. This adds 0.4 % of the bus.
- Nothing here sets a fault or changes a limit, BMS_OK or a contactor. `make values-rig-test` runs
  every fault scenario with and without 1,000 requests a second.
