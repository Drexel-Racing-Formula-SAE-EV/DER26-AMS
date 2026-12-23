# DER26 AMS flight-recorder contract

**Schema:** v1
**Implementation status:** Normal capture uses ordinary SRAM. The r3 profile 4 bench build has an optional warm-reset retention mode.
**Introduced from baseline:** v2.6.27 / firmware 0.5.30
**Feature branch firmware:** 0.5.31

## Purpose

The flight recorder captures the system trajectory around the first hard fault without becoming part of BMS authority. It is an observability feature: failure to initialize, record, or export data must never grant or remove BMS authority.

The recorder is intentionally bounded:

- the existing 20 Hz error/safety task is the sole full-record writer;
- the recorder uses fixed static storage and no dynamic allocation;
- ordinary SRAM capture is the default;
- no flash writes occur in the real-time path;
- the recorder does not add a task or mutex;
- the vehicle CLI remains compiled out by the existing vehicle profile;
- the optional retention build uses two `.noinit` banks and exposes one validated previous-boot capture.

## Capture window

| Item | Value |
|---|---:|
| Sampling rate | 20 Hz |
| Nominal sample interval | 50 ms |
| Ring capacity | 110 records |
| Pre-trigger records retained after a full history exists | 100 |
| Post-trigger records | 10 |
| Record size | 80 bytes |
| Header size | 56 bytes |
| Recorder object size | 8,856 bytes |

The writer continuously overwrites the oldest sample before a trigger. The first trigger freezes trigger metadata. Ten subsequent samples are accepted, after which the ring becomes frozen. When the ring was already full, this leaves the newest 100 pre-trigger records and 10 post-trigger records.

## First-cause rule

The first trigger wins. Later faults may change ordinary recorded state and the existing retained fault log, but cannot replace:

- trigger sequence;
- trigger tick;
- trigger event;
- trigger reason.

`recorder clear` is the explicit service re-arm operation in service-capable builds.

## Record schema

`ams_flight_record_v1_t` is fixed at 80 bytes and protected by a compile-time size assertion. The current fields are:

- record sequence and 32-bit system tick;
- immutable measurement sequence;
- pack voltage and current;
- min/max usable cell voltage and flattened cell indices;
- maximum usable temperature and flattened sensor index;
- estimator SoC in permille;
- current uncertainty/range;
- 1 s discharge/charge power limits;
- measurement validity flags;
- compact safety-fault mask;
- ADBMS active/latched fault masks;
- CAN state flags;
- heartbeat stale mask;
- AMS state, BMS_OK, CAN authority, bus-off recovery, balancing and estimator validity;
- CRC32;
- commit word written last.

Cell and temperature summaries are generated only from the immutable measurement snapshot's usable masks. Missing measurements remain zero with their validity flags unset; old values are not relabeled as fresh.

## Header schema

The 56-byte header records:

- magic and schema version;
- record size;
- boot sequence;
- write sequence/index and valid count;
- trigger sequence/tick/event/reason;
- post-trigger remaining count;
- runtime-manifest CRC;
- triggered/frozen flags;
- header CRC and commit word.

The current capture header is bound to the runtime manifest. A retained bank preserves its original boot and manifest identity.

## Concurrency and timing

The production integration currently has one full writer: `error_task_update()` after the safety critical section has ended. The recorder therefore does not lengthen the BMS_OK decision critical section.

Service clear/manual trigger operations use a short RTOS critical section. Each CLI dump record is copied under a short critical section and formatted/transmitted after interrupts are re-enabled.

The generic trigger API performs only bounded scalar/header operations. Direct ISR triggers are not wired in Stage A; that is reserved for the next integration step after target latency measurement. CAN and panic events still appear through the 20 Hz safety writer and the existing retained fault log.

## Trigger policy in Stage A

Automatic:

- first aggregated `hard_fault` observed by the error supervisor.

Service validation:

- `recorder trigger-test`.

Future direct event-time triggers will include CAN hard bus-off, watchdog feed-stop and panic paths after the ISR path is target-measured.

## CLI

Service-capable builds expose:

```text
recorder status
recorder header
recorder dump [1..110]
recorder previous [1..110]
recorder clear
recorder trigger-test
```

`recorder dump` emits paired `r1`/`r2` lines with a common sequence. `recorder previous` emits the same rows preceded by the previous boot sequence and manifest CRC. Keep current and previous boot dumps separate. Their record sequence numbers can overlap.

Vehicle builds keep the service CLI compiled out. Recorder capture remains independent of CLI availability.

## Retention and tooling

For the headless profile 4 bench build use `AMS_FLIGHT_RECORDER_RETAINED=1`. The two banks occupy 17,712 bytes in linked `.noinit`; this mode is incompatible with the D-cache benchmark. A verified warm reset can expose the immediately previous boot while the new boot writes to the other bank. Cold or brownout resets and invalid previous headers do not produce a previous recording. The firmware rejects invalid records rather than reconstructing a torn bank.

The historical host decoder below is absent from this r3 ZIP. Keep the raw CLI dump with its boot/manifest identifiers and exact ELF. Use a compatible external copy only after checking its capture format.

```text
Tools/ams_flight_recorder_decode.py
```

Examples:

```bash
python3 Tools/ams_flight_recorder_decode.py capture.txt
python3 Tools/ams_flight_recorder_decode.py capture.txt --format csv -o incident.csv
python3 Tools/ams_flight_recorder_decode.py capture.txt --format json -o incident.json
```

## Stage-A acceptance

Completed in host tests:

- ring wrap and chronological export;
- first-trigger-wins;
- exact ten-record post-trigger freeze;
- clear/re-arm;
- record/header CRC rejection;
- 32-bit record-sequence wrap;
- error-task integration;
- no BMS-state mutation by recorder capture;
- whole-source bench and vehicle analysis.

Qualification status for the optional r3 mode:

- the [bench Release](bench/evidence/BENCH_PROFILE4_RELEASE.md) linked and its `.noinit` bank placement was checked;
- previous-bank selection, cold-reset rejection, corrupt headers and sequence wrap passed in host recorder tests;
- target RAM/stack margin, error-task WCET and critical-section duration still need measurement;
- BMS fail-low latency and actual software/watchdog-reset retention still need target verification.

## Runtime identity linkage (0.5.31)

The Stage-A recorder header is now bound to the compact runtime manifest CRC
rather than the previous placeholder zero. The boot sequence comes from the
retained fault log established before `app_create()`. A service current-zero
identity change rebuilds the runtime manifest and starts a fresh recorder
evidence epoch so one dump cannot silently mix two calibration identities.

See the [runtime manifest contract](AMS_RUNTIME_MANIFEST_CONTRACT.md) and [incident workflow](AMS_INCIDENT_REPLAY_WORKFLOW.md).
