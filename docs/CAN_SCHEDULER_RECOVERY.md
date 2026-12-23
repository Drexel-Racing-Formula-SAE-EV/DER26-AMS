# AMS CAN scheduler and recovery

The 60S vehicle CAN bench publishes a protected generation every 100 ms and detail every 500 ms. The charger configuration uses the critical stream on its own bus. The two configurations share the transport. This document describes the current implementation following the September scheduler review.

## Ownership and delivery

The CAN task builds frames. The task and IRQ share one pump owner. A frame token identifies controller epoch, stream, generation and frame index. A mailbox requires software ownership to be free, hardware TME to be set and RQCP to be clear. HAL dispatch retires every completion from its snapshot before the pump refills the hardware. A software publication, a mailbox write and a successful bus transmission are separate events.

| Stream | Admission and retirement |
| --- | --- |
| Critical | The newest command supersedes old work. Shutdown completion uses the request ID. Hardware load revalidates the command. |
| Protected | The scheduler reserves the eight required frames before advisory frames. Only successful completions of required frames advance the delivery counter. A generation marked stale cannot restore authority. |
| Detail | Active telemetry finishes first. One newer snapshot can wait. Fast tuning yields to pending base telemetry. A discarded frame marks that snapshot failed. |

### Detail buffers and interrupt cost

Three fixed slots have distinct active, pending and staging indices. The producer encodes directly into staging and initializes the state for each appended frame. Critical and protected builds also borrow staging until commit. Only the producer changes the staging index. The ISR can exchange active and pending indices while staging is being written. Commit checks the captured controller epoch and transfers ownership under exclusion.

The detail cursor advances on reservation and rewinds on a failed load. The remaining count includes all nonterminal states. The queued count includes pending and reserved frames. Each accepted terminal callback decrements remaining exactly once. A zero count permits promotion by index swap. This removes the 192-frame copy, array clear and repeated scan from detail promotion. Small critical and protected arrays retain bounded scans. The standalone publication API still copies external buffers.

## Fault handling

All three vectors enter the same wrapper. Only bus-off is configured as an ERRI source. The wrapper temporarily masks the generic error notification, accounts for a pending ERRI once, acknowledges it, dispatches HAL for TX/RX and restores the notification. This keeps HAL from clearing a later ERRI during another vector's dispatch. The IRQ contract test rejects additional error sources until the decoder supports them. The task consumes an event sequence and checks the same sequence again before committing recovery.

Abort requests combine the selected ABRQ bits into one direct TSR write. RQCP bits are write-one-to-clear. A read/modify/write can accidentally retire a different mailbox's completion. The hardware abort request leaves the token owned until a completion or abort callback settles it.

| Transport phase | Entry | Exit |
| --- | --- | --- |
| Running | Startup or successful refresh | A TX load failure, notification failure, stalled mailbox or physical bus-off begins settlement. |
| Settling | The pump stops and the task checks outstanding requests | Hardware BOFF must clear, all three mailboxes and callbacks must settle, and the controller must be listening. Recovery resets the epoch and drops pre-fault work. |
| Refresh | The old epoch has settled | The CAN task rebuilds current commands and protected traffic. Successful publication permits the pump to restart. |

The repeated-bus-off latch and application authority remain independent of pump state. A physical bus-off during recovery takes precedence over the older recovery attempt. The existing first-event discharge deadline and repeated-event policy still apply.

### Timing decisions

- The task checks mailbox residence on each error poll. At 300 ms or older, one stalled mailbox initiates transport settlement. The task checks time at its polling cadence, so detection can occur later than the threshold.
- Settlement has 2 s from the first settlement poll. After that BMS_OK is latched off until a reset or service recovery, but the task keeps trying the bus and sends status again once it settles. This is a separate timer from the physical bus-off policy.
- If the bus is not free when CAN is started, the start is tried again at every error poll.
- Vehicle CAN delivery authority expires when the latest required completion is older than 300 ms. Startup also checks its age. A new qualifying generation must complete to restore it. Charger-only builds use their separate charger freshness logic.
- The timeout values reuse the existing ECU heartbeat and discharge recovery constants. Review them against measured latency before hardware qualification. A local TX completion does not establish which peer received the frame.

## Debugging with `can diag`

| Observation | Meaning |
| --- | --- |
| `recovery_wait`, `refresh_wait`, `service` | The transport is settling or waiting for a fresh publication. `service` means a CAN fault holds BMS_OK off until a reset or service recovery. |
| `stall`, `max_mb_ms` | Number of stall episodes and maximum observed mailbox residence, including completed requests. |
| `settlement_timeout` | Number of times settlement took longer than 2 s, counted again every further 2 s. |
| `expired` | Previously ready vehicle delivery authority aged out. |
| `detail_failed` | A retired snapshot lost at least one frame. Recovery drops and supersession have separate counters. |
| Pending counts | Active and queued generations combined, excluding loaded hardware requests. |

## Repeatable verification

From `AMS/host_tests` run the following with GNU Make and Python.

```sh
make can-tx-scheduler-test can-tx-regression-test ecu-can-bench-test charge-review-test
make can-irq-contract-gate can-v4-contract-gate can-clock-contract-gate can-load-budget
```

The unit test checks 100,000 transitions and the detail ownership/count invariants. The transport suite includes 512 seeded interleavings of completions, delayed bus-off handling, aborts and recovery. It checks all seven mailbox abort masks and timeout behavior across tick wrap. The charge-review fixture explicitly sets its open-wire test option. Its outcome describes that fixture.

The paired STM32 SIL runner uses the production protected publisher and mailbox pump. The AMS fixture selects the lowest pending standard ID and delivers one simulated completion per IRQ. Each of four generations must qualify on its eighth completion and finish all eleven frames. The ECU consumes the resulting 44 frames. The fixture also tests expiry with a missing next generation.

## Remaining physical validation

Use an isolated low-voltage CAN fixture to measure IRQ duration and mailbox residence under competing traffic. Capture the bus and diagnostics together. Confirm the actual peripheral preserves unrelated RQCP flags across aborts, presents a bus-off event once across competing vectors, and resumes with a fresh generation after recovery. Check a delayed ACK, a missing peer, an interrupted detail transfer and repeated bus-off events. Record firmware identity, bitrate, bus load, latencies, error counters and the first generation received after recovery. The simulated peripheral supplies deterministic register events and cannot establish electrical timing or ACK behavior.

## Runtime delivery and peer visibility

After the first required generation completes, a gap over 300 ms in discharge sets the CAN recovery blocker. The supervisor checks age between CAN task runs. The existing refresh path requires a new completed generation. Charger-only builds have no ECU delivery dependency.

The CAN CLI distinguishes local completion from peer feedback. A version 1 feedback packet is recent for 1500 ms (three nominal periods). The peer freshness and power bits are diagnostic. Older ECU versions may give the freshness bit a narrower meaning. No peer bit grants an output permit. Use the paired tests in the repository STM32-SIL directory.
