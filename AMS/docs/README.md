# AMS Documentation

## Current r3 bench

- [AMS60 r3 build and LV bring-up](../README.md)
- [Bench CLI, panic capture, and retained recorder](BENCH_CLI_RELIABILITY_NOTES.md)
- [Build and validation evidence](../validation/README.md)
- [FreeRTOS provenance](FREERTOS_PROVENANCE.md)
- [Host test quickstart](../host_tests/docs/QUICKSTART.md)

The current project is the four-SMB 60S charger variant. The current bench uses ST-LINK and UART. Historical vehicle wiring, five-SMB sequences, and supervised charger commissioning references do not define the profile 4 smoke procedure.

## Architecture and ownership

- [Concurrency and ownership](CONCURRENCY_OWNERSHIP.md)
- [AIR/contactors monitoring](AIR_CONTACTOR_MONITORING.md)
- [AMS code map](CODE_MAP.md)

## Observability and reference contracts

- [Flight recorder contract](AMS_FLIGHT_RECORDER_CONTRACT.md)
- [Runtime manifest contract](AMS_RUNTIME_MANIFEST_CONTRACT.md)
- [Incident-to-regression workflow](AMS_INCIDENT_REPLAY_WORKFLOW.md)
- [Bounded hardware transaction contract](AMS_HARDWARE_TRANSACTION_CONTRACT.md)
- [AMS ↔ ECU CAN contract](AMS_ECU_CAN_CONTRACT.md) (vehicle reference; deferred for this bench)
- [Logger CAN contract](AMS_LOGGER_CAN_CONTRACT_V1.md)
- [Tuning CAN/SD contract](AMS_TUNING_CAN_SD_CONTRACT.md)

## Historical review and migration records

- [v2.6.28 Muad'Dib lessons-transfer implementation](MUADDIB_LESSONS_TRANSFER_IMPLEMENTATION_v2.6.28.md)
- [Muad'Dib lessons-transfer plan](DER26_AMS_MuadDib_Lessons_Transfer_Plan_v0.1.md)
- [v2.6.27 final software-freeze candidate](PRE_ZEPHYR_FINAL_SOFTWARE_FREEZE_CANDIDATE_v2.6.27.md)
- [v2.6.26 final repeated-bus-off closeout](PRE_ZEPHYR_FINAL_BUSOFF_CLOSEOUT_v2.6.26.md)
- [v2.6.25 pre-Zephyr freeze hardening](PRE_ZEPHYR_FREEZE_HARDENING_v2.6.25.md)
- [v2.6.24 final pre-Zephyr code fixes](PRE_ZEPHYR_FINAL_CODE_FIXES_v2.6.24.md)
- [v2.6.23 safety-policy closeout](SAFETY_POLICY_CLOSEOUT_v2.6.23.md)
- [v2.6.22 post-closeout regression fixes](POST_CLOSEOUT_REVIEW_FIXES_v2.6.22.md)
- [v2.6.21 migration-readiness code closeout](OPEN_FINDINGS_CODE_CLOSEOUT_v2.6.21.md)
- [Updated Zephyr migration plan](DER26_AMS_Codebase_Review_and_Zephyr_Migration_Plan_2026-09-17-v0.5.31.md)

## Historical release notes

- [AMS v0.5.16](releases/AMS_v0.5.16.md)
- [AMS v0.5.15](releases/AMS_v0.5.15.md)
- [AMS v0.5.19](releases/AMS_v0.5.19.md)
- [AMS v0.5.18](releases/AMS_v0.5.18.md)
- [AMS v0.5.17](releases/AMS_v0.5.17.md)

Repository-level documentation is indexed in [`../../docs/README.md`](../../docs/README.md).
