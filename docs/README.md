# AMS documentation

Start with the [main README](../README.md) for the folder map, build and flash commands.

## How it works

- [Architecture](ARCHITECTURE.md)
- [Safety model](SAFETY_MODEL.md)
- [Code organization](CODE_ORGANIZATION.md) and [code map](CODE_MAP.md)
- [Which task owns which data](CONCURRENCY_OWNERSHIP.md)
- [CAN scheduler and recovery](CAN_SCHEDULER_RECOVERY.md)
- [Contactor monitoring](AIR_CONTACTOR_MONITORING.md)
- [Fuse heat model](FUSE_HEAT_MODEL.md): the new model, watching only for now
- [Validation strategy](VALIDATION.md)
- [Driving build for the 60S pack](DRIVING_BUILD_60S.md): what differs from wheels-up and what is still to prove

## Contracts with other boards and tools

- [AMS to ECU CAN](AMS_ECU_CAN_CONTRACT.md)
- [Logger CAN](AMS_LOGGER_CAN_CONTRACT_V1.md)
- [Tuning CAN and SD](AMS_TUNING_CAN_SD_CONTRACT.md)
- [Flight recorder](AMS_FLIGHT_RECORDER_CONTRACT.md) and [incident replay](AMS_INCIDENT_REPLAY_WORKFLOW.md)
- [Runtime manifest](AMS_RUNTIME_MANIFEST_CONTRACT.md)
- [Hardware transaction time limits](AMS_HARDWARE_TRANSACTION_CONTRACT.md)

## Bench guides

- [60S charger and profile 4 bench](bench/CHARGER_60S_BENCH.md)
- [Bench command line and crash capture](bench/BENCH_CLI_RELIABILITY_NOTES.md)
- [ECU and AMS on a low-voltage CAN bench](bench/ECU_CAN_LV_BENCH.md)
- [Host test quickstart](../AMS/host_tests/docs/QUICKSTART.md)
- Older fixtures: [one SMB](bench/ONE_SMB_BENCH.md), [SPI link only](bench/SPI_LINK_ONLY_BENCH.md), [onboard 6822](bench/ONBOARD_6822_BRINGUP.md), [five-SMB ring](bench/BENCH_5_SMB_RING_TEST.md)
- [Bench evidence](bench/evidence/README.md)

## Reference

- [Repository layout](REPOSITORY_LAYOUT.md)
- [Changelog](CHANGELOG.md)
- [Attribution](ATTRIBUTION.md)
- [FreeRTOS source record](FREERTOS_PROVENANCE.md)
- [SPI6 redesign plan](AMS_SPI6_REDESIGN_PLAN.md)
- [Firmware size and C++ study](FIRMWARE_SIZE_AND_CPP_STUDY.md)
- [History](history/README.md): old reviews, patches and plans
