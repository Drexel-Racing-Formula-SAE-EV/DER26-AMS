# AMS Code Map

Paths are under `AMS/`. Each header sits next to its source file, and includes start from `AMS/`, for example `#include "logic/cells/accumulator.h"`.

| Area | Where | What it does |
|---|---|---|
| RTOS tasks | `app/tasks/` | acquisition, safety, estimator, CAN, CLI and supporting tasks |
| App state and start-up | `app/app.c`, `app/board.c` | shared state, `BMS_OK` pin, device set-up |
| Cells | `logic/cells/`, `drivers/cell_monitor/` (the ADBMS6830 library: start at `cell_monitor.h`; no ST types, no AMS switches), `drivers/cell_monitor_board.c` (its settings, SPI, chip selects and timer) | ADBMS6830 reads, topology, voltage and temperature limits |
| Pack monitor (APM) | `drivers/pack_monitor/` | ADBMS2950 driver |
| Current | `drivers/current_sensor.c`, `logic/current/`, `app/tasks/current_task.c` | DHAB acquisition, filtering, validity, current limits and fuse models |
| Safety | `logic/faults/ams_safety.c`, `app/tasks/error_task.c` | `BMS_OK` permission, fault aggregation and panic behavior |
| Fault log | `logic/faults/ams_fault_log.c` | fault events kept across a reset |
| Watchdog | `logic/faults/ams_watchdog.c` | independent watchdog start, feed and block reasons |
| Contactors | `logic/contactors/air_monitor.c` | AIR state checks |
| Estimator | `logic/estimator/` | state of charge, electrical and thermal estimates |
| Power limits | `logic/power_limit/` | allowed current, strategy and power-state publication |
| Battery health | `logic/health/` | state of health |
| CAN | `drivers/can/` (`canbus.c` start-up and filters, `canbus_tx.c` sending, `canbus_rx.c` receiving, `canbus_errors.c` faults and recovery), `app/tasks/canbus_task.c`, `app/can/` (`can_ecu_frames.c` for the ECU, `can_log_frames.c` pack and cells, `can_log_estimator.c`, `can_log_health.c` the AMS itself) | protected and passive CAN publication |
| CAN update | `app/update/`, `shared/boot/` | update receiver and bootloader |
| Diagnostics | `app/cli.c`, `app/tasks/cli_task.c`, `app/cli/`, `app/diagnostics/` | service and bench observability |
| Pins and MCU | `board/` | CubeMX start-up code, `stm32f767z.c`, HAL and FreeRTOS |
| Tests | `host_tests/`, the main test program is `host_tests/src/` | host unit, stress, profile and source checks, and the fault simulator |
