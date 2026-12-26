#!/usr/bin/env bash
set -euo pipefail
ROOT="${1:-..}"
missing=0
for p in \
  app/app.h \
  app/tasks/canbus_task.c \
  app/can/can_charger.c \
  app/can/can_ecu_frames.c \
  app/can/can_frames_common.c \
  app/can/can_log_frames.c \
  app/can/can_log_estimator.c \
  app/can/can_log_health.c \
  app/tasks/adbms_task.c \
  app/tasks/adbms_diagnostics.c \
  app/tasks/adbms_faults.c \
  app/tasks/adbms_recovery.c \
  app/tasks/error_task.c \
  logic/cells/accumulator.c \
  logic/cells/accumulator_stats.c \
  logic/cells/accumulator_balance.c \
  drivers/can/canbus.c \
  drivers/can/canbus_tx.c \
  drivers/can/canbus_rx.c \
  drivers/can/canbus_errors.c \
  drivers/charger.c; do
  if [[ ! -e "$ROOT/$p" ]]; then
    echo "missing: $ROOT/$p"
    missing=1
  fi
done
exit "$missing"
