#!/usr/bin/env bash
set -euo pipefail
ROOT="${1:-..}"
missing=0
for p in \
  app/app.h \
  app/tasks/canbus_task.c \
  app/tasks/adbms_task.c \
  app/tasks/error_task.c \
  logic/cells/accumulator.c \
  drivers/can/canbus.c \
  drivers/charger.c; do
  if [[ ! -e "$ROOT/$p" ]]; then
    echo "missing: $ROOT/$p"
    missing=1
  fi
done
exit "$missing"
