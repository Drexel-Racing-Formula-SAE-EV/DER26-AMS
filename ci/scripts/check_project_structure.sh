#!/usr/bin/env bash
set -euo pipefail

required_paths=(
  "AMS/app"
  "AMS/logic"
  "AMS/drivers"
  "AMS/config"
  "AMS/shared/boot"
  "AMS/shared/hw"
  "AMS/board/Core"
  "AMS/board/Drivers"
  "AMS/board/Middlewares"
  "AMS/host_tests/Makefile"
  "AMS/app/app.h"
  "AMS/app/app.c"
  "AMS/logic/estimator/ams_soc_ekf.h"
  "AMS/logic/estimator/ams_soc_ekf.c"
  "AMS/logic/estimator/ams_estimator_lut.c"
  "AMS/board/STM32F767ZITX_FLASH.ld"
  "AMS/board/Core/Startup/startup_stm32f767zitx.s"
)

for path in "${required_paths[@]}"; do
  if [[ ! -e "$path" ]]; then
    echo "Missing required path: $path"
    exit 1
  fi
done

python3 ci/scripts/check_layers.py AMS
python3 ci/scripts/check_switches.py AMS
python3 Tools/settings.py check
python3 Tools/can_messages.py check

echo "Project structure check passed."
