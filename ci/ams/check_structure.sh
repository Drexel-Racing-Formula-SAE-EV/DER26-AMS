#!/usr/bin/env bash
# Author: Mahad Faisal* (2026)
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


echo "AMS structure check passed."
