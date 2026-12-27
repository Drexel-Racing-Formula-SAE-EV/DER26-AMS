#!/usr/bin/env bash
# Author: Mahad Faisal* (2026)
# Build the AMS rig: rig/build.sh [output]. RIG_BUILD=drive builds the driving
# profile as drive-60s-TEST, with the release flags set for this test only. RIG_BUILD=first: the
# same as drive-60s-first-TEST, with both fuse flags at 0. RIG_RELAXED=1: with
# AMS_TEST_RELAXED, which the presets switch on. RIG_BUILD=charger or charger_lv: the charger
# builds, only for cell_monitor/record.c, which RIG_MAIN builds in place of ams_rig.c.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"; A="$(realpath "$here/../..")"; out="$(realpath -m "${1:-$here/../build/ams_rig}")"; obj="$(mktemp -d)"; trap 'rm -rf "$obj"' EXIT
car="-DAMS_WHEELS_UP_60S=1"
[[ ! "${RIG_BUILD:-}" =~ ^(drive|first)$ ]] || { car="-DAMS_WHEELS_UP_60S=0 -DAMS_DRIVE_60S=1 -DAMS_DRIVE_60S_TEST=1"; AMS_IMD_SHUTDOWN_VALIDATED=1; }
set -a; . "$A/../ci/ams/presets/wheels-up-60s.env"; set +a
[[ "${RIG_RELAXED:-0}" != 1 ]] || car="$car -DAMS_TEST_RELAXED=1"
[[ "${RIG_BUILD:-}" != first ]] || { AMS_FUSE_MODEL_VALIDATED=0; AMS_FUSE_LOW_CURRENT_EXTRAPOLATION_VALIDATED=0; AMS_FUSE_FIRST_DRIVE_REVIEWED=1; }
D="-DUSE_HAL_DRIVER -DSTM32F767xx -DAMS_BUILD_PROFILE=3 -DAMS_ECU_CAN_BENCH=0 $car -DAMS_FLIGHT_RECORDER_RETAINED=0 -DAMS_ADBMS_SPI_DMA=1 -DAMS_ADBMS_SPI_PRESCALER_DIV=${AMS_ADBMS_SPI_PRESCALER_DIV:-256} -DAMS_SPI6_CHECKED=0 -DAMS_SPI6_REGISTER_POLL=0 -DDER26_CAN_BITRATE_KBPS=1000 -DAMS_CAN_BOOT=1 -DFAST_CODE_ITCM -DAMS_DFU_SERIAL=1 -DCHIP_SUPPLY_HOST_TEST"
skip="cli_task|app/cli/|"
if [[ "${RIG_BUILD:-}" =~ ^charger ]]; then
  profile=6; [[ "$RIG_BUILD" != charger_lv ]] || profile=4
  D="$(printf '%s' "$D" | sed -E "s/$car//; s/PROFILE=3/PROFILE=$profile/; s/BITRATE_KBPS=1000/BITRATE_KBPS=250/; s/-DAMS_(CAN_BOOT|DFU_SERIAL)=1//g")"; skip=""
fi
for v in $(compgen -v | grep -E '^AMS_(.*_VALIDATED|.*_REVIEWED|DHAB_CAL_.*)$'); do D="$D -D$v=${!v}"; done
for r in GIT_COMMIT:BUILD INPUT_SHA256:BUILD TYPE_NAME:BUILD; do D="$D -DAMS_BUILD_${r%%:*}=\"rig\""; done
D="$D -DAMS_CURRENT_CALIBRATION_REVISION=\"rig\" ${RIG_DEFS:-}"
F="$A/board/Middlewares/Third_Party/FreeRTOS/Source"; H="$A/board/Drivers"
I="-I$here -I$here/../include -I$A -I$A/board/Core/Inc -I$H/STM32F7xx_HAL_Driver/Inc -I$H/STM32F7xx_HAL_Driver/Inc/Legacy -I$H/CMSIS/Device/ST/STM32F7xx/Include -I$H/CMSIS/Include -I$H/CMSIS/DSP/Include -I$H/CMSIS/DSP/PrivateInclude -I$F/include -I$F/CMSIS_RTOS_V2 -I$F/portable/GCC/ARM_CM7/r0p1 -I$A/shared/boot"
cd "$A"
src="$(find app drivers logic shared/{values,diag,log} board/Drivers/CMSIS/DSP/Source board/stm32f767z.c -name '*.c' ! -path 'app/update/*' | sort | grep -vE "${skip}ams_spi6_transport|shared/diag/(call_stack|crash_flash)")"
for f in $src "${RIG_MAIN:-$here/ams_rig.c}"; do echo "$f"; done | xargs -P 4 -I{} sh -c 'gcc -std=gnu11 -g -O2 -w -no-pie -fno-pie -include rig_pre.h '"$(printf '%s' "$D" | sed 's/"/\\"/g')"' '"$I"' -c "{}" -o "'"$obj"'/$(echo "{}" | tr / _).o"'
# The rig maps fake chip memory at 0x08000000 and 0x40000000-0x60100000. Linked at the
# usual 0x400000 the heap can start inside one of them, and MAP_FIXED then wipes it
# (SIGABRT in about 1 of 800 runs). Above 0x60100000 it cannot.
mkdir -p "$(dirname "$out")"; gcc -no-pie "$obj"/*.o -lm -o "$out" -Wl,-Ttext-segment=0x60200000
