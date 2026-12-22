#!/usr/bin/env bash
# Build the AMS rig: rig/build.sh [output]
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"; A="$(realpath "$here/../..")"; out="$(realpath -m "${1:-$here/../build/ams_rig}")"; obj="$(mktemp -d)"; trap 'rm -rf "$obj"' EXIT
set -a; . "$A/../ci/stm32/presets/wheels-up-60s.env"; set +a
D="-DUSE_HAL_DRIVER -DSTM32F767xx -DAMS_BUILD_PROFILE=3 -DAMS_ECU_CAN_BENCH=0 -DAMS_WHEELS_UP_60S=1 -DAMS_FLIGHT_RECORDER_RETAINED=0 -DAMS_ADBMS_SPI_DMA=1 -DAMS_ADBMS_SPI_PRESCALER_DIV=${AMS_ADBMS_SPI_PRESCALER_DIV:-256} -DAMS_SPI6_CHECKED=0 -DAMS_SPI6_REGISTER_POLL=0 -DDER26_CAN_BITRATE_KBPS=1000 -DAMS_CAN_BOOT=1 -DFAST_CODE_ITCM -DAMS_DFU_SERIAL=1"
for v in $(compgen -v | grep -E '^AMS_(.*_VALIDATED|.*_REVIEWED|DHAB_CAL_.*)$'); do D="$D -D$v=${!v}"; done
for r in GIT_COMMIT:BUILD INPUT_SHA256:BUILD TYPE_NAME:BUILD; do D="$D -DAMS_BUILD_${r%%:*}=\"rig\""; done
D="$D -DAMS_CURRENT_CALIBRATION_REVISION=\"rig\" ${RIG_DEFS:-}"
F="$A/Middlewares/Third_Party/FreeRTOS/Source"; H="$A/Drivers"
I="-I$here -I$here/../include -I$A -I$A/Core/Inc -I$A/Core/Inc/ext_drivers -I$A/Core/Inc/tasks -I$A/Core/Inc/estimator -I$H/STM32F7xx_HAL_Driver/Inc -I$H/STM32F7xx_HAL_Driver/Inc/Legacy -I$H/CMSIS/Device/ST/STM32F7xx/Include -I$H/CMSIS/Include -I$F/include -I$F/CMSIS_RTOS_V2 -I$F/portable/GCC/ARM_CM7/r0p1 -I$A/Bootloader"
cd "$A/Core/Src"
src="app.c board.c $(ls sop/*.c estimator/*.c measurement/*.c soh/*.c diagnostics/*.c tasks/*.c ext_drivers/*.c | grep -vE 'cli_task|ams_spi6_transport')"
for f in $src "$here/ams_rig.c"; do echo "$f"; done | xargs -P 4 -I{} sh -c 'gcc -std=gnu11 -g -O2 -w -no-pie -fno-pie -include rig_pre.h '"$(printf '%s' "$D" | sed 's/"/\\"/g')"' '"$I"' -c "{}" -o "'"$obj"'/$(echo "{}" | tr / _).o"'
mkdir -p "$(dirname "$out")"; gcc -no-pie "$obj"/*.o -lm -o "$out"
