#!/usr/bin/env bash
# Author: Mahad Faisal* (2026)
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
AMS_DIR="$ROOT_DIR/AMS"
# A setting out of range, a broken rule or an old header stops the build here.
python3 "$ROOT_DIR/Tools/settings.py" check
# CI only: sets every release flag of the driving build without evidence. The
# result is called drive-60s-TEST, cannot turn BMS_OK on, and gives no image.
AMS_DRIVE_TEST="${AMS_DRIVE_TEST:-0}"
# With AMS_FUSE_FIRST_DRIVE_REVIEWED=1 it is the first-drive build, fuse flags at 0.
test_first="${AMS_FUSE_FIRST_DRIVE_REVIEWED:-0}"
case "$AMS_DRIVE_TEST" in
  0) ;;
  1) [[ "${AMS_BUILD_PROFILE:-}" == drive-60s ]] || { echo "AMS_DRIVE_TEST requires drive-60s" >&2; exit 2; }
     . "$ROOT_DIR/ci/ams/presets/drive-60s.env"
     AMS_FUSE_FIRST_DRIVE_REVIEWED="$test_first"
     SOURCE_DATE_EPOCH="${SOURCE_DATE_EPOCH:-0}" ;;
  *) echo "AMS_DRIVE_TEST must be 0 or 1" >&2; exit 2 ;;
esac
AMS_BUILD_TYPE="${AMS_BUILD_TYPE:-Debug}"
case "$AMS_BUILD_TYPE" in
  Debug) MODE_FLAGS=(-O0 -g3 -DDEBUG) ;;
  # Keep the optimized Release ELF symbolized for incident decoding. The
  # authority profile and optimization are independent of debug information.
  Release) MODE_FLAGS=(-Os -g3) ;;
  *) echo "AMS_BUILD_TYPE must be Debug or Release" >&2; exit 2 ;;
esac

# Same profiles as CubeIDE. Default to the inhibited LV diagnostic build.
AMS_BUILD_PROFILE="${AMS_BUILD_PROFILE:-4}"
AMS_WHEELS_UP_60S=0
AMS_DRIVE_60S=0
case "$AMS_BUILD_PROFILE" in
  wheels-up-60s)
    AMS_BUILD_PROFILE=3
    AMS_WHEELS_UP_60S=1
    AMS_BUILD_PROFILE_NAME="wheels-up-60s-1m"
    default_spi_dma=0
    ;;
  drive-60s)
    AMS_BUILD_PROFILE=3
    AMS_DRIVE_60S=1
    AMS_BUILD_PROFILE_NAME="drive-60s"
    [[ "${AMS_FUSE_FIRST_DRIVE_REVIEWED:-0}" != 1 ]] || AMS_BUILD_PROFILE_NAME+="-first"
    [[ "$AMS_DRIVE_TEST" == 0 ]] || AMS_BUILD_PROFILE_NAME+="-TEST"
    default_spi_dma=0
    ;;
  4) AMS_BUILD_PROFILE_NAME="charger-lv-60s-250"; default_spi_dma=1 ;;
  6) AMS_BUILD_PROFILE_NAME="charger-60s-250"; default_spi_dma=0 ;;
  *) echo "Select profile 4, 6, wheels-up-60s or drive-60s" >&2; exit 2 ;;
esac
AMS_VEHICLE_60S=$(( AMS_WHEELS_UP_60S || AMS_DRIVE_60S ))

# Accept individual target attestations only for the physical 60S build.
# Record exactly what the operator supplied. Never infer calibration, CAN
# acceptance or overall release approval from a hardware test.
target_flags=()
for name in AMS_IMD_TARGET_VALIDATED AMS_IWDG_TARGET_VALIDATED \
    AMS_CURRENT_POLARITY_VALIDATED AMS_CURRENT_CALIBRATION_VALIDATED \
    AMS_SOP_MODEL_VALIDATED AMS_SOP_CALIBRATION_VALIDATED \
    AMS_TEMP_PULLUPS_TARGET_VALIDATED \
    AMS_TEMP_THRESHOLDS_VALIDATED AMS_FUSE_MODEL_VALIDATED \
    AMS_FUSE_LOW_CURRENT_EXTRAPOLATION_VALIDATED \
    AMS_VEHICLE_PROFILE_REVIEWED AMS_CAN_VEHICLE_CONTRACT_VALIDATED \
    AMS_SOP_CAN_CONTRACT_VALIDATED AMS_MISSION_CAN_CONTRACT_VALIDATED AMS_C_ONLY_MVP_RELEASE_REVIEWED \
    AMS_IMD_SHUTDOWN_VALIDATED AMS_FUSE_FIRST_DRIVE_REVIEWED; do
  [[ "$AMS_DRIVE_TEST" == 0 || "$name" == AMS_FUSE_FIRST_DRIVE_REVIEWED ||
     ( "$test_first" == 1 && "$name" == AMS_FUSE_* ) ]] || declare "$name=1"
  if [[ -v "$name" ]]; then
    if [[ "$AMS_VEHICLE_60S" != 1 || ! "${!name}" =~ ^[01]$ ]]; then
      echo "$name requires wheels-up-60s or drive-60s and a value of 0 or 1" >&2
      exit 2
    fi
    target_flags+=("-D$name=${!name}")
  fi
done

# Bench only: the longest critical section, shared/diag/interrupts_off.h.
target_flags+=("-DAMS_BENCH_INTERRUPTS_OFF=${AMS_BENCH_INTERRUPTS_OFF:-0}")

# Bench only: `der hold`, shared/values/values.h.
target_flags+=("-DDER_BENCH_HOLDS=${DER_BENCH_HOLDS:-0}")
[[ "${DER_BENCH_HOLDS:-0}" != 1 ]] || AMS_BUILD_PROFILE_NAME+="-holds"

# Test and data-logging car, docs/ams/TEST_RELAXED.md.
if [[ -v AMS_TEST_RELAXED ]]; then
  if [[ "$AMS_VEHICLE_60S" != 1 || ! "$AMS_TEST_RELAXED" =~ ^[01]$ ]]; then
    echo "AMS_TEST_RELAXED requires wheels-up-60s or drive-60s and a value of 0 or 1" >&2
    exit 2
  fi
  target_flags+=("-DAMS_TEST_RELAXED=$AMS_TEST_RELAXED")
fi

# Pack current sampled in the background, AMS/drivers/current_stream.h. Bench first.
if [[ -v AMS_CURRENT_STREAM ]]; then
  if [[ "$AMS_VEHICLE_60S" != 1 || ! "$AMS_CURRENT_STREAM" =~ ^[01]$ ]]; then
    echo "AMS_CURRENT_STREAM requires wheels-up-60s or drive-60s and a value of 0 or 1" >&2
    exit 2
  fi
  target_flags+=("-DAMS_CURRENT_STREAM=$AMS_CURRENT_STREAM")
fi

# Energy and charge for pacing in the race, docs/ams/RACE_ENERGY.md. Log only.
if [[ -v AMS_RACE_ENERGY ]]; then
  if [[ "$AMS_VEHICLE_60S" != 1 || ! "$AMS_RACE_ENERGY" =~ ^[01]$ ]]; then
    echo "AMS_RACE_ENERGY requires wheels-up-60s or drive-60s and a value of 0 or 1" >&2
    exit 2
  fi
  target_flags+=("-DAMS_RACE_ENERGY=$AMS_RACE_ENERGY")
fi

# Measured DHAB calibration record (60S car only). Integers in the units
# named by each input; compiled in and applied at boot with AIRs open.
dhab_flags=()
for name in AMS_DHAB_CAL_ID AMS_DHAB_CAL_CAPTURE_TIME_S \
    AMS_DHAB_CAL_ZERO_OFFSET_50A_MA AMS_DHAB_CAL_ZERO_OFFSET_800A_MA \
    AMS_DHAB_CAL_ADC_VREF_UV AMS_DHAB_CAL_SUPPLY_UV AMS_DHAB_CAL_TEMP_DECI_C \
    AMS_DHAB_CAL_UNCERTAINTY_50A_MA AMS_DHAB_CAL_UNCERTAINTY_800A_MA; do
  [[ -v "$name" ]] || continue
  if [[ "$AMS_VEHICLE_60S" != 1 || ! "${!name}" =~ ^-?[0-9]{1,10}$ ]]; then
    echo "$name requires wheels-up-60s or drive-60s and an integer value" >&2
    exit 2
  fi
  dhab_flags+=("-D$name=${!name}")
done

# The calibration identity is independent of the vehicle validation flags.
calibration_revision="${AMS_CURRENT_CALIBRATION_REVISION:-}"
if [[ -n "$calibration_revision" ]]; then
  if [[ "$AMS_VEHICLE_60S" != 1 || ! "$calibration_revision" =~ ^[A-Za-z0-9._-]+$ ]]; then
    echo "AMS_CURRENT_CALIBRATION_REVISION requires wheels-up-60s or drive-60s and a revision identifier" >&2
    exit 2
  fi
fi

AMS_ECU_CAN_BENCH="${AMS_ECU_CAN_BENCH:-0}"
can_bitrate_kbps=250
if [[ "$AMS_VEHICLE_60S" == 1 ]]; then
  can_bitrate_kbps=1000
fi
case "$AMS_ECU_CAN_BENCH" in
  0) ;;
  1)
    [[ "$AMS_BUILD_PROFILE" == 4 ]] || { echo "ECU CAN bench requires profile 4" >&2; exit 2; }
    AMS_BUILD_PROFILE_NAME="ecu-can-bench-60s-1m"
    can_bitrate_kbps=1000
    ;;
  *) echo "AMS_ECU_CAN_BENCH must be zero or one" >&2; exit 2 ;;
esac

# CAN bootloader layout: application at 0x08020200, image packed for the ECU.
AMS_CAN_BOOT="${AMS_CAN_BOOT:-0}"
case "$AMS_CAN_BOOT" in
  0) linker_script="$AMS_DIR/board/STM32F767ZITX_FLASH.ld" ;;
  1) linker_script="$AMS_DIR/board/STM32F767ZITX_FLASH_CANBOOT.ld" ;;
  *) echo "AMS_CAN_BOOT must be 0 or 1" >&2; exit 2 ;;
esac

# USB port of the vehicle image: off, flash (only `dfu`/`dfu id`), read (status CLI) or
# full (service CLI, wheels-up only).
AMS_VEHICLE_CLI="${AMS_VEHICLE_CLI:-off}"
cli_flags=()
case "$AMS_VEHICLE_CLI" in
  off) ;;
  flash) cli_flags=(-DAMS_DFU_SERIAL=1) ;;
  read) cli_flags=(-DAMS_ENABLE_CLI=1) ;;
  full) cli_flags=(-DAMS_ENABLE_CLI=1 -DAMS_ENABLE_SERVICE_CLI=1) ;;
  *) echo "AMS_VEHICLE_CLI must be off, flash, read or full" >&2; exit 2 ;;
esac
if [[ "$AMS_VEHICLE_CLI" != off && "$AMS_VEHICLE_60S" != 1 ]]; then
  echo "AMS_VEHICLE_CLI requires wheels-up-60s or drive-60s" >&2; exit 2
fi
if [[ "$AMS_VEHICLE_CLI" == full && "$AMS_DRIVE_60S" == 1 ]]; then
  echo "The driving build has no service CLI" >&2; exit 2
fi
if [[ "$AMS_DRIVE_60S" == 1 && "$AMS_DRIVE_TEST" == 0 ]]; then
  # ams_build_profile.h refuses the build too; this names everything at once.
  missing=()
  for name in AMS_IMD_SHUTDOWN_VALIDATED AMS_IWDG_TARGET_VALIDATED \
      AMS_CURRENT_POLARITY_VALIDATED AMS_CURRENT_CALIBRATION_VALIDATED \
      AMS_SOP_MODEL_VALIDATED AMS_SOP_CALIBRATION_VALIDATED AMS_TEMP_PULLUPS_TARGET_VALIDATED \
      AMS_TEMP_THRESHOLDS_VALIDATED AMS_FUSE_MODEL_VALIDATED \
      AMS_FUSE_LOW_CURRENT_EXTRAPOLATION_VALIDATED AMS_VEHICLE_PROFILE_REVIEWED \
      AMS_CAN_VEHICLE_CONTRACT_VALIDATED AMS_SOP_CAN_CONTRACT_VALIDATED \
      AMS_MISSION_CAN_CONTRACT_VALIDATED AMS_C_ONLY_MVP_RELEASE_REVIEWED; do
    [[ "$name" != AMS_FUSE_* || "${AMS_FUSE_FIRST_DRIVE_REVIEWED:-0}" != 1 ]] || continue
    [[ "${!name:-0}" == 1 ]] || missing+=("$name")
  done
  if (( ${#missing[@]} )); then
    echo "The driving build is locked. Still to prove (docs/ams/DRIVING_BUILD_60S.md):" >&2
    printf '  %s\n' "${missing[@]}" >&2
    exit 1
  fi
fi

AMS_FLIGHT_RECORDER_RETAINED="${AMS_FLIGHT_RECORDER_RETAINED:-0}"
case "$AMS_FLIGHT_RECORDER_RETAINED" in
  0) ;;
  1) [[ "$AMS_BUILD_PROFILE" == 4 ]] || { echo "Retained recorder is a profile 4 bench option" >&2; exit 2; } ;;
  *) echo "AMS_FLIGHT_RECORDER_RETAINED must be 0 or 1" >&2; exit 2 ;;
esac

AMS_BENCH_VALIDATION_SINGLE_SMB="${AMS_BENCH_VALIDATION_SINGLE_SMB:-0}"
case "$AMS_BENCH_VALIDATION_SINGLE_SMB" in
  0|1) ;;
  *) echo "AMS_BENCH_VALIDATION_SINGLE_SMB must be 0 or 1" >&2; exit 2 ;;
esac
AMS_ADBMS_SPI_DMA="${AMS_ADBMS_SPI_DMA:-$default_spi_dma}"
case "$AMS_ADBMS_SPI_DMA" in
  0|1) ;;
  *) echo "AMS_ADBMS_SPI_DMA must be 0 or 1" >&2; exit 2 ;;
esac
# Explicit opt-in, independent of optimization and authority profile.
AMS_ADBMS_SPI_PRESCALER_DIV="${AMS_ADBMS_SPI_PRESCALER_DIV:-256}"
case "$AMS_ADBMS_SPI_PRESCALER_DIV" in
  64|128|256) ;;
  *) echo "Select SPI6 prescaler 64, 128 or 256" >&2; exit 2 ;;
esac
AMS_SPI6_CHECKED="${AMS_SPI6_CHECKED:-0}"
AMS_SPI6_REGISTER_POLL="${AMS_SPI6_REGISTER_POLL:-0}"
for value in "$AMS_SPI6_CHECKED" "$AMS_SPI6_REGISTER_POLL"; do
  case "$value" in
    0|1) ;;
    *) echo "SPI6 candidate options must be zero or one" >&2; exit 2 ;;
  esac
done
AMS_WARNINGS_AS_ERRORS="${AMS_WARNINGS_AS_ERRORS:-0}"
case "$AMS_WARNINGS_AS_ERRORS" in
  0|1) ;;
  *) echo "AMS_WARNINGS_AS_ERRORS must be 0 or 1" >&2; exit 2 ;;
esac
if [[ "$AMS_BUILD_TYPE" == "Release" && -z "${SOURCE_DATE_EPOCH:-}" ]]; then
  echo "Release builds require SOURCE_DATE_EPOCH for deterministic build metadata" >&2
  exit 2
fi
if [[ -n "${SOURCE_DATE_EPOCH:-}" ]]; then
  [[ "$SOURCE_DATE_EPOCH" =~ ^[0-9]+$ ]] || { echo "Invalid SOURCE_DATE_EPOCH" >&2; exit 2; }
  export SOURCE_DATE_EPOCH
fi
for tool in arm-none-eabi-gcc arm-none-eabi-size arm-none-eabi-objcopy arm-none-eabi-objdump sha256sum awk find sort; do
  command -v "$tool" >/dev/null || { echo "Missing required tool: $tool" >&2; exit 2; }
done
PYTHON3="${PYTHON3:-python3}"
command -v "$PYTHON3" >/dev/null || { echo "Missing required tool: $PYTHON3" >&2; exit 2; }
"$PYTHON3" "$AMS_DIR/host_tests/tools/check_freertos_provenance.py"

# Folders with our own code. Shared bootloader files are added only for the CAN/USB boot build.
SOURCE_DIRS=(app config drivers logic)

# Hash the actual compile/link input tree, independent of archive filename or
# working-directory metadata. This remains available even when the release ZIP
# is detached from Git, and makes the provenance record identify immutable
# source/configuration bytes rather than only a human version string.
SOURCE_INPUT_TREE_SHA256="$({
  find "${SOURCE_DIRS[@]/#/$AMS_DIR/}" "$AMS_DIR/shared" "$AMS_DIR/board/Drivers" "$AMS_DIR/board/Middlewares" "$AMS_DIR/board/Core" -type f -print0
  printf '%s\0' "$AMS_DIR"/board/stm32f767z.{c,h} "$AMS_DIR/board/STM32F767ZITX_FLASH.ld" "$AMS_DIR/board/DER26-AMS-60S-250.ioc" "$AMS_DIR/board/.cproject"
} | LC_ALL=C sort -z | while IFS= read -r -d '' file; do
  rel="${file#$ROOT_DIR/}"
  hash="$(sha256sum "$file" | awk '{print $1}')"
  printf '%s  %s\n' "$hash" "$rel"
done | sha256sum | awk '{print $1}')"

# Preserve previous ELF/MAP evidence, including failed-build diagnostics.
mkdir -p "$AMS_DIR/build"
BUILD_DIR="$(mktemp -d "$AMS_DIR/build/${AMS_BUILD_TYPE}.XXXXXX")"
echo "Build artifacts: $BUILD_DIR"

{
  echo "build_type=$AMS_BUILD_TYPE"
  echo "build_profile=$AMS_BUILD_PROFILE"
  echo "build_profile_name=$AMS_BUILD_PROFILE_NAME"
  echo "ecu_can_bench=$AMS_ECU_CAN_BENCH"
  echo "can_boot=$AMS_CAN_BOOT"
  echo "vehicle_cli=$AMS_VEHICLE_CLI"
  echo "can_bitrate_kbps=$can_bitrate_kbps"
  echo "flight_recorder_retained=$AMS_FLIGHT_RECORDER_RETAINED"
  echo "bench_validation_single_smb=$AMS_BENCH_VALIDATION_SINGLE_SMB"
  echo "adbms_spi_dma=$AMS_ADBMS_SPI_DMA"
  echo "adbms_spi_prescaler_div=$AMS_ADBMS_SPI_PRESCALER_DIV"
  echo "spi6_checked=$AMS_SPI6_CHECKED"
  echo "spi6_register_poll=$AMS_SPI6_REGISTER_POLL"
  echo "mode_flags=${MODE_FLAGS[*]}"
  echo "warnings_as_errors=$AMS_WARNINGS_AS_ERRORS"
  echo "source_date_epoch=${SOURCE_DATE_EPOCH:-unset}"
  echo "source_input_tree_sha256=$SOURCE_INPUT_TREE_SHA256"
  if [[ "$AMS_VEHICLE_60S" == 1 ]]; then
    echo "current_calibration_revision=${calibration_revision:-unspecified}"
    echo "target_attestations=${target_flags[*]}"
    echo "dhab_calibration_record=${dhab_flags[*]}"
  fi
  echo "compiler=$(arm-none-eabi-gcc --version | head -n 1)"
  echo "firmware_revision=$(awk '/^#define AMS_VERSION_MAJOR /{maj=$3} /^#define AMS_VERSION_MINOR /{min=$3} /^#define AMS_VERSION_PATCH /{pat=$3} /^#define AMS_RELEASE_DATE /{gsub(/"/, "", $3); date=$3} END{printf "DER26-AMS-v%s.%s.%s-%s", maj,min,pat,date}' "$AMS_DIR/config/ams_version.h")"
  "$PYTHON3" "$AMS_DIR/host_tests/tools/check_freertos_provenance.py" --manifest
  echo "linker_script_sha256=$(sha256sum "$AMS_DIR/board/STM32F767ZITX_FLASH.ld" | awk '{print $1}')"
  echo "cubemx_ioc_sha256=$(sha256sum "$AMS_DIR/board/DER26-AMS-60S-250.ioc" | awk '{print $1}')"
  echo "cubeide_cproject_sha256=$(sha256sum "$AMS_DIR/board/.cproject" | awk '{print $1}')"
} > "$BUILD_DIR/BUILD_PROVENANCE.txt"

CFLAGS=(
  -mcpu=cortex-m7
  -mthumb
  -mfpu=fpv5-d16
  -mfloat-abi=hard
  -std=gnu11
  "${MODE_FLAGS[@]}"
  -fstack-usage
  "-ffile-prefix-map=$ROOT_DIR=."
  "-fdebug-prefix-map=$ROOT_DIR=."
  -ffunction-sections
  -fdata-sections
  -Wall
  -Wextra
  -Wno-unused-parameter
  -Wno-missing-field-initializers
  -DUSE_HAL_DRIVER
  -DSTM32F767xx
  -DAMS_BUILD_PROFILE="$AMS_BUILD_PROFILE"
  -DAMS_ECU_CAN_BENCH="$AMS_ECU_CAN_BENCH"
  -DAMS_WHEELS_UP_60S="$AMS_WHEELS_UP_60S"
  -DAMS_DRIVE_60S="$AMS_DRIVE_60S"
  -DAMS_DRIVE_60S_TEST="$AMS_DRIVE_TEST"
  -DAMS_FLIGHT_RECORDER_RETAINED="$AMS_FLIGHT_RECORDER_RETAINED"
  "-DAMS_BUILD_INPUT_SHA256=\"$SOURCE_INPUT_TREE_SHA256\""
  "-DAMS_BUILD_TYPE_NAME=\"$AMS_BUILD_TYPE\""
  -DAMS_BENCH_VALIDATION_SINGLE_SMB="$AMS_BENCH_VALIDATION_SINGLE_SMB"
  -DAMS_ADBMS_SPI_DMA="$AMS_ADBMS_SPI_DMA"
  -DAMS_ADBMS_SPI_PRESCALER_DIV="$AMS_ADBMS_SPI_PRESCALER_DIV"
  -DAMS_SPI6_CHECKED="$AMS_SPI6_CHECKED"
  -DAMS_SPI6_REGISTER_POLL="$AMS_SPI6_REGISTER_POLL"
  -DDER26_CAN_BITRATE_KBPS="$can_bitrate_kbps"
)

CFLAGS+=("${cli_flags[@]}")
AMS_ICACHE="${AMS_ICACHE:-0}"
[[ "$AMS_ICACHE" =~ ^[01]$ ]] || { echo "AMS_ICACHE must be 0 or 1" >&2; exit 2; }
CFLAGS+=("-DAMS_BENCHMARK_ICACHE=$AMS_ICACHE")
if [[ "$AMS_CAN_BOOT" == 1 ]]; then
  CFLAGS+=(-DAMS_CAN_BOOT=1 -DFAST_CODE_ITCM -DUSER_VECT_TAB_ADDRESS -DVECT_TAB_OFFSET=0x20200U)
fi
if [[ "$AMS_VEHICLE_60S" == 1 ]]; then
  CFLAGS+=("${target_flags[@]}")
  CFLAGS+=("${dhab_flags[@]}")
fi
if [[ -n "$calibration_revision" ]]; then
  CFLAGS+=("-DAMS_CURRENT_CALIBRATION_REVISION=\"$calibration_revision\"")
fi

# A dirty input tree has no corresponding immutable Git commit. Its hash
# remains in the provenance record and the vehicle commit check stays active.
if [[ "$AMS_VEHICLE_60S" == 1 ]] &&
   git -C "$ROOT_DIR" rev-parse --verify HEAD >/dev/null 2>&1 &&
   source_status="$(git -C "$ROOT_DIR" status --porcelain --untracked-files=all -- \
     "${SOURCE_DIRS[@]/#/AMS/}" AMS/shared AMS/board ci/ams/build_ams_headless_gcc.sh)" &&
   [[ -z "$source_status" ]]; then
  source_commit="$(git -C "$ROOT_DIR" rev-parse --verify HEAD)"
  CFLAGS+=("-DAMS_BUILD_GIT_COMMIT=\"$source_commit\"")
fi

INCLUDES=(
  -I"$AMS_DIR"
  -I"$AMS_DIR/board/Core/Inc"
  -I"$AMS_DIR/board/Drivers/STM32F7xx_HAL_Driver/Inc"
  -I"$AMS_DIR/board/Drivers/STM32F7xx_HAL_Driver/Inc/Legacy"
  -I"$AMS_DIR/board/Drivers/CMSIS/Device/ST/STM32F7xx/Include"
  -I"$AMS_DIR/board/Drivers/CMSIS/Include"
  -I"$AMS_DIR/board/Drivers/CMSIS/DSP/Include"
  -I"$AMS_DIR/board/Drivers/CMSIS/DSP/PrivateInclude"
  -I"$AMS_DIR/board/Middlewares/Third_Party/CmBacktrace"
  -I"$AMS_DIR/board/Middlewares/Third_Party/FreeRTOS/Source/include"
  -I"$AMS_DIR/board/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2"
  -I"$AMS_DIR/board/Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM7/r0p1"
)

SOURCES=()

# Our code and the CubeMX files.
while IFS= read -r src; do
  SOURCES+=("$src")
done < <(find "${SOURCE_DIRS[@]/#/$AMS_DIR/}" "$AMS_DIR"/shared/{hw,values,diag,log} "$AMS_DIR/board/Core/Src" "$AMS_DIR/board/stm32f767z.c" -name "*.c" -print | sort)
PROJECT_SOURCE_COUNT="${#SOURCES[@]}"

while IFS= read -r src; do
  SOURCES+=("$src")
done < <(find "$AMS_DIR/board/Drivers/STM32F7xx_HAL_Driver/Src" -name "*.c" -print | sort)

[[ "$AMS_CAN_BOOT" == 0 ]] || SOURCES+=("$AMS_DIR/shared/boot/dfu_shared.c")

FREERTOS_SOURCES=(
  "$AMS_DIR/board/Drivers/CMSIS/DSP/Source/arm_bitreversal2.c"
  "$AMS_DIR/board/Drivers/CMSIS/DSP/Source/arm_cfft_f32.c"
  "$AMS_DIR/board/Drivers/CMSIS/DSP/Source/arm_cfft_radix8_f32.c"
  "$AMS_DIR/board/Drivers/CMSIS/DSP/Source/arm_common_tables_2048.c"
  "$AMS_DIR/board/Drivers/CMSIS/DSP/Source/arm_rfft_fast_f32.c"
  "$AMS_DIR/board/Middlewares/Third_Party/CmBacktrace/cm_backtrace.c"
  "$AMS_DIR/board/Middlewares/Third_Party/FreeRTOS/Source/croutine.c"
  "$AMS_DIR/board/Middlewares/Third_Party/FreeRTOS/Source/event_groups.c"
  "$AMS_DIR/board/Middlewares/Third_Party/FreeRTOS/Source/list.c"
  "$AMS_DIR/board/Middlewares/Third_Party/FreeRTOS/Source/queue.c"
  "$AMS_DIR/board/Middlewares/Third_Party/FreeRTOS/Source/stream_buffer.c"
  "$AMS_DIR/board/Middlewares/Third_Party/FreeRTOS/Source/tasks.c"
  "$AMS_DIR/board/Middlewares/Third_Party/FreeRTOS/Source/timers.c"
  "$AMS_DIR/board/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2/cmsis_os2.c"
  "$AMS_DIR/board/Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM7/r0p1/port.c"
  "$AMS_DIR/board/Middlewares/Third_Party/FreeRTOS/Source/portable/MemMang/heap_4.c"
)

for src in "${FREERTOS_SOURCES[@]}"; do
  if [[ -f "$src" ]]; then
    SOURCES+=("$src")
  else
    echo "Missing expected FreeRTOS source: $src"
    exit 1
  fi
done

OBJECTS=()

echo "Compiling ${#SOURCES[@]} C files..."

for i in "${!SOURCES[@]}"; do
  src="${SOURCES[$i]}"
  rel="${src#$AMS_DIR/}"
  obj="$BUILD_DIR/${rel//\//_}.o"
  PROJECT_FLAGS=()
  if [[ "$AMS_WARNINGS_AS_ERRORS" == 1 && "$i" -lt "$PROJECT_SOURCE_COUNT" ]]; then
    PROJECT_FLAGS=(-Werror)
  fi
  [[ "$src" != */CmBacktrace/* ]] || PROJECT_FLAGS=(-w) # unchanged library file
  arm-none-eabi-gcc "${CFLAGS[@]}" "${PROJECT_FLAGS[@]}" "${INCLUDES[@]}" -c "$src" -o "$obj"
  OBJECTS+=("$obj")
done

STARTUP="$AMS_DIR/board/Core/Startup/startup_stm32f767zitx.s"
STARTUP_OBJ="$BUILD_DIR/startup_stm32f767zitx.o"

arm-none-eabi-gcc "${CFLAGS[@]}" "${INCLUDES[@]}" -x assembler-with-cpp -c "$STARTUP" -o "$STARTUP_OBJ"
OBJECTS+=("$STARTUP_OBJ")

LDFLAGS=(
  -mcpu=cortex-m7
  -mthumb
  -mfpu=fpv5-d16
  -mfloat-abi=hard
  -T"$linker_script"
  -Wl,-Map="$BUILD_DIR/DER26-AMS.map"
  -Wl,--gc-sections
  -specs=nano.specs
  -specs=nosys.specs
  -lc
  -lm
  -lnosys
)
# Bench/charger profiles carry the service CLI, which formats floats; newlib-nano
# prints %f as empty unless float printf is linked. A vehicle image
# without the CLI stays without the extra ~15 KB.
if [[ "$AMS_BUILD_PROFILE" != 3 || "$AMS_VEHICLE_CLI" =~ ^(read|full)$ ]]; then
  LDFLAGS+=(-u _printf_float)
fi

echo "Linking DER26-AMS.elf..."

[[ "${AMS_BENCH_INTERRUPTS_OFF:-0}" != 1 ]] || LDFLAGS+=(-Wl,--wrap=vPortEnterCritical -Wl,--wrap=vPortExitCritical)
arm-none-eabi-gcc "${OBJECTS[@]}" "${LDFLAGS[@]}" -o "$BUILD_DIR/DER26-AMS.elf"

arm-none-eabi-size "$BUILD_DIR/DER26-AMS.elf"
if [[ "$AMS_DRIVE_TEST" == 1 ]]; then
  rm -f "$BUILD_DIR/DER26-AMS.elf"
  echo "$AMS_BUILD_PROFILE_NAME compiles and links. Test only: no image is kept."
  exit 0
fi
arm-none-eabi-objcopy -O binary --gap-fill 0xFF -R .dfu_header "$BUILD_DIR/DER26-AMS.elf" "$BUILD_DIR/DER26-AMS.bin"
if [[ "$AMS_CAN_BOOT" == 1 ]]; then
  bash "$ROOT_DIR/ci/ams/build_ams_bootloader.sh" "$BUILD_DIR"
  python3 "$ROOT_DIR/Tools/flash/dfu_pack.py" --board ams --app "$BUILD_DIR/DER26-AMS.bin" --elf "$BUILD_DIR/DER26-AMS.elf" \
    --boot "$BUILD_DIR/AMS-bootloader.bin" --out "$BUILD_DIR" --cells 60 --profile "$AMS_BUILD_PROFILE" \
    --version "$(git -C "$ROOT_DIR" rev-parse --short=10 HEAD 2>/dev/null || echo nogit) ${AMS_BUILD_PROFILE_NAME%-1m}$([[ "$AMS_VEHICLE_60S" == 1 ]] && echo " usb:$AMS_VEHICLE_CLI")"
fi
arm-none-eabi-objcopy -O ihex "$BUILD_DIR/DER26-AMS.elf" "$BUILD_DIR/DER26-AMS.hex"
arm-none-eabi-objdump -h -S "$BUILD_DIR/DER26-AMS.elf" > "$BUILD_DIR/DER26-AMS.list"

(
  cd "$BUILD_DIR"
  sha256sum DER26-AMS.elf DER26-AMS.map DER26-AMS.hex DER26-AMS.bin > SHA256SUMS.txt
)

# Keep the unique build directory as the immutable evidence location, while
# publishing stable links for CI/reporting steps that consume AMS/build/*.
# This avoids coupling downstream jobs to mktemp's Debug.* / Release.* suffix.
build_leaf="$(basename "$BUILD_DIR")"
for artifact in DER26-AMS.elf DER26-AMS.map DER26-AMS.hex DER26-AMS.bin DER26-AMS.list BUILD_PROVENANCE.txt SHA256SUMS.txt; do
  ln -sfn "$build_leaf/$artifact" "$AMS_DIR/build/$artifact"
done

echo "Headless STM32 ARM-GCC build complete."
