#!/usr/bin/env bash
# Author: Mahad Faisal* (2026)
# Build the AMS bootloader (CAN and USB) into $1.
set -euo pipefail
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
B="$ROOT_DIR/AMS/shared/boot"; OUT="$1"
arm-none-eabi-gcc -mcpu=cortex-m7 -mthumb -mfloat-abi=soft -std=gnu11 -Os -g3 \
  -ffunction-sections -fdata-sections -ffreestanding -Wall -Wextra -Werror -DSTM32F767xx -DBOOT_BOARD=1 \
  "-ffile-prefix-map=$ROOT_DIR=." -I"$B" \
  -isystem "$ROOT_DIR/AMS/board/Drivers/CMSIS/Device/ST/STM32F7xx/Include" \
  -isystem "$ROOT_DIR/AMS/board/Drivers/CMSIS/Include" \
  "$B/boot_main.c" "$B/boot_core.c" "$B/dfu_shared.c" "$B/dfu_link.c" \
  -nostartfiles -specs=nano.specs -specs=nosys.specs -T"$B/boot.ld" -Wl,--gc-sections \
  -Wl,-Map="$OUT/AMS-bootloader.map" -o "$OUT/AMS-bootloader.elf"
arm-none-eabi-size "$OUT/AMS-bootloader.elf"
arm-none-eabi-objcopy -O binary "$OUT/AMS-bootloader.elf" "$OUT/AMS-bootloader.bin"
