#!/usr/bin/env bash
# Author: Mahad Faisal* (2026)
# Tests on the real FreeRTOS kernel with the board's FreeRTOSConfig.h, on an emulated
# Cortex-M7 (qemu-system-arm, machine mps2-an500). IDENTICAL COPY in DER26-AMS and
# DER26-ECU. Needs arm-none-eabi-gcc and qemu-system-arm.
#   kernel/run.sh [output directory]
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; root="$(cd "$here/../.." && pwd)"
out="$(realpath -m "${1:-$here/../build/kernel}")"; mkdir -p "$out"
K="$root/board/Middlewares/Third_Party/FreeRTOS/Source"
if [[ -d "$root/app/diagnostics" ]]; then
  board=(-DKERNEL_TEST_AMS -DAMS_BENCH_INTERRUPTS_OFF=1); own=("$root/app/diagnostics/ams_perf.c")
else
  board=(-DECU_BENCH_INTERRUPTS_OFF=1); own=("$root/drivers/task_time.c")
fi
flags=(-mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard -std=gnu11 -Og -g3 -Wall -Wextra -Wno-unused-parameter
  -Wno-missing-field-initializers -ffunction-sections -fdata-sections -DUSE_HAL_DRIVER -DSTM32F767xx "${board[@]}"
  -I"$here/include" -I"$here" -I"$root" -I"$root/board/Core/Inc" -I"$K/include" -I"$K/CMSIS_RTOS_V2"
  -I"$K/portable/GCC/ARM_CM7/r0p1" -I"$root/board/Drivers/CMSIS/Device/ST/STM32F7xx/Include" -I"$root/board/Drivers/CMSIS/Include"
  -I"$root/board/Drivers/STM32F7xx_HAL_Driver/Inc")
kernel=("$K"/{tasks,queue,list,timers,event_groups,stream_buffer}.c "$K/CMSIS_RTOS_V2/cmsis_os2.c")
! grep -Eq 'configSUPPORT_DYNAMIC_ALLOCATION[[:space:]]+1' "$root/board/Core/Inc/FreeRTOSConfig.h" ||
  kernel+=("$K/portable/MemMang/heap_4.c")

build() { # name, more flags and sources
  local name="$1"; shift
  arm-none-eabi-gcc "${flags[@]}" "$here/mps2_an500.c" "$@" -T "$here/mps2_an500.ld" -nostartfiles -specs=nano.specs \
    -Wl,--gc-sections -Wl,--no-warn-rwx-segments -o "$out/$name.elf"
}
run() { # name: one instruction takes 32 ns of the emulated time, so every run is the same
  (cd "$out" && timeout 120 qemu-system-arm -M mps2-an500 -nographic -monitor none -serial none -icount shift=5 \
    -semihosting-config enable=on,target=native -kernel "$1.elf")
}

build rtos_log "$here/rtos_log_kernel_test.c" "${kernel[@]}" "$K/portable/GCC/ARM_CM7/r0p1/port.c" "${own[@]}" \
  "$root"/shared/diag/{timeline,task_wait,lock_wait,late_timer,interrupts_off,fpu_flags}.c \
  -Wl,--wrap=vPortEnterCritical -Wl,--wrap=vPortExitCritical
run rtos_log
# ECU: the SD logger without privileges and its crashes, on the kernel port with memory
# protection (ECU_LOGGER_CONTAINED=1).
if [[ -f "$here/logger_guard_kernel_test.c" ]]; then
  F="$root/board/Middlewares/Third_Party/FatFs/src"; P="$K/portable"
  with_logger() { # name, test, linker script, more flags: one program with the real logger and FatFs
    local name="$1" test="$2" ld="$3" dir="$out/$1.obj" src objs=(); shift 3; rm -rf "$dir"; mkdir -p "$dir"
    for src in "$here"/{mps2_an500,logger_board}.c "$here/$test" "$here/../storage/sd_card_sim.c" "${kernel[@]}" \
      "${port[@]}" "$F"/{ff,diskio,ff_gen_drv,option/syscall}.c \
      "$root"/board/FATFS/Target/{user_diskio,user_diskio_spi}.c "$root"/drivers/storage/sdcard_service.c \
      "$root"/app/logging/{logger_guard,ecu_data_logger,ecu_log_row,ecu_event_log,ecu_rtos_log,log_feed}.c \
      "$root"/shared/log/{crash_log,reg_check,run_stats}.c "$root"/drivers/ams_link/{ams,ams_power_consumer}.c \
      "$root"/app/{cli,tasks/side_task_guard}.c "$root"/shared/diag/{timeline,task_wait,lock_wait,fpu_flags,interrupts_off,chip_supply,late_timer}.c "$root"/drivers/{task_time,can_rx_queue}.c; do
      local more=(); [[ "$src" != *ecu_data_logger.c && "$src" != *sdcard_service.c ]] || more=(-DLOGGER_KERNEL_CALLS)
      objs+=("$dir/$(basename "$src").o")
      arm-none-eabi-gcc "${flags[@]}" -w -O2 -UECU_BENCH_INTERRUPTS_OFF -DCHIP_SUPPLY_HOST_TEST -DKERNEL_TEST_BOARD_MAIN \
        -DLOGGER_GUARD_SPI_BASE=0x60000000u -DLOGGER_GUARD_SPI_BYTES=0x1000000u -DLOGGER_GUARD_CS_BASE=0x20100000u \
        -DSD_SIM_BLOCKS=24576u -DSD_SIM_REAL_CLOCK -I"$here/.." -I"$root/board/FATFS/App" -I"$root/board/FATFS/Target" -I"$F" \
        "${more[@]}" "$@" -c "$src" -o "${objs[-1]}"
    done
    arm-none-eabi-gcc "${flags[@]}" "${objs[@]}" -T "$here/$ld" -nostartfiles -specs=nano.specs -u _printf_float \
      -Wl,--gc-sections -Wl,--no-warn-rwx-segments -Wl,--wrap=HAL_SPI_Transmit -Wl,--wrap=vTaskDelay \
      -Wl,--wrap=xTaskIncrementTick -Wl,--wrap=SysTick_Handler -lm -o "$out/$name.elf"
    run "$name"
  }
  # Hung side tasks, on the normal kernel port.
  port=("$P/GCC/ARM_CM7/r0p1/port.c")
  with_logger side_tasks side_task_kernel_test.c mps2_an500_card.ld

  # What the port with memory protection costs, against the normal one.
  switch_time() { # name, linker script, more flags and sources
    local name="$1" ld="$2"; shift 2
    arm-none-eabi-gcc "${flags[@]}" "$@" -UECU_BENCH_INTERRUPTS_OFF -O2 "$here"/{mps2_an500,switch_time_kernel_test}.c "${kernel[@]}" \
      "$root"/shared/diag/{timeline,fpu_flags}.c "$root"/drivers/task_time.c -T "$here/$ld" -nostartfiles -specs=nano.specs \
      -Wl,--gc-sections -Wl,--no-warn-rwx-segments -o "$out/$name.elf"
    echo "$name"; run "$name"
  }
  switch_time normal_kernel_port mps2_an500.ld "$P/GCC/ARM_CM7/r0p1/port.c"
  flags=("${flags[@]/ARM_CM7\/r0p1/ARM_CM4_MPU}")
  switch_time kernel_port_with_memory_protection mps2_an500_mpu.ld -DECU_LOGGER_CONTAINED=1 -w \
    "$P"/GCC/ARM_CM4_MPU/{port,mpu_wrappers_v2_asm}.c "$P/Common/mpu_wrappers_v2.c"
  port=("$P"/GCC/ARM_CM4_MPU/{port,mpu_wrappers_v2_asm}.c "$P/Common/mpu_wrappers_v2.c")
  guard=(logger_guard_kernel_test.c mps2_an500_mpu.ld -DECU_LOGGER_CONTAINED=1)
  with_logger logger_guard_1 "${guard[@]}" -DLOGGER_TEST_PART=1
  with_logger logger_guard_2 "${guard[@]}" -DLOGGER_TEST_PART=2
  with_logger logger_guard_many "${guard[@]}" -DLOGGER_GUARD_RESTARTS=20u
fi
echo "PASS real FreeRTOS kernel on an emulated Cortex-M7"
