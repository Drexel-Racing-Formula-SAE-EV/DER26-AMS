# Author: Mahad Faisal* (2026)
# Include from each board's host_tests Makefile. SIL links test shims only.
SIL_COMMON ?= ../../sim/sil
SIL_CC ?= arm-none-eabi-gcc
SIL_LINKER := $(SIL_COMMON)/stm32f767-ram.ld
SIL_ARM_FLAGS := -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard \
	-Os -g3 -ffunction-sections -fdata-sections -fno-tree-loop-distribute-patterns \
	-DDER26_STM32_SIL=1 -I"$(SIL_COMMON)"
SIL_LINK_FLAGS := -nostartfiles --specs=nosys.specs -T"$(SIL_LINKER)" -Wl,--gc-sections
