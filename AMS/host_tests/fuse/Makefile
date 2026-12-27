# Author: Mahad Faisal* (2026)
AMS_ROOT ?= ../..
REPO_ROOT := $(abspath $(AMS_ROOT)/..)
TOOL_DIR := $(REPO_ROOT)/sim/models/fuse_replay
CC ?= gcc
CFLAGS := -std=c11 -O2 -Wall -Wextra -Werror -pedantic \
	-Wconversion -Wsign-conversion -Wshadow -Wdouble-promotion \
	-DSTM32F767xx -DUSE_HAL_DRIVER -DAMS_HOST_TEST=1 \
	-I$(AMS_ROOT)/host_tests/include \
	-I$(AMS_ROOT) \
	-I$(AMS_ROOT)/board/Core/Inc \
	-I$(TOOL_DIR) \
	-I$(AMS_ROOT)/board/Drivers/CMSIS/Include \
	-I$(AMS_ROOT)/board/Drivers/CMSIS/Device/ST/STM32F7xx/Include \
	-I$(AMS_ROOT)/board/Drivers/STM32F7xx_HAL_Driver/Inc \
	-I$(AMS_ROOT)/board/Drivers/STM32F7xx_HAL_Driver/Inc/Legacy
SRC := fuse_oracle_test.c \
	$(TOOL_DIR)/fuse_reference_oracle.c \
	$(AMS_ROOT)/logic/current/ams_fuse_observer.c \
	$(AMS_ROOT)/logic/power_limit/ams_sop.c \
	$(AMS_ROOT)/logic/estimator/ams_estimator_lut.c
BIN := fuse_oracle_test
HEAT_SRC := fuse_heat_test.c \
	$(AMS_ROOT)/logic/current/ams_fuse_heat.c \
	$(AMS_ROOT)/logic/current/ams_fuse_observer.c \
	$(AMS_ROOT)/logic/power_limit/ams_sop.c \
	$(AMS_ROOT)/logic/estimator/ams_estimator_lut.c
HEAT_BIN := fuse_heat_test

.PHONY: all test asan clean
all: test

test:
	$(CC) $(CFLAGS) $(SRC) -lm -o $(BIN)
	./$(BIN)
	$(CC) $(CFLAGS) $(HEAT_SRC) -lm -o $(HEAT_BIN)
	./$(HEAT_BIN)
	python3 -B $(REPO_ROOT)/sim/models/fuse_heat/fit_stages.py --check

asan:
	$(CC) $(CFLAGS) -O1 -g -fsanitize=address,undefined \
		$(SRC) -lm -o $(BIN)_asan
	ASAN_OPTIONS=detect_leaks=0:halt_on_error=1 ./$(BIN)_asan
	$(CC) $(CFLAGS) -O1 -g -fsanitize=address,undefined \
		$(HEAT_SRC) -lm -o $(HEAT_BIN)_asan
	ASAN_OPTIONS=detect_leaks=0:halt_on_error=1 ./$(HEAT_BIN)_asan

clean:
	rm -f $(BIN) $(BIN)_asan $(HEAT_BIN) $(HEAT_BIN)_asan
