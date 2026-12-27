# Author: Mahad Faisal* (2026)
# DER26 AMS reusable host-side test harness
#
# Intended location:
#   <AMS repo root>/host_tests/Makefile
#
# Usage from inside host_tests:
#   make test
#   make asan
#   make analyze
#
# Usage from outside the repo:
#   make AMS_ROOT=/path/to/DER26-AMS-feature-canbus_charger test

AMS_ROOT ?= ..
REPO_ROOT ?= $(abspath $(AMS_ROOT)/..)
BUILD_DIR ?= build
CC ?= gcc
CLANG ?= clang
PYTHON ?= python3

SRC := src/ams_host_test_runner.c
BIN = $(BUILD_DIR)/ams_host_tests
UNIT_SRC := unit/ams_unit_test_runner.c
UNIT_BIN = $(BUILD_DIR)/ams_unit_tests
OWNER_SRC := production/bms_owner_test.c
OWNER_BIN = $(BUILD_DIR)/bms_owner_test
ESTIMATOR_TOPOLOGY_SRC := production/estimator_topology_test.c
ESTIMATOR_SRC := \
	$(AMS_ROOT)/logic/estimator/ams_thermal_observer.c \
	$(AMS_ROOT)/logic/estimator/ams_soc_ekf.c \
	$(AMS_ROOT)/logic/estimator/ams_estimator_lut.c

ADBMS2950_SRC := \
	$(AMS_ROOT)/drivers/pack_monitor/adbms2950.c

AIR_MONITOR_SRC := \
	$(AMS_ROOT)/logic/contactors/air_monitor.c \
	$(AMS_ROOT)/logic/current/main_fuse_monitor.c \
	$(AMS_ROOT)/logic/cells/parallel_connection_observer.c \
	$(AMS_ROOT)/logic/cells/stuck_thermistor.c

THERMISTOR_SRC := \
	$(AMS_ROOT)/logic/cells/thermistor_model.c
CANBUS_SRC := $(sort $(wildcard $(AMS_ROOT)/drivers/can/canbus*.c))
CAN_TX_SCHED_SRC := \
	$(AMS_ROOT)/drivers/can/can_tx_scheduler.c
CAN_TX_SCHED_UNIT_SRC := unit/can_tx_scheduler_unit_test.c
CAN_TX_SCHED_UNIT_BIN = $(BUILD_DIR)/can_tx_scheduler_unit_tests
FLIGHT_RECORDER_SRC := \
	$(AMS_ROOT)/app/diagnostics/ams_flight_recorder.c
FLIGHT_RECORDER_UNIT_SRC := unit/flight_recorder_test.c
FLIGHT_RECORDER_UNIT_BIN = $(BUILD_DIR)/flight_recorder_tests
RUNTIME_MANIFEST_SRC := \
	$(AMS_ROOT)/app/diagnostics/ams_runtime_manifest.c
RUNTIME_MANIFEST_UNIT_SRC := unit/runtime_manifest_test.c
RUNTIME_MANIFEST_UNIT_BIN = $(BUILD_DIR)/runtime_manifest_tests
PERF_SRC := $(AMS_ROOT)/app/diagnostics/ams_perf.c production/can_dfu_stub.c
ACCUMULATOR_SRC := $(addprefix $(AMS_ROOT)/logic/cells/,accumulator.c accumulator_stats.c accumulator_balance.c) $(AMS_ROOT)/drivers/cell_monitor_board.c
ADBMS_TASK_SRC := $(addprefix $(AMS_ROOT)/app/tasks/,adbms_task.c adbms_diagnostics.c adbms_faults.c adbms_recovery.c)
CAN_TASK_SRC := $(AMS_ROOT)/app/tasks/canbus_task.c $(sort $(wildcard $(AMS_ROOT)/app/can/*.c))
CLI_SRC := $(AMS_ROOT)/app/tasks/cli_task.c $(sort $(wildcard $(AMS_ROOT)/app/cli/*.c))
VALUES_SRC := $(AMS_ROOT)/shared/values/values.c $(AMS_ROOT)/app/diagnostics/ams_event_log.c
SYSTEM_SRC := src/rtos_log_stub.c $(PERF_SRC) $(SRC) $(CAN_TX_SCHED_SRC) $(FLIGHT_RECORDER_SRC) $(RUNTIME_MANIFEST_SRC) $(VALUES_SRC)
MEASUREMENT_SRC := \
	$(AMS_ROOT)/logic/cells/ams_measurement.c
POWER_SRC := \
	$(AMS_ROOT)/logic/cells/ams_cell_info.c \
	$(AMS_ROOT)/logic/faults/ams_problem_log.c \
	$(AMS_ROOT)/shared/log/reg_check.c \
	$(AMS_ROOT)/logic/health/ams_soh.c \
	$(AMS_ROOT)/logic/power_limit/ams_sop.c \
	$(AMS_ROOT)/logic/current/ams_fuse_observer.c \
	$(AMS_ROOT)/logic/current/ams_fuse_heat.c \
	$(AMS_ROOT)/logic/power_limit/ams_power_strategy.c \
	$(AMS_ROOT)/logic/power_limit/ams_power_state.c \
	$(AMS_ROOT)/logic/power_limit/ams_power_can.c
THERMISTOR_UNIT_SRC := unit/thermistor_model_unit_test.c
THERMISTOR_UNIT_BIN = $(BUILD_DIR)/thermistor_model_unit_tests
OBSERVER_SAFETY_UNIT_SRC := unit/observer_safety_unit_test.c
OBSERVER_SAFETY_UNIT_BIN = $(BUILD_DIR)/observer_safety_unit_tests
TEMP_ACK_DECODER_UNIT_SRC := unit/adbms_temp_ack_decoder_unit_test.c
TEMP_ACK_DECODER_UNIT_BIN = $(BUILD_DIR)/adbms_temp_ack_decoder_unit_tests
THERMISTOR_TOOL_DIR := $(REPO_ROOT)/sim/models/thermistor_model
THERMISTOR_SOURCE_CSV := $(THERMISTOR_TOOL_DIR)/source/NTC_RT_Calculation_Vishay_NTCLE350E4103FHB0.csv
THERMISTOR_COMPILED_REPORT := $(BUILD_DIR)/thermistor_compiled_validation.json
SOP_REFERENCE_DIR := $(REPO_ROOT)/sim/models/sop_reference
FUSE_REPLAY_DIR := $(REPO_ROOT)/sim/models/fuse_replay
DASHBOARD_TEST_DIR := $(REPO_ROOT)/Tools/dashboard_logger/tests

COMMON_DEFS := \
	-DSTM32F767xx \
	-DUSE_HAL_DRIVER \
	-DAMS_HOST_TEST=1

# Every source folder except vendor code and the bootloader.
FIRMWARE_SRC_DIRS = "$(AMS_ROOT)/app" "$(AMS_ROOT)/config" "$(AMS_ROOT)/drivers" "$(AMS_ROOT)/logic" \
	"$(AMS_ROOT)/shared/hw" "$(AMS_ROOT)/board/Core/Src" "$(AMS_ROOT)/board/stm32f767z.c"
FIRMWARE_INC_DIRS = "$(AMS_ROOT)/board/Core/Inc" "$(AMS_ROOT)/board/stm32f767z.h"

# standin/ comes first: PC versions of files that touch registers.
INC := \
	-Istandin \
	-Iinclude \
	-I$(AMS_ROOT) \
	-I$(AMS_ROOT)/board/Core/Inc \
	-I$(AMS_ROOT)/board/Drivers/CMSIS/Include \
	-I$(AMS_ROOT)/board/Middlewares/Third_Party/CmBacktrace \
	-I$(AMS_ROOT)/board/Drivers/CMSIS/DSP/Include \
	-I$(AMS_ROOT)/board/Drivers/CMSIS/DSP/PrivateInclude \
	-I$(AMS_ROOT)/board/Drivers/CMSIS/Device/ST/STM32F7xx/Include \
	-I$(AMS_ROOT)/board/Drivers/STM32F7xx_HAL_Driver/Inc \
	-I$(AMS_ROOT)/board/Drivers/STM32F7xx_HAL_Driver/Inc/Legacy \
	-I$(AMS_ROOT)/board/Middlewares/Third_Party/FreeRTOS/Source/include \
	-I$(AMS_ROOT)/board/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2 \
	-I$(AMS_ROOT)/board/Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM7/r0p1

WARN := \
	-Wall -Wextra \
	-Wno-unused-parameter \
	-Wno-unused-function \
	-Wno-missing-field-initializers \
	-Wno-pointer-to-int-cast \
	-Wno-int-to-pointer-cast

CFLAGS_COMMON := -std=c11 -g -O0 $(WARN) $(COMMON_DEFS) $(INC)
LDLIBS := -lm

.PHONY: help check-root check-core-root unit flight-recorder-test runtime-manifest-test bounded-io-gate can-tx-scheduler-test temp-ack-decoder-test apm-hardening-test can-logger-contract-test testday-lock-test can-load-budget can-v4-contract-gate can-irq-contract-gate rtos-fail-low-order-gate can-clock-contract-gate adbms-v05-contract-gate power-core power-metamorphic power-sensitivity power-oracle power-resources fuse-oracle fuse-replay dashboard-decoder thermistor-validate system-test observer-safety-test estimator-topology-test release-identity-gate static-allocation-gate state-ownership-gate ci asan ubsan clang-analyze clean make-build-dir

help:
	@echo "make ci             everything GitHub runs, except the memory checkers"
	@echo "make charge-only-ci the self-contained part, also run under asan and ubsan"
	@echo "make system-test    the main runner, in the charger and ECU bench builds"
	@echo "make ams-fault-rig  the real car firmware against simulated chips, all scenarios"
	@echo "make asan ubsan     memory and undefined-behaviour checkers"
	@echo "make clang-analyze  search the firmware sources for memory errors"
	@echo "Single tests are the other targets of this file."

check-root:
	@test -d "$(AMS_ROOT)/board/Core/Inc" || (echo "ERROR: AMS_ROOT does not point to AMS repo root: $(AMS_ROOT)"; exit 2)
	@test -f "$(AMS_ROOT)/app/tasks/canbus_task.c" || (echo "ERROR: missing app/tasks/canbus_task.c under AMS_ROOT"; exit 2)
	@test -f "$(AMS_ROOT)/logic/cells/accumulator.c" || (echo "ERROR: missing logic/cells/accumulator.c under AMS_ROOT"; exit 2)
	@test -f "$(AMS_ROOT)/logic/estimator/ams_soc_ekf.c" || (echo "ERROR: missing logic/estimator/ams_soc_ekf.c under AMS_ROOT"; exit 2)
	@test -f "$(AMS_ROOT)/logic/estimator/ams_estimator_lut.c" || (echo "ERROR: missing logic/estimator/ams_estimator_lut.c under AMS_ROOT"; exit 2)
	@test -f "$(AMS_ROOT)/logic/cells/thermistor_model.c" || (echo "ERROR: missing thermistor_model.c under AMS_ROOT"; exit 2)
	@test -f "$(THERMISTOR_TOOL_DIR)/validate_compiled_model.py" || (echo "ERROR: missing thermistor compiled-model validator"; exit 2)
	@test -f "$(THERMISTOR_SOURCE_CSV)" || (echo "ERROR: missing Vishay thermistor source CSV"; exit 2)
	@test -f "$(SOP_REFERENCE_DIR)/model.py" || (echo "ERROR: missing independent SoP oracle"; exit 2)
	@test -f "$(FUSE_REPLAY_DIR)/fuse_reference_oracle.c" || (echo "ERROR: missing independent fuse oracle"; exit 2)
	@test -f "$(DASHBOARD_TEST_DIR)/decoder_smoke_test.c" || (echo "ERROR: missing dashboard decoder tests"; exit 2)

# Lightweight repo check for focused driver work.  Unlike check-root, this
# does not require external thermistor/SoP/dashboard validation assets that
# are not part of every firmware-only archive.
check-core-root:
	@test -d "$(AMS_ROOT)/board/Core/Inc" || (echo "ERROR: AMS_ROOT does not point to AMS repo root: $(AMS_ROOT)"; exit 2)
	@test -f "$(AMS_ROOT)/drivers/pack_monitor/adbms2950.c" || (echo "ERROR: missing ADBMS2950B driver under AMS_ROOT"; exit 2)
	@test -f "$(AMS_ROOT)/drivers/pack_monitor/adbms2950.h" || (echo "ERROR: missing ADBMS2950B header under AMS_ROOT"; exit 2)


build:
	mkdir -p $(BUILD_DIR)
make-build-dir:
	@mkdir -p "$(BUILD_DIR)"


unit: CFLAGS_COMMON += -DAMS_HW_BRINGUP=0
unit: check-core-root make-build-dir
	$(CC) $(CFLAGS_COMMON) $(UNIT_SRC) unit/host_clock_stubs.c $(ESTIMATOR_SRC) $(ADBMS2950_SRC) $(AIR_MONITOR_SRC) $(THERMISTOR_SRC) -o $(UNIT_BIN) $(LDLIBS)
	$(UNIT_BIN)
	$(CC) $(CFLAGS_COMMON) $(THERMISTOR_UNIT_SRC) $(THERMISTOR_SRC) -o $(THERMISTOR_UNIT_BIN) $(LDLIBS)
	$(THERMISTOR_UNIT_BIN)


flight-recorder-test: check-core-root make-build-dir
	$(CC) $(CFLAGS_COMMON) -Werror $(FLIGHT_RECORDER_UNIT_SRC) $(FLIGHT_RECORDER_SRC) \
		-o "$(FLIGHT_RECORDER_UNIT_BIN)" $(LDLIBS)
	"$(FLIGHT_RECORDER_UNIT_BIN)"

runtime-manifest-test: check-core-root make-build-dir
	$(CC) $(CFLAGS_COMMON) -Werror $(RUNTIME_MANIFEST_UNIT_SRC) $(RUNTIME_MANIFEST_SRC) $(FLIGHT_RECORDER_SRC) \
		-o "$(RUNTIME_MANIFEST_UNIT_BIN)" $(LDLIBS)
	"$(RUNTIME_MANIFEST_UNIT_BIN)"



bounded-io-gate: check-core-root
	$(PYTHON) tools/check_bounded_io.py

can-tx-scheduler-test: check-core-root make-build-dir
	$(CC) $(CFLAGS_COMMON) -Werror $(CAN_TX_SCHED_UNIT_SRC) $(CAN_TX_SCHED_SRC) \
		-o "$(CAN_TX_SCHED_UNIT_BIN)" $(LDLIBS)
	"$(CAN_TX_SCHED_UNIT_BIN)"

.PHONY: can-tx-regression-test
can-tx-regression-test: check-core-root make-build-dir
	$(CC) $(CFLAGS_COMMON) -Werror -ffunction-sections -fdata-sections \
		unit/can_tx_regression_test.c $(CAN_TX_SCHED_SRC) \
		-Wl,--gc-sections -o "$(BUILD_DIR)/can_tx_regression_tests" $(LDLIBS)
	"$(BUILD_DIR)/can_tx_regression_tests"

temp-ack-decoder-test: check-core-root make-build-dir
	$(CC) $(CFLAGS_COMMON) -Werror $(TEMP_ACK_DECODER_UNIT_SRC) \
		-o "$(TEMP_ACK_DECODER_UNIT_BIN)" $(LDLIBS)
	"$(TEMP_ACK_DECODER_UNIT_BIN)"

apm-hardening-test: check-core-root make-build-dir
	$(CC) $(CFLAGS_COMMON) -Werror unit/apm_link_clock.c \
		-DAMS_HOST_ONLY_ADBMS2950_HARDENING_TEST=1 \
		$(UNIT_SRC) $(ESTIMATOR_SRC) $(ADBMS2950_SRC) $(AIR_MONITOR_SRC) $(THERMISTOR_SRC) \
		-o "$(BUILD_DIR)/adbms2950_hardening_tests" $(LDLIBS)
	"$(BUILD_DIR)/adbms2950_hardening_tests"



can-logger-contract-test: check-core-root make-build-dir
	$(CC) $(CFLAGS_COMMON) -Werror -DAMS_BUILD_PROFILE=4 -DAMS_ECU_CAN_BENCH=1 \
		-DAMS_HOST_ONLY_CAN_LOGGER_TEST=1 \
		$(SYSTEM_SRC) $(AIR_MONITOR_SRC) $(THERMISTOR_SRC) $(POWER_SRC) \
		-o "$(BUILD_DIR)/can_logger_contract_tests" $(LDLIBS)
	"$(BUILD_DIR)/can_logger_contract_tests"


testday-lock-test: check-core-root make-build-dir
	$(CC) $(CFLAGS_COMMON) -Werror \
		-DAMS_BUILD_PROFILE=4 -DAMS_HOST_TESTDAY_LOCK_TEST=1 \
		-DNSMBS=4 -DACCUMULATOR_PHYSICAL_CHAIN_COUNT=4 -DAMS_ENABLE_APM_2950=0 \
		$(SYSTEM_SRC) $(AIR_MONITOR_SRC) $(THERMISTOR_SRC) $(POWER_SRC) \
		-o "$(BUILD_DIR)/testday_lock_tests" $(LDLIBS)
	"$(BUILD_DIR)/testday_lock_tests"
	$(CC) $(CFLAGS_COMMON) -Werror -ffunction-sections -fdata-sections \
		-DAMS_BUILD_PROFILE=4 -DNSMBS=4 -DACCUMULATOR_PHYSICAL_CHAIN_COUNT=4 \
		-DAMS_ENABLE_APM_2950=0 \
		$(AMS_ROOT)/app/app.c src/rtos_log_stub.c $(MEASUREMENT_SRC) $(POWER_SRC) \
		$(ESTIMATOR_SRC) $(PERF_SRC) $(OWNER_SRC) -Wl,--gc-sections \
		-o "$(BUILD_DIR)/testday_bms_writer_lock" $(LDLIBS)
	"$(BUILD_DIR)/testday_bms_writer_lock"
	@grep -q 'AMS_PROFILE_BALANCE_RUNTIME_AUTHORITY_ALLOWED' \
		$(ADBMS_TASK_SRC)
	@echo "PASS TESTDAY final BMS writer and balancing application are compile-locked"



# Firmware-only ADBMS2950B gate.  This intentionally avoids check-root because
# release ZIPs do not always include the sibling thermistor/SoP/dashboard
# oracle repositories required by the full program CI target.


power-core: check-root
	$(MAKE) -C sop test

power-metamorphic: check-root
	$(MAKE) -C sop metamorphic

# Useful when changing limits/model calibration; not a pass/fail CI target.
power-sensitivity: check-root
	$(MAKE) -C sop sensitivity

power-oracle: check-root
	PYTHONDONTWRITEBYTECODE=1 $(PYTHON) -m unittest discover -v \
		-s "$(SOP_REFERENCE_DIR)/tests"



charge-only-ci: fuse-oracle
fuse-oracle: check-root
	$(MAKE) -C fuse clean test
	$(MAKE) -C "$(FUSE_REPLAY_DIR)" clean all smoke-ci

# Characterization only: builds the replay tool, regenerates deterministic
# traces, and writes the policy sweep.  It is intentionally not a CI gate.
fuse-replay: check-root
	$(MAKE) -C "$(FUSE_REPLAY_DIR)" clean all traces policy-sweep

power-resources: check-root
	$(MAKE) -C sop clean benchmark stack-report
	@mkdir -p "$(BUILD_DIR)/power-resources"
	$(CC) $(CFLAGS_COMMON) -O2 -fstack-usage -DAMS_BUILD_PROFILE=4 -c \
		"$(AMS_ROOT)/app/tasks/estimator_task.c" \
		-o "$(BUILD_DIR)/power-resources/estimator_task.o"
	@cat "$(BUILD_DIR)/power-resources/estimator_task.su"

dashboard-decoder: check-root
	$(MAKE) -C "$(DASHBOARD_TEST_DIR)" clean test syntax

thermistor-validate: check-root make-build-dir
	$(PYTHON) "$(THERMISTOR_TOOL_DIR)/validate_compiled_model.py" \
		--repo "$(REPO_ROOT)" \
		--csv "$(THERMISTOR_SOURCE_CSV)" \
		--output "$(THERMISTOR_COMPILED_REPORT)" \
		--cc "$(CC)"

# Normal run: catches logic regressions and compile/link problems.




static-allocation-gate: check-core-root
	@task_sources="$$(find "$(AMS_ROOT)/app/tasks" -maxdepth 1 -name '*_task.c' -type f)"; \
	if grep -nE '(^|[^A-Za-z0-9_])xTaskCreate[[:space:]]*\(' $$task_sources; then \
		echo "ERROR: dynamic application task creation is not permitted"; exit 1; \
	fi; \
	count="$$(grep -hE '(^|[^A-Za-z0-9_])xTaskCreateStatic[[:space:]]*\(' $$task_sources | wc -l)"; \
	test "$$count" -eq 9 || \
		(echo "ERROR: expected 9 static application tasks, found $$count"; exit 1)
	@if $(CC) $(CFLAGS_COMMON) -E "$(AMS_ROOT)/board/Core/Src/main.c" | \
		grep -qE 'defaultTaskHandle[[:space:]]*=[[:space:]]*osThreadNew'; then \
		echo "ERROR: Cube defaultTask is compiled and would allocate dynamically"; \
		exit 1; \
	fi
	@grep -q 'configSUPPORT_STATIC_ALLOCATION[[:space:]]*1' \
		"$(AMS_ROOT)/board/Core/Inc/FreeRTOSConfig.h"
	@grep -q 'configKERNEL_PROVIDED_STATIC_MEMORY[[:space:]]*1' \
		"$(AMS_ROOT)/board/Core/Inc/FreeRTOSConfig.h"
	@grep -q 'void vApplicationGetIdleTaskMemory' \
		"$(AMS_ROOT)/board/Middlewares/Third_Party/FreeRTOS/Source/tasks.c"
	@grep -q 'void vApplicationGetTimerTaskMemory' \
		"$(AMS_ROOT)/board/Middlewares/Third_Party/FreeRTOS/Source/tasks.c"
	@grep -q 'xQueueCreateStatic' \
		"$(AMS_ROOT)/board/Middlewares/Third_Party/FreeRTOS/Source/timers.c"
	@grep -q 'cb_mem = &adbms_spi_mutex_cb' "$(AMS_ROOT)/app/app.c"
	@grep -q 'cb_mem = &current_window_mutex_cb' "$(AMS_ROOT)/app/app.c"
	@echo "PASS application, idle, timer-task, timer-queue, ADBMS and current-window static-allocation gate"

state-ownership-gate: check-core-root
	@if grep -R -nE '(data->state|app\.state)[[:space:]]*=[^=]' \
		$(FIRMWARE_SRC_DIRS) $(FIRMWARE_INC_DIRS) | \
		grep -v "$(AMS_ROOT)/app/app.c:" | \
		grep -v "$(AMS_ROOT)/app/app.h:"; then \
		echo "ERROR: application state write exists outside app initialization/transition boundary"; \
		exit 1; \
	fi
	@if grep -R -nE 'HAL_CAN_(Start|Stop|ActivateNotification|DeactivateNotification|ConfigFilter)' \
		$(FIRMWARE_SRC_DIRS) | \
		grep -vE "$(AMS_ROOT)/drivers/can/canbus(_errors|_tx)?.c:"; then \
		echo "ERROR: CAN control HAL call exists outside CAN service"; \
		exit 1; \
	fi
	@grep -q 'ams_state_transition_begin' "$(AMS_ROOT)/app/tasks/error_task.c"
	@grep -q 'ams_state_transition_begin' $(CLI_SRC)
	@echo "PASS centralized state writers and CAN control ownership gate"



.PHONY: freertos-provenance-gate contract-check-tests
freertos-provenance-gate: check-core-root
	$(PYTHON) "$(AMS_ROOT)/host_tests/tools/check_freertos_provenance.py"


# Dedicated final-ring ADBMS2950 gate.  The unit binary links the real driver;
# the system binary exercises topology ownership, advisory fault behavior and
# the CLI through the deterministic SIL transport.








# The CI tests again, stopping at the first memory error or undefined operation.
SANITIZE := -fno-sanitize-recover=all -fno-omit-frame-pointer
asan: check-core-root
	ASAN_OPTIONS=detect_leaks=0:halt_on_error=1 $(MAKE) BUILD_DIR="$(BUILD_DIR)/asan" \
		CC="$(CC) -fsanitize=address,undefined $(SANITIZE)" unit charge-only-ci
	$(MAKE) -C sop clean topology-guard-asan metamorphic-asan

ubsan: check-core-root
	$(MAKE) BUILD_DIR="$(BUILD_DIR)/ubsan" CC="$(CC) -fsanitize=undefined $(SANITIZE)" unit charge-only-ci

# GCC static analyzer. Useful for null/bounds/uninitialized regressions.


# All firmware sources; a value that is stored and never read is not an error. Clang 21
# also reports every access to a register of the chip. Older versions do not know that
# check and refuse its name.
CLANG_REGISTERS_OK = $(shell echo 'int x;' | $(CLANG) --analyze -x c - -o /dev/null \
	-Xclang -analyzer-disable-checker=core.FixedAddressDereference 2>/dev/null && \
	echo -Xclang -analyzer-disable-checker=core.FixedAddressDereference)
clang-analyze: check-core-root
	find $(FIRMWARE_SRC_DIRS) -name '*.c' ! -path '*/board/Core/Src/*' -print0 | \
		xargs -0 -n 1 $(CLANG) $(CFLAGS_COMMON) -std=gnu11 -w -DAMS_BUILD_PROFILE=4 -DAMS_HW_BRINGUP=0 \
		--analyze --analyzer-output text -Xclang -analyzer-werror -Xclang -analyzer-disable-checker=deadcode $(CLANG_REGISTERS_OK) -o /dev/null


can-v4-contract-gate: check-core-root
	$(PYTHON) tools/check_can_v4_contract.py

can-irq-contract-gate: check-core-root
	$(PYTHON) tools/check_can_irq_contract.py

rtos-fail-low-order-gate: check-core-root
	$(PYTHON) tools/check_rtos_fail_low_order.py

can-clock-contract-gate: check-core-root
	$(PYTHON) tools/check_can_clock_contract.py

adbms-v05-contract-gate: check-core-root
	$(PYTHON) tools/check_adbms_v05_contract.py


can-load-budget: check-core-root
	$(PYTHON) tools/check_can_load_budget.py




clean:
	rm -rf $(BUILD_DIR) "$(AMS_ROOT)/build"
	$(MAKE) -C sop clean
	@if [ -d "$(DASHBOARD_TEST_DIR)" ]; then $(MAKE) -C "$(DASHBOARD_TEST_DIR)" clean; fi

.PHONY: measurement-integrity-test
measurement-integrity-test: check-core-root make-build-dir
	$(CC) $(CFLAGS_COMMON) -Werror -ffunction-sections -fdata-sections -DNSMBS=4 \
		unit/measurement_integrity_test.c $(MEASUREMENT_SRC) \
		$(AMS_ROOT)/logic/power_limit/ams_sop.c \
		$(AMS_ROOT)/logic/health/ams_soh.c \
		$(AMS_ROOT)/logic/estimator/ams_estimator_lut.c \
		-Wl,--gc-sections -o "$(BUILD_DIR)/measurement_integrity_tests" $(LDLIBS)
	"$(BUILD_DIR)/measurement_integrity_tests"

.PHONY: current-window-test
charge-only-ci: current-stream-test
.PHONY: current-stream-test
current-stream-test: check-core-root make-build-dir
	$(CC) $(CFLAGS_COMMON) -Werror -DAMS_BUILD_PROFILE=4 \
		unit/current_stream_test.c $(AMS_ROOT)/drivers/current_stream.c -o "$(BUILD_DIR)/current_stream_test" $(LDLIBS)
	"$(BUILD_DIR)/current_stream_test"

charge-only-ci: noise-spectrum-test
.PHONY: noise-spectrum-test
CMSIS_DSP := $(AMS_ROOT)/board/Drivers/CMSIS/DSP
noise-spectrum-test: check-core-root make-build-dir
	$(CC) $(CFLAGS_COMMON) -O2 -D__GNUC_PYTHON__ -DAMS_BUILD_PROFILE=4 \
		-ffunction-sections -fdata-sections unit/noise_spectrum_test.c $(AMS_ROOT)/logic/current/noise_spectrum.c \
		$(wildcard $(CMSIS_DSP)/Source/*.c) -Wl,--gc-sections -o "$(BUILD_DIR)/noise_spectrum_test" $(LDLIBS)
	"$(BUILD_DIR)/noise_spectrum_test"

# Random CAN frames into the message readers, with both checkers: the messages of
# the car and of the charger. About 20 s in all.
charge-only-ci: can-fuzz-test
.PHONY: can-fuzz-test
CAN_FUZZ_SECONDS ?= 9
CAN_FUZZ = $(CC) $(CFLAGS_COMMON) -O1 -fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer \
	-ffunction-sections -fdata-sections -DAMS_CAN_BOOT=1 -DAMS_ENABLE_CLI=1 -I$(AMS_ROOT)/shared/boot \
	unit/can_fuzz_test.c \
	$(CAN_TX_SCHED_SRC) $(AMS_ROOT)/logic/power_limit/ams_power_strategy.c \
	$(AMS_ROOT)/logic/power_limit/ams_power_can.c -Wl,--gc-sections
can-fuzz-test: check-core-root make-build-dir
	$(CAN_FUZZ) -DAMS_BUILD_PROFILE=4 -DAMS_ECU_CAN_BENCH=1 -DAMS_HOST_VEHICLE_VARIANT_TEST=1 -o "$(BUILD_DIR)/can_fuzz_car" $(LDLIBS)
	$(CAN_FUZZ) -DAMS_BUILD_PROFILE=4 -o "$(BUILD_DIR)/can_fuzz_charger" $(LDLIBS)
	for t in car charger; do ASAN_OPTIONS=detect_leaks=0 "$(BUILD_DIR)/can_fuzz_$$t" 1 $(CAN_FUZZ_SECONDS) || exit 1; done

# can/messages.toml against the sender of the AMS
charge-only-ci: can-messages-test
.PHONY: can-messages-test
can-messages-test: check-core-root make-build-dir
	$(CC) $(CFLAGS_COMMON) -O2 -DAMS_BUILD_PROFILE=4 -DAMS_ECU_CAN_BENCH=1 -DAMS_HOST_VEHICLE_VARIANT_TEST=1 \
		-ffunction-sections -fdata-sections unit/can_messages_test.c $(AMS_ROOT)/app/can/can_ecu_frames.c \
		$(AMS_ROOT)/app/can/can_frames_common.c $(AMS_ROOT)/logic/power_limit/ams_power_strategy.c \
		$(AMS_ROOT)/logic/power_limit/ams_power_can.c -Wl,--gc-sections -o "$(BUILD_DIR)/can_messages_test" $(LDLIBS)
	"$(BUILD_DIR)/can_messages_test"

charge-only-ci: current-window-test
current-window-test: check-core-root make-build-dir
	$(CC) $(CFLAGS_COMMON) -DAMS_BUILD_PROFILE=4 -ffunction-sections -fdata-sections \
		unit/current_window_test.c $(MEASUREMENT_SRC) \
		-Wl,--gc-sections -o "$(BUILD_DIR)/current_window_tests" $(LDLIBS)
	"$(BUILD_DIR)/current_window_tests"
	$(CC) $(CFLAGS_COMMON) -DAMS_BUILD_PROFILE=4 -DAMS_CURRENT_STREAM=1 -ffunction-sections -fdata-sections \
		unit/current_window_test.c $(MEASUREMENT_SRC) \
		-Wl,--gc-sections -o "$(BUILD_DIR)/current_window_stream_tests" $(LDLIBS)
	"$(BUILD_DIR)/current_window_stream_tests"

.PHONY: adbms-post-sequence-test
adbms-post-sequence-test: check-core-root
	python3 tools/test_adbms_post_sequence.py

.PHONY: task-schedule-test
task-schedule-test: check-core-root make-build-dir
	$(CC) $(CFLAGS_COMMON) -Werror unit/task_schedule_test.c -o "$(BUILD_DIR)/task_schedule_tests"
	"$(BUILD_DIR)/task_schedule_tests"

testday-cell-policy-test: check-core-root make-build-dir
	$(CC) $(CFLAGS_COMMON) -Werror \
		-DAMS_BUILD_PROFILE=4 -DAMS_HOST_TESTDAY_CELL_POLICY_TEST=1 \
		-DNSMBS=4 -DACCUMULATOR_PHYSICAL_CHAIN_COUNT=4 -DAMS_ENABLE_APM_2950=0 \
		$(SYSTEM_SRC) $(AIR_MONITOR_SRC) $(THERMISTOR_SRC) $(POWER_SRC) \
		-o "$(BUILD_DIR)/testday_cell_policy_tests" $(LDLIBS)
	"$(BUILD_DIR)/testday_cell_policy_tests"

.PHONY: testday-hardware-map-gate
testday-hardware-map-gate: check-core-root
	$(PYTHON) tools/check_testday_hardware_map.py
	$(CC) $(CFLAGS_COMMON) -Werror -DAMS_BUILD_PROFILE=4 \
		-fsyntax-only $(CLI_SRC) $(AMS_ROOT)/app/board.c

.PHONY: adbms-wake-policy-test
.PHONY: cli-async-test
cli-async-test: | make-build-dir
	$(CC) $(CFLAGS_COMMON) -Werror -DAMS_BUILD_PROFILE=4 -ffunction-sections -fdata-sections \
		production/cli_async_test.c $(PERF_SRC) -Wl,--gc-sections -o "$(BUILD_DIR)/cli_async_test" $(LDLIBS)
	"$(BUILD_DIR)/cli_async_test"
.PHONY: ekf-refinement-test
ekf-refinement-test: | make-build-dir
	$(CC) $(CFLAGS_COMMON) -O2 -Werror -DAMS_BUILD_PROFILE=4 \
		production/ekf_refinement_test.c $(AMS_ROOT)/logic/estimator/ams_estimator_lut.c \
		-o "$(BUILD_DIR)/ekf_refinement_test" $(LDLIBS)
	"$(BUILD_DIR)/ekf_refinement_test"

.PHONY: charger-only-test
charger-only-test: check-core-root make-build-dir
	$(CC) $(CFLAGS_COMMON) -Werror -DAMS_BUILD_PROFILE=4 -DAMS_HOST_CHARGER_ONLY_TEST=1 \
		$(SYSTEM_SRC) $(AIR_MONITOR_SRC) $(THERMISTOR_SRC) $(POWER_SRC) \
		-o "$(BUILD_DIR)/charger_only_tests" $(LDLIBS)
	"$(BUILD_DIR)/charger_only_tests"
	$(CC) $(CFLAGS_COMMON) -Werror -fsyntax-only \
		$(CLI_SRC) $(AMS_ROOT)/app/tasks/error_task.c \
		$(CAN_TASK_SRC) $(AMS_ROOT)/board/Core/Src/main.c
	$(PYTHON) tools/check_charger_project.py

.PHONY: ssa-diagnostics-test charge-review-test
ssa-diagnostics-test: check-core-root make-build-dir
	$(CC) $(CFLAGS_COMMON) -Werror -DAMS_BUILD_PROFILE=6 -DAMS_HOST_SSA_DIAGNOSTICS_TEST=1 \
		$(SYSTEM_SRC) $(AIR_MONITOR_SRC) $(THERMISTOR_SRC) $(POWER_SRC) \
		-o "$(BUILD_DIR)/ssa_diagnostics_tests" $(LDLIBS)
	"$(BUILD_DIR)/ssa_diagnostics_tests"

charge-review-test: check-core-root make-build-dir
	$(CC) $(CFLAGS_COMMON) -Werror -DAMS_BUILD_PROFILE=6 -DAMS_HOST_CHARGE_REVIEW_TEST=1 -DAMS_CHARGE_REQUIRE_OPEN_WIRE=1 \
		$(SYSTEM_SRC) $(AIR_MONITOR_SRC) $(THERMISTOR_SRC) $(POWER_SRC) \
		-o "$(BUILD_DIR)/charge_review_tests" $(LDLIBS)
	"$(BUILD_DIR)/charge_review_tests"
	$(CC) $(CFLAGS_COMMON) -Werror -DAMS_BUILD_PROFILE=6 -fsyntax-only \
		$(AMS_ROOT)/app/app.c src/rtos_log_stub.c $(CLI_SRC) \
		$(AMS_ROOT)/app/tasks/error_task.c $(CAN_TASK_SRC) \
		$(CANBUS_SRC) $(AMS_ROOT)/board/Core/Src/main.c
	$(CC) $(CFLAGS_COMMON) -Werror -ffunction-sections -fdata-sections \
		-DAMS_BUILD_PROFILE=6 -DNSMBS=4 -DACCUMULATOR_PHYSICAL_CHAIN_COUNT=4 \
		-DAMS_ENABLE_APM_2950=0 \
		$(AMS_ROOT)/app/app.c src/rtos_log_stub.c $(AMS_ROOT)/logic/cells/ams_measurement.c \
		$(AMS_ROOT)/logic/health/ams_soh.c $(AMS_ROOT)/logic/power_limit/ams_sop.c \
		$(AMS_ROOT)/logic/current/ams_fuse_observer.c $(AMS_ROOT)/logic/current/ams_fuse_heat.c $(AMS_ROOT)/logic/power_limit/ams_power_strategy.c \
		$(AMS_ROOT)/logic/power_limit/ams_power_state.c $(AMS_ROOT)/logic/power_limit/ams_power_can.c \
		$(AMS_ROOT)/logic/estimator/ams_soc_ekf.c $(AMS_ROOT)/logic/estimator/ams_estimator_lut.c \
		$(AMS_ROOT)/logic/estimator/ams_thermal_observer.c $(PERF_SRC) production/bms_owner_test.c -Wl,--gc-sections \
		-o "$(BUILD_DIR)/charge_review_bms_owner" $(LDLIBS)
	"$(BUILD_DIR)/charge_review_bms_owner"

# The bytes to the cell chips, their order and their timing against cell_monitor/recordings.
.PHONY: cell-recordings
cell-recordings: check-core-root
	bash cell_monitor/run.sh

.PHONY: ams-fault-rig
ams-fault-rig: | make-build-dir
	bash rig/build.sh "$(BUILD_DIR)/ams_rig"
	$(PYTHON) rig/run_rig.py "$(BUILD_DIR)/ams_rig" 400
	RIG_BUILD=drive bash rig/build.sh "$(BUILD_DIR)/ams_rig_drive"
	$(PYTHON) rig/run_rig.py "$(BUILD_DIR)/ams_rig_drive" 400
	RIG_BUILD=first bash rig/build.sh "$(BUILD_DIR)/ams_rig_first"
	$(PYTHON) rig/run_rig.py "$(BUILD_DIR)/ams_rig_first" 400
	RIG_RELAXED=1 bash rig/build.sh "$(BUILD_DIR)/ams_rig_relaxed"
	$(PYTHON) rig/run_rig.py "$(BUILD_DIR)/ams_rig_relaxed" 400
	RIG_RELAXED=1 RIG_DEFS="-DAMS_CURRENT_STREAM=1 -DAMS_RACE_ENERGY=1" bash rig/build.sh "$(BUILD_DIR)/ams_rig_stream"
	$(PYTHON) rig/run_rig.py "$(BUILD_DIR)/ams_rig_stream" 400
	RIG_RELAXED=1 RIG_BUILD=first bash rig/build.sh "$(BUILD_DIR)/ams_rig_first_relaxed"
	$(PYTHON) rig/run_rig.py "$(BUILD_DIR)/ams_rig_first_relaxed" 400

# The 60S car profiles: what the driving build shares with wheels-up and what not,
# and that the driving build is locked until every flag is proven.
CAR_60S := -std=gnu11 -Wall -Werror -fsyntax-only -I$(AMS_ROOT) -DAMS_BUILD_PROFILE=3 -DDER26_CAN_BITRATE_KBPS=1000 -DAMS_BUILD_GIT_COMMIT=\"test\" \
	$(foreach v,ID=2 CAPTURE_TIME_S=1 ZERO_OFFSET_50A_MA=0 ZERO_OFFSET_800A_MA=0 ADC_VREF_UV=1 SUPPLY_UV=1 TEMP_DECI_C=1 UNCERTAINTY_50A_MA=1 UNCERTAINTY_800A_MA=1,-DAMS_DHAB_CAL_$(v))
CAR_60S_FLAGS := AMS_IWDG_TARGET_VALIDATED AMS_CURRENT_POLARITY_VALIDATED AMS_CURRENT_CALIBRATION_VALIDATED \
	AMS_SOP_MODEL_VALIDATED AMS_SOP_CALIBRATION_VALIDATED AMS_TEMP_PULLUPS_TARGET_VALIDATED AMS_TEMP_THRESHOLDS_VALIDATED \
	AMS_FUSE_MODEL_VALIDATED AMS_FUSE_LOW_CURRENT_EXTRAPOLATION_VALIDATED AMS_VEHICLE_PROFILE_REVIEWED \
	AMS_CAN_VEHICLE_CONTRACT_VALIDATED AMS_SOP_CAN_CONTRACT_VALIDATED AMS_MISSION_CAN_CONTRACT_VALIDATED AMS_C_ONLY_MVP_RELEASE_REVIEWED
DRIVE_60S := $(CAR_60S) -DAMS_DRIVE_60S=1 -DAMS_CURRENT_CALIBRATION_REVISION=\"test\"
DRIVE_60S_FLAGS := $(CAR_60S_FLAGS) AMS_IMD_SHUTDOWN_VALIDATED
FIRST_DRIVE = $(DRIVE_60S) $(patsubst %,-D%=1,$(filter-out AMS_FUSE_%,$(DRIVE_60S_FLAGS)) AMS_FUSE_FIRST_DRIVE_REVIEWED)
.PHONY: drive-60s-test
charge-only-ci: drive-60s-test
drive-60s-test:
	@$(CC) $(CAR_60S) -DAMS_WHEELS_UP_60S=1 -DAMS_IMD_TARGET_VALIDATED=1 $(CAR_60S_FLAGS:%=-D%=1) production/drive_60s_profile_test.c
	@$(CC) $(DRIVE_60S) $(DRIVE_60S_FLAGS:%=-D%=1) production/drive_60s_profile_test.c
	@$(CC) $(DRIVE_60S) $(DRIVE_60S_FLAGS:%=-D%=1) -DAMS_DRIVE_60S_TEST=1 production/drive_60s_profile_test.c
	@$(CC) $(DRIVE_60S) $(DRIVE_60S_FLAGS:%=-D%=1) -DAMS_DRIVE_60S_TEST=1 -D__arm__ production/drive_60s_profile_test.c
	@$(CC) $(FIRST_DRIVE) production/drive_60s_profile_test.c
	@$(CC) $(FIRST_DRIVE) -DAMS_DRIVE_60S_TEST=1 -D__arm__ production/drive_60s_profile_test.c
	@! $(CC) $(DRIVE_60S) $(DRIVE_60S_FLAGS:%=-D%=1) -DAMS_FUSE_FIRST_DRIVE_REVIEWED=1 production/drive_60s_profile_test.c 2>/dev/null || \
		{ echo "ERROR: first drive accepted next to both fuse flags"; exit 1; }
	@! $(CC) $(CAR_60S) -DAMS_WHEELS_UP_60S=1 -DAMS_IMD_TARGET_VALIDATED=1 $(patsubst %,-D%=1,$(filter-out AMS_FUSE_%,$(CAR_60S_FLAGS))) \
		-DAMS_FUSE_FIRST_DRIVE_REVIEWED=1 production/drive_60s_profile_test.c 2>/dev/null || \
		{ echo "ERROR: first drive accepted outside the driving build"; exit 1; }
	@for flag in $(filter-out AMS_FUSE_%,$(DRIVE_60S_FLAGS)); do \
		! $(CC) $(FIRST_DRIVE) -U$$flag production/drive_60s_profile_test.c 2>/dev/null || \
			{ echo "ERROR: the first-drive build compiles without $$flag"; exit 1; }; \
	done
	@for flag in $(DRIVE_60S_FLAGS); do \
		! $(CC) $(DRIVE_60S) $(DRIVE_60S_FLAGS:%=-D%=1) -U$$flag production/drive_60s_profile_test.c 2>/dev/null || \
			{ echo "ERROR: the driving build compiles without $$flag"; exit 1; }; \
		grep -q "^$$flag=0$$" $(REPO_ROOT)/ci/ams/presets/drive-60s.env || \
			echo "note: $$flag is set in the driving preset"; \
	done
	@! $(CC) $(DRIVE_60S) $(DRIVE_60S_FLAGS:%=-D%=1) -DAMS_ENABLE_CLI=1 -DAMS_ENABLE_SERVICE_CLI=1 production/drive_60s_profile_test.c 2>/dev/null || \
		{ echo "ERROR: the driving build accepts the service CLI"; exit 1; }
	@! $(CC) $(DRIVE_60S) $(DRIVE_60S_FLAGS:%=-D%=1) -DAMS_ENABLE_AUTO_C_OPEN_WIRE=1 -DAMS_C_OPEN_WIRE_TARGET_VALIDATED=1 production/drive_60s_profile_test.c 2>/dev/null || \
		{ echo "ERROR: the driving build accepts the automatic open-wire check"; exit 1; }
	@echo "PASS 60S driving profile: settings, and locked on each of $(words $(DRIVE_60S_FLAGS)) flags"

.PHONY: race-budget-test
charge-only-ci: race-budget-test
race-budget-test:
	$(PYTHON) "$(REPO_ROOT)/Tools/race_budget/test_race_budget.py"

# SD card log replay (Tools/log_replay) on a log recorded from the rig.
.PHONY: power-hold-test
charge-only-ci: power-hold-test
power-hold-test: | make-build-dir
	$(CC) $(CFLAGS_COMMON) -Werror -DAMS_BUILD_PROFILE=4 -DNSMBS=4 -DACCUMULATOR_PHYSICAL_CHAIN_COUNT=4 -DAMS_ENABLE_APM_2950=0 \
		-ffunction-sections -fdata-sections unit/power_hold_test.c $(POWER_SRC) $(MEASUREMENT_SRC) $(ESTIMATOR_SRC) \
		-Wl,--gc-sections -o "$(BUILD_DIR)/power_hold_test" $(LDLIBS)
	"$(BUILD_DIR)/power_hold_test"

.PHONY: log-replay-test
charge-only-ci: log-replay-test
log-replay-test: | make-build-dir
	bash rig/build.sh "$(BUILD_DIR)/log_replay_rig"
	$(PYTHON) "$(REPO_ROOT)/Tools/log_replay/test_replay.py" "$(BUILD_DIR)/log_replay_rig"

.PHONY: headroom-test
headroom-test: | make-build-dir
	$(CC) $(CFLAGS_COMMON) -Wno-unused-variable -Wno-unused-function -DAMS_BUILD_PROFILE=4 -ffunction-sections -fdata-sections \
		production/headroom_test.c $(AMS_ROOT)/logic/cells/voltage_fault.c $(AMS_ROOT)/logic/cells/temperature_fault.c \
		$(ACCUMULATOR_SRC) $(AMS_ROOT)/logic/cells/ams_measurement.c \
		$(AMS_ROOT)/drivers/current_sensor.c \
		-Wl,--gc-sections -o "$(BUILD_DIR)/headroom_test" $(LDLIBS)
	"$(BUILD_DIR)/headroom_test"

.PHONY: stuck-thermistor-test
stuck-thermistor-test: | make-build-dir
	$(CC) $(CFLAGS_COMMON) -Werror -DAMS_BUILD_PROFILE=4 unit/stuck_thermistor_unit_test.c \
		$(AMS_ROOT)/logic/cells/stuck_thermistor.c -o $(BUILD_DIR)/stuck_thermistor_test
	$(BUILD_DIR)/stuck_thermistor_test

charge-only-ci: stuck-thermistor-test

adbms-wake-policy-test: | make-build-dir
	$(CC) $(CFLAGS_COMMON) -Wno-unused-variable -Werror -DAMS_BUILD_PROFILE=4 -ffunction-sections -fdata-sections \
		production/adbms_wake_policy_test.c $(AMS_ROOT)/drivers/cell_monitor/adbms_shared.c \
		$(AMS_ROOT)/logic/cells/thermistor_model.c \
		-Wl,--gc-sections -o "$(BUILD_DIR)/adbms_wake_policy_test" $(LDLIBS)
	"$(BUILD_DIR)/adbms_wake_policy_test"


.PHONY: ecu-can-bench-test wheels-up-sil-build
wheels-up-sil-build: check-core-root make-build-dir
	$(CC) $(CFLAGS_COMMON) -Werror -DAMS_BUILD_PROFILE=4 -DAMS_ECU_CAN_BENCH=1 \
		-DAMS_HOST_WHEELS_UP_SIL=1 $(SYSTEM_SRC) $(AIR_MONITOR_SRC) $(THERMISTOR_SRC) $(POWER_SRC) \
		-o "$(BUILD_DIR)/ams_wheels_up_sil" $(LDLIBS)

SIL_COMMON ?= ../../sim/sil
ifneq ($(filter wheels-up-stm32-sil,$(MAKECMDGOALS)),)
include $(SIL_COMMON)/arm.mk
endif
.PHONY: wheels-up-stm32-sil
wheels-up-stm32-sil: check-core-root make-build-dir
	$(SIL_CC) $(filter-out -O0,$(CFLAGS_COMMON)) $(SIL_ARM_FLAGS) -Werror \
		-DAMS_BUILD_PROFILE=4 -DAMS_ECU_CAN_BENCH=1 -DAMS_HOST_WHEELS_UP_SIL=1 \
		$(SYSTEM_SRC) $(AIR_MONITOR_SRC) $(THERMISTOR_SRC) $(POWER_SRC) "$(SIL_COMMON)/startup.c" \
		$(SIL_LINK_FLAGS) -Wl,-Map,"$(BUILD_DIR)/DER26-AMS-60S-WHEELS-UP-SIL.map" \
		-o "$(BUILD_DIR)/DER26-AMS-60S-WHEELS-UP-SIL.elf" $(LDLIBS)

charge-only-ci: ecu-can-bench-test can-logger-contract-test
ecu-can-bench-test: check-core-root make-build-dir
	$(CC) $(CFLAGS_COMMON) -Werror -DAMS_BUILD_PROFILE=4 -DAMS_ECU_CAN_BENCH=1 \
		-DAMS_HOST_VEHICLE_VARIANT_TEST=1 $(SYSTEM_SRC) $(AIR_MONITOR_SRC) $(THERMISTOR_SRC) $(POWER_SRC) \
		-o "$(BUILD_DIR)/ecu_can_bench_tests" $(LDLIBS)
	"$(BUILD_DIR)/ecu_can_bench_tests"


# Vehicle source contains the shared ADBMS2950B driver, but profile 3/4
# excludes the APM from the installed vehicle hardware. Host-only coverage.
.PHONY: apm-driver-regression
apm-driver-regression: check-core-root make-build-dir
	$(CC) $(CFLAGS_COMMON) -Werror -DAMS_HOST_ONLY_ADBMS2950_HARDENING_TEST=1 unit/apm_regression.c $(ESTIMATOR_SRC) $(ADBMS2950_SRC) $(AIR_MONITOR_SRC) $(THERMISTOR_SRC) -o "$(BUILD_DIR)/apm_driver_regression" $(LDLIBS)
	"$(BUILD_DIR)/apm_driver_regression"

# Supported native CI for this vehicle-only project. The inherited `unit`,
# `test`, and full `ci` targets still exercise obsolete bench/charge fixtures
# and must not be mistaken for validated vehicle tests.

.PHONY: diag-budget-test
diag-budget-test: | make-build-dir
	$(CC) $(CFLAGS_COMMON) -Werror production/diag_budget_test.c -o "$(BUILD_DIR)/diag_budget_test"
	"$(BUILD_DIR)/diag_budget_test"

.PHONY: acquisition-sil
acquisition-sil:
	python3 sil/run_acquisition_sil.py

.PHONY: spi6-transport-test spi6-dma-test
spi6-transport-test: | make-build-dir
	$(CC) -std=c11 -Wall -Wextra -Werror -I$(AMS_ROOT) production/spi_session_test.c -o $(BUILD_DIR)/spi_session_test
	$(BUILD_DIR)/spi_session_test
	$(CC) -Idma_fakes $(CFLAGS_COMMON) -Werror -DAMS_BUILD_PROFILE=4 -DAMS_ADBMS_SPI_DMA=1 production/spi6_dma_test.c -o $(BUILD_DIR)/spi6_dma_test
	$(BUILD_DIR)/spi6_dma_test
	$(CC) -Idma_fakes $(CFLAGS_COMMON) -Werror -DAMS_BUILD_PROFILE=4 -DAMS_ADBMS_SPI_DMA=1 -DAMS_SPI6_CHECKED=1 production/spi6_dma_test.c -o $(BUILD_DIR)/spi6_checked_test
	$(BUILD_DIR)/spi6_checked_test

spi6-dma-test: spi6-transport-test
	$(CC) -Idma_fakes $(CFLAGS_COMMON) -Wno-unused-variable -Werror -DAMS_BUILD_PROFILE=4 -DAMS_ADBMS_SPI_DMA=1 -ffunction-sections -fdata-sections production/mux_dma_test.c $(AMS_ROOT)/drivers/cell_monitor/adbms_shared.c $(THERMISTOR_SRC) -Wl,--gc-sections -o $(BUILD_DIR)/mux_dma_test $(LDLIBS)
	$(BUILD_DIR)/mux_dma_test
	$(PYTHON) tools/check_spi_dma.py


.PHONY: therm-phase-test
therm-phase-test: | make-build-dir
	$(CC) $(CFLAGS_COMMON) -Wno-unused-variable -Werror -DAMS_BUILD_PROFILE=4 -DAMS_ENABLE_ADBMS_THERM_OPEN_WIRE_DIAG=1 -ffunction-sections -fdata-sections production/therm_phase_test.c $(AMS_ROOT)/drivers/cell_monitor/adbms_shared.c $(THERMISTOR_SRC) -Wl,--gc-sections -o $(BUILD_DIR)/therm_phase_test $(LDLIBS)
	$(BUILD_DIR)/therm_phase_test

.PHONY: perf-test
perf-test: | make-build-dir
	$(CC) $(CFLAGS_COMMON) -Werror production/perf_test.c $(PERF_SRC) -o $(BUILD_DIR)/perf_test
	$(BUILD_DIR)/perf_test

.PHONY: diag-scheduler-test
diag-scheduler-test: | make-build-dir
	$(CC) $(CFLAGS_COMMON) -Werror -DAMS_BUILD_PROFILE=4 -DAMS_HOST_DIAG_SCHEDULER_TEST=1 -DAMS_ENABLE_ADBMS_THERM_OPEN_WIRE_DIAG=1 -DAMS_ENABLE_ADBMS_AUX2_REDUNDANCY=1 $(SYSTEM_SRC) $(AIR_MONITOR_SRC) $(THERMISTOR_SRC) $(POWER_SRC) -o $(BUILD_DIR)/diag_scheduler_test $(LDLIBS)
	$(BUILD_DIR)/diag_scheduler_test

.PHONY: temp-pipeline-test
temp-pipeline-test: | make-build-dir
	$(CC) $(CFLAGS_COMMON) -Wno-unused-variable -Werror -DAMS_BUILD_PROFILE=4 -ffunction-sections -fdata-sections production/temp_pipeline_test.c $(AMS_ROOT)/drivers/cell_monitor/adbms_shared.c $(THERMISTOR_SRC) -Wl,--gc-sections -o $(BUILD_DIR)/temp_pipeline_test $(LDLIBS)
	$(BUILD_DIR)/temp_pipeline_test


.PHONY: stage4-test
stage4-test: | make-build-dir
	$(CC) $(CFLAGS_COMMON) -Werror -Wno-unused-variable -DAMS_BUILD_PROFILE=4 -DAMS_CLI_UART_DMA=1 -ffunction-sections -fdata-sections production/uart_dma_test.c -Wl,--gc-sections -o $(BUILD_DIR)/uart_dma_test
	$(BUILD_DIR)/uart_dma_test
	$(CC) $(CFLAGS_COMMON) -Werror -Wno-unused-variable -DAMS_BUILD_PROFILE=4 -DAMS_CURRENT_PAIRED_START=1 -ffunction-sections -fdata-sections production/current_pair_test.c -Wl,--gc-sections -o $(BUILD_DIR)/current_pair_test $(LDLIBS)
	$(BUILD_DIR)/current_pair_test
	$(CC) $(CFLAGS_COMMON) -Werror -Wno-unused-variable -DAMS_BUILD_PROFILE=4 -DAMS_ADBMS_READY_POLL=1 -ffunction-sections -fdata-sections production/aux_ready_test.c $(AMS_ROOT)/drivers/cell_monitor/adbms_shared.c $(THERMISTOR_SRC) -Wl,--gc-sections -o $(BUILD_DIR)/aux_ready_test $(LDLIBS)
	$(BUILD_DIR)/aux_ready_test
	$(CC) $(CFLAGS_COMMON) -Werror -Wno-unused-variable -DAMS_BUILD_PROFILE=4 -DAMS_CURRENT_PAIRED_START=1 -DAMS_CURRENT_TIMER_TRIGGER=1 -ffunction-sections -fdata-sections production/current_pair_test.c -Wl,--gc-sections -o $(BUILD_DIR)/current_timer_test $(LDLIBS)
	$(BUILD_DIR)/current_timer_test

.PHONY: crash-log-test
crash-log-test: | make-build-dir
	$(CC) $(CFLAGS_COMMON) -Werror -DAMS_BUILD_PROFILE=4 unit/crash_log_test.c \
		$(AMS_ROOT)/shared/log/crash_log.c $(AMS_ROOT)/shared/diag/crash_flash.c \
		-o $(BUILD_DIR)/crash_log_test $(LDLIBS)
	$(BUILD_DIR)/crash_log_test

.PHONY: cell-info-test
cell-info-test: | make-build-dir
	$(CC) $(CFLAGS_COMMON) -Werror -DAMS_BUILD_PROFILE=4 -DCHIP_SUPPLY_HOST_TEST unit/cell_info_test.c $(AMS_ROOT)/logic/cells/ams_cell_info.c \
		$(AMS_ROOT)/shared/diag/chip_supply.c \
		$(AMS_ROOT)/logic/faults/ams_problem_log.c \
		$(AMS_ROOT)/logic/estimator/ams_soc_ekf.c $(AMS_ROOT)/logic/estimator/ams_estimator_lut.c \
		-o $(BUILD_DIR)/cell_info_test $(LDLIBS)
	$(BUILD_DIR)/cell_info_test

.PHONY: race-energy-test
charge-only-ci: race-energy-test
race-energy-test: | make-build-dir
	$(CC) $(CFLAGS_COMMON) -Werror -DAMS_BUILD_PROFILE=4 -ffunction-sections -fdata-sections unit/race_energy_test.c \
		$(AMS_ROOT)/logic/cells/ams_race_energy.c $(MEASUREMENT_SRC) -Wl,--gc-sections -o $(BUILD_DIR)/race_energy_test $(LDLIBS)
	$(BUILD_DIR)/race_energy_test

.PHONY: reg-check-test
reg-check-test: | make-build-dir
	$(CC) -std=c11 -Wall -Wextra -Werror -I$(AMS_ROOT) unit/reg_check_test.c $(AMS_ROOT)/shared/log/reg_check.c -o $(BUILD_DIR)/reg_check_test
	$(BUILD_DIR)/reg_check_test

# The real FreeRTOS kernel on an emulated Cortex-M7. Needs qemu-system-arm and the ARM
# compiler, so it runs with the firmware build and not in `charge-only-ci`.
.PHONY: kernel-test
kernel-test: | make-build-dir
	bash kernel/run.sh "$(BUILD_DIR)/kernel"

# Timeline, late cycles and mutex waits; the timelines in the flash.
.PHONY: rtos-log-test
rtos-log-test: | make-build-dir
	$(CC) -std=gnu11 -Wall -Wextra -Werror -fsanitize=address,undefined -Iunit/rtos_log_include -I$(AMS_ROOT) \
		unit/rtos_log_test.c -o $(BUILD_DIR)/rtos_log_test
	$(BUILD_DIR)/rtos_log_test
	$(CC) -std=gnu11 -Wall -Wextra -Werror -Wno-int-to-pointer-cast -no-pie -Iunit/rtos_log_include -I$(AMS_ROOT) \
		unit/timeline_flash_test.c -o $(BUILD_DIR)/timeline_flash_test
	$(BUILD_DIR)/timeline_flash_test

# The table of named values that a laptop can read, shared/values
.PHONY: values-test
values-test: | make-build-dir
	$(CC) -std=gnu11 -O2 -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all -I$(AMS_ROOT) \
		unit/values_test.c $(AMS_ROOT)/shared/values/values.c -o $(BUILD_DIR)/values_test
	$(BUILD_DIR)/values_test
	$(CC) -std=gnu11 -O2 -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all -I$(AMS_ROOT) -DDER_BENCH_HOLDS=1 \
		unit/values_test.c $(AMS_ROOT)/shared/values/values.c -o $(BUILD_DIR)/values_test_bench
	$(BUILD_DIR)/values_test_bench

# A laptop that asks as fast as it can changes nothing in any fault scenario
.PHONY: values-rig-test
values-rig-test: | make-build-dir
	bash rig/build.sh "$(BUILD_DIR)/values_rig"
	$(PYTHON) rig/values_test.py "$(BUILD_DIR)/values_rig" 60
	RIG_BUILD=drive RIG_RELAXED=1 bash rig/build.sh "$(BUILD_DIR)/values_rig_drive"
	$(PYTHON) rig/values_test.py "$(BUILD_DIR)/values_rig_drive" 60

charge-only-ci: values-test values-rig-test cell-info-test crash-log-test reg-check-test rtos-log-test can-load-budget

.PHONY: thermal-observer-test
thermal-observer-test: | make-build-dir
	$(CC) -std=c11 -Wall -Wextra -Werror -pedantic -I$(AMS_ROOT) unit/thermal_observer_test.c $(AMS_ROOT)/logic/estimator/ams_thermal_observer.c -lm -o $(BUILD_DIR)/thermal_observer_test
	$(BUILD_DIR)/thermal_observer_test

.PHONY: thermal-integration-test
thermal-integration-test: | make-build-dir
	$(CC) $(CFLAGS_COMMON) -Werror -DAMS_BUILD_PROFILE=4 -DAMS_HOST_THERMAL_INTEGRATION_TEST=1 $(SYSTEM_SRC) $(AIR_MONITOR_SRC) $(THERMISTOR_SRC) $(POWER_SRC) -o $(BUILD_DIR)/thermal_integration_test $(LDLIBS)
	$(BUILD_DIR)/thermal_integration_test

.PHONY: power-limit-temp-test
power-limit-temp-test: | make-build-dir
	$(CC) $(CFLAGS_COMMON) -Werror -O2 -DAMS_BUILD_PROFILE=4 production/power_limit_temp_test.c \
		$(AMS_ROOT)/logic/estimator/ams_soc_ekf.c $(AMS_ROOT)/logic/estimator/ams_estimator_lut.c \
		$(wildcard $(AMS_ROOT)/logic/power_limit/*.c) $(AMS_ROOT)/logic/current/ams_fuse_observer.c $(AMS_ROOT)/logic/current/ams_fuse_heat.c $(AMS_ROOT)/logic/health/ams_soh.c \
		-o $(BUILD_DIR)/power_limit_temp_test $(LDLIBS)
	$(BUILD_DIR)/power_limit_temp_test

.PHONY: charge-only-ci
charge-only-ci: power-limit-temp-test charger-only-test charge-review-test ssa-diagnostics-test spi6-transport-test testday-cell-policy-test ekf-refinement-test task-schedule-test can-tx-scheduler-test adbms-wake-policy-test thermal-observer-test \
	measurement-integrity-test testday-lock-test can-tx-regression-test runtime-manifest-test cli-async-test derflash-test

.PHONY: derflash-test
derflash-test:
	$(PYTHON) "$(REPO_ROOT)/Tools/flash/test_derflash.py"

# The main runner in the two builds it covers: charger without high voltage, and the car's
# four segments with 1 Mbit/s CAN. The car builds themselves run in ams-fault-rig.
system-test: check-core-root make-build-dir
	$(CC) $(CFLAGS_COMMON) -DAMS_BUILD_PROFILE=4 $(SYSTEM_SRC) $(AIR_MONITOR_SRC) $(THERMISTOR_SRC) $(POWER_SRC) \
		-o "$(BUILD_DIR)/system_charger" $(LDLIBS)
	"$(BUILD_DIR)/system_charger"
	$(CC) $(CFLAGS_COMMON) -DAMS_BUILD_PROFILE=4 -DAMS_ECU_CAN_BENCH=1 $(SYSTEM_SRC) $(AIR_MONITOR_SRC) $(THERMISTOR_SRC) $(POWER_SRC) \
		-o "$(BUILD_DIR)/system_bench" $(LDLIBS)
	"$(BUILD_DIR)/system_bench"

observer-safety-test: check-core-root make-build-dir
	$(CC) $(CFLAGS_COMMON) -Werror \
		-DAMS_MAIN_FUSE_PLAUSIBILITY_VALIDATED=1 -DAMS_MAIN_FUSE_LOAD_VOLTAGE_TARGET_VALIDATED=1 \
		-DAMS_ENABLE_AIR_AUX_FEEDBACK=1 -DAMS_CURRENT_CALIBRATION_VALIDATED=1 $(OBSERVER_SAFETY_UNIT_SRC) \
		$(AMS_ROOT)/logic/current/main_fuse_monitor.c $(AMS_ROOT)/logic/cells/parallel_connection_observer.c \
		-o "$(OBSERVER_SAFETY_UNIT_BIN)" $(LDLIBS)
	"$(OBSERVER_SAFETY_UNIT_BIN)"

estimator-topology-test: check-core-root make-build-dir
	$(CC) $(CFLAGS_COMMON) -Werror -DAMS_BUILD_PROFILE=4 $(ESTIMATOR_TOPOLOGY_SRC) $(ESTIMATOR_SRC) \
		-o "$(BUILD_DIR)/estimator_topology" $(LDLIBS)
	"$(BUILD_DIR)/estimator_topology"

release-identity-gate: check-core-root
	$(PYTHON) tools/check_release_identity.py "$(AMS_ROOT)"

contract-check-tests: release-identity-gate can-irq-contract-gate
	$(PYTHON) tools/test_review_fixes.py

# Everything that passes on a PC. No target of this file may be left out of it without a reason.
ci: unit charge-only-ci system-test observer-safety-test estimator-topology-test contract-check-tests freertos-provenance-gate \
	flight-recorder-test temp-ack-decoder-test apm-hardening-test apm-driver-regression adbms-post-sequence-test \
	power-core power-metamorphic power-oracle dashboard-decoder thermistor-validate \
	bounded-io-gate static-allocation-gate state-ownership-gate can-v4-contract-gate rtos-fail-low-order-gate \
	can-clock-contract-gate adbms-v05-contract-gate testday-hardware-map-gate \
	headroom-test spi6-dma-test therm-phase-test perf-test diag-scheduler-test diag-budget-test temp-pipeline-test \
	thermal-integration-test stage4-test acquisition-sil wheels-up-sil-build

# The pack current around a fault, from the sample ring to the CAN frames
charge-only-ci: fault-snapshot-test
.PHONY: fault-snapshot-test
fault-snapshot-test: | make-build-dir
	$(CC) -std=gnu11 -O2 -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all -I$(AMS_ROOT) \
		unit/fault_snapshot_test.c $(AMS_ROOT)/logic/current/fault_snapshot.c -lm -o $(BUILD_DIR)/fault_snapshot_test
	$(BUILD_DIR)/fault_snapshot_test
