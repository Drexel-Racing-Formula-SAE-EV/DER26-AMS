#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""Static DER26-CAN-V4 AMS contract gate."""
from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[2]
app = (ROOT / "app/app.h").read_text()
messages = (ROOT / "shared/can/ams_ecu_messages.h").read_text()
logger = (ROOT / "drivers/can/ams_can_logger.h").read_text()
profile = (ROOT / "config/ams_build_profile.h").read_text()
canbus_h = (ROOT / "drivers/can/canbus.h").read_text()
canbus = "".join(path.read_text() for path in sorted((ROOT / "drivers/can").glob("canbus*.c")))
task = "\n".join(p.read_text() for p in [ROOT / "app/tasks/canbus_task.c", *sorted((ROOT / "app/can").glob("*.c"))])
estimator = (ROOT / "logic/estimator/ams_soc_ekf.h").read_text()


def macro(text: str, name: str) -> int:
    m = re.search(rf"^#define\s+{re.escape(name)}\s+(0x[0-9A-Fa-f]+|\d+)u?\b", text, re.M)
    if not m:
        raise SystemExit(f"FAIL missing numeric macro {name}")
    return int(m.group(1), 0)

# The ids are frozen: loggers, displays and old logs know them. can/messages.toml holds them.
ids = {name: int(value, 16) for name, value in re.findall(r"^#define CAN_ID_(\w+) (0x[0-9A-F]+)u$", messages, re.M)}


def frozen(first: int, names: str) -> None:
    for expected, name in enumerate(names.split(), first):
        if ids.get(name) != expected:
            raise SystemExit(f"FAIL {name} must be 0x{expected:03X}")


# 0x688 is intentionally the existing ECU->AMS mission request/control ID.
frozen(0x680, "STATUS ELECTRICAL THERMAL HEALTH DISCHARGE_LIMIT CHARGE_LIMIT HEALTH_ESTIMATE ENVELOPE "
              "MISSION_REQUEST STRATEGY BINDINGS CURRENT_SOURCE FAST_CURRENT")
frozen(0x6B1, "LOG_OLD_PAGES LOG_ESTIMATOR LOG_CAN_SEND LOG_ESTIMATOR_VOLTAGE LOG_EKF_STATE LOG_EKF_MODEL "
              "LOG_EKF_COVARIANCE LOG_EKF_SOH LOG_EKF_INPUTS LOG_LIMIT_DISCHARGE LOG_LIMIT_CHARGE LOG_LIMIT_BINDING "
              "LOG_FUSE LOG_FUSE_LIMIT LOG_TUNING LOG_LIMIT_REASONS LOG_CELL_INFO LOG_CHIP_RESET LOG_BLOCKERS LOG_NOISE "
              "LOG_CRASH LOG_SUPPLY LOG_NOISE_SPECTRUM LOG_TASK LOG_CAN_ERRORS LOG_WAITS "
              "LOG_FAULT_SNAPSHOT LOG_RACE_ENERGY LOG_RACE_CHARGE")
frozen(0x6F0, "ECU_FEEDBACK")
for name, value in ids.items():
    if name.startswith("LOG_") and value < 0x690:
        raise SystemExit(f"FAIL detail ID {name}=0x{value:03X} outranks protected class")

cell_info = (ROOT / "logic/cells/ams_cell_info.h").read_text()
problem_log = (ROOT / "logic/faults/ams_problem_log.h").read_text()
if macro(problem_log, "AMS_SHARED_LOG_PERIOD_MS") != 50:
    raise SystemExit("FAIL waits and queues must share 20 frames a second with 0x6C3, 0x6C5 and 0x6C8")
if macro(cell_info, "AMS_CELL_INFO_PERIOD_MS") != 1000:
    raise SystemExit("FAIL cell information must stay at 1 Hz")
if macro(logger, "AMS_LOGGER_PROTOCOL_VERSION") != 4:
    raise SystemExit("FAIL logger protocol must be v4 for full-covariance/acquisition pages")
if macro(logger, "AMS_TUNING_CAN_ACQ_PERIOD_MS") != 1000:
    raise SystemExit("FAIL acquisition tuning telemetry must remain at 1 Hz")
if "AMS tuning CAN is prohibited at 250" not in (ROOT / "config/ams_app_config.h").read_text():
    raise SystemExit("FAIL 250-kbit/s tuning compile exclusion is missing")
if "#define AMS_ENABLE_TUNING_CAN" not in (ROOT / "config/ams_app_config.h").read_text():
    raise SystemExit("FAIL tuning CAN feature gate must be defined in common app configuration")
if not re.search(r"#define\s+AMS_ENABLE_LEGACY_CAN_TELEMETRY\s+0\b", profile):
    raise SystemExit("FAIL legacy compatibility telemetry must default disabled")
if "vehicle build forbids legacy bulk telemetry" not in profile:
    raise SystemExit("FAIL vehicle build lacks legacy-telemetry compile gate")
if "hcan1.Init.TransmitFifoPriority = DISABLE" not in (ROOT / "board/Core/Src/main.c").read_text():
    raise SystemExit("FAIL TXFP must remain disabled so CAN-ID arbitration is authoritative")
if "CAN_TX_TIMEOUT_TICKS" in canbus:
    raise SystemExit("FAIL historical 1-tick mailbox timeout remains in production canbus*.c")
if re.search(r"HAL_CAN_GetTxMailboxesFreeLevel[^\n]*\n(?:.|\n){0,300}?osDelay\(", canbus):
    raise SystemExit("FAIL production TX path still polls mailboxes with osDelay")
if "AMS_CAN_DETAIL_FULL_PERIOD_MS 500u" not in profile:
    raise SystemExit("FAIL detail snapshot period is not 500 ms / 2 Hz")
if "AMS_CAN_PROTECTED_PERIOD_MS 100u" not in profile:
    raise SystemExit("FAIL protected publication period is not 100 ms / 10 Hz")
if "canbus_publish_protected_generation" not in task or "canbus_publish_detail_snapshot" not in task:
    raise SystemExit("FAIL CAN task does not build V4 protected/detail publications")
if "canbus_publish_tuning_fast" not in task or "CANBUS_TX_BUILD_DETAIL" not in task:
    raise SystemExit("FAIL tuning telemetry is not explicitly built as DETAIL traffic")
if "p_soc_vp1" not in task or "p_soc_vp2" not in task or "p_vp1_vp2" not in task:
    raise SystemExit("FAIL tuning CAN does not export full EKF cross-covariance")
if "send_tuning_acquisition_meta" not in task or "acquisition_candidate_soc" not in task:
    raise SystemExit("FAIL tuning CAN lacks per-segment acquisition diagnostics")
if "covariance_repair_count" not in task or "innovation_variance_v2" not in task:
    raise SystemExit("FAIL tuning CAN lacks covariance-repair / exact innovation-variance diagnostics")
if "canbus_tuning_health_guard" not in task or "can_tuning_suppressed" not in task:
    raise SystemExit("FAIL tuning stream lacks one-way runtime suppression guard")
if "ams_can_tx_publish_protected" not in canbus or "ams_can_tx_publish_detail" not in canbus:
    raise SystemExit("FAIL CAN driver does not commit publications into V4 TX scheduler")
if "HAL_CAN_TxMailbox0CompleteCallback" not in canbus or "canbus_tx_kick_from_isr" not in canbus:
    raise SystemExit("FAIL interrupt-driven TX refill callbacks are missing")

# Prevent accidental resurrection of old active production IDs. Strings/docs are
# allowed; numeric production definitions are not.
for path in [ROOT / "app/app.h", ROOT / "drivers/can/ams_can_logger.h"]:
    for line in path.read_text().splitlines():
        if re.search(r"^#define\s+\w+\s+0x0?69u?\b", line):
            raise SystemExit(f"FAIL historical high-priority detail ID remains: {path.name}: {line}")
if re.search(r"^#define\s+\w+\s+0x421u?\b", estimator, re.M):
    raise SystemExit("FAIL historical 0x421 estimator diagnostic ID remains")

print("PASS DER26-CAN-V4 AMS ID/priority/scheduler publication contract")
