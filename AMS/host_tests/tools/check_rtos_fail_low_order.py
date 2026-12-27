#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""Verify fatal RTOS hooks fail BMS_OK low before diagnostic bookkeeping."""
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[2]
text = (ROOT / "app/diagnostics/ams_rtos_diag.c").read_text()
safety = "\n".join((ROOT / "logic/faults" / name).read_text()
                   for name in ("ams_safety.c", "ams_fault_log.c", "ams_watchdog.c"))

def function_body(source, name):
    match = re.search(rf"\bvoid\s+{name}\s*\([^)]*\)\s*\{{(.*?)^\}}", source, re.S | re.M)
    if not match:
        raise SystemExit(f"FAIL cannot locate {name}")
    return re.sub(r"/\*.*?\*/|//[^\n]*", "", match.group(1), flags=re.S).lstrip()


for name in ("ams_safety_panic_at", "ams_safety_exception_panic"):
    body = function_body(safety, name)
    if not re.match(r"ams_safety_record_panic\s*\([^;]*\);", body):
        raise SystemExit(f"FAIL {name} must call the fail-low panic helper first")

if not re.match(r"ams_safety_panic_at\s*\([^;]*\);", function_body(safety, "ams_safety_panic")):
    raise SystemExit("FAIL ams_safety_panic must go straight to ams_safety_panic_at")

panic = function_body(safety, "ams_safety_record_panic")
if not re.match(r"ams_safety_force_bms_low\s*\(\s*\);", panic):
    raise SystemExit("FAIL ams_safety_record_panic must force BMS_OK low first")
if not re.search(r"\bams_fault_log_event_raw_tick\s*\(", panic):
    raise SystemExit("FAIL ams_safety_record_panic no longer records a panic event")

checks = [
    ("vApplicationStackOverflowHook", "AMS_PANIC_RTOS_STACK_OVERFLOW", "ams_rtos_set_fault"),
    ("vApplicationMallocFailedHook", "AMS_PANIC_RTOS_MALLOC_FAILED", "ams_rtos_set_fault"),
    ("ams_rtos_assert_failed", "AMS_PANIC_RTOS_ASSERT_FAILED", "ams_rtos_set_fault"),
]
for func, reason, diagnostic in checks:
    b = function_body(text, func)
    call = re.search(rf"\bams_safety_panic(?:_at)?\({reason}\b", b)
    p = call.start() if call else -1
    d = b.find(diagnostic)
    if p < 0 or d < 0 or p > d:
        raise SystemExit(f"FAIL {func} performs diagnostic work before fail-low panic")

# The overflow hook looks up the task for the record: BMS_OK low comes first.
b = function_body(text, "vApplicationStackOverflowHook")
low = b.find("ams_safety_force_bms_low();")
if low < 0 or low > b.find("ams_rtos_task_id_from_handle"):
    raise SystemExit("FAIL vApplicationStackOverflowHook looks up the task before fail-low")

print("PASS fatal RTOS hooks force fail-low panic before diagnostic bookkeeping")
