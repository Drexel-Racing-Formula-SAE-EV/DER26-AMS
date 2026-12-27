#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""Regenerate the checked-in HIL source/provenance manifest."""

from __future__ import annotations

import hashlib
import json
import platform
import shutil
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path


HIL_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = HIL_ROOT.parents[1]
OUTPUT = HIL_ROOT / "SOURCE_MANIFEST.json"
BASE_COMMIT = "82c8607798b7d17726b52dcd96e6bdacd402559a"
INPUT_ARCHIVE_SHA256 = (
    "670167b4963d845f4dd812008fa9d0074a4d2d1943e45fa6c55e54fc54be883a"
)

IMPORTANT_FILES = [
    "AMS/logic/cells/accumulator.h",
    "AMS/logic/cells/accumulator.c",
    "AMS/logic/cells/accumulator_balance.c",
    "AMS/logic/cells/accumulator_internal.h",
    "AMS/logic/cells/accumulator_stats.c",
    "AMS/app/tasks/cli_task.c",
    "AMS/app/cli/cli_adbms.c",
    "AMS/app/cli/cli_adc.c",
    "AMS/app/cli/cli_apm.c",
    "AMS/app/cli/cli_bringup.c",
    "AMS/app/cli/cli_can.c",
    "AMS/app/cli/cli_cells.c",
    "AMS/app/cli/cli_charger.c",
    "AMS/app/cli/cli_common.c",
    "AMS/app/cli/cli_current.c",
    "AMS/app/cli/cli_internal.h",
    "AMS/app/cli/cli_spi.c",
    "AMS/app/cli/cli_spi_pins.c",
    "AMS/app/cli/cli_status.c",
    "AMS/app/cli/cli_system.c",
    "AMS/app/cli/cli_temps.c",
    "AMS/host_tests/src/ams_host_test_runner.c",
    "AMS/host_tests/src/parts/build_variant_tests.c",
    "AMS/host_tests/src/parts/can_recovery_tests.c",
    "AMS/host_tests/src/parts/can_rx_tests.c",
    "AMS/host_tests/src/parts/can_tests.c",
    "AMS/host_tests/src/parts/cell_monitor_resilience_tests.c",
    "AMS/host_tests/src/parts/cells_tests.c",
    "AMS/host_tests/src/parts/charger_diagnostics_tests.c",
    "AMS/host_tests/src/parts/charger_tests.c",
    "AMS/host_tests/src/parts/cli_tests.c",
    "AMS/host_tests/src/parts/contactor_tests.c",
    "AMS/host_tests/src/parts/current_tests.c",
    "AMS/host_tests/src/parts/estimator_tests.c",
    "AMS/host_tests/src/parts/fakes_cell_monitor.c",
    "AMS/host_tests/src/parts/fakes_cli.c",
    "AMS/host_tests/src/parts/fakes_hal.c",
    "AMS/host_tests/src/parts/fakes_pack_monitor_adc.c",
    "AMS/host_tests/src/parts/fault_tests.c",
    "AMS/host_tests/src/parts/helpers.c",
    "AMS/host_tests/src/parts/production_gate_tests.c",
    "AMS/host_tests/src/parts/safety_tests.c",
    "AMS/host_tests/src/parts/system_helpers.c",
    "AMS/host_tests/src/parts/system_recovery_tests.c",
    "AMS/host_tests/src/parts/system_stress_tests.c",
    "AMS/host_tests/src/parts/system_tests.c",
    "AMS/host_tests/src/parts/temperature_tests.c",
    "AMS/host_tests/src/parts/wheels_up_tests.c",
    "sim/hil/docs/ATOMIC_CAN_IMAGE_PROTOCOL.md",
    "sim/hil/docs/HARDWARE_QUALIFICATION_PLAN.md",
    "docs/ams/history/hil/HIL_REFACTOR_VALIDATION_REPORT.md",
    "sim/hil/README.md",
    "sim/hil/esp32_plant/components/CAN/mcp2515_driver.c",
    "sim/hil/esp32_plant/components/CAN/mcp2515_driver.h",
    "sim/hil/esp32_plant/components/CAN/mcp2515_tx_status.h",
    "sim/hil/esp32_plant/main/main.c",
    "sim/hil/esp32_plant/main/plant_shared.h",
    "sim/hil/esp32_plant/README.md",
    "sim/hil/esp32_plant/tests/Makefile",
    "sim/hil/esp32_plant/tests/mcp2515_driver_host_test.c",
    "sim/hil/esp32_plant/tests/mcp2515_tx_status_test.c",
    "sim/plant/+hil/dataset_normalization_options.m",
    "sim/plant/+hil/configure_model.m",
    "sim/plant/+hil/codegen_chart_script.m",
    "sim/plant/+hil/export_codegen_parity_case.m",
    "sim/plant/+hil/export_validation_report.m",
    "sim/plant/+hil/fit_r1c1.m",
    "sim/plant/+hil/fit_r2c2.m",
    "sim/plant/+hil/generate_code.m",
    "sim/plant/+hil/normalize_dataset.m",
    "sim/plant/+hil/package_codegen_for_esp32.m",
    "sim/plant/+hil/validate_all.m",
    "sim/plant/+hil/validate_configuration.m",
    "sim/plant/+hil/validate_dataset.m",
    "sim/plant/+hil/validate_dynamic_profile.m",
    "sim/plant/+hil/validate_hppc.m",
    "sim/plant/+hil/write_esp32_interface_files.m",
    "sim/plant/adapters/load_p42a_hcgt.m",
    "sim/plant/configs/acceptances/p42a.m",
    "sim/plant/configs/cells/p42a.m",
    "sim/plant/configs/datasets/p42a_published_hcgt.m",
    "sim/plant/scripts/run_all_tests.m",
    "sim/plant/scripts/generate_esp32_plant.m",
    "sim/plant/scripts/validate_p42a_75s6p.m",
    "sim/plant/README.md",
    "sim/plant/tests/run_static_checks.py",
    "sim/plant/tools/qualify_generated_plant.py",
    "sim/hil/tools/run_toolchain_qualification.py",
    "sim/hil/tools/write_source_manifest.py",
]


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def command_version(command: list[str]) -> str:
    executable = shutil.which(command[0])
    if executable is None:
        return "unavailable"
    completed = subprocess.run(
        [executable, *command[1:]],
        check=False,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
    )
    lines = completed.stdout.strip().splitlines()
    return lines[0] if lines else "unknown"


def main() -> int:
    records: list[dict[str, str]] = []
    for name in IMPORTANT_FILES:
        path = REPO_ROOT / name
        if not path.is_file():
            raise RuntimeError(f"important source file is missing: {path}")
        records.append({"path": name, "sha256": sha256(path)})

    manifest = {
        "schema_version": 1,
        "manifest_scope": "HIL qualification-readiness source snapshot",
        "generated_utc": datetime.now(timezone.utc).isoformat(),
        "base_repository_commit": BASE_COMMIT,
        "patch_review_revision": "hil-qualification-readiness-v3-2026-07-29",
        "reviewed_input_archive": "DER26-AMS-HIL-Completion-2026-07-29.zip",
        "reviewed_input_archive_sha256": INPUT_ARCHIVE_SHA256,
        "file_records": records,
        "toolchain_status": {
            "matlab": {
                "status": "NOT_RUN",
                "version": "unavailable in managed review environment",
            },
            "simulink": {
                "status": "NOT_RUN",
                "version": "unavailable in managed review environment",
            },
            "simulink_coder": {
                "status": "NOT_RUN",
                "version": "unavailable in managed review environment",
            },
            "esp_idf": {
                "status": "NOT_RUN",
                "version": command_version(["idf.py", "--version"]),
            },
            "hardware": {
                "status": "NOT_RUN",
                "version": "ESP32/MCP2515/AMS bench unavailable",
            },
            "host_python": {
                "status": "PASS",
                "version": sys.version.splitlines()[0],
            },
            "host_c_compiler": {
                "status": "PASS",
                "version": command_version(["cc", "--version"]),
            },
            "host_platform": {
                "status": "INFORMATIONAL",
                "version": platform.platform(),
            },
        },
    }
    OUTPUT.write_text(
        json.dumps(manifest, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )
    print(f"Wrote {OUTPUT} with {len(records)} source hashes")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
