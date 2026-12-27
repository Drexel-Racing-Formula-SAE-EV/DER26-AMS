#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""Check release identity and CubeMX identity without building the target."""
from pathlib import Path
import re
import sys
import xml.etree.ElementTree as ET

ROOT = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parents[2]

def require(condition, message):
    if not condition:
        raise SystemExit("FAIL " + message)

version = (ROOT / "config/ams_version.h").read_text()
app = (ROOT / "app/app.h").read_text()
profile = (ROOT / "config/ams_build_profile.h").read_text()
project_name = ET.parse(ROOT / "board/.project").findtext("name")
require(project_name == "DER26-AMS-60S-250", "unexpected CubeIDE project name")
ioc_path = ROOT / f"board/{project_name}.ioc"
require(ioc_path.is_file(), "vehicle CubeMX .ioc missing")
ioc = ioc_path.read_text()
main_h = (ROOT / "board/Core/Inc/main.h").read_text()
for suffix in ("MAJOR", "MINOR", "PATCH"):
    require(re.search(rf"^#define AMS_VERSION_{suffix} [0-9]+$", version, re.M),
            f"missing canonical {suffix}")
for alias, suffix in (("MAJOR", "MAJOR"), ("MINOR", "MINOR"), ("BUG", "PATCH")):
    require(re.search(rf"^#define VER_{alias}\s+AMS_VERSION_{suffix}$", app, re.M),
            f"VER_{alias} must alias canonical version")
require('#include "config/ams_version.h"' in profile, "profile must include canonical identity")
require("#define AMS_SOURCE_REVISION" not in profile, "duplicate source revision in profile")
require('#define AMS_SOURCE_REVISION "DER26-AMS-v" AMS_VERSION_STRING "-" AMS_RELEASE_DATE' in version,
        "source revision must derive from canonical semantic version")
require(re.search(rf"^ProjectManager.ProjectName={re.escape(project_name)}$", ioc, re.M), "CubeMX project name")
require(re.search(rf"^ProjectManager.ProjectFileName={re.escape(ioc_path.name)}$", ioc, re.M), "CubeMX project file")
require(re.search(r'^Mcu\.Pin[0-9]+=PE4$', ioc, re.M), "CubeMX must include PE4")
require(re.search(r'^PE4\.GPIO_Label=CS_B$', ioc, re.M), "CubeMX PE4 must be CS_B")
require(re.search(r'^#define CS_B_Pin GPIO_PIN_4$', main_h, re.M), "firmware CS_B pin must be GPIO pin 4")
require(re.search(r'^#define CS_B_GPIO_Port GPIOE$', main_h, re.M), "firmware CS_B port must be GPIOE/PE4")
firmware_sources = [p for folder in ("app", "config", "drivers", "logic", "shared", "board/Core/Src")
                    for p in (ROOT / folder).rglob("*.c")] + list((ROOT / "board").glob("*.c"))
require(firmware_sources, "firmware sources not found")
for path in firmware_sources:
    require("__DATE__" not in path.read_text() and "__TIME__" not in path.read_text(),
            f"independent compilation timestamp in {path.name}")
manifest = (ROOT / "app/app.c").read_text()
cli = "\n".join(p.read_text() for p in [ROOT / "app/tasks/cli_task.c", *sorted((ROOT / "app/cli").glob("*.c"))])
require(".build_date = AMS_BUILD_DATE" in manifest and ".build_time = AMS_BUILD_TIME" in manifest,
        "manifest must own build timestamp")
require("ams_build_manifest.build_date, ams_build_manifest.build_time" in cli,
        "CLI must read manifest timestamp")
print("PASS canonical firmware/CLI identity, shared timestamp, CubeMX identity and PE4 CS_B contract")
