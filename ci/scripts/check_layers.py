#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""Fail if a file includes something from a layer it should not use.

    check_layers.py <firmware root>     the folder that holds app/, logic/, drivers/ ...

Each layer may include itself and the layers listed for it in ALLOWED.
logic/ and shared/log/ must also stay free of ST, FreeRTOS and CubeMX headers, so
they run on a PC.
Known exceptions are in ci/<board>/layer_exceptions.txt. The list may only
shrink: a line that is no longer needed also fails the check.
"""
import re
import sys
from pathlib import Path

ALLOWED = {
    "app": {"logic", "drivers", "board", "shared", "shared/log", "config", "platform"},
    "logic": {"config", "shared/log"},
    "drivers": {"board", "shared", "shared/log", "config", "platform"},
    "board": {"shared", "shared/log", "config", "platform"},
    "shared": {"shared/log", "config", "platform"},
    "shared/log": {"config"},
    "config": set(),
}
PLATFORM = re.compile(
    r"^(stm32f7\w*|main|cmsis\w*|core_cm7|FreeRTOS\w*|task|queue|semphr|timers|event_groups"
    r"|ff|fatfs|diskio|user_diskio\w*)\.h$"
)
VENDOR = ("board/Drivers/", "board/Middlewares/")
INCLUDE = re.compile(r'^\s*#\s*include\s*["<]([^">]+)[">]', re.M)

root = Path(sys.argv[1]).resolve()
listing = Path(__file__).resolve().parents[1] / root.name.lower() / "layer_exceptions.txt"
exceptions = {
    line.split("#")[0].strip()
    for line in listing.read_text().splitlines()
    if line.split("#")[0].strip()
}

def layer_of(path):
    return "shared/log" if path.startswith("shared/log/") else path.split("/")[0]


found = set()
missing = []
files = 0
for folder in sorted({name.split("/")[0] for name in ALLOWED}):
    for path in sorted((root / folder).rglob("*")):
        rel = path.relative_to(root).as_posix()
        layer = layer_of(rel)
        if path.suffix not in {".c", ".h", ".inc"} or rel.startswith(VENDOR):
            continue
        files += 1
        for name in INCLUDE.findall(path.read_text(errors="replace")):
            if "/" in name and layer_of(name) in ALLOWED:
                target = layer_of(name)
                if not (root / name).is_file():
                    missing.append(f"{rel}: {name} does not exist")
            elif PLATFORM.match(name):
                target = "platform"
            else:
                continue
            if target != layer and target not in ALLOWED[layer]:
                found.add(f"{rel} -> {name}")

new = sorted(found - exceptions)
stale = sorted(exceptions - found)
for line in missing:
    print("MISSING ", line)
for line in new:
    print("NEW     ", line)
for line in stale:
    print("REMOVE  ", line, "(no longer needed, delete it from layer_exceptions.txt)")
if missing or new or stale:
    sys.exit(f"Layer check failed: {len(new)} new, {len(stale)} stale, {len(missing)} missing.")
print(f"Layer check passed: {files} files, {len(exceptions)} known exceptions.")
