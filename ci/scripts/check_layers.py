#!/usr/bin/env python3
"""Fail if a file includes something from a layer it should not use.

    check_layers.py <firmware root>     the folder that holds app/, logic/, drivers/ ...

Each layer may include itself and the layers listed for it in ALLOWED.
logic/ must also stay free of ST, FreeRTOS and CubeMX headers, so it runs on a PC.
Known exceptions are in layer_exceptions.txt next to this file. The list may only
shrink: a line that is no longer needed also fails the check.
"""
import re
import sys
from pathlib import Path

ALLOWED = {
    "app": {"logic", "drivers", "board", "shared", "config", "platform"},
    "logic": {"config"},
    "drivers": {"board", "shared", "config", "platform"},
    "board": {"shared", "config", "platform"},
    "shared": {"config", "platform"},
    "config": set(),
}
PLATFORM = re.compile(
    r"^(stm32f7\w*|main|cmsis\w*|core_cm7|FreeRTOS\w*|task|queue|semphr|timers|event_groups"
    r"|ff|fatfs|diskio|user_diskio\w*)\.h$"
)
VENDOR = ("board/Drivers/", "board/Middlewares/")
INCLUDE = re.compile(r'^\s*#\s*include\s*["<]([^">]+)[">]', re.M)

root = Path(sys.argv[1] if len(sys.argv) > 1 else ".").resolve()
listing = Path(__file__).with_name("layer_exceptions.txt")
exceptions = {
    line.split("#")[0].strip()
    for line in listing.read_text().splitlines()
    if line.split("#")[0].strip()
}

found = set()
missing = []
files = 0
for layer in ALLOWED:
    for path in sorted((root / layer).rglob("*")):
        rel = path.relative_to(root).as_posix()
        if path.suffix not in {".c", ".h", ".inc"} or rel.startswith(VENDOR):
            continue
        files += 1
        for name in INCLUDE.findall(path.read_text(errors="replace")):
            top = name.split("/")[0]
            if top in ALLOWED and "/" in name:
                target = top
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
