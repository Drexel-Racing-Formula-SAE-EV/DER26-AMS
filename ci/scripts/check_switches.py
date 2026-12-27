#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""Count the build switches (#if) in the code of the car. The number may only go down.

    check_switches.py <firmware root>          the folder that holds app/, logic/, drivers/
    check_switches.py <firmware root> list     every file and what it depends on

Include guards do not count. A new switch belongs in config/, a number that differs
between builds in config/settings.toml, what a fault does in the fault table, and test
code in host_tests/. For a constant from config/ use a plain if().
"""
import re
import sys
from pathlib import Path

SWITCH = re.compile(r"^[ \t]*#[ \t]*(if|ifdef|ifndef|elif)\b[ \t]*(.*)", re.M)

root = Path(sys.argv[1]).resolve()
LIMITS = Path(__file__).resolve().parents[1] / root.name.lower() / "switch_limits.txt"
count = {}
for layer in ("app", "logic", "drivers"):
    count[layer] = 0
    for path in sorted((root / layer).rglob("*.[ch]")):
        text = path.read_text(errors="replace").replace("\\\n", " ")
        found = [(m[1], m[2]) for m in SWITCH.finditer(text)]
        guard = re.search(r"^[ \t]*#[ \t]*ifndef[ \t]+(\w+)[ \t]*\r?\n[ \t]*#[ \t]*define[ \t]+\1[ \t]*\r?$", text, re.M)
        if path.suffix == ".h" and guard and ("ifndef", guard[1]) in [(k, v.strip()) for k, v in found]:
            found.remove(next(f for f in found if f[0] == "ifndef" and f[1].strip() == guard[1]))
        count[layer] += len(found)
        if found and len(sys.argv) > 2:
            print(f"{len(found):3} {path.relative_to(root)}: " + "; ".join(sorted({f"{k} {v.strip()[:60]}" for k, v in found})))

limit = {k: int(v) for k, v in (line.split() for line in LIMITS.read_text().splitlines() if line and line[0] != "#")}
bad = 0
for layer, n in count.items():
    if n > limit[layer]:
        print(f"{layer}/ has {n} build switches, {limit[layer]} are allowed. See ci/scripts/check_switches.py")
        bad = 1
    elif n < limit[layer]:
        print(f"{layer}/ is down to {n} build switches: write {n} into ci/{root.name.lower()}/switch_limits.txt")
        bad = 1
if not bad:
    print("Build switches: " + ", ".join(f"{k}/ {n}" for k, n in count.items()))
sys.exit(bad)
