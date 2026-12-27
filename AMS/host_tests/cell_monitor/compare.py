#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""compare.py RECORDING NEW: same bytes to the cell chips, in the same order, at the same time?

The bytes and the order have to be the same. A time may be up to 3 us off: reading the
timer takes time too. No part may take longer than before (0.1 %).
"""
import re
import sys

LINE = re.compile(r" *(\d+) +(\d+) +(\d+) \| (.*)")


def parts(path):
    name, out = "", {}
    for line in open(path):
        line = line.rstrip("\n")
        if line.startswith("## "):
            name = line
        out.setdefault(name, []).append(line)
    return out


old, new = parts(sys.argv[1]), parts(sys.argv[2])
bad = [] if list(old) == list(new) else ["the parts are not the same"]
for name in old:
    a, b = old[name], new.get(name, [])
    before = after = 0
    if len(a) != len(b):
        bad.append(f"{name}: {len(a)} lines before, {len(b)} now")
    for x, y in zip(a, b):
        m, n = LINE.fullmatch(x), LINE.fullmatch(y)
        if not (m and n):
            same = x == y
        else:
            times = [(int(p), int(q)) for p, q in zip(m.groups()[:3], n.groups()[:3])]
            same = m[4] == n[4] and all(abs(p - q) <= 3 for p, q in times)
            before += sum(p for p, _ in times)
            after += sum(q for _, q in times)
        if not same:
            bad.append(f"{name}\n  before: {x}\n  now:    {y}")
            break
    if after > before * 1.001 + 3:
        bad.append(f"{name}: {before} us of waiting before, {after} us now")
print("\n".join(bad) if bad else f"PASS {sys.argv[1]}: {sum(map(len, old.values()))} lines")
sys.exit(bool(bad))
