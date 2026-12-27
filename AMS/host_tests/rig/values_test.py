#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""A laptop that asks for values as fast as it can changes nothing: every fault scenario, chip reset
and random mix of faults runs with and without the requests (RIG_ASK), and must end the same.
usage: values_test.py <ams_rig> [random runs]"""
import concurrent.futures as cf
import os
import re
import subprocess
import sys

rig, runs = sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 200
count = int(subprocess.run([rig], capture_output=True, text=True).stdout.split()[0])
resets = int(subprocess.run([rig, "r-1"], capture_output=True, text=True).stdout)
cases = [str(i) for i in range(count)] + [f"r{i}" for i in range(resets)] + [f"x{i}" for i in range(runs)]


def run(job):
    case, ask = job
    env = {k: v for k, v in os.environ.items() if k != "RIG_ASK"} | ({"RIG_ASK": "1"} if ask else {})
    r = subprocess.run([rig, case], capture_output=True, text=True, timeout=300, env=env)
    out = [line for line in r.stdout.strip().split("\n") if not line.startswith("stream")][-1]
    # What the car notices: the end, how often and when BMS_OK dropped, what is latched
    found = re.search(r"(ok|LATCH|LOW|RULE|RESET.*?) +drops (\d+) first (-?\d+) \| latched (.*?)\| blockers (\w+)", out)
    return (r.returncode, *found.groups()) if found else (r.returncode, out), out, "RULE" in r.stdout and r.stdout


with cf.ThreadPoolExecutor() as pool:
    results = list(pool.map(run, [(c, ask) for c in cases for ask in (False, True)]))
bad = 0
for case, without, asked in zip(cases, results[::2], results[1::2]):
    if without[0] != asked[0]:
        bad += 1
        if bad <= 8:
            print(f"DIFFERENT {case}\n  without: {without[1][:230]}\n  asked:   {asked[1][:230]}\n{asked[2] or ''}")
print(f"{'FAIL' if bad else 'PASS'} requests change nothing: {bad} of {len(cases)} runs differ")
sys.exit(bool(bad))
