#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""Run the AMS fault scenarios and random mixes. usage: run_rig.py <ams_rig> [random runs]
D  BMS_OK stays high   R  BMS_OK drops, comes back by itself   L  drops and stays latched"""
import concurrent.futures as cf, os, subprocess, sys
rig = sys.argv[1]; runs = int(sys.argv[2]) if len(sys.argv) > 2 else 200
# 55-60: readings missing for long, 61-63: no estimate,
# 64: little stack left (W: drops, then the watchdog resets the board),
# 65: inverter noise (* = not judged without the switch), 66: over-voltage while charging
#         0-3    4-7: chain  8-11      12-15   16-21 CAN  22-25    26-30     31-33   34-37
expect = 'DDDD' + 'DDRR' + 'DRDD' + 'DRDD' + 'DRLDD' + 'DDDD' + 'D' + 'RLLL' + 'DD' + 'LLDLD' + 'DDDD' + 'D' + 'DD' + 'DD' + 'DLLL' + 'DD' + 'DRL' + 'RRRRLL' + 'DDD' + 'W*L'   # 42-43: IMD PWM bad (42 scenarios have none)   44: must reach 70 A   45: Qualify   46-49: overcurrent trips   50-51: limp mode
def one(i): return subprocess.run([rig, str(i)], capture_output=True, text=True, timeout=300)
n, relaxed = map(int, subprocess.run([rig], capture_output=True, text=True).stdout.split()); bad = 0
# AMS_TEST_RELAXED: lost readings and CAN alone do not drop BMS_OK for 5 s.
if relaxed: expect = 'DDDD' + 'DDDD' + 'DDDD' + 'DDDD' + 'DDDDD' + 'DDDD' + 'D' + 'DDLL' + 'DD' + 'LLDLD' + 'DDDD' + 'D' + 'DD' + 'DD' + 'DLLL' + 'DD' + 'DDL' + 'RRDRLL' + 'DDD' + 'DDL'
def code(o): return 'L' if 'LATCH' in o else 'D' if 'ok    drops 0 ' in o else 'R' if 'ok    drops' in o or 'LOW ' in o else '?'
with cf.ThreadPoolExecutor() as ex:
    res = list(ex.map(one, range(n)))
    for i, r in enumerate(res):
        o = [l for l in r.stdout.strip().split('\n') if not l.startswith('stream')][-1]; got = code(o); got = '0' if i == 40 and 'lost 0 ms' not in o else got;   # 40: torque limit must open
        got = '0' if i == 41 and 'stuck selector 2 soft 1 hard 0' not in o else got   # 41: warns, BMS_OK stays high
        got = 'W' if 'watchdog about to reset' in r.stdout and 'drops 1' in o else got
        ok = got == expect[i:i+1] and (r.returncode == 0 or got == 'W') or expect[i:i+1] == '*'; bad += not ok
        print(('  ' if ok else '!!') + f' {i:2} {got} ' + o.split(' | gap')[0])
    out = [r.stdout for r in ex.map(one, [f'x{k}' for k in range(runs)])]
wrong = [o for o in out if 'RULE' in o or not (o.startswith('ok') or o.startswith('LATCH'))]
print(f'random faults: {runs} runs, {len(wrong)} broke a rule or did not recover'); print(''.join(wrong[:6]), end='')

# Cell chip resets (r0, r1, ...). D and R as above, L: a real fault trips.
resets = 'DDDR' + 'DDDD' + 'DLLLL' + 'DD' if relaxed else 'DDDR' + 'RDRR' + 'LLLLL' + 'DD'
def run(i, **env): return subprocess.run([rig, i], capture_output=True, text=True, timeout=300, env={**os.environ, **{k: str(v) for k, v in env.items()}})
def drop(r): return int(r.stdout.split('first ')[-1].split()[0])
count = int(run('r-1').stdout); bad += count != len(resets)
with cf.ThreadPoolExecutor() as ex:
    for i, r in enumerate(ex.map(run, [f'r{k}' for k in range(count)])):
        got = code(r.stdout); ok = got == resets[i] and r.returncode == 0; bad += not ok
        print(('  ' if ok else '!!') + f' r{i:<2} {got} ' + r.stdout.strip().split(' | gap')[0])
    # A second chip at any time of a recovery, and every chip during start-up.
    more = [('r7', dict(RIG_AT=a)) for a in range(3, 240, 9)] + [('r13', dict(RIG_AT=a, RIG_CHIP=c)) for c in range(4) for a in range(600, 1280, 85)]
    late = [o for o in ex.map(lambda m: run(m[0], **m[1]), more) if o.returncode]
    print(f'resets at other times: {len(more)} runs, {len(late)} wrong'); print(''.join(o.stdout for o in late[:4]), end=''); bad += len(late)
    # Real trips must not wait for a recovery: 50 ms (0.2 s hot cell: it needs a new reading, one sweep is 0.8 s).
    for i, allowed in (*((8, 50),) * (not relaxed), (9, 50), (10, 200), (11, 200), (12, 5)):
        base = drop(run(f'r{i}', RIG_NORESET=1)); t = [drop(o) for o in ex.map(lambda a: run(f'r{i}', RIG_AT=a), range(0, 1300, 24))]
        ok = base > 0 and min(t) > 0 and max(t) <= base + allowed; bad += not ok
        print(('  ' if ok else '!!') + f' r{i} trips after {base} ms without a reset, {min(t)} to {max(t)} ms with one')
# Every real fault in inverter noise, five times each. Without the switch only shown.
with cf.ThreadPoolExecutor() as ex:
    for i, most in ((28, 700), (29, 3000), (32, 1000), (33, 500), (35, 500), (47, 1000), (48, 500), (49, 200), (54, 3000), (59, 3000), (66, 500)):
        o = list(ex.map(lambda s: run(str(i), RIG_NOISE=1, RIG_SEED=s), range(1, 6))); t = [drop(r) for r in o]
        ok = not relaxed or (min(t) > 0 and max(t) <= most and all(code(r.stdout) == 'L' for r in o)); bad += not ok
        print(('  ' if ok else '!!') + f' {i} in inverter noise: trips after {t} ms')
# 5 minutes of driving with +/-20 A of noise on the current sensor only.
import re
with cf.ThreadPoolExecutor() as ex:
    o = list(ex.map(lambda s: run('0', RIG_NOISE_A=20, RIG_SOC=.7, RIG_END=312000, RIG_SEED=s), range(1, 6)))
m = [re.search(r'limit ([\d.]+) A, learned resistance (\d+)', r.stdout) for r in o]
ok = not relaxed or all(float(k[1]) > 69 and 85 <= int(k[2]) <= 115 and 'drops 0' in r.stdout for k, r in zip(m, o)); bad += not ok
print(('  ' if ok else '!!') + ' +/-20 A for 5 min: average limit, learned resistance ' + ', '.join(f'{k[1]} A {k[2]} %' for k in m))
# Warm pack, 20 s pulls for 13 min: the limit stays, and with twice the table
# resistance it comes back within about 2 s of the pause (before: 330 s at 0 A).
for name, end, env, good in (
        ('35 C air', 790000, dict(RIG_AMB=35, RIG_PULL='70,20,10,10'), lambda low, dead, now, cell: low > 69.8 and cell > 2800),
        ('twice the resistance', 790000, dict(RIG_AMB=25, RIG_R=2, RIG_PULL='70,20,1,40'), lambda low, dead, now, cell: dead < 30000 and now > 69.8 and cell > 2800)):
    r = run('0', RIG_SOC=.88, RIG_END=end, **env); m = re.search(r'limit ([\d.]+) A at \d+ ms, 0 A for (\d+) ms, limit now ([\d.]+) A, lowest cell (\d+)', r.stdout)
    ok = bool(m) and good(*map(float, m.groups())) and 'drops 0' in r.stdout; bad += not ok
    print(('  ' if ok else '!!') + f' {name}: ' + (m.group(0) if m else r.stdout.strip()[-200:]))
# AMS_CURRENT_STREAM: four different ways to stop it, at any time in the cycle. Heating by a real ripple and by noise.
if 'stream starts' in run('0').stdout:
    with cf.ThreadPoolExecutor() as ex:
        o = list(ex.map(lambda a: run('0', RIG_STOP=a), range(6000, 6040)))
    ok = all(r.returncode == 0 and 'drops 0' in r.stdout and 'stream starts 5' in r.stdout for r in o); bad += not ok
    print(('  ' if ok else '!!') + f' stream stopped four times: {len(o)} runs, started again each time, no reading lost')
    heat = lambda **e: float(re.search(r'heating ([\d.]+) %', run('0', RIG_SOC=.7, RIG_END=60000, **e).stdout)[1])
    clean, real, noise = heat(), heat(RIG_RIPPLE=20), heat(RIG_PICKUP=100)
    ok = 98 < real < 102 and 95 < noise < 105; bad += not ok
    print(('  ' if ok else '!!') + f' heating against the real one: {clean} %, with a real 20 A ripple at 215 Hz {real} %, with +/-100 A of pickup {noise} %')
sys.exit('FAIL AMS fault rig' if bad or wrong or n != len(expect) else print('PASS AMS fault rig') or 0)
