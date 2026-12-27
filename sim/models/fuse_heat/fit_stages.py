#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""Fit the four heat stages of the fuse model to the melt curve.

    fit_stages.py            print the table for AMS/logic/current/ams_fuse_heat.c
    fit_stages.py --check    fail if the table in the firmware is not this fit

The melt curve is read from ams_fuse_observer.c, so there is one copy of it. A
current I that just melts the fuse after t seconds must bring the heat to 1.0:

    I^2 * sum(a_i * (1 - exp(-t / tau_i))) = 1

The fit makes the largest error in current as small as it can. It needs only
the Python standard library and always gives the same answer.
"""
import argparse
import math
import re
import sys
from pathlib import Path

CURRENT = Path(__file__).resolve().parents[3] / "AMS/logic/current"
# Start values: spread evenly over the time range of the curve.
START_TAU_S = (0.01, 0.2, 3.0, 40.0)
NUMBER = r"([0-9.]+(?:e[-+]?[0-9]+)?)f"


def pairs(source: Path, table: str) -> list[tuple[float, float]]:
    text = source.read_text(encoding="utf-8")
    block = re.search(rf"{table}\[[^\]]*\] = \{{(.*?)\n\}};", text, re.S)
    if block is None:
        sys.exit(f"{table} not found in {source}")
    return [(float(a), float(b)) for a, b in
            re.findall(rf"\{{{NUMBER}, {NUMBER}\}}", block[1])]


def errors(curve, stages):
    """Error in melting current at each curve point, as a fraction."""
    return [1.0 / (amps * math.sqrt(sum(a * -math.expm1(-t / tau)
                                        for tau, a in stages))) - 1.0
            for amps, t in curve]


def solve(matrix, right):
    n = len(right)
    rows = [row[:] + [value] for row, value in zip(matrix, right)]
    for i in range(n):
        pivot = max(range(i, n), key=lambda r: abs(rows[r][i]))
        rows[i], rows[pivot] = rows[pivot], rows[i]
        for r in range(i + 1, n):
            f = rows[r][i] / rows[i][i]
            rows[r] = [x - f * y for x, y in zip(rows[r], rows[i])]
    out = [0.0] * n
    for i in reversed(range(n)):
        out[i] = (rows[i][n] - sum(rows[i][k] * out[k]
                                   for k in range(i + 1, n))) / rows[i][i]
    return out


def least_squares(curve, p, power):
    """Levenberg-Marquardt on log(tau), log(a), for sum(|error|^power)."""
    def stages(q):
        return [(math.exp(q[2 * i]), math.exp(q[2 * i + 1]))
                for i in range(len(q) // 2)]

    def residuals(q):
        return [math.copysign(abs(100.0 * e) ** (power / 2.0), e)
                for e in errors(curve, stages(q))]

    r = residuals(p)
    cost, damping, n = sum(x * x for x in r), 1e-2, len(p)
    for _ in range(3000):
        jac = []
        for k in range(n):
            q = p[:]
            q[k] += 1e-6
            jac.append([(x - y) / 1e-6 for x, y in zip(residuals(q), r)])
        normal = [[sum(x * y for x, y in zip(jac[i], jac[j]))
                   for j in range(n)] for i in range(n)]
        gradient = [-sum(x * y for x, y in zip(jac[i], r)) for i in range(n)]
        while damping < 1e12:
            step = solve([[normal[i][j] + (damping * (normal[i][i] + 1e-9)
                                           if i == j else 0.0)
                           for j in range(n)] for i in range(n)], gradient)
            if max(map(abs, step)) < 1.0:
                q = [x + s for x, s in zip(p, step)]
                trial = residuals(q)
                new = sum(x * x for x in trial)
                if new < cost:
                    break
            damping *= 4.0
        else:
            return p
        done = cost - new < 1e-13 * cost
        p, r, cost, damping = q, trial, new, max(damping / 4.0, 1e-12)
        if done:
            return p
    return p


def fit(curve, tau=START_TAU_S):
    p = [x for t in tau for x in (math.log(t), math.log(1e-5))]
    for power in (2, 4, 8, 16):
        p = least_squares(curve, p, power)
    return sorted((math.exp(p[2 * i]), math.exp(p[2 * i + 1]))
                  for i in range(len(tau)))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--check", action="store_true")
    check = parser.parse_args().check
    curve = pairs(CURRENT / "ams_fuse_observer.c", "EAC14_80_TYPICAL_CURVE")
    stages = [(float(f"{tau:.4g}"), float(f"{a:.4g}")) for tau, a in fit(curve)]
    if check:
        firmware = pairs(CURRENT / "ams_fuse_heat.c", "FUSE_HEAT_STAGES")
        if len(firmware) != len(stages) or any(
                abs(x / y - 1.0) > 0.01
                for got, want in zip(firmware, stages)
                for x, y in zip(got, want)):
            sys.exit(f"FAIL firmware table {firmware} is not the fit {stages}")
        stages = firmware
    else:
        for tau, a in stages:
            print(f"    {{{tau:g}f, {a:.3e}f}},")
    worst = max(map(abs, errors(curve, stages)))
    print(f"{'PASS ' if check else ''}{len(curve)} curve points within "
          f"{100 * worst:.2f}% in current, melts at "
          f"{sum(a for _, a in stages) ** -0.5:.0f} A steady")
    return 0


if __name__ == "__main__":
    sys.exit(main())
