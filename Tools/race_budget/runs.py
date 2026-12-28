#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""Works on logs of whole runs, CAN###.BIN of the ECU or PI####.BIN, one file for each run.

  runs.py profile RUN1.BIN RUN2.BIN > my_profile.toml    what the pack gave, for race_budget.py
  runs.py check RUN.BIN                                  counted charge against the charge estimate

profile takes the lowest Wh and Ah of the runs until the first group is empty, --empty volts for
1 s. What came back in between is taken off, and a gap in the log counts nothing, so the numbers
can only be too low. laps, reserve and what the log does not know are left for you to fill in.

docs/ams/RACE_ENERGY.md explains the numbers.
"""
import argparse
import sys
from pathlib import Path

import race_budget as rb

STATUS, ELECTRICAL, HEALTH, CELL_INFO = 0x680, 0x681, 0x683, 0x6C1
rb.MESSAGES |= rb.message_list((STATUS, ELECTRICAL, HEALTH, CELL_INFO))
CAPACITY_AH = 25.2      # 6 cells of 4.2 Ah, AMS/config/ams_pack_config.h
EMPTY_S = 1.0           # so long at the limit: not just one sag
GAP_S = 0.5             # the pack current comes every 0.1 s
MIN_DROP = 20.0         # % of charge, less says nothing
MAX_OFF = 0.10


class Run:
    """The totals of one log, until the first group is empty."""

    def __init__(self, path, empty_v=None):
        self.path = path
        self.wh = self.ah = self.gap_s = self.seconds = 0.0
        self.empty = None                   # segment and group, both from 0
        self.lowest_mv = self.low_c = self.high_c = self.calibration = None
        self.start_charge = self.end_charge = None      # % of the weakest cell, the start only at rest
        self.end_at_rest = False
        self.from_ams = False               # Wh and Ah counted by the AMS itself
        energy, charge = [], []             # first and last count of the AMS
        last = good = where = low_since = start = None
        for now, can_id, data in rb.read_log(path):
            if can_id not in rb.MESSAGES:
                continue
            m = rb.decode(can_id, data)
            if can_id == STATUS:
                good = m["voltage_valid"] and m["current_valid"]
            elif can_id == HEALTH:
                where = m["min_cell_segment"], m["min_cell_index"]
            elif can_id == ELECTRICAL and good:
                watt = m["pack_voltage"] * m["pack_current"]
                if last and 0 < now - last[0] <= GAP_S:
                    step = (now - last[0]) / 3600
                    self.ah += step * (m["pack_current"] + last[1]) / 2
                    self.wh += step * (watt + last[2]) / 2
                elif last:
                    self.gap_s += now - last[0]
                last = now, m["pack_current"], watt
                start = now if start is None else start
                self.seconds = now - start
                if m["min_cell"]:
                    self.lowest_mv = min(self.lowest_mv or 9999, m["min_cell"])
                    if not empty_v or m["min_cell"] > empty_v * 1000:
                        low_since = None
                    elif low_since is None:
                        low_since = now
                    elif now - low_since >= EMPTY_S:
                        self.empty = where or ("?", "?")
                        break
            elif can_id == rb.THERMAL and m["min_temp"] > -3000 and m["max_temp"] > -3000:
                self.low_c = min(m["min_temp"], 999 if self.low_c is None else self.low_c)
                self.high_c = max(m["max_temp"], -999 if self.high_c is None else self.high_c)
            elif can_id == CELL_INFO and m["weakest_valid"]:
                self.end_at_rest = not m["weakest_held"]
                if self.start_charge is None and self.end_at_rest and abs(self.ah) < 0.1:
                    self.start_charge = m["weakest_charge"]
                self.end_charge = m["weakest_charge"]
            elif can_id == rb.ENERGY and m["state"] == rb.COUNTING:
                energy = [energy[0] if energy else m, m]
            elif can_id == rb.CHARGE and m["calibration"]:
                charge = [charge[0] if charge else m, m]
                self.calibration = m["calibration"]
        if last is None:
            raise ValueError(f"{path}: no valid pack voltage and current")
        # The count of the AMS is better, but where it had to estimate it is too high.
        if energy and charge and charge[1]["estimated"] == 0 and charge[1]["reason"] == 0:
            wh, ah = ([b[k] - a[k] for k in ("discharged", "returned")] for a, b in (energy, charge))
            if min(wh + ah) >= 0 and self.gap_s == 0:
                self.wh, self.ah, self.from_ams = wh[0] - wh[1], ah[0] - ah[1], True

    def text(self):
        end = (f"empty in segment {self.empty[0]}, group {self.empty[1]} (from 0)" if self.empty else
               f"not empty, lowest group {self.lowest_mv or 0} mV")
        return (f"{Path(self.path).name}: {self.wh:.0f} Wh, {self.ah:.2f} Ah in {self.seconds / 60:.0f} min, {end}, "
                f"{'counted by the AMS' if self.from_ams else 'added up from the log'}"
                + (f", {self.gap_s:.0f} s missing in the log" if self.gap_s else ""))


def profile(paths, empty_v, out, note):
    runs = [Run(p, empty_v) for p in paths]
    for run in runs:
        print(run.text(), file=note)
        if not run.empty:
            print("   the pack can give more than this run took", file=note)
    wh, ah = min(r.wh for r in runs), min(r.ah for r in runs)
    if wh <= 0 or ah <= 0:
        raise ValueError("a run took nothing out of the pack")
    calibrations = {r.calibration for r in runs}
    known = calibrations.pop() if len(calibrations) == 1 else None
    cold = [r.low_c for r in runs if r.low_c is not None]
    warm = [r.high_c for r in runs if r.high_c is not None]
    lines = [f"# {run.text()}" for run in runs]
    # Rounded down, a TOML string with ' has no escapes.
    lines += ["evidence = '" + ", ".join(Path(p).name for p in paths).replace("'", " ") + f"; until the lowest group is at {empty_v:g} V'",
              f"wh_lower = {int(wh * 10) / 10}", f"ah_lower = {int(ah * 1000) / 1000}",
              "# reserve = 0.10      # your choice: the part that the race must not use",
              "# laps = 22           # of the race",
              f"calibration = {known}" if known else "# calibration = 2     # AMS_DHAB_CAL_ID of the runs, not in these logs"]
    if cold and warm:
        lines += [f"min_c = {min(cold):.1f}", f"max_c = {max(warm):.1f}"]
    else:
        lines += ["# min_c = 15.0         # cell temperatures of the runs, not in these logs", "# max_c = 50.0"]
    print("\n".join(lines), file=out)


def check(path, capacity, out):
    """True: agrees. None: can't tell."""
    run = Run(path)
    print(run.text(), file=out)
    first, end = run.start_charge, run.end_charge
    if first is None or first - end < MIN_DROP:
        print(f"Can't tell: needs the estimate at rest at the start, and a drop of {MIN_DROP:.0f} %.", file=out)
        return None
    if run.gap_s > 0.01 * run.seconds:
        print("Can't tell: too much is missing in the log.", file=out)
        return None
    implied = run.ah / (first - end) * 100
    off = implied / capacity - 1
    print(f"Estimate {first:.1f} to {end:.1f} %. With the counted {run.ah:.2f} Ah the weakest group would have "
          f"{implied:.1f} Ah, expected {capacity:.1f} Ah ({off:+.0%})." + ("" if run.end_at_rest else " No rest at the end."), file=out)
    if abs(off) <= MAX_OFF:
        print("They agree.", file=out)
        return True
    print("They DISAGREE. Check the current sensor (zero and scale), then the capacity of the cells, then the "
          "battery tables. Don't pace with this until it is clear.", file=out)
    return False


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("what", choices=("profile", "check"))
    parser.add_argument("logs", type=Path, nargs="+")
    parser.add_argument("--empty", type=float, default=3.0, help="V of the lowest group, default 3.0 (the AMS warns there)")
    parser.add_argument("--capacity", type=float, default=CAPACITY_AH, help="Ah of a healthy group, default 25.2")
    args = parser.parse_args()
    if not 2.5 <= args.empty <= 3.6 or not 1 <= args.capacity <= 100:
        parser.error("--empty is 2.5 to 3.6 V, --capacity 1 to 100 Ah")
    try:
        if args.what == "profile":
            profile(args.logs, args.empty, sys.stdout, sys.stderr)
            return 0
        return 0 if all([check(p, args.capacity, sys.stdout) is not False for p in args.logs]) else 2
    except (OSError, ValueError) as error:
        print(error, file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
