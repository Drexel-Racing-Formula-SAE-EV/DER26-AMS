#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""Energy budget for the endurance race: used so far, against the plan for the laps done.

  race_budget.py my_profile.toml --live http://raspberrypi.local:8080    in the pit, from the Pi's page
  race_budget.py my_profile.toml PI0001.BIN --laps laps.csv              afterwards, from a log

In the pit: Enter for each finished lap, u takes one back, q ends. After a restart of the AMS
c goes on from the last totals, if the car stood still meanwhile. --matched-start says that
the pack is as in the profile: charge, temperature and cooling. The AMS counts since it started,
so what it used before the race is in the budget too, and nothing refills it. The state is saved
next to the profile, so the tool can be closed and opened again. --new starts another race.

It only reads. Nothing here changes what the car does. Needs Python 3.11 and nothing else.
docs/ams/RACE_ENERGY.md explains the numbers.
"""
import argparse
import csv
import json
import math
import os
import struct
import sys
import threading
import time
import tomllib
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ENERGY, CHARGE, THERMAL = 0x6CC, 0x6CD, 0x682
BITS = {"bit": 1, "u4": 4, "u8": 8, "u16": 16, "i16": 16, "u24": 24}
WAITING, COUNTING, STALE_AMS, BROKEN = range(4)
REASONS = {1: "BMS_OK was high before the first complete reading", 2: "no good reading for 10 s",
           3: "the current calibration changed", 4: "the AMS count went wrong"}
STALE_S = 3.0           # no message for so long
RESTART_S = 15.0        # the AMS start may seem to move this much: slow WiFi, clocks
OUTSIDE_S = 10.0        # cells outside the temperatures of the profile
RESTARTED = "the AMS started again"
FORECAST_LAPS = 3
SHOWS_PLAN = ("ACTIVE", "RESERVE", "COMPLETE")


def message_list(ids):
    listed = tomllib.loads((ROOT / "can/messages.toml").read_text(encoding="utf-8"))
    return {m["id"]: m["fields"] for m in listed.values() if m["id"] in ids}


MESSAGES = message_list((ENERGY, CHARGE, THERMAL))


def decode(can_id, data):
    out = {}
    for name, f in MESSAGES[can_id].items():
        byte, _, bit = f["at"].partition(".")
        kind = f.get("type", "bit")
        size = max(BITS[kind] // 8, 1)
        raw = int.from_bytes(data[int(byte):int(byte) + size], "big", signed=kind[0] == "i")
        if BITS[kind] < 8:
            raw = raw >> int(bit or 0) & (1 << BITS[kind]) - 1
        out[name] = raw * f["scale"] if "scale" in f else raw
    return out


def load_profile(path):
    """The profile, or why there is none."""
    try:
        p = tomllib.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError) as error:
        return None, f"profile: {error}"
    known = {"evidence", "wh_lower", "ah_lower", "reserve", "laps", "calibration", "min_c", "max_c"}
    if missing := sorted(known - p.keys()):
        return None, "the profile has no " + ", ".join(missing)
    if unknown := sorted(p.keys() - known):
        return None, "the profile has unknown entries: " + ", ".join(unknown)

    def number(name, low, high):
        v = p[name]
        return type(v) in (int, float) and math.isfinite(v) and low <= v <= high

    if not (isinstance(p["evidence"], str) and p["evidence"].strip()):
        return None, "the profile does not name the runs it comes from"
    good = (number("wh_lower", 1, 6350) and number("ah_lower", 0.01, 25.2) and number("reserve", 0.001, 0.999)
            and number("min_c", 0, 60) and number("max_c", 0, 60) and p["min_c"] < p["max_c"]
            and type(p["laps"]) is int and 1 <= p["laps"] <= 500
            and type(p["calibration"]) is int and p["calibration"] > 0)
    if not good or p["wh_lower"] > 252 * p["ah_lower"]:     # 60 cells of 4.2 V
        return None, "a number in the profile is not possible"
    return p, ""


class Budget:
    """feed() gets each CAN message, lap() each finished lap. now: seconds of any clock."""

    KEPT = ("laps", "latched", "why", "marks", "best", "ams_start", "seen", "before", "restarts", "unseen_s", "gap_from", "outside")

    def __init__(self, profile, why="", matched=False):
        self.profile, self.why = profile, why
        self.matched = matched
        self.latched = ""                   # LOST or RESERVE
        self.laps = 0
        self.marks = []                     # Wh and Ah used at each lap
        self.energy = self.charge = None
        self.seen = -math.inf
        self.best = [0.0] * 5               # Wh out and in, Ah out and in, s estimated: only go up
        self.before = [0.0] * 5             # the same from before the last restart of the AMS
        self.restarts, self.unseen_s = 0, 0.0
        self.gap_from = None                # last message before that restart
        self.ams_start = None               # on our clock
        self.outside = None                 # lowest and highest temperature outside the profile
        self.outside_since = None

    # ---- to keep over a restart of this tool
    def saved(self):
        return {k: getattr(self, k) for k in self.KEPT} | {"profile": self.profile}

    def restore(self, old):
        if old["profile"] != self.profile:
            raise ValueError("the saved race has another profile. Start a new one with --new")
        for k in self.KEPT:
            setattr(self, k, old[k])
        self.matched = True

    def lose(self, why):
        if self.latched != "LOST":
            self.latched, self.why = "LOST", why

    def new_clock(self):
        """The next log: its time starts at 0 again."""
        self.seen, self.ams_start, self.outside_since, self.gap_from = -math.inf, None, None, None

    def carry_on(self):
        """After a restart of the AMS: add its new count to the old one. Only the crew knows
        that the car stood still in between. False: this is not such a case."""
        if self.latched != "LOST" or self.why != RESTARTED:
            return False
        self.before = [a + b for a, b in zip(self.before, self.best)]
        self.best = [0.0] * 5
        self.gap_from = self.seen if math.isfinite(self.seen) else None
        self.energy = self.charge = self.ams_start = None
        self.latched = self.why = ""
        self.restarts += 1
        return True

    def feed(self, now, can_id, data):
        if can_id not in MESSAGES or len(data) != 8 or not self.profile or not self.matched:
            return
        m = decode(can_id, data)
        if can_id == THERMAL:
            self._temperature(now, m)
            return
        if can_id == ENERGY:
            if m["state"] == BROKEN:
                self.lose("the AMS stopped counting" if not self.charge else
                          REASONS.get(self.charge["reason"], "the AMS stopped counting"))
            if m["state"] == WAITING:
                if any(self.best):
                    self.lose(RESTARTED)
                return
            start = now - m["running"]
            if self.ams_start is not None and m["running"] < 65535 and abs(start - self.ams_start) > RESTART_S:
                self.lose(RESTARTED)
            if self.gap_from is not None and self.latched != "LOST":
                self.unseen_s += max(0.0, start - self.gap_from)
                self.gap_from = None
            self.ams_start = start
            self.energy, at = m, 0
            if m["state"] != STALE_AMS and self.latched != "LOST":
                self.seen = now
        else:
            self.charge, at = m, 2
            if m["reason"]:
                self.lose(REASONS.get(m["reason"], "the AMS stopped counting"))
            elif self.energy and m["calibration"] != self.profile["calibration"] & 255:
                self.lose("the current calibration is not that of the profile")
        counts = [m["discharged"], m["returned"]] + ([m["estimated"]] if at else [])
        if any(new < old for new, old in zip(counts, self.best[at:])):
            self.lose(RESTARTED)
        elif self.latched != "LOST":        # a restart that only the time shows can have a higher count
            self.best[at:at + len(counts)] = counts
        if self.energy and self.charge and not self.latched:
            wh, ah = self.free()
            if wh <= 0 or ah <= 0:
                self.latched = "RESERVE"
                self.why = "energy" if ah > 0 else "charge" if wh > 0 else "energy and charge"

    def _temperature(self, now, m):
        # -32768 in units of 0.1 C is "not known"
        low, high = m["min_temp"], m["max_temp"]
        if low < -3000 or high < -3000:
            return
        if self.profile["min_c"] <= low and high <= self.profile["max_c"]:
            self.outside_since = None
        elif self.outside_since is None:
            self.outside_since = now
        elif now - self.outside_since >= OUTSIDE_S:
            was = self.outside or [low, high]
            self.outside = [min(low, was[0]), max(high, was[1])]

    def allowance(self):
        return [self.profile[k] * (1 - self.profile["reserve"]) for k in ("wh_lower", "ah_lower")]

    def used(self):
        """No credit for energy that came back."""
        return [self.count(0), self.count(2)]

    def count(self, i):
        return self.before[i] + self.best[i]

    def free(self):
        return [max(0.0, a - u) for a, u in zip(self.allowance(), self.used())]

    def target(self):
        """Wh for each lap still to go, so that neither energy nor charge reaches the reserve."""
        left = self.profile["laps"] - self.laps
        wh, ah = self.free()
        used_wh, used_ah = self.used()
        return min(wh, ah * used_wh / used_ah if used_ah else wh) / left if left else None

    def forecast(self):
        """What is left above the reserve at the finish, Wh and Ah, if the rest goes like the last
        laps. Less than 0: into the reserve. The first lap has the time before the race in it."""
        marks = self.marks[-FORECAST_LAPS - 1:]
        left = self.profile["laps"] - self.laps
        if len(marks) < 2:
            return None
        out = []
        for whole, now, first, last in zip(self.allowance(), self.used(), marks[0], marks[-1]):
            lap = (last - first) / (len(marks) - 1)
            # A slow lap shows before it is over.
            out.append(whole - max(last + lap * left, now + lap * max(left - 1, 0)))
        return out

    def lap(self):
        """False: not counted, all laps are done."""
        if not self.profile or self.laps >= self.profile["laps"]:
            return False
        self.laps += 1
        self.marks.append(self.used())
        return True

    def undo(self):
        if self.laps:
            self.laps -= 1
            self.marks.pop()

    def status(self, now):
        if not self.profile:
            return "UNAVAILABLE"
        if self.latched == "LOST":
            return "LOST"
        if not self.matched:
            return "UNAVAILABLE"
        if not self.energy or not self.charge or now - self.seen > STALE_S:
            return "STALE"
        if self.latched:
            return self.latched
        return "COMPLETE" if self.laps == self.profile["laps"] else "ACTIVE"

    def row(self, now, laps_known=True):
        """Numbers that are not known are None."""
        status = self.status(now)
        names = ("used_wh", "used_ah", "net_wh", "net_ah", "free_wh", "free_ah", "delta_wh", "delta_ah",
                 "target_lap_wh", "finish_wh", "finish_ah", "last_lap_wh", "last_lap_ah", "estimated_s", "restarts", "unseen_s")
        out = {"status": status, "lap": self.laps if laps_known else None} | dict.fromkeys(names)
        if status not in SHOWS_PLAN:
            return out
        used, free, whole = self.used(), self.free(), self.allowance()
        out |= {"used_wh": used[0], "used_ah": used[1], "free_wh": free[0], "free_ah": free[1],
                "net_wh": used[0] - self.count(1), "net_ah": used[1] - self.count(3),
                "estimated_s": self.count(4), "restarts": self.restarts, "unseen_s": self.unseen_s}
        if laps_known:
            if status == "ACTIVE":
                out["target_lap_wh"] = self.target()
            if status != "COMPLETE" and (finish := self.forecast()):
                out["finish_wh"], out["finish_ah"] = finish
            for i, unit in enumerate(("wh", "ah")):
                out[f"delta_{unit}"] = whole[i] * self.laps / self.profile["laps"] - used[i]
                if len(self.marks) > 1:
                    out[f"last_lap_{unit}"] = self.marks[-1][i] - self.marks[-2][i]
        return out


def as_text(row, budget):
    laps = f"lap {row['lap']}/{budget.profile['laps']}  " if row["lap"] is not None and budget.profile else ""
    if row["status"] not in SHOWS_PLAN:
        why = budget.why or {"STALE": "no new numbers from the AMS",
                             "UNAVAILABLE": "not confirmed with --matched-start"}.get(row["status"], "")
        return f"{laps}{row['status']}: {why}" + (". c: go on, if the car stood still" if why == RESTARTED else "")

    def both(name, sign=""):
        if row[name + "_wh"] is None:
            return "-"
        return f"{row[name + '_wh']:{sign}.0f} Wh {row[name + '_ah']:{sign}.2f} Ah"
    state = row["status"] + (f" ({budget.why})" if row["status"] == "RESERVE" else "")
    text = f"{laps}{state} | plan {both('delta', '+')} | used {both('used')} | net {row['net_wh']:.0f} Wh | left {both('free')}"
    if row["target_lap_wh"] is not None:
        text += f" | USE {row['target_lap_wh']:.0f} Wh PER LAP"
    if row["last_lap_wh"] is not None:
        text += f" | last lap {row['last_lap_wh']:.0f} Wh"
    if row["finish_wh"] is not None:
        measured = [budget.profile[k] - a for k, a in zip(("wh_lower", "ah_lower"), budget.allowance())]
        finish = row["finish_wh"], row["finish_ah"]
        text += " | like the last laps: " + (
            "finish" if min(finish) >= 0 else
            "finish, but into the reserve" if all(f + m >= 0 for f, m in zip(finish, measured)) else "NO FINISH")
        text += f", {both('finish', '+')}"
    if row["estimated_s"]:
        text += f" | {row['estimated_s']:.0f} s estimated"
    if row["restarts"]:
        text += f" | AMS RESTARTED {row['restarts']}x, {row['unseen_s']:.0f} s not counted"
    if budget.outside:
        text += " | CELLS OUTSIDE THE PROFILE: {:.0f} to {:.0f} C".format(*budget.outside)
    return text


# ---- from a log of the ECU's SD card or of the Pi
RECORD, HEADER_SIZE = struct.Struct("<IIIBB8sH"), 32


def read_log(path):
    raw = Path(path).read_bytes()
    if raw[:7] != b"DERCAN1" or int.from_bytes(raw[10:12], "little") != RECORD.size:
        sys.exit(f"{path} is not a CAN log of the ECU or the Pi")
    body = raw[HEADER_SIZE:]
    for ms, _, can_id, dlc, flags, data, _ in RECORD.iter_unpack(body[:len(body) // RECORD.size * RECORD.size]):
        if flags & 3 == 1 and dlc == 8:         # standard id, not remote
            yield ms / 1000, can_id, data


def read_laps(path):
    """A CSV with the column seconds: time in the first log at which each lap ended."""
    with open(path, newline="", encoding="utf-8") as stream:
        laps = [float(row["seconds"]) for row in csv.DictReader(stream)]
    if not laps or not all(map(math.isfinite, laps)) or laps != sorted(set(laps)) or laps[0] < 0:
        raise ValueError(f"{path}: the lap times must go up")
    return laps


def from_logs(budget, logs, laps, over_restarts, out):
    columns = ["seconds", *budget.row(0), "outside_profile", "why"]
    writer = csv.DictWriter(out, columns)
    writer.writeheader()

    def write(at):
        row = budget.row(at, bool(laps))
        writer.writerow({"seconds": f"{at:.1f}", "outside_profile": int(bool(budget.outside)), "why": budget.why} |
                        {k: f"{v:.3f}" if isinstance(v, float) else v for k, v in row.items()})
    waiting, now, last = list(laps or ()), 0.0, ""
    if waiting and len(logs) > 1:
        raise ValueError("lap times need a single log")
    for path in logs:
        budget.new_clock()
        for now, can_id, data in read_log(path):
            while waiting and waiting[0] <= now:
                if not budget.lap():
                    raise ValueError("more laps than the profile has")
                write(waiting.pop(0))
            budget.feed(now, can_id, data)
            if budget.status(now) != last:
                last = budget.status(now)
                write(now)
                if over_restarts:
                    budget.carry_on()
    if waiting:
        raise ValueError(f"the log ends before lap {budget.laps + 1}")
    write(now)


# ---- live
def pi_messages(url):
    """(id, age in s, data) from the page of the Pi, Tools/telemetry in DER26-ECU, once a second."""
    with urllib.request.urlopen(url.rstrip("/") + "/stream", timeout=10) as stream:
        for line in stream:
            if line.startswith(b"data: "):
                for can_id, standard, _, age, text, _ in json.loads(line[6:]).get("ids", ()):
                    if standard and can_id in MESSAGES:
                        yield can_id, age, bytes.fromhex(text)


def live(budget, url, save):
    lock, problem, ended = threading.Lock(), ["connecting"], threading.Event()

    def listen():
        while not ended.is_set():
            try:
                for can_id, age, data in pi_messages(url):
                    problem[0] = ""
                    with lock:
                        if age <= STALE_S:
                            budget.feed(time.time() - age, can_id, data)
                problem[0] = "the page of the Pi ended the connection"
            except (OSError, ValueError) as error:
                problem[0] = f"no connection to {url}: {error}"
            time.sleep(1)

    def show():
        while not ended.wait(1):
            with lock:
                save()
                text = as_text(budget.row(time.time()), budget)
            if problem[0]:
                text += f" [{problem[0]}]"
            print(f"\r\033[K{text}", end="", flush=True)
    for job in (listen, show):
        threading.Thread(target=job, daemon=True).start()
    try:
        for line in sys.stdin:
            word = line.strip().lower()
            if word == "q":
                break
            with lock:
                if word == "u":
                    budget.undo()
                elif word == "c" and not budget.carry_on():
                    print("c is only for a restart of the AMS")
                elif word == "" and not budget.lap():
                    print("all laps are done")
                save()
                print(as_text(budget.row(time.time()), budget))
    except KeyboardInterrupt:
        pass
    ended.set()
    with lock:
        save()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("profile", type=Path)
    parser.add_argument("logs", type=Path, nargs="*", help="CAN###.BIN or PI####.BIN")
    parser.add_argument("--laps", type=Path, help="CSV with the column seconds, the end of each lap in the log")
    parser.add_argument("--live", metavar="URL", help="page of the Raspberry Pi")
    parser.add_argument("--matched-start", action="store_true", help="the pack is as in the profile")
    parser.add_argument("--over-restarts", action="store_true", help="logs: as c in the pit")
    parser.add_argument("--new", action="store_true", help="forget the saved race")
    args = parser.parse_args()
    if bool(args.live) == bool(args.logs):
        parser.error("give one of them: logs, or --live")
    profile, why = load_profile(args.profile)
    budget = Budget(profile, why, args.matched_start)
    if not profile:
        print(f"UNAVAILABLE: {why}")
        return 1
    try:
        if args.logs:
            from_logs(budget, args.logs, read_laps(args.laps) if args.laps else None, args.over_restarts, sys.stdout)
            return 0
        file = args.profile.with_suffix(".race.json")
        if args.new and file.exists():
            file.rename(file.with_name(f"{file.stem}.{int(time.time())}.json"))
        if file.exists():
            budget.restore(json.loads(file.read_text(encoding="utf-8")))
            print(f"goes on with the race in {file}")

        def save():
            if budget.matched:
                part = file.with_suffix(".part")
                part.write_text(json.dumps(budget.saved()), encoding="utf-8")
                os.replace(part, file)
        live(budget, args.live, save)
        return 0
    except (OSError, ValueError, KeyError) as error:
        print(f"{type(error).__name__}: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
