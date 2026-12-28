#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""Tests race_budget.py with made-up messages, without hardware. No number here is of the real pack."""
import http.server
import io
import json
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

import race_budget as rb
import runs

TOOL = Path(rb.__file__)
PROFILE = {"evidence": "made up", "wh_lower": 4000.0, "ah_lower": 20.0, "reserve": 0.1, "laps": 20,
           "calibration": 2, "min_c": 15, "max_c": 50}


def energy(running, wh, back=0.0, state=rb.COUNTING, seq=0):
    return bytes([state | seq << 4]) + int(running).to_bytes(2, "big") + round(wh * 100).to_bytes(3, "big") \
        + round(back * 10).to_bytes(2, "big")


def charge(ah, back=0.0, reason=0, estimated=0, calibration=2, seq=0):
    return bytes([reason | seq << 4, estimated, calibration]) + round(ah * 10000).to_bytes(3, "big") \
        + round(back * 1000).to_bytes(2, "big")


def thermal(low, high):
    return b"".join(round(v * 10).to_bytes(2, "big", signed=True) for v in (high, low, low)) + bytes(2)


def write_profile(folder, **changes):
    path = Path(folder) / "profile.toml"
    path.write_text("".join(f"{k} = {json.dumps(v)}\n" for k, v in (PROFILE | changes).items() if v is not None))
    return path


class Car:
    """An AMS that started at `start` on the clock of the tool."""

    def __init__(self, budget, start=0.0):
        self.budget, self.start = budget, start

    def send(self, now, wh, ah, back_wh=0.0, back_ah=0.0):
        self.budget.feed(now, rb.ENERGY, energy(now - self.start, wh, back_wh))
        self.budget.feed(now, rb.CHARGE, charge(ah, back_ah))


class BudgetTest(unittest.TestCase):
    def setUp(self):
        self.budget = rb.Budget(dict(PROFILE), matched=True)
        self.car = Car(self.budget)

    def hour(self, wh, ah, back=0.0, skip=lambda t: False):
        """One hour in 20 laps. Gives when the reserve was reached."""
        reached = None
        for t in range(1, 3601):
            if not skip(t):
                self.car.send(t, wh * t / 3600, ah * t / 3600, back * wh * t / 3600, back * ah * t / 3600)
            if t % 180 == 0:
                self.assertTrue(self.budget.lap())
            if reached is None and self.budget.status(t) == "RESERVE":
                reached = t
        return reached

    def test_hour(self):
        self.assertIsNone(self.hour(3400, 17))
        row = self.budget.row(3600)
        self.assertEqual(row["status"], "COMPLETE")
        self.assertAlmostEqual(row["free_wh"], 200, delta=0.1)
        self.assertAlmostEqual(row["delta_ah"], 1, delta=0.01)
        self.assertAlmostEqual(row["last_lap_wh"], 170, delta=0.1)
        self.assertIsNone(row["target_lap_wh"])
        self.assertIsNone(row["finish_wh"])
        self.assertFalse(self.budget.lap())

    def test_reserve_by_energy_and_by_charge(self):
        self.assertAlmostEqual(self.hour(4000, 17), 3240, delta=2)
        self.assertEqual(self.budget.why, "energy")
        self.setUp()
        self.assertAlmostEqual(self.hour(3400, 20), 3240, delta=2)
        self.assertEqual(self.budget.why, "charge")

    def test_regen_gives_no_credit(self):
        self.assertAlmostEqual(self.hour(4000, 17, back=0.2), 3240, delta=2)
        self.assertAlmostEqual(self.budget.row(3600)["net_wh"], 3200, delta=0.2)

    def test_dropped_messages_lose_nothing(self):
        self.assertIsNone(self.hour(3400, 17, skip=lambda t: t % 7 or 1000 < t < 1200))
        self.car.send(3600, 3400, 17)
        self.assertAlmostEqual(self.budget.row(3600)["used_wh"], 3400, delta=0.01)

    def test_plan_and_pace(self):
        self.car.send(100, 900, 4)
        row = self.budget.row(100)
        self.assertAlmostEqual(row["delta_wh"], -900)
        for _ in range(4):
            self.budget.lap()
        row = self.budget.row(100)
        self.assertAlmostEqual(row["delta_wh"], 3600 * 4 / 20 - 900)
        self.assertAlmostEqual(row["target_lap_wh"], 2700 / 16)
        self.budget.undo()
        self.assertEqual((self.budget.laps, len(self.budget.marks)), (3, 3))

    def test_target_uses_the_tighter_budget(self):
        self.budget.lap()
        self.car.send(100, 1000, 10)                    # 2600 Wh left, but only 8 Ah of 100 Wh each
        self.assertAlmostEqual(self.budget.row(100)["target_lap_wh"], 800 / 19)

    def drive(self, *laps):
        """Laps of so many Wh, at 200 V."""
        for wh in laps:
            used = self.budget.used()[0] + wh
            self.car.send(self.budget.laps + 1, used, used / 200)
            self.budget.lap()
        return self.budget.row(self.budget.laps)

    def test_forecast(self):
        self.assertIsNone(self.drive(300)["finish_wh"])
        row = self.drive(150, 150, 150)
        self.assertAlmostEqual(row["finish_wh"], 3600 - 750 - 16 * 150)
        self.assertIn("like the last laps: finish, +450 Wh", rb.as_text(row, self.budget))
        # Only the last three count
        row = self.drive(190, 190, 190)
        self.assertAlmostEqual(row["finish_wh"], 3600 - 1320 - 13 * 190)
        self.assertIn("finish, but into the reserve, -190 Wh", rb.as_text(row, self.budget))
        # A slow lap shows before it ends
        self.car.send(8, 1320 + 450, 1770 / 200)
        self.assertAlmostEqual(self.budget.row(8)["finish_wh"], 3600 - 1770 - 12 * 190)
        self.assertIn("NO FINISH", rb.as_text(self.budget.row(8), self.budget))

    def test_forecast_in_the_reserve(self):
        row = self.drive(*[185] * 19, 100)
        self.assertEqual(row["status"], "RESERVE")
        self.assertIsNone(row["target_lap_wh"])
        self.setUp()
        row = self.drive(*[191] * 19)
        self.assertEqual(row["status"], "RESERVE")
        self.assertIn("finish, but into the reserve", rb.as_text(row, self.budget))

    def test_no_pace_without_laps(self):
        self.car.send(100, 900, 4)
        row = self.budget.row(100, laps_known=False)
        self.assertEqual(row["free_wh"], 2700)
        self.assertTrue(all(row[k] is None for k in ("lap", "delta_wh", "target_lap_wh", "finish_wh", "last_lap_wh")))

    def test_reserve_stays(self):
        self.car.send(10, 3700, 10)
        self.assertEqual(self.budget.status(10), "RESERVE")
        for _ in range(20):
            self.budget.lap()
        self.car.send(11, 3700, 10, back_wh=500)
        self.assertEqual(self.budget.status(11), "RESERVE")

    def test_stale_hides_numbers_and_comes_back(self):
        self.car.send(10, 100, 1)
        row = self.budget.row(14)
        self.assertEqual(row["status"], "STALE")
        self.assertEqual({v for k, v in row.items() if k not in ("status", "lap")}, {None})
        self.assertIn("STALE", rb.as_text(row, self.budget))
        self.car.send(20, 110, 1.1)
        self.assertEqual(self.budget.status(20), "ACTIVE")
        # The AMS has no new measurement, but still sends
        for t in range(21, 26):
            self.budget.feed(t, rb.ENERGY, energy(t, 110, state=rb.STALE_AMS))
        self.assertEqual(self.budget.status(25), "STALE")

    def test_driver_change(self):
        self.car.send(1800, 1700, 8.5)
        for t in range(1801, 2000):
            self.car.send(t, 1700, 8.5)
        self.assertEqual(self.budget.row(1999)["used_wh"], 1700)
        self.assertEqual(self.budget.status(1999), "ACTIVE")

    def test_restart_is_lost_for_good(self):
        def after(what):
            self.setUp()
            self.car.send(1800, 1700, 8.5)
            what()
            self.assertEqual(self.budget.status(1900), "LOST")
            self.car.send(1900, 1800, 9)
            self.assertEqual(self.budget.status(1900), "LOST")
            self.assertIsNone(self.budget.row(1900)["free_wh"])
        after(lambda: Car(self.budget, 1850).send(1900, 5, 0.1))
        after(lambda: Car(self.budget, 1850).send(1900, 1750, 9))       # only the running time tells
        after(lambda: self.budget.feed(1900, rb.ENERGY, energy(0, 0, state=rb.WAITING)))
        after(lambda: self.budget.feed(1900, rb.CHARGE, charge(0.1)))
        after(lambda: self.budget.feed(1900, rb.ENERGY, energy(1900, 1800, state=rb.BROKEN)))
        after(lambda: self.budget.feed(1900, rb.CHARGE, charge(9, reason=2)))
        after(lambda: self.budget.feed(1900, rb.CHARGE, charge(9, calibration=3)))

    def test_slow_wifi_is_no_restart(self):
        self.car.send(1800, 1700, 8.5)
        self.budget.feed(1812, rb.ENERGY, energy(1804, 1702))
        self.budget.feed(1812, rb.ENERGY, energy(1812, 1705))
        self.assertEqual(self.budget.status(1812), "ACTIVE")

    def test_go_on_after_a_restart(self):
        self.car.send(1800, 1700, 8.5, back_wh=50)
        self.assertFalse(self.budget.carry_on())
        self.budget.lap()
        new = Car(self.budget, 1920)
        self.budget.feed(1925, rb.ENERGY, energy(0, 0, state=rb.WAITING))
        self.assertEqual(self.budget.status(1925), "LOST")
        self.assertIn("c: go on", rb.as_text(self.budget.row(1925), self.budget))
        self.assertTrue(self.budget.carry_on())
        self.budget.feed(1926, rb.ENERGY, energy(0, 0, state=rb.WAITING))
        self.assertEqual(self.budget.status(1926), "STALE")
        new.send(1950, 10, 0.05)
        row = self.budget.row(1950)
        self.assertEqual([row[k] for k in ("status", "used_wh", "net_wh", "used_ah", "restarts", "unseen_s")],
                         ["ACTIVE", 1710, 1660, 8.55, 1, 120])
        self.assertIn("RESTARTED 1x, 120 s", rb.as_text(row, self.budget))
        new.send(2900, 1901, 9)
        self.assertEqual(self.budget.status(2900), "RESERVE")
        # Again, and now the reserve must stay
        Car(self.budget, 3000).send(3001, 0, 0)
        self.assertTrue(self.budget.carry_on())
        Car(self.budget, 3000).send(3002, 0, 0)
        self.assertEqual(self.budget.status(3002), "RESERVE")

    def test_go_on_only_after_a_restart(self):
        self.car.send(1800, 1700, 8.5)
        self.budget.feed(1801, rb.CHARGE, charge(8.5, reason=2))
        self.assertFalse(self.budget.carry_on())
        self.assertEqual(self.budget.status(1801), "LOST")

    def test_higher_count_after_a_restart_is_not_mixed(self):
        self.car.send(100, 50, 0.2)
        new = Car(self.budget, 200)
        new.send(300, 80, 0.4)              # more than before, only the time shows the restart
        self.assertEqual(self.budget.status(300), "LOST")
        self.budget.carry_on()
        new.send(301, 80, 0.4)
        self.assertEqual(self.budget.row(301)["used_wh"], 130)

    def test_temperature_is_a_warning(self):
        self.car.send(1, 1, 0.01)
        for t in range(2, 9):
            self.budget.feed(t, rb.THERMAL, thermal(20, 51))
        self.budget.feed(9, rb.THERMAL, thermal(20, 49))
        self.budget.feed(10, rb.THERMAL, thermal(-3276.8, -3276.8))
        for t in range(11, 21):
            self.budget.feed(t, rb.THERMAL, thermal(14, 30))
        self.assertIsNone(self.budget.outside)
        self.budget.feed(21, rb.THERMAL, thermal(14, 30))
        self.budget.feed(22, rb.THERMAL, thermal(20, 30))
        self.car.send(22, 1, 0.01)
        row = self.budget.row(22)
        self.assertEqual(row["status"], "ACTIVE")
        self.assertIn("OUTSIDE THE PROFILE: 14 to 30 C", rb.as_text(row, self.budget))

    def test_not_confirmed(self):
        self.budget.matched = False
        self.car.send(1, 1, 0.01)
        self.assertEqual(self.budget.row(1)["status"], "UNAVAILABLE")

    def test_tool_restart(self):
        self.car.send(1800, 1700, 8.5)
        self.budget.lap()
        kept = json.loads(json.dumps(self.budget.saved()))
        new = rb.Budget(dict(PROFILE))
        new.restore(kept)
        self.assertEqual(new.status(2000), "STALE")
        Car(new).send(2000, 1705, 8.6)
        self.assertEqual((new.status(2000), new.laps, new.latched), ("ACTIVE", 1, ""))
        again = rb.Budget(dict(PROFILE))
        again.restore(kept)
        Car(again, 1900).send(2000, 1705, 8.6)
        self.assertEqual(again.status(2000), "LOST")
        with self.assertRaises(ValueError):
            rb.Budget(PROFILE | {"wh_lower": 5000}).restore(kept)

    def test_lost_and_reserve_survive_a_tool_restart(self):
        for wh, state, wanted in ((3700, rb.COUNTING, "RESERVE"), (10, rb.BROKEN, "LOST")):
            self.setUp()
            self.budget.feed(1, rb.CHARGE, charge(0.1))
            self.budget.feed(1, rb.ENERGY, energy(1, wh, state=state))
            new = rb.Budget(dict(PROFILE))
            new.restore(self.budget.saved())
            Car(new).send(2, wh, 0.1)
            self.assertEqual(new.status(2), wanted)


class ProfileTest(unittest.TestCase):
    def test_profiles(self):
        with tempfile.TemporaryDirectory() as folder:
            self.assertEqual(rb.load_profile(write_profile(folder)), (PROFILE, ""))
            for change in ({"wh_lower": None}, {"evidence": " "}, {"wh_lower": 0}, {"wh_lower": 5100.0},
                           {"ah_lower": 25.3}, {"reserve": 0}, {"reserve": 1}, {"laps": 0}, {"laps": 2.5},
                           {"laps": True}, {"calibration": 0}, {"min_c": 50}, {"wh_lowr": 1}):
                profile, why = rb.load_profile(write_profile(folder, **change))
                self.assertIsNone(profile, change)
                self.assertTrue(why)
            self.assertIsNone(rb.load_profile(Path(folder) / "none.toml")[0])
        self.assertIsNone(rb.load_profile(TOOL.with_name("profile_empty.toml"))[0])


class LogTest(unittest.TestCase):
    @staticmethod
    def log(path, messages):
        out = io.BytesIO()
        out.write((b"DERCAN1\0" + bytes(2) + (24).to_bytes(2, "little")).ljust(32, b"\0"))
        for i, (t, can_id, data) in enumerate(messages):
            out.write(rb.RECORD.pack(round(t * 1000), i, can_id, 8, 1, data, 0))
        path.write_bytes(out.getvalue())

    def run_tool(self, *args):
        return subprocess.run([sys.executable, str(TOOL), *map(str, args)], capture_output=True, text=True, timeout=60)

    def test_log(self):
        with tempfile.TemporaryDirectory() as name:
            folder = Path(name)
            profile = write_profile(folder)
            self.log(folder / "PI0001.BIN", [
                (t, *m) for t in range(1, 401) for m in (
                    (0x680, bytes(8)), (rb.ENERGY, energy(t + 50, t)), (rb.CHARGE, charge(t / 200)))
                if m[0] == 0x680 or not 300 < t < 310])
            (folder / "laps.csv").write_text("seconds\n180\n360\n")
            args = ("--matched-start", profile, folder / "PI0001.BIN")
            done = self.run_tool(*args, "--laps", folder / "laps.csv")
            self.assertEqual(done.returncode, 0, done.stderr)
            rows = [line.split(",") for line in done.stdout.splitlines()]
            self.assertEqual(rows[-1][:4], ["400.0", "ACTIVE", "2", "400.000"])
            self.assertIn(["180.0", "ACTIVE", "1"], [r[:3] for r in rows])
            self.assertIn(["304.0", "STALE", "1", ""], [r[:4] for r in rows])
            self.assertIn(["310.0", "ACTIVE", "1", "310.000"], [r[:4] for r in rows])
            for bad in ("seconds\n5\n4\n", "seconds\nnan\n", "seconds\n900\n", "lap\n1\n"):
                (folder / "laps.csv").write_text(bad)
                self.assertEqual(self.run_tool(*args, "--laps", folder / "laps.csv").returncode, 1, bad)
            self.log(folder / "PI0002.BIN", [(t, *m) for t in range(1, 50) for m in (
                (rb.ENERGY, energy(t, t)), (rb.CHARGE, charge(t / 200)))])
            two = (*args, folder / "PI0002.BIN")
            self.assertIn(",LOST,", self.run_tool(*two).stdout.splitlines()[-1])
            self.assertTrue(self.run_tool(*two, "--over-restarts").stdout.splitlines()[-1].startswith("49.0,ACTIVE,,449.000"))
            self.assertIn("UNAVAILABLE", self.run_tool(profile, folder / "PI0001.BIN").stdout)


class RunsTest(unittest.TestCase):
    """A pack of 252 V that falls 1 V for each Ah, at 50 A."""

    @staticmethod
    def run_of(path, hours=0.4, amps=50.0, counted=True, back=0.0, sag_at=None, rest_start=True, rest_end=True, charge_ah=25.2, gap=()):
        def messages():
            ah = wh = 0.0
            for i in range(int(hours * 36000) + 1):
                t = i / 10
                volt = 252 - ah
                now_a = 0 if t < 5 else amps
                ah += now_a / 36000
                wh += now_a * volt / 36000
                if gap and gap[0] < t < gap[1]:
                    continue
                low = 2900 if ah > 18 or sag_at and sag_at < t < sag_at + 0.8 else 3500
                yield t, rb.THERMAL, thermal(21, 38)
                yield t, 0x680, bytes([1, i & 255, 0, 0x30, 0, 0, 0, 0])
                yield t, 0x683, bytes([0, 1, 2, 7, 0, 0, 60, 48])
                yield t, 0x681, (round(volt * 10).to_bytes(2, "big") + round(now_a * 10).to_bytes(2, "big", signed=True)
                                 + low.to_bytes(2, "big") + bytes(2))
                if counted and i % 5 == 0:
                    yield t, rb.ENERGY, energy(t + 9, wh + back + 3, back)
                    yield t, rb.CHARGE, charge(ah + back / 250 + 0.01, back / 250)
                if i % 10 == 0:
                    at_rest = rest_start and t < 5 or rest_end and t > hours * 3600 - 1
                    yield t, 0x6C1, bytes([8 if at_rest else 24, 0, 0, 0]) \
                        + round(1000 * (0.98 - ah / charge_ah)).to_bytes(2, "big") + bytes(2)
        LogTest.log(path, messages())
        return path

    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.folder = Path(folder.name)

    def test_run_until_empty(self):
        for counted in (True, False):
            run = runs.Run(self.run_of(self.folder / "A.BIN", counted=counted, sag_at=600), 3.0)
            self.assertEqual((run.from_ams, run.empty), (counted, (2, 7)))
            self.assertAlmostEqual(run.ah, 18.01, delta=0.03)
            self.assertAlmostEqual(run.wh, 18 * 252 - 18 * 18 / 2, delta=8)

    def test_gap_and_regen_make_it_lower(self):
        gap = runs.Run(self.run_of(self.folder / "A.BIN", gap=(600, 700)), 3.0)
        self.assertFalse(gap.from_ams)
        self.assertAlmostEqual(gap.gap_s, 100, delta=0.5)
        self.assertAlmostEqual(gap.ah, 18 - 100 * 50 / 3600, delta=0.05)

    def test_profile(self):
        one = self.run_of(self.folder / "one.BIN")
        two = self.run_of(self.folder / "two.BIN", hours=0.3)      # stops before it is empty
        done = subprocess.run([sys.executable, str(TOOL.with_name("runs.py")), "profile", str(one), str(two)],
                              capture_output=True, text=True, timeout=60)
        self.assertEqual(done.returncode, 0, done.stderr)
        self.assertIn("empty in segment 2, group 7", done.stderr)
        self.assertIn("can give more", done.stderr)
        path = self.folder / "p.toml"
        path.write_text(done.stdout)
        self.assertEqual(rb.load_profile(path), (None, "the profile has no laps, reserve"))
        path.write_text(done.stdout + "laps = 22\nreserve = 0.1\n")
        profile, why = rb.load_profile(path)
        self.assertEqual(why, "")
        self.assertAlmostEqual(profile["ah_lower"], 0.3 * 50, delta=0.1)
        self.assertEqual((profile["calibration"], profile["min_c"], profile["max_c"]), (2, 21, 38))

    def test_check(self):
        out = io.StringIO()
        self.assertTrue(runs.check(self.run_of(self.folder / "A.BIN", hours=0.3), 25.2, out))
        self.assertFalse(runs.check(self.run_of(self.folder / "B.BIN", hours=0.3, charge_ah=20), 25.2, out))
        self.assertIn("DISAGREE", out.getvalue())
        self.assertTrue(runs.check(self.run_of(self.folder / "C.BIN", hours=0.3, rest_end=False), 25.2, out))
        self.assertIn("No rest at the end", out.getvalue())
        self.assertIsNone(runs.check(self.run_of(self.folder / "D.BIN", hours=0.05), 25.2, out))
        self.assertIsNone(runs.check(self.run_of(self.folder / "E.BIN", hours=0.3, gap=(300, 400)), 25.2, out))
        self.assertIsNone(runs.check(self.run_of(self.folder / "F.BIN", hours=0.3, rest_start=False), 25.2, out))

    def test_no_run(self):
        LogTest.log(self.folder / "A.BIN", [(1, 0x680, bytes(8))])
        with self.assertRaises(ValueError):
            runs.Run(self.folder / "A.BIN")


class LiveTest(unittest.TestCase):
    def test_page_of_the_pi(self):
        class Page(http.server.BaseHTTPRequestHandler):
            def do_GET(self):
                self.send_response(200)
                self.end_headers()
                try:
                    for i in range(100):
                        ids = [[rb.ENERGY, 1, i, 0.2, energy(60 + i, 100 + i).hex(" "), "a"],
                               [rb.CHARGE, 1, i, 0.1, charge(1 + i / 100).hex(" "), "b"],
                               [rb.CHARGE, 0, i, 0.1, charge(9).hex(" "), "c"]]
                        self.wfile.write(f"data: {json.dumps({'v': {}})}\n\ndata: {json.dumps({'ids': ids})}\n\n".encode())
                        self.wfile.flush()
                        time.sleep(1)
                except OSError:
                    pass

            def log_message(self, *_):
                pass
        server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), Page)
        server.daemon_threads = True
        threading.Thread(target=server.serve_forever, daemon=True).start()
        with tempfile.TemporaryDirectory() as name:
            command = [sys.executable, str(TOOL), str(write_profile(name)), "--live",
                       f"http://127.0.0.1:{server.server_port}"]
            for more, laps in (["--matched-start"], 1), ([], 2):
                tool = subprocess.Popen(command + more, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
                time.sleep(2.5)
                tool.stdin.write("\n")
                tool.stdin.flush()
                time.sleep(0.5)
                out, _ = tool.communicate("q\n", timeout=20)
                self.assertEqual(tool.returncode, 0)
                self.assertIn(f"lap {laps}/20  ", out)
                if laps == 1:
                    self.assertIn("ACTIVE | plan", out)
                else:       # the page counts from the beginning again, like an AMS that restarted
                    self.assertIn("goes on with the race", out)
                    self.assertIn("LOST: the AMS started again", out)
        server.shutdown()
        server.server_close()


if __name__ == "__main__":
    unittest.main()
