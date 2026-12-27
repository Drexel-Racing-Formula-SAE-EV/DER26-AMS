#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""Test replay.py on a log made by the real AMS firmware: the fault rig runs
every task and records its CAN frames while a pack model discharges.
usage: test_replay.py <ams_rig>"""
import csv, os, pathlib, struct, subprocess, sys, tempfile

import replay

RUN_MS = 150_000


def rig_log(rig, tmp, soc):
    """[ms, seq, id, dlc, flags, data, reserved] as the ECU stores them, and the true SoC in %."""
    frames, truth = tmp / "frames", tmp / "truth"
    subprocess.run([rig, "0"], check=True, capture_output=True, env={**os.environ, "RIG_SOC": str(soc),
                   "RIG_END": str(RUN_MS), "RIG_FRAMES": str(frames), "RIG_TRUTH": str(truth)})
    records = [[ms, i + 1, can_id & 0x7FF, 8, 0x15, data, 0]
               for i, (ms, can_id, data) in enumerate(struct.iter_unpack("<II8s", frames.read_bytes()))]
    return records, {int(ms): float(v) * 100 for ms, v in csv.reader(truth.open())}


def bin_file(tmp, records, tail=b""):
    path = tmp / "CAN000.BIN"
    path.write_bytes(b"DERCAN1\0" + bytes([1, 0, 24, 0]) + bytes(20)
                     + b"".join(r if isinstance(r, bytes) else replay.RECORD.pack(*r) for r in records) + tail)
    return path


def between(record, a, b):
    return a <= record[0] < b


def worst(rows, truth, a=8_000, b=RUN_MS, offset=0):
    """Largest SoC error of any segment against the pack model, in %."""
    return max(abs(float(r[f"s{s}_soc_pct"]) - truth[(int(r["time_ms"]) - offset) // 100 * 100])
               for r in rows if a <= int(r["time_ms"]) - offset < b for s in (1, 2, 3, 4))


def main():
    with tempfile.TemporaryDirectory() as name:
        tmp = pathlib.Path(name)
        runner = tmp / "replay_runner"
        replay.build_runner(runner)
        log, truth = rig_log(sys.argv[1], tmp, 0.7)
        assert truth[8_000] - truth[RUN_MS - 100] > 2.5, "the pack barely moved"

        rows, s = replay.replay(bin_file(tmp, log), runner)
        assert not s["rejected"] and not s["gaps"] and s["scans"] == {"scans replayed": len(rows)}, s
        assert max(s["acquired_ms"]) < 8_000, s["acquired_ms"]
        assert worst(rows, truth) < 0.3 and s["difference_clean"][0] < 0.15, (worst(rows, truth), s["difference_clean"])
        assert s["difference_clean"][2] > 250
        assert all(0 < float(r["fuse_new_pct"]) < 90 and float(r["fuse_new_1s_A"]) == 80 for r in rows[3:]), "fuse columns"
        print(f"PASS clean log: SoC within {worst(rows, truth):.2f} % of the pack, {s['difference_clean'][0]:.2f} % of the AMS")

        lost, s = replay.replay(bin_file(tmp, [r for r in log if not between(r, 60_000, 66_000)]), runner)
        after = next(r for r in lost if int(r["time_ms"]) > 60_000)
        assert len(s["gaps"]) == 1 and 5_900 < s["gaps"][0][1] - s["gaps"][0][0] < 6_100, s["gaps"]
        assert after["s1_valid"] == "0" and int(after["s1_faults"], 16) & 0x100, after
        assert lost[-1]["s1_valid"] == "1" and worst(lost, truth) < 0.6, worst(lost, truth)
        print(f"PASS 6 s hole: reported, no charge invented, SoC within {worst(lost, truth):.2f} %")

        scan = (0x6A0, 0x6A1, 0x6A2, 0x6AD)
        blind, s = replay.replay(bin_file(tmp, [r for r in log if not (between(r, 60_000, 66_000) and r[2] in scan)]), runner)
        bridge = [r for r in blind if not r["voltages"]]
        assert not s["gaps"] and len(bridge) >= 10 and len(bridge) == s["scans"]["scans bridged on current alone"], s
        assert all(r["s1_valid"] == "0" for r in bridge)
        assert worst(blind, truth) < 0.3, worst(blind, truth)
        print("PASS lost cell scans: bridged on current alone")

        partial, s = replay.replay(bin_file(tmp, [r for r in log if not (
            between(r, 60_000, 62_000) and r[2] == 0x6A0 and r[5][0] & 7 == 1)]), runner)
        inside = [r for r in partial if between([int(r["time_ms"])], 60_100, 61_800)]
        assert inside and all(r["s2_valid"] == "0" and r["s1_valid"] == "1" for r in inside)
        assert s["scans"]["segments without a full scan"] == 4 and worst(partial, truth) < 0.3
        print("PASS one segment without voltages: the other three carry on")

        bad = list(log)
        for i in range(5_000, 25_000, 1_000):
            bad[i] = b"\xff" * 24                       # garbage
        bad[30_000:30_021] = [bytes(24)] * 21           # an unwritten sector
        for i in range(32_000, 32_500, 100):            # numbers from another place
            bad[i] = [bad[i][0], bad[i][1] ^ 0x40000000, *bad[i][2:]]
        bad[33_000] = [bad[33_000][0] ^ 0x8000000, *bad[33_000][1:]]
        rows_bad, s = replay.replay(bin_file(tmp, bad, tail=bytes(10)), runner)
        assert s["rejected"] == {"not a CAN record": 41, "out of order": 6, "cut short": 1}, s["rejected"]
        assert worst(rows_bad, truth) < 0.4, worst(rows_bad, truth)
        print("PASS corrupt and cut-off records: 48 rejected, none used")

        path = tmp / "CAN000.csv"
        with path.open("w", newline="") as stream:
            out = csv.writer(stream)
            out.writerow(["timestamp_ms", "sequence", "id_hex", "dlc", "payload_hex"])
            out.writerows([r[0], r[1], f"0x{r[2]:X}", r[3], r[5].hex().upper()] for r in log)
            stream.write("149999,999999,0x68C,8,00\r\n149999,99")
        rows_csv, s = replay.replay(path, runner)
        assert s["rejected"] == {"not a CAN record": 2} and rows_csv == rows
        print("PASS decoded CSV gives the same replay, cut-off rows rejected")

        late = [r for r in log if r[0] >= 30_000]
        rows_late, s = replay.replay(bin_file(tmp, late), runner, initial_soc=truth[30_000])
        assert worst(rows_late, truth) < 0.4 and s["acquired_ms"][0] < 31_000
        print("PASS log starting mid-run with --initial-soc")

        shift = RUN_MS + 2_000
        twice = log + [[r[0] + shift, r[1] + len(log), *r[2:]] for r in log]
        rows_twice, s = replay.replay(bin_file(tmp, twice), runner)
        second = [r for r in rows_twice if int(r["time_ms"]) >= shift]
        assert s["scans"]["AMS restarts"] == 1 and second[0]["s1_acquired"] == "0"
        assert worst(second, truth, offset=shift) < 0.3
        print("PASS AMS restart: the estimator starts again")


if __name__ == "__main__":
    main()
