#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""Replay an ECU SD card CAN log through the real AMS estimator code.

  python replay.py CAN000.BIN                 raw log from the card
  python replay.py CAN000.csv -o run.csv      or the CSV from the ECU decoder
  python replay.py CAN000.BIN --initial-soc 64   the log starts mid-run

Compiles AMS/ from this checkout with gcc, so edit the estimator and run again.
README.md says what the log cannot show.
"""
import argparse, bisect, collections, csv, math, pathlib, re, struct, subprocess, sys, tempfile

HERE = pathlib.Path(__file__).resolve().parent
AMS = HERE.parents[1] / "AMS"
PRESET = HERE.parents[1] / "ci/ams/presets/wheels-up-60s.env"

# ECU docs/ecu/ECU_SD_CAN_DATA_LOGGER.md
HEADER_SIZE, RECORD = 32, struct.Struct("<IIIBB8sH")
STANDARD, REMOTE = 1, 2
Frame = collections.namedtuple("Frame", "ms seq id data")

# AMS docs/ams/AMS_LOGGER_CAN_CONTRACT_V1.md and AMS_ECU_CAN_CONTRACT.md
ELECTRICAL, CURRENT_DIAG, FAST_CURRENT, CURRENT_DETAIL = 0x681, 0x68B, 0x68C, 0x697
CELLS, TEMPS, VOLTAGE_MASKS, SNAPSHOT, ESTIMATOR = 0x6A0, 0x6A1, 0x6A2, 0x6AD, 0x6B2
USED = {ELECTRICAL, CURRENT_DIAG, FAST_CURRENT, CURRENT_DETAIL, CELLS, TEMPS,
        VOLTAGE_MASKS, SNAPSHOT, ESTIMATOR}
SNAPSHOT_VERSION, SEGMENTS, SEGMENT_CELLS, SEGMENT_TEMPS = 2, 4, 15, 24
NO_TEMP = -32768
AMS_SOC_VALID = 0x01            # AMS_EKF_FLAG_VALID

CURRENT_GAP_MS = 100            # AMS_CURRENT_WINDOW_MAX_INTEGRATION_GAP_MS
SCAN_PERIOD_MS = 500            # AMS_CAN_DETAIL_FULL_PERIOD_MS
AGE_WINDOW_MS, AGE_FALLBACK_MS, AGE_MAX_MS = 60_000, 50, 250


# ---------------------------------------------------------------- the log
def read_bin(raw, rejected):
    if len(raw) < HEADER_SIZE or raw[:7] != b"DERCAN1":
        sys.exit("not a DER26 raw CAN log")
    if int.from_bytes(raw[10:12], "little") != RECORD.size:
        sys.exit("unsupported record size")
    body = raw[HEADER_SIZE:]
    if len(body) % RECORD.size:
        rejected["cut short"] += 1
    for ms, seq, can_id, dlc, flags, data, reserved in RECORD.iter_unpack(body[:len(body) // RECORD.size * RECORD.size]):
        if not flags & STANDARD or flags & REMOTE or flags >> 5 or reserved or can_id > 0x7FF or dlc > 8:
            rejected["not a CAN record"] += 1
        else:
            yield Frame(ms, seq, can_id, data[:dlc])


def read_csv(path, rejected):
    with open(path, newline="", errors="replace") as stream:
        rows = csv.DictReader(stream)
        if not {"timestamp_ms", "sequence", "id_hex", "dlc", "payload_hex"} <= set(rows.fieldnames or ()):
            sys.exit("not the main CSV written by the ECU decode_can_log.py")
        for row in rows:
            try:
                if None in row.values():
                    raise ValueError
                frame = Frame(int(row["timestamp_ms"]), int(row["sequence"]), int(row["id_hex"], 16),
                              bytes.fromhex(row["payload_hex"]))
                if len(frame.data) != int(row["dlc"]) or not 0 <= frame.id <= 0x7FF or min(frame[:2]) < 0:
                    raise ValueError
            except (TypeError, ValueError):
                rejected["not a CAN record"] += 1
            else:
                yield frame


def follows(a, b):
    """b can come after a: the logger numbers records and never goes back in time."""
    return 0 < b.seq - a.seq < 1 << 24 and 0 <= b.ms - a.ms < 3_600_000


def drop_out_of_order(frames, rejected):
    """Reject a record that does not fit between neighbours that fit each other."""
    good = []
    for i, frame in enumerate(frames):
        after = frames[i + 1] if i + 1 < len(frames) else None
        if good and not follows(good[-1], frame) and (after is None or follows(good[-1], after)):
            rejected["out of order"] += 1
        elif good and after and not follows(frame, after) and follows(good[-1], after):
            rejected["out of order"] += 1
        else:
            good.append(frame)
    return good


def read_log(path):
    rejected = collections.Counter()
    source = read_csv(path, rejected) if path.suffix.lower() == ".csv" else read_bin(path.read_bytes(), rejected)
    frames = []
    for frame in drop_out_of_order(list(source), rejected):
        if frame.id in USED and len(frame.data) != 8:
            rejected["wrong length"] += 1
        else:
            frames.append(frame)
    return frames, rejected


# ------------------------------------------------- frames to estimator input
class Scan:
    """One 2 Hz detail snapshot: every cell and temperature of one AMS scan."""
    def __init__(self, ms, tag):
        self.ms, self.tag, self.sequence, self.ams = ms, tag, None, None
        self.mv = [[0] * SEGMENT_CELLS for _ in range(SEGMENTS)]
        self.temp = [[NO_TEMP] * SEGMENT_TEMPS for _ in range(SEGMENTS)]
        self.fresh = [0] * SEGMENTS

    def cells(self):
        """0 where the cell was not read in this scan, as the firmware skips a cached value."""
        return [[mv if fresh >> i & 1 else 0 for i, mv in enumerate(seg)] for seg, fresh in zip(self.mv, self.fresh)]


def decode(frames, rejected):
    """Current samples (ms, A, valid, calibrated, range) and scans, in log order."""
    current, scans, calibrated, current_range = [], [], 0, 0
    for f in frames:
        d = f.data
        if f.id == CURRENT_DIAG:
            calibrated = int(d[1] >= 2)
        elif f.id == CURRENT_DETAIL:
            current_range = d[2]
        elif f.id == FAST_CURRENT:
            current.append((f.ms, int.from_bytes(d[:2], "big", signed=True) / 10, d[2] & 1, calibrated, current_range))
        elif f.id == ESTIMATOR:
            if scans and f.ms - scans[-1].ms < SCAN_PERIOD_MS:
                scans[-1].ams = d
        elif f.id in (SNAPSHOT, CELLS, TEMPS, VOLTAGE_MASKS):
            tag, segment = (d[1] & 0x1F, d[2]) if f.id == SNAPSHOT else (d[0] >> 3, d[0] & 7)
            if f.id == SNAPSHOT and (d[0], d[3]) != (SNAPSHOT_VERSION, SEGMENTS):
                sys.exit(f"snapshot version {d[0]} with {d[3]} segments: this tool replays version "
                         f"{SNAPSHOT_VERSION} with {SEGMENTS} segments")
            if segment >= SEGMENTS:
                rejected["bad segment"] += 1
                continue
            if not scans or scans[-1].tag != tag or f.ms - scans[-1].ms > 2 * SCAN_PERIOD_MS:
                scans.append(Scan(f.ms, tag))
            scan = scans[-1]
            if f.id == SNAPSHOT:
                scan.sequence = int.from_bytes(d[4:], "big")
            elif f.id == VOLTAGE_MASKS:
                scan.fresh[segment] = int.from_bytes(d[1:3], "big") & int.from_bytes(d[3:5], "big")
            else:
                table, fmt = (scan.mv, ">3H") if f.id == CELLS else (scan.temp, ">3h")
                if d[1] % 3 or d[1] >= len(table[segment]):
                    rejected["bad cell or sensor number"] += 1
                else:
                    table[segment][d[1]:d[1] + 3] = struct.unpack(fmt, d[2:])
    return current, scans


def scan_age(current, volts):
    """Age of the cell scan when it was sent, or None if the current is too steady.
    The log has no scan time, and a few 10 ms of error under changing current reads
    as resistance. 0x681 carries the same scan at 10 Hz: find the shift at which
    its voltage steps match the 50 Hz current steps best."""
    times = [c[0] for c in current]

    def amps(ms):
        i = bisect.bisect_right(times, ms)
        if not 0 < i < len(times) or times[i] - times[i - 1] > CURRENT_GAP_MS:
            return None
        a, b = current[i - 1], current[i]
        return a[1] + (b[1] - a[1]) * (ms - a[0]) / (b[0] - a[0]) if b[0] > a[0] else b[1]

    best = (0.8, None)          # correlation needed to believe it
    for age in range(0, AGE_MAX_MS + 1, 5):
        vv = ii = vi = n = 0
        for (t0, v0), (t1, v1) in zip(volts, volts[1:]):
            i0, i1 = amps(t0 - age), amps(t1 - age)
            if t1 - t0 <= 150 and i0 is not None and i1 is not None:
                vv, ii, vi, n = vv + (v1 - v0) ** 2, ii + (i1 - i0) ** 2, vi - (v1 - v0) * (i1 - i0), n + 1
        if n >= 50 and vv and ii / n >= 1 and vi / math.sqrt(vv * ii) > best[0]:
            best = (vi / math.sqrt(vv * ii), age)
    return best[1]


def scan_ages(frames, current):
    """scan_age() for every minute of log: the AMS tasks drift against each other."""
    volts, amps, ages = collections.defaultdict(list), collections.defaultdict(list), {}
    for f in frames:
        if f.id == ELECTRICAL and f.data[:2] != b"\0\0":
            volts[f.ms // AGE_WINDOW_MS].append((f.ms, int.from_bytes(f.data[:2], "big") / 10))
    for c in current:
        amps[c[0] // AGE_WINDOW_MS].append(c)
    for window in volts:
        age = scan_age(amps[window], volts[window])
        if age is not None:
            ages[window] = age
    return ages


def build_events(current, scans, age_of, stats):
    """Runner input lines in time order, and the Scan (or None) behind each step."""
    times = [c[0] for c in current]
    events = [(c[0], 1, "I %d %.1f %d %d %d" % c) for c in current]
    steps, previous = [], None

    def step(ms, sequence, scan):
        cells = scan.cells() if scan else [[0] * SEGMENT_CELLS] * SEGMENTS
        temps = scan.temp if scan else [[NO_TEMP] * SEGMENT_TEMPS] * SEGMENTS
        numbers = " ".join(str(n) for c, t in zip(cells, temps) for n in c + t)
        events.append((ms, 2, f"E {ms} {sequence} {numbers}"))
        steps.append(scan)

    for scan in scans:
        if not scan.sequence:
            stats["scans without a measurement"] += 1
            continue
        ms = max(scan.ms - age_of(scan.ms), 0)
        if previous and scan.sequence < previous[1]:
            stats["AMS restarts"] += 1
            events.append((ms, 0, "B"))
        elif previous and (scan.sequence == previous[1] or ms <= previous[0]):
            stats["scans repeated"] += 1
            continue
        elif previous:
            # Lost scans: let the firmware predict on current alone, as it does
            # for a scan without voltages, instead of losing that charge.
            t, sequence = previous[0] + SCAN_PERIOD_MS, previous[1] + 1
            while t < ms - SCAN_PERIOD_MS // 2 and sequence < scan.sequence:
                i = bisect.bisect_right(times, t)
                if i and t - times[i - 1] <= CURRENT_GAP_MS:
                    step(t, sequence, None)
                    stats["scans bridged on current alone"] += 1
                    sequence += 1
                t += SCAN_PERIOD_MS
        stats["scans replayed"] += 1
        stats["segments without a full scan"] += sum(0 in seg for seg in scan.cells())
        step(ms, scan.sequence, scan)
        previous = (ms, scan.sequence)
    events.sort(key=lambda e: e[:2])        # stable: steps stay in order
    return [e[2] for e in events], steps


# ----------------------------------------------------------------- firmware
def build_runner(out, cc="gcc"):
    """The production estimator and its task, 60S wheels-up, release attestations."""
    preset = re.findall(r"^(AMS_\w+_(?:VALIDATED|REVIEWED)|AMS_DHAB_CAL_\w+)=(-?\d+)", PRESET.read_text(), re.M)
    defines = ["USE_HAL_DRIVER", "STM32F767xx", "AMS_BUILD_PROFILE=3", "AMS_WHEELS_UP_60S=1",
               "DER26_CAN_BITRATE_KBPS=1000", *(f"{k}={v}" for k, v in preset),
               *(f'{k}="log-replay"' for k in ("AMS_BUILD_GIT_COMMIT", "AMS_BUILD_INPUT_SHA256",
                                               "AMS_BUILD_TYPE_NAME", "AMS_CURRENT_CALIBRATION_REVISION"))]
    hal, rtos = "board/Drivers", "board/Middlewares/Third_Party/FreeRTOS/Source"
    includes = ["host_tests/rig", ".", "board/Core/Inc", f"{hal}/STM32F7xx_HAL_Driver/Inc",
                f"{hal}/STM32F7xx_HAL_Driver/Inc/Legacy", f"{hal}/CMSIS/Device/ST/STM32F7xx/Include",
                f"{hal}/CMSIS/Include", f"{hal}/CMSIS/DSP/Include", f"{hal}/CMSIS/DSP/PrivateInclude",
                f"{rtos}/include", f"{rtos}/CMSIS_RTOS_V2",
                f"{rtos}/portable/GCC/ARM_CM7/r0p1", "host_tests/include", "shared/boot"]
    # All of logic/, so a new file there needs no change here. replay_runner.c
    # stands in for these. The linker drops what is not used.
    stubbed = {"accumulator.c", "accumulator_stats.c", "accumulator_balance.c", "ams_safety.c", "ams_fault_log.c", "ams_watchdog.c"}
    sources = [HERE / "replay_runner.c", "app/tasks/estimator_task.c",
               *sorted(f for f in (AMS / "logic").rglob("*.c") if f.name not in stubbed)]
    # -w: the ARM headers cast 32-bit register addresses to PC pointers.
    subprocess.run([cc, "-std=gnu11", "-O2", "-w", "-include", "rig_pre.h", *(f"-D{d}" for d in defines),
                    *(f"-I{i}" for i in includes), "-ffunction-sections", "-fdata-sections", *map(str, sources),
                    "-Wl,--gc-sections", "-lm", "-o", str(out)], cwd=AMS, check=True)


def run_runner(runner, events, initial_soc):
    args = [str(runner)] + ([] if initial_soc is None else [str(initial_soc / 100)])
    done = subprocess.run(args, input="\n".join(events) + "\n", capture_output=True, text=True)
    if done.returncode:
        sys.exit(f"replay runner failed ({done.returncode}): {done.stderr.strip()}")
    return list(csv.DictReader(done.stdout.splitlines()))


# ------------------------------------------------------------------ results
def add_ams(row, scan):
    """The AMS's own estimate, 0x6B2: one segment, 0.01 % and 0.01 mohm."""
    row["voltages"] = int(scan is not None)
    d = scan.ams if scan else None
    segment, soc, r0 = (d[0], int.from_bytes(d[2:4], "big") / 100, int.from_bytes(d[6:8], "big") / 100) if d else ("", "", "")
    good = d and d[1] & AMS_SOC_VALID and segment < SEGMENTS and row[f"s{segment + 1}_valid"] == "1"
    row.update(ams_segment=segment + 1 if d else "", ams_soc_pct=soc, ams_r0_mohm=r0, ams_flags=f"0x{d[1]:02X}" if d else "",
               soc_diff_pct=f"{float(row[f's{segment + 1}_soc_pct']) - soc:.3f}" if good else "")


def current_gaps(current):
    return [(a[0], b[0]) for a, b in zip(current, current[1:]) if b[0] - a[0] > CURRENT_GAP_MS]


def difference(rows):
    d = [float(r["soc_diff_pct"]) for r in rows if r["soc_diff_pct"]]
    return (max(map(abs, d)), math.sqrt(sum(x * x for x in d) / len(d)), len(d)) if d else None


def replay(path, runner, initial_soc=None, scan_age_ms=None):
    """Returns (rows, summary)."""
    frames, rejected = read_log(pathlib.Path(path))
    current, scans = decode(frames, rejected)
    stats = collections.Counter({"scans replayed": 0})
    ages = scan_ages(frames, current) if scan_age_ms is None else {0: scan_age_ms}

    def age_of(ms):         # steady current: use the nearest minute that has one
        return ages[min(ages, key=lambda w: abs(w - ms // AGE_WINDOW_MS))] if ages else AGE_FALLBACK_MS

    events, steps = build_events(current, scans, age_of, stats)
    if not current or not stats["scans replayed"]:
        sys.exit("nothing to replay: the log needs 0x68C current and 0x6A0/0x6AD cell scans")
    rows = run_runner(runner, events, initial_soc)
    if len(rows) != len(steps):
        sys.exit("replay runner stopped early")
    for row, scan in zip(rows, steps):
        add_ams(row, scan)
    gaps = current_gaps(current)
    clean = [r for r in rows if r["ams_segment"] and r[f"s{r['ams_segment']}_acquired"] == "1"
             and (not gaps or int(r["time_ms"]) <= gaps[0][0])]
    return rows, {
        "frames": len(frames), "rejected": dict(rejected), "seconds": (frames[-1].ms - frames[0].ms) / 1000,
        "scan_ages": sorted(set(ages.values())), "current_samples": len(current), "gaps": gaps, "scans": {k: v for k, v in stats.items() if v},
        "difference": difference(rows), "difference_clean": difference(clean),
        "acquired_ms": [next((int(r["time_ms"]) for r in rows if r[f"s{s}_acquired"] == "1"), None)
                        for s in range(1, SEGMENTS + 1)],
        "steps_with_fault": sum(any(r[f"s{s}_faults"] != "0x0" for s in range(1, SEGMENTS + 1)) for r in rows)}


def print_summary(rows, s):
    def diff(d):
        return "nothing to compare" if d is None else f"max {d[0]:.2f} %  RMS {d[1]:.2f} %  over {d[2]} points"
    print(f"log: {s['seconds']:.1f} s, {s['frames']} good frames, {sum(s['rejected'].values())} unusable {s['rejected'] or ''}")
    print("scans: " + ", ".join(f"{v} {k}" for k, v in s["scans"].items()))
    ages = s["scan_ages"]
    print("scan age when sent: " + (f"{ages[0]} to {ages[-1]} ms" if ages else f"{AGE_FALLBACK_MS} ms assumed, the current is too steady to tell"))
    lost = sum(b - a for a, b in s["gaps"])
    print(f"current: {s['current_samples']} samples, {len(s['gaps'])} gaps over {CURRENT_GAP_MS} ms, {lost / 1000:.1f} s of charge unknown")
    for a, b in s["gaps"][:10]:
        print(f"  gap at {a / 1000:.1f} s, {(b - a) / 1000:.1f} s long")
    print("start-up SoC found at: " + ", ".join("never" if t is None else f"{t / 1000:.1f} s" for t in s["acquired_ms"])
          + ("" if None not in s["acquired_ms"] else "  (no rest at the start? try --initial-soc)"))
    print(f"steps with an estimator fault flag: {s['steps_with_fault']} of {len(rows)}")
    print("SoC at the end: " + ", ".join(f"{float(rows[-1][f's{i}_soc_pct']):.2f} %" for i in range(1, SEGMENTS + 1)))
    print(f"replay minus AMS SoC, whole log: {diff(s['difference'])}")
    print(f"  after start-up, before the first gap: {diff(s['difference_clean'])}")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("log", type=pathlib.Path)
    p.add_argument("-o", "--output", type=pathlib.Path, help="default: <log>_replay.csv")
    p.add_argument("--initial-soc", type=float, metavar="PCT", help="skip start-up and begin here")
    p.add_argument("--scan-age-ms", type=int, help="age of a cell scan when it was sent (default: found from the log)")
    p.add_argument("--cc", default="gcc")
    a = p.parse_args()
    if a.initial_soc is not None and not 0 <= a.initial_soc <= 100:
        p.error("--initial-soc must be 0 to 100")
    with tempfile.TemporaryDirectory() as tmp:
        runner = pathlib.Path(tmp) / "replay_runner"
        build_runner(runner, a.cc)
        rows, summary = replay(a.log, runner, a.initial_soc, a.scan_age_ms)
    output = a.output or a.log.with_name(a.log.stem + "_replay.csv")
    with open(output, "w", newline="") as stream:
        writer = csv.DictWriter(stream, rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    print_summary(rows, summary)
    print(output)


if __name__ == "__main__":
    main()
