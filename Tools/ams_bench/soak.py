"""Collect passive Profile 4 telemetry over the AMS UART."""
import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import re
import time


COMMANDS = ("spi status", "spi health", "volt", "temp")
DONE = re.compile(r"CMD done rc:(-?\d+)")
BOOT = re.compile(r"boot sequence:(\d+) uptime_ms:(\d+)")
INHIBITED = re.compile(r"^BMS_OK state:0 inhibit:1(?: |$)")


class BenchError(RuntimeError):
    pass


def record(log, **fields):
    fields["utc"] = datetime.now(timezone.utc).isoformat()
    log.write(json.dumps(fields) + "\n")
    log.flush()


def request(port, log, command, timeout, pace_s):
    deadline = time.monotonic() + timeout
    lines = []
    pending = bytearray()
    accepted = False
    payload_start = None
    outcome = None
    try:
        # Ctrl-U makes firmware discard any partial line through the CR.
        for byte in ("\x15\r" + command + "\r").encode("ascii"):
            port.write(bytes((byte,)))
            if pace_s:
                time.sleep(pace_s)

        while time.monotonic() < deadline:
            pending.extend(port.read_until(b"\n", size=256))
            if len(pending) > 256:
                raise BenchError("overlong UART reply")
            if not pending.endswith(b"\n"):
                continue
            line = pending.decode("ascii", errors="replace").strip()
            pending.clear()
            if line:
                lines.append(line)
            if line == "CMD accepted":
                if payload_start is not None:
                    raise BenchError("a second command was accepted before the reply ended")
                accepted = True
            elif accepted and line.startswith("CMD input:"):
                if line != f"CMD input:{command}":
                    raise BenchError(f"unexpected command echo {line!r}")
                payload_start = len(lines)
            elif payload_start is not None and line.startswith("CMD outcome:"):
                outcome = line.removeprefix("CMD outcome:")
            elif payload_start is not None and (done := DONE.fullmatch(line)):
                rc = int(done[1])
                record(log, command=command, outcome=outcome, rc=rc, lines=lines)
                if outcome != "OK" or rc != 0:
                    raise BenchError(f"{command}: {outcome or 'missing outcome'} (rc {rc})")
                return lines[payload_start:]
        raise BenchError(f"{command}: timed out waiting for a matching complete reply")
    except (BenchError, OSError) as exc:
        record(log, error=str(exc), command=command, lines=lines,
               partial=pending.decode("ascii", errors="replace"))
        raise


def identify(port, log, timeout, pace_s, previous=None):
    lines = request(port, log, "ver", timeout, pace_s)
    if not any("profile:charger-lv-60s-250 " in line for line in lines):
        raise BenchError("expected the Profile 4 LV firmware")
    boot = next((match for line in lines if (match := BOOT.fullmatch(line))), None)
    if boot is None:
        raise BenchError("firmware reply lacks boot identity")
    sequence, uptime = map(int, boot.groups())
    if previous is not None and (sequence != previous[0] or uptime < previous[1]):
        raise BenchError("AMS rebooted during the soak")
    return sequence, uptime


def soak(port, log, samples, interval, timeout, pace_s):
    boot = identify(port, log, timeout, pace_s)
    status = request(port, log, "bmsok status", timeout, pace_s)
    if not any(INHIBITED.match(line) for line in status):
        raise BenchError("expected BMS_OK low and inhibited on the LV fixture")
    for sample in range(1, samples + 1):
        started = time.monotonic()
        record(log, event="sample", number=sample, boot=boot[0])
        for command in COMMANDS:
            request(port, log, command, timeout, pace_s)
        boot = identify(port, log, timeout, pace_s, boot)
        if sample < samples:
            time.sleep(max(0.0, started + interval - time.monotonic()))
    record(log, event="complete", samples=samples, boot=boot[0])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, help="AMS serial port, for example COM4")
    parser.add_argument("--log", required=True, type=Path, help="new JSONL output file")
    parser.add_argument("--samples", type=int, default=60)
    parser.add_argument("--interval", type=float, default=2.0, help="seconds between samples")
    parser.add_argument("--timeout", type=float, default=5.0, help="seconds per CLI reply")
    parser.add_argument("--pace-ms", type=float, default=1.0, help="inter-byte delay in milliseconds")
    args = parser.parse_args()
    if (args.samples < 1 or
            not all(math.isfinite(v) for v in (args.interval, args.timeout, args.pace_ms)) or
            args.interval < 0 or args.timeout <= 0 or args.pace_ms < 0):
        parser.error("use positive samples/timeout and nonnegative interval/pace")

    try:
        import serial
    except ImportError:
        parser.exit(2, "Install pyserial with python -m pip install pyserial\n")

    try:
        with args.log.open("x", encoding="utf-8") as log:
            try:
                with serial.Serial(args.port, 115200, timeout=0.1, write_timeout=0.5) as port:
                    soak(port, log, args.samples, args.interval, args.timeout, args.pace_ms / 1000)
            except KeyboardInterrupt:
                record(log, event="interrupted")
                return 130
            except (BenchError, OSError) as exc:
                record(log, event="failed", error=str(exc))
                raise
    except (BenchError, OSError) as exc:
        parser.exit(1, f"{exc}\n")
    print(f"Recorded {args.samples} samples in {args.log}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
