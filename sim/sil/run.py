# Author: Mahad Faisal* (2026)
"""Execute the RAM-only AMS and ECU Cortex-M7 SIL ELFs in Renode."""

import argparse
from pathlib import Path
import struct
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parent
WORKSPACE = ROOT.parents[2]
MAILBOX_ADDRESS = 0x20000000
RAM_END = 0x20080000
VECTOR_ADDRESS = 0x20001000
MAILBOX_SIZE = 1040
PASS = 0x50415353


def verify_elf(path):
    elf = path.read_bytes()
    if elf[:7] != b"\x7fELF\x01\x01\x01" or struct.unpack_from("<HH", elf, 16) != (2, 40):
        raise ValueError(f"{path} must be an ARM ELF32 executable")

    entry, program_headers = struct.unpack_from("<II", elf, 24)
    header_size, header_count = struct.unpack_from("<HH", elf, 42)
    if not (VECTOR_ADDRESS <= entry < RAM_END and entry & 1):
        raise ValueError(f"{path} entry point is outside Thumb SRAM code")

    for index in range(header_count):
        kind, _, va, pa, _, size, _, _ = struct.unpack_from(
            "<8I", elf, program_headers + index * header_size
        )
        if kind == 1 and size and not (va == pa and MAILBOX_ADDRESS <= pa < pa + size <= RAM_END):
            raise ValueError(f"{path} has a load segment outside SIL SRAM")


def renode_path(path):
    return "@" + path.resolve().as_posix().replace(" ", "\\ ")


def run_image(renode, stage, elf, work_dir, expected_mask, replay=None, *, duration='0.1', suite=False):
    verify_elf(elf)
    result = work_dir / f"{stage}.bin"
    commands = [
        f'mach create "{stage}"',
        f"machine LoadPlatformDescription {renode_path(ROOT / 'cortex-m7.repl')}",
        f"sysbus LoadELF {renode_path(elf)}",
        f"cpu VectorTableOffset {VECTOR_ADDRESS:#x}",
    ]
    if replay is not None:
        commands.append(f"sysbus LoadBinary {renode_path(replay)} {MAILBOX_ADDRESS:#x}")
        # A CPU that never starts must never inherit a passing AMS status.
        commands.append(f"sysbus WriteDoubleWord {MAILBOX_ADDRESS:#x} 0")
    commands += [
        f'emulation RunFor "{duration}"',
        f'dump_file {MAILBOX_ADDRESS:#x} {MAILBOX_SIZE} "{result.as_posix()}"',
        "quit",
    ]

    run = subprocess.run(
        [renode, "--disable-gui", "--plain", "-P", "-1", "-e", "; ".join(commands)],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=60, check=False,
    )
    if run.returncode != 0 or not result.is_file():
        raise RuntimeError(f"{stage}: Renode produced no usable result\n{run.stdout}")

    status, line, frames, mask = struct.unpack_from("<4I", result.read_bytes())
    if (status, line, mask) != (PASS, 0, expected_mask) or not (frames == 0 if suite else 0 < frames <= 64):
        raise RuntimeError(
            f"{stage}: status={status:#010x} fail_line={line} frames={frames} "
            f"authority={mask:#x}\n{run.stdout}"
        )
    if suite:
        print(f"PASS {stage}", flush=True)
        return result
    print(f"PASS {stage}: frames={frames}, authority by cycle={mask:#06b}", flush=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--renode", default="renode")
    parser.add_argument("--ams", type=Path, default=WORKSPACE / "DER26-AMS/AMS/host_tests/build/DER26-AMS-60S-WHEELS-UP-SIL.elf")
    parser.add_argument("--ecu", type=Path, default=WORKSPACE / "DER26-ECU/ECU/host_tests/build/DER26-ECU-60S-WHEELS-UP-SIL.elf")
    args = parser.parse_args()

    with tempfile.TemporaryDirectory(prefix="der26-stm32-sil-") as temp:
        work_dir = Path(temp)
        capture = run_image(args.renode, "AMS", args.ams, work_dir, expected_mask=0b0111)
        run_image(args.renode, "ECU", args.ecu, work_dir, expected_mask=0b0110, replay=capture)


if __name__ == "__main__":
    main()
