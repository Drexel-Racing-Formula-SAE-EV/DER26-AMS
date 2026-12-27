#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)

import argparse
import subprocess
from pathlib import Path


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--elf", required=True)
    parser.add_argument("--out", required=True)
    args = parser.parse_args()

    elf = Path(args.elf)
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)

    result = subprocess.run(["arm-none-eabi-size", str(elf)], check=True, text=True, capture_output=True)
    lines = result.stdout.strip().splitlines()
    if len(lines) < 2:
        raise RuntimeError(f"Unexpected arm-none-eabi-size output: {result.stdout!r}")

    header = lines[0].split()
    values = lines[1].split()
    data = dict(zip(header, values))

    report = "\n".join([
        f"# {elf.stem} Firmware Size Report",
        "",
        f"ELF: {elf}",
        "",
        "| Section | Bytes |",
        "|---|---:|",
        f"| text | {data.get('text', 'n/a')} |",
        f"| data | {data.get('data', 'n/a')} |",
        f"| bss | {data.get('bss', 'n/a')} |",
        f"| dec | {data.get('dec', 'n/a')} |",
        f"| hex | {data.get('hex', 'n/a')} |",
        "",
        "Raw arm-none-eabi-size output:",
        "",
        result.stdout.strip(),
        "",
    ])
    out.write_text(report, encoding="utf-8")
    print(report)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
