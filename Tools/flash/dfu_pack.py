#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""Pack an application for the DER26 bootloader (format: dfu_shared.h).
IDENTICAL COPY in DER26-AMS and DER26-ECU.

<NAME>-image.bin          update file for Tools/flash/derflash.py; for the AMS also ST-LINK
                          to the ECU at 0x08180000, then `ams flash`
<NAME>-first-install.bin  bootloader + application + the same as backup, ST-LINK to 0x08000000, once
--elf FILE                also writes the header into the linked ELF, so a debugger can flash it
                          behind the bootloader. Alone (CubeIDE post-build step) it makes no files.
"""
import argparse, pathlib, struct, zlib
APP, HDR, SLOT, BOOT = 0x08020000, 0x200, 0x60000, 0x8000
BOARDS = {"ams": (1, "AMS"), "ecu": (2, "DER26-ECU")}
p = argparse.ArgumentParser()
p.add_argument("--board", choices=BOARDS, required=True)
p.add_argument("--version", required=True)
for a in ("--app", "--boot", "--out", "--elf"): p.add_argument(a)
p.add_argument("--cells", type=int, required=True); p.add_argument("--profile", type=int, required=True)
a = p.parse_args()
if not a.elf and not a.app or a.app and not (a.boot and a.out): p.error("give --app, --boot and --out, or --elf")
board, name = BOARDS[a.board]


def elf_segments(elf):
    """(flash address, file offset, size) of everything a debugger writes to the slot."""
    if elf[:6] != b"\x7fELF\x01\x01": raise SystemExit("not a 32-bit ELF")
    table, = struct.unpack_from("<I", elf, 28); size, count = struct.unpack_from("<HH", elf, 42)
    found = [struct.unpack_from("<5I", elf, table + i * size) for i in range(count)]
    return [(lma, at, n) for kind, at, _, lma, n in found if kind == 1 and n and APP <= lma < APP + SLOT]


if a.elf:
    elf = bytearray(pathlib.Path(a.elf).read_bytes())
    slot = bytearray(b"\xff" * SLOT); end = 0; header_at = None
    for lma, at, n in elf_segments(elf):
        slot[lma - APP:lma - APP + n] = elf[at:at + n]; end = max(end, lma - APP + n)
        if lma == APP and n >= HDR: header_at = at
    if header_at is None: raise SystemExit("the ELF has no room for the header: link it with the bootloader script")
    if len(slot) > SLOT: raise SystemExit("image too large")
    linked = bytes(slot[HDR:end + -end % 4])
app = pathlib.Path(a.app).read_bytes() if a.app else linked
app += b"\xff" * (-len(app) % 4)
if a.elf and app != linked: raise SystemExit("the ELF and the binary are not the same program")
boot = pathlib.Path(a.boot).read_bytes() if a.boot else b""
sp, reset = struct.unpack_from("<II", app)
if not (0x20000000 < sp <= 0x20080000 and reset & 1 and APP + HDR <= reset < APP + HDR + len(app)):
    raise SystemExit("application is not linked for the bootloader")
if len(app) > SLOT - HDR or len(boot) > BOOT: raise SystemExit("image too large")
# 0x8000: DFU_PROFILE_HEALTHY_MARK, the application in this tree sets the mark
h = struct.pack("<IHHIIIHH36s", 0x57465244, 1, board, APP + HDR, len(app), zlib.crc32(app),
                a.cells, a.profile | 0x8000, a.version.encode()[:35])
h += struct.pack("<I", zlib.crc32(h)); assert len(h) == 64
blank = h + b"\xff" * (HDR - 64)
confirmed = bytearray(blank); confirmed[0x100:0x104] = bytes(4)
if a.elf:
    elf[header_at:header_at + HDR] = confirmed; pathlib.Path(a.elf).write_bytes(elf)
if not a.app:
    print(f"{a.elf}: header written, {len(app)} B, crc {zlib.crc32(app):08X}"); raise SystemExit
out = pathlib.Path(a.out)
(out / f"{name}-image.bin").write_bytes(blank + app)
slot = bytes(confirmed) + app                   # twice: the second is the backup slot
(out / f"{name}-first-install.bin").write_bytes(boot.ljust(0x20000, b"\xff") + slot.ljust(SLOT, b"\xff") + slot)
print(f"packed {name} {a.version}: app {len(app)} B, crc {zlib.crc32(app):08X}, bootloader {len(boot)} B")
