#!/usr/bin/env python3
"""Pack an application for the DER26 bootloader (format: dfu_shared.h).
IDENTICAL COPY in DER26-AMS and DER26-ECU.

<NAME>-image.bin          update file for Tools/can_dfu/derflash.py; for the AMS also ST-LINK
                          to the ECU at 0x08180000, then `ams flash`
<NAME>-first-install.bin  bootloader + application, ST-LINK to 0x08000000, once
"""
import argparse, pathlib, struct, zlib
APP, HDR, SLOT, BOOT = 0x08020000, 0x200, 0x60000, 0x8000
BOARDS = {"ams": (1, "AMS"), "ecu": (2, "DER26-ECU")}
p = argparse.ArgumentParser()
p.add_argument("--board", choices=BOARDS, required=True)
for a in ("--app", "--boot", "--out", "--version"): p.add_argument(a, required=True)
p.add_argument("--cells", type=int, required=True); p.add_argument("--profile", type=int, required=True)
a = p.parse_args()
board, name = BOARDS[a.board]
app = pathlib.Path(a.app).read_bytes(); app += b"\xff" * (-len(app) % 4)
boot = pathlib.Path(a.boot).read_bytes()
sp, reset = struct.unpack_from("<II", app)
if not (0x20000000 < sp <= 0x20080000 and reset & 1 and APP + HDR <= reset < APP + HDR + len(app)):
    raise SystemExit("application is not linked for the bootloader")
if len(app) > SLOT - HDR or len(boot) > BOOT: raise SystemExit("image too large")
h = struct.pack("<IHHIIIHH36s", 0x57465244, 1, board, APP + HDR, len(app), zlib.crc32(app),
                a.cells, a.profile, a.version.encode()[:35])
h += struct.pack("<I", zlib.crc32(h)); assert len(h) == 64
out = pathlib.Path(a.out)
blank = h + b"\xff" * (HDR - 64)
(out / f"{name}-image.bin").write_bytes(blank + app)
confirmed = bytearray(blank); confirmed[0x100:0x104] = bytes(4)
(out / f"{name}-first-install.bin").write_bytes(boot + b"\xff" * (0x20000 - len(boot)) + bytes(confirmed) + app)
print(f"packed {name} {a.version}: app {len(app)} B, crc {zlib.crc32(app):08X}, bootloader {len(boot)} B")
