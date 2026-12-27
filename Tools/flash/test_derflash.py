#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""derflash.py against a fake serial port with an ECU and an AMS behind it. No hardware.
IDENTICAL COPY in DER26-AMS and DER26-ECU."""
import contextlib, io, pathlib, struct, sys, tempfile, types, unittest, zlib
sys.dont_write_bytecode = True
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import derflash as df

AMS, ECU = 1, 2


def image(board, version, cells=60):
    app = version.encode() * 100; app += bytes(-len(app) % 4)
    h = struct.pack("<IHHIIIHH36s", 0x57465244, 1, board, 0x08020200, len(app), zlib.crc32(app), cells, 6, version.encode())
    return (h + struct.pack("<I", zlib.crc32(h))).ljust(df.HEADER, b"\xff") + app


def crc_of(data): return struct.unpack_from("<I", data, 16)[0]


class Car:
    """The serial port of one board (`cable`): its CLI, its bootloader, and the ECU's relay."""
    in_waiting, baudrate = 0, df.SLOW

    def __init__(self, cable=ECU):
        self.now, self.cable, self.mode, self.wire, self.out = 0.0, cable, "cli", bytearray(), bytearray()
        self.old = {b: crc_of(image(b, "old")) for b in (AMS, ECU)}
        self.crc, self.confirmed, self.installed = dict(self.old), {AMS: True, ECU: True}, []
        self.fail_install = self.revert = self.exit_ms = None; self.can = True; self.frames = 0; self.busy = 0.0

    def read(self, _):
        self.now += 0.01
        if self.busy and self.now >= self.busy: self.busy = 0.0; self.out += b"usage\r\n"
        d, self.out = bytes(self.out), bytearray(); return d

    def write(self, data):
        self.wire += data
        while self.wire:
            if self.wire[0] == 0xA5:
                n = self.wire[2] + 7
                if len(self.wire) < n: return
                f = bytes(self.wire[:n]); del self.wire[:n]
                assert zlib.crc32(f[1:-4]) == struct.unpack("<I", f[-4:])[0]
                self.frames += 1
                if self.mode != "cli": self.command(f[1], f[3:-4])
            else:
                if b"\r" not in self.wire: return
                line, _, rest = bytes(self.wire).partition(b"\r"); self.wire = bytearray(rest)
                if self.mode == "cli" and not self.busy: self.cli(line.decode())

    def cli(self, line):
        b = self.cable
        if line == "dfu id":
            self.out += b"DFU-ID board:%d boot:3 crc:%08X confirmed:%d version:v\r\nlast update: installed\r\n" % (b, self.crc[b], self.confirmed[b])
        elif line == "dfu": self.out += b"DFU-ENTER: restarting\r\n"; self.mode, self.target = "boot", b
        elif line == "ams usb" and b == ECU: self.mode, self.target = "relay", AMS; self.out += df.frame(df.TEXT, b"ECU relay ready")
        elif line == "ams fw" and self.can:
            self.out += b"AMS firmware: crc:%08X boot:v3 %s backup:yes cli:none age:300ms\r\n  last update: installed (event 1)\r\n" % (
                self.crc[AMS], b"confirmed" if self.confirmed[AMS] else b"NOT CONFIRMED YET")
        elif line == "ams fw": self.out += b"AMS firmware: no status on CAN (AMS off)\r\n"
        elif self.exit_ms: self.busy = self.now + self.exit_ms / 1000       # the AMS flash port drops lines while it answers
        else: self.out += b"Command not found\r\n"

    def command(self, kind, d):
        code, error, tail = d[0], 0, bytes(4)
        if code == df.ENTER: d = bytes([code, df.PROTO, 0])
        elif code == df.INFO: d = bytes([code, 0, self.target]); tail = struct.pack("<HH", 60, 6)
        elif code == df.BAUD: error = 2                                      # stays at 115200
        elif code == df.BEGIN: self.want, self.data = struct.unpack_from("<I", d, 4)[0], bytearray(int.from_bytes(d[1:4], "little"))
        elif code == df.WRITE:
            at = struct.unpack_from("<H", d, 1)[0] * df.BLOCK; part = d[8:][:len(self.data) - at]
            self.data[at:at + len(part)] = part
        elif code == df.END: assert zlib.crc32(self.data[df.HEADER:]) == self.want == crc_of(self.data)
        elif code == df.INSTALL:
            if self.fail_install == self.target: error = 6
            else: self.installed.append(self.target); self.crc[self.target] = self.want
        self.out += df.frame(df.REPLY, bytes([code | 0x80]) + d[1:3] + bytes([error]) + tail)
        if code == df.RUN:
            if self.mode == "relay" and self.installed: self.out += df.frame(df.RESULT, b"\0")
            if self.target == ECU and self.revert: self.crc[self.revert] = self.old[self.revert]
            self.mode = "cli"


class Derflash(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory(); self.addCleanup(folder.cleanup)
        self.path = {}
        for name, data in (("ams", image(AMS, "new ams")), ("ecu", image(ECU, "new ecu")), ("ecu75", image(ECU, "new ecu", 75))):
            self.path[name] = str(pathlib.Path(folder.name, name)); pathlib.Path(self.path[name]).write_bytes(data)
        self.new = {AMS: crc_of(image(AMS, "new ams")), ECU: crc_of(image(ECU, "new ecu"))}
        self.car = Car(); kept = df.time, df.open_port, sys.argv
        def restore(): df.time, df.open_port, sys.argv = kept
        self.addCleanup(restore)
        def sleep(s): self.car.now += s
        df.time = types.SimpleNamespace(monotonic=lambda: self.car.now, sleep=sleep)
        df.open_port = lambda name: self.car

    def tool(self, *args):
        """(exit code, printed text) of a command line; names of images become paths."""
        sys.argv = ["derflash.py", *(self.path.get(a, a) for a in args)]; out = io.StringIO()
        with contextlib.redirect_stdout(out): code = df.main()
        return code, out.getvalue()

    def refused(self, word, *args):
        code, text = self.tool(*args); self.assertEqual(code, 1); self.assertIn(word, text)
        self.assertEqual((self.car.frames, self.car.crc), (0, self.car.old), text)

    def test_both(self):
        code, text = self.tool("--both", "ams", "ecu")
        self.assertEqual((code, self.car.installed, self.car.crc), (0, [AMS, ECU], self.new), text)
        self.assertIn("DONE: both boards", text)

    def test_first_board_fails(self):
        self.car.fail_install = AMS; code, text = self.tool("--both", "ams", "ecu")
        self.assertEqual((code, self.car.installed, self.car.crc), (1, [], self.car.old), text)
        self.assertIn("ECU was not updated", text); self.assertNotIn("2 of 2", text)

    def test_second_board_fails(self):
        self.car.fail_install = ECU; code, text = self.tool("--both", "ams", "ecu")
        self.assertEqual((code, self.car.installed), (1, [AMS]), text); self.assertIn("AMS already runs its new image", text)

    def test_refused_before_writing(self):
        self.refused("AMS image first", "--both", "ecu", "ams")
        self.refused("AMS image first", "--both", "ams", "ams")
        self.refused("75S", "--both", "ams", "ecu75")
        self.car.cable = AMS; self.refused("cable in the ECU", "--both", "ams", "ecu")

    def test_check_finds_another_image(self):
        self.car.revert = AMS; code, text = self.tool("--both", "ams", "ecu")
        self.assertEqual((code, self.car.installed), (1, [AMS, ECU]), text)
        self.assertIn(f"AMS: WRONG IMAGE: runs crc {self.car.old[AMS]:08X}, expected {self.new[AMS]:08X}", text)
        self.assertIn("ECU: runs the new image", text); self.assertNotIn("DONE: both", text)

    def test_check_cannot_confirm(self):
        self.car.can = False; code, text = self.tool("--both", "ams", "ecu")
        self.assertEqual(code, 1); self.assertIn("AMS: NOT CHECKED", text)
        self.car = Car(); self.car.confirmed[AMS] = False; code, text = self.tool("--both", "ams", "ecu")
        self.assertEqual(code, 1); self.assertIn("NOT CONFIRMED yet", text)

    def test_one_board(self):
        for name, board in (("ams", AMS), ("ecu", ECU)):
            self.car = Car(); code, text = self.tool(name)
            self.assertEqual((code, self.car.installed, self.car.crc[board]), (0, [board], self.new[board]), text)
        self.assertEqual(self.tool("--status")[0], 0)

    def test_waits_for_the_answer_to_exit(self):
        self.car = Car(AMS); self.car.exit_ms = 100      # `dfu id` sent too early is lost
        self.assertEqual(self.tool("--status")[0], 0)


if __name__ == "__main__":
    unittest.main()
