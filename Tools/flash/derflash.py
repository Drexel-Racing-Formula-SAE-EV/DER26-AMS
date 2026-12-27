#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""Update a DER26 board over USB. IDENTICAL COPY in DER26-AMS and DER26-ECU.

  python derflash.py AMS-image.bin              AMS, cable in the AMS or in the ECU
  python derflash.py DER26-ECU-image.bin        ECU, cable in the ECU
  python derflash.py --both AMS-image.bin DER26-ECU-image.bin
                                                both boards, then check them, cable in the ECU
  python derflash.py --status                   what is running
  python derflash.py --rollback ams|ecu         previous firmware
Options: --port COM5 (default: find it), --rescue (application is stuck),
         --force (other cell count), --slow (stay at 115200 baud)

Close the serial terminal first: only one program can hold the port.
"""
import argparse, collections, pathlib, re, struct, sys, time, zlib

ENTER, BEGIN, WRITE, END, INSTALL, RUN, ROLLBACK, INFO, RESCUE, BAUD = range(1, 11)
CMD, DATA, REPLY, TEXT, RESULT = 0x01, 0x02, 0x81, 0x82, 0x83
BLOCK, HEADER, PROTO = 224, 512, 3
SLOW, FAST = 115200, (921600, 460800)      # tried in order, only while flashing
NAMES = {1: "AMS", 2: "ECU"}
ERRORS = ["ok", "wrong state", "bad size", "block out of order", "frames missing", "block CRC",
          "flash write/erase failed", "bad or missing image header", "image is for another board",
          "image CRC", "no answer from the AMS", "AMS is running but refused: pack current above 5 A, "
          "or no bootloader yet (install AMS-first-install.bin once by ST-LINK)", "timeout", "CAN bus error", "no previous firmware stored"]


class Failed(Exception):
    pass


def frame(kind, payload):
    body = bytes([kind, len(payload)]) + payload
    return b"\xa5" + body + struct.pack("<I", zlib.crc32(body))


class Link:
    """Framed binary protocol mixed with plain CLI text on one serial port."""
    def __init__(self, port, say=print):
        self.port, self.say, self.raw, self.text = port, say, bytearray(), bytearray()
        self.frames = collections.deque(); self.relay = False

    def pump(self):
        self.raw += self.port.read(max(1, getattr(self.port, "in_waiting", 0) or 0))
        while self.raw:
            start = self.raw.find(b"\xa5")
            if start != 0:
                cut = len(self.raw) if start < 0 else start
                self.text += self.raw[:cut]; del self.raw[:cut]
                continue
            if len(self.raw) < 3 or (self.raw[2] <= 232 and len(self.raw) < self.raw[2] + 7):
                return
            n = self.raw[2]
            if n <= 232 and zlib.crc32(bytes(self.raw[1:n + 3])) == struct.unpack_from("<I", self.raw, n + 3)[0]:
                kind, body = self.raw[1], bytes(self.raw[3:n + 3]); del self.raw[:n + 7]
                if kind == TEXT:
                    self.relay = self.relay or b"relay ready" in body
                    self.say("  " + body.decode("ascii", "replace"))
                else: self.frames.append((kind, body))
            else:
                del self.raw[:1]

    def expect(self, want, timeout):
        """Next frame accepted by want(kind, body), or None."""
        end = time.monotonic() + timeout
        while True:
            while self.frames:
                f = self.frames.popleft()
                if want(*f): return f[1]
            if time.monotonic() >= end: return None
            self.pump()

    def command(self, code, a=b"\0\0\0", b=0, timeout=2.0, tries=3):
        for _ in range(tries):
            self.port.write(frame(CMD, bytes([code]) + a + struct.pack("<I", b)))
            answer = ENTER if code == RESCUE else code
            r = self.expect(lambda k, d: k == REPLY and d[0] == answer | 0x80, timeout)
            if r:
                if r[3]: raise Failed(ERRORS[r[3]] if r[3] < len(ERRORS) else f"error {r[3]}")
                return r
            if self.port.baudrate != SLOW: self.port.baudrate = SLOW   # the board falls back too
        raise Failed("no answer")

    def faster(self):
        """Raise the baud rate if the board, the USB chip and the PC all manage it."""
        for baud in FAST:
            try: self.command(BAUD, b=baud, timeout=0.5, tries=1)
            except Failed: return
            try:
                time.sleep(0.02); self.port.baudrate = baud
                for _ in range(3):
                    self.port.write(frame(CMD, bytes([INFO]) + bytes(7)))
                    if self.expect(lambda k, d: k == REPLY and d[0] == INFO | 0x80, 0.3):
                        self.say(f"  {baud} baud"); return
            except (OSError, ValueError): pass
            self.port.baudrate = SLOW            # wait for the board to fall back (5 s)
            if not self.expect_info(8.0): raise Failed("lost the connection while changing speed; run it again with --slow")

    def expect_info(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.port.write(frame(CMD, bytes([INFO]) + bytes(7)))
            if self.expect(lambda k, d: k == REPLY and d[0] == INFO | 0x80, 0.5): return True
        return False

    def enter(self, code=ENTER, timeout=0.05, seconds=5.0):
        end = time.monotonic() + seconds
        hello = frame(CMD, bytes([code]) + b"DFU" + bytes([0, 0, PROTO, 0]))
        while time.monotonic() < end:
            self.port.write(hello)
            r = self.expect(lambda k, d: k == REPLY and d[0] == ENTER | 0x80, timeout)
            if r:
                if r[3]: raise Failed(ERRORS[r[3]] if r[3] < len(ERRORS) else f"error {r[3]}")
                if r[1] != PROTO: raise Failed(f"bootloader protocol {r[1]}, this tool needs {PROTO}")
                return r
        return None

    def shell(self, line, pattern, timeout):
        """Send a CLI line; return the regex match in what comes back."""
        self.text.clear(); self.port.write(line.encode() + b"\r")
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.pump()
            m = re.search(pattern, self.text.decode("ascii", "replace"))
            if m: return m
        return None

    def identify(self):
        """(board, crc, confirmed, version) from the running application, or None."""
        for _ in range(2):
            self.shell("exit", r"(?!)", 0.35)      # leave an `ams cli` session on the ECU
            m = self.shell("dfu id", r"DFU-ID board:(\d) boot:(\d+) crc:([0-9A-F]{8}) confirmed:(\d) version:([^\r\n]*)\r?\n", 1.0)
            if m: return int(m[1]), int(m[2]), int(m[3], 16), m[4] == "1", m[5]
        return None


def load(path):
    data = pathlib.Path(path).read_bytes()
    if data[:4] != b"DRFW":
        raise Failed(f"{path} is not an update image. Use the ...-image.bin file.")
    magic, _, board, _, size, crc, cells, profile, version = struct.unpack_from("<IHHIIIHH36s", data)
    if len(data) != size + HEADER or zlib.crc32(data[HEADER:]) != crc or \
       zlib.crc32(data[:60]) != struct.unpack_from("<I", data, 60)[0]:
        raise Failed(f"{path} is damaged")
    return data, board, crc, cells, version.split(b"\0")[0].decode("ascii", "replace")


def send(link, data, crc):
    size = len(data); blocks = (size + BLOCK - 1) // BLOCK
    link.say("  erasing"); link.command(BEGIN, struct.pack("<I", size)[:3], crc, 45.0, 2)
    first, nxt, stalls, shown, start = 0, 0, 0, 0, time.monotonic()
    while first < blocks:
        while nxt < min(blocks, first + 4):      # the board buffers four
            chunk = data[nxt * BLOCK:(nxt + 1) * BLOCK].ljust(BLOCK, b"\xff")
            link.port.write(frame(DATA, struct.pack("<BHBI", WRITE, nxt, 0, zlib.crc32(chunk)) + chunk)); nxt += 1
        ack = lambda k, d: k == REPLY and d[0] == WRITE | 0x80
        r = link.expect(ack, 1.0); lost = False
        while True:
            if r and r[3] in (1, 2, 6): raise Failed(ERRORS[r[3]])
            if r and r[3] == 0:
                done = struct.unpack_from("<H", r, 1)[0] + 1
                if first < done <= nxt: first, stalls = done, 0
            else: lost = True
            if not lost: break
            if r is None: break                  # every outstanding answer is in
            r = link.expect(ack, 0.15)
        if lost:                                 # go back to the oldest missing block, once
            stalls += 1
            if stalls > 12: raise Failed("the connection keeps losing data")
            nxt = first
        percent = first * 100 // blocks
        if percent >= shown + 10: shown = percent - percent % 10; link.say(f"  sending {shown}%")
    link.say(f"  sent {size} bytes in {time.monotonic() - start:.0f} s, verifying")
    link.command(END, timeout=12.0)
    link.say("  installing (safe to lose power)"); link.command(INSTALL, b=crc, timeout=125.0, tries=2)


def reach(link, target, rescue):
    """Bring `target` into its bootloader. True when going through the ECU."""
    me = link.identify()
    if me is None:                               # bootloader already, or a dead application
        code = RESCUE if rescue else ENTER
        if link.enter(code, 0.05, 0.5) is None:
            link.say("Board not answering: POWER-CYCLE IT NOW (30 s)")
            if link.enter(code, 0.05, 30.0) is None:
                raise Failed("no answer. Check the cable and port, and that no terminal has it open")
        board = link.command(INFO)[2]
        if board != target: raise Failed(f"this cable is in the {NAMES.get(board, '?')}, which is in its bootloader")
        return False
    board, boot, _, _, version = me
    link.say(f"Cable is in the {NAMES.get(board, '?')} ({version})")
    if board == target:
        if boot == 0: raise Failed("it has no bootloader yet: flash the ...-first-install.bin once by ST-LINK")
        m = link.shell("dfu", r"DFU-ENTER|Refused[^\r\n]*[\r\n]", 6.0)
        if not m or m[0].startswith("Refused"): raise Failed(m[0].strip() if m else "`dfu` did not answer")
        if link.enter() is None: raise Failed("it did not enter its bootloader")
        return False
    if board != 2: raise Failed("an ECU image needs the cable in the ECU")
    link.text.clear(); link.port.write(b"ams usb\r")
    end = time.monotonic() + 8.0                 # closing the SD log can take 3 s
    while time.monotonic() < end and not link.relay:
        link.pump(); t = link.text.decode("ascii", "replace")
        m = re.search(r"(Refused|FAILED|Command)[^\r\n]*[\r\n]", t)
        if m: raise Failed(m[0].strip())
    # Only now does the ECU listen for frames; anything sent earlier is lost.
    if not link.relay: raise Failed("the ECU did not start its relay")
    if link.enter(RESCUE if rescue else ENTER, 40.0, 41.0) is None: raise Failed("no answer from the ECU relay")
    return True


def finish(link, relayed, crc):
    link.command(RUN, timeout=5.0)
    if relayed:
        r = link.expect(lambda k, d: k == RESULT, 40.0)
        link.port.baudrate = SLOW
        if not r or r[0]: raise Failed("installed, but the AMS did not confirm it (see above)")
        return
    link.port.baudrate = SLOW
    link.say("  restarted, waiting for it to confirm itself")
    end = time.monotonic() + 15.0; me = None; time.sleep(1.0)
    while time.monotonic() < end:
        me = link.identify() or me
        if me and me[2] == crc and me[3]: link.say("DONE: running and confirmed"); return
        if me and me[2] != crc: raise Failed("it is running a different image: the new one was rolled back")
    if me: link.say("DONE: running. Not confirmed yet" + (": the AMS confirms itself once it is on the CAN bus" if me[0] == 1 else "")); return
    raise Failed("installed, but the application does not answer")


def cancel(link):
    try: link.port.write(frame(CMD, bytes([RUN]) + bytes(7)))
    except Exception: pass


def run(link, a):
    if a.status:
        me = link.identify()
        if not me: raise Failed("no answer (old firmware, or in the bootloader)")
        link.pump(); link.pump()
        link.say(f"{NAMES[me[0]]}: {me[4]} | crc {me[2]:08X} | bootloader v{me[1]} | {'confirmed' if me[3] else 'not confirmed'}")
        m = re.search(r"last update:[^\r\n]*", link.text.decode("ascii", "replace")); link.say(m[0] if m else "")
        if me[0] == 2:
            m = link.shell("ams fw", r"(?s)AMS firmware:.*?last update[^\r\n]*[\r\n]|AMS firmware: no[^\r\n]*[\r\n]", 2.0)
            if m: link.say(m[0].strip())
        return
    if a.rollback:
        relayed = reach(link, 1 if a.rollback == "ams" else 2, a.rescue)
        try:
            crc = struct.unpack_from("<I", link.command(INFO, b"\1\0\0"), 4)[0]
            if not crc: raise Failed("no previous firmware stored")
            link.say("  restoring the previous firmware (safe to lose power)")
            link.command(ROLLBACK, b=crc, timeout=185.0, tries=2)
        except Failed: cancel(link); raise
        return finish(link, relayed, crc)
    data, board, crc, cells, version = load(a.image)
    link.say(f"Image: {NAMES[board]} {version} | {cells}S | {len(data)} bytes | crc {crc:08X}")
    relayed = reach(link, board, a.rescue)
    try:
        now = struct.unpack_from("<H", link.command(INFO, b"\2\0\0"), 4)[0]
        if now and now != cells and not a.force:
            raise Failed(f"the image is for {cells}S but the board runs {now}S firmware. Use --force if that is intended")
        if not a.slow: link.faster()
        send(link, data, crc)
    except Failed: cancel(link); raise           # the old firmware is untouched
    finish(link, relayed, crc)


def check(link, want):
    """Compare what both boards say they run with want {board: crc}, over the ECU cable."""
    end = time.monotonic() + 15.0                # AMS status is sent once a second
    while True:
        me = link.identify()
        m = link.shell("ams fw", r"AMS firmware: (?:crc:([0-9A-F]{8}) boot:v\d+ (confirmed|NOT CONFIRMED YET) [^\r\n]*age:(\d+)ms|no )[^\r\n]*[\r\n]", 2.0)
        runs = {1: (int(m[1], 16), m[2] == "confirmed") if m and m[1] and int(m[3]) < 5000 else None,
                2: me[2:4] if me and me[0] == 2 else None}
        passed = all(runs[b] == (want[b], True) for b in want)
        if passed or time.monotonic() >= end: break
    for b, crc in want.items():
        if not runs[b]: result = "NOT CHECKED: no answer"
        elif runs[b][0] != crc: result = f"WRONG IMAGE: runs crc {runs[b][0]:08X}, expected {crc:08X}"
        else: result = f"runs the new image, crc {crc:08X}, " + ("confirmed" if runs[b][1] else "NOT CONFIRMED yet")
        link.say(f"  {NAMES[b]}: {result}")
    if not passed: raise Failed("both images were installed but the check did not pass (see above). Look again with --status")


def both(link, a):
    """AMS first: it is reached through the ECU, so use the ECU firmware that is known to work.
    If the AMS fails the ECU is untouched. The ECU itself can always be reached by its cable."""
    ams, ecu = load(a.both[0]), load(a.both[1])
    if (ams[1], ecu[1]) != (1, 2):
        raise Failed("--both needs the AMS image first, then the ECU image. These are for the "
                     f"{NAMES.get(ams[1], '?')} and the {NAMES.get(ecu[1], '?')}. Nothing was written")
    if ams[3] != ecu[3] and not a.force:
        raise Failed(f"the AMS image is for {ams[3]}S and the ECU image for {ecu[3]}S. "
                     "Use --force if that is intended. Nothing was written")
    me = link.identify()
    if not me: raise Failed("the ECU does not answer. If it is stuck, update it alone first. Nothing was written")
    if me[0] != 2: raise Failed("--both needs the cable in the ECU. Nothing was written")
    if not me[1]: raise Failed("the ECU has no bootloader yet: flash the ...-first-install.bin once by ST-LINK. Nothing was written")
    link.say("1 of 2: AMS"); a.image = a.both[0]
    try: run(link, a)
    except Failed as e: raise Failed(f"AMS: {e}. Stopped here: the ECU was not updated")
    link.say("2 of 2: ECU"); a.image = a.both[1]
    try:
        end = time.monotonic() + 15.0            # the relay ends in a restart
        while not link.identify():
            if time.monotonic() >= end: raise Failed("it did not come back after updating the AMS")
        run(link, a)
    except Failed as e: raise Failed(f"ECU: {e}. The AMS already runs its new image: update the ECU alone")
    link.say("Checking both boards"); check(link, {1: ams[2], 2: ecu[2]})
    link.say("DONE: both boards run the new images")


def open_port(name):
    try:
        import serial, serial.tools.list_ports as ports
    except ImportError:
        raise Failed("pyserial is missing: python -m pip install pyserial")
    if not name:
        found = [p.device for p in ports.comports() if p.vid is not None]
        if len(found) != 1:
            raise Failed("choose the port with --port: " + (", ".join(found) or "none found"))
        name = found[0]
    try: return serial.serial_for_url(name, 115200, timeout=0.01)
    except serial.SerialException as e: raise Failed(f"cannot open {name}: {e}")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("image", nargs="?"); p.add_argument("--port"); p.add_argument("--rescue", action="store_true")
    p.add_argument("--force", action="store_true"); p.add_argument("--slow", action="store_true")
    p.add_argument("--status", action="store_true"); p.add_argument("--rollback", choices=("ams", "ecu"))
    p.add_argument("--both", nargs=2, metavar=("AMS_IMAGE", "ECU_IMAGE"))
    a = p.parse_args()
    if a.both and (a.image or a.status or a.rollback): p.error("use --both on its own, with the two images")
    if not (a.image or a.status or a.rollback or a.both): p.error("give an image, --both, --status or --rollback")
    try: (both if a.both else run)(Link(open_port(a.port)), a)
    except Failed as e: print(f"FAILED: {e}"); return 1
    except KeyboardInterrupt: print("Stopped. The board restarts by itself within a minute."); return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
