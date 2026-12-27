#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""End-to-end USB updates with the real binaries: derflash.py <-> bootloader (both
boards), and derflash.py <-> ECU relay code <-> CAN <-> AMS bootloader.
usage: emulate_usb.py AMS-first-install.bin AMS-image.bin DER26-ECU-first-install.bin DER26-ECU-image.bin DER26-ECU.elf derflash.py"""
import argparse, importlib.util, random, re, struct, subprocess, sys, time
from stm32f767_emu import *
spec = importlib.util.spec_from_file_location('derflash', sys.argv[6]); df = importlib.util.module_from_spec(spec); spec.loader.exec_module(df)
MS = 96000
class Clock:                                     # derflash sees emulated time
    now = 0.0
clock = Clock(); df.time.monotonic = lambda: clock.now
Board.tick = 2400

class Usb:
    """The board as a serial port: CLI of a fake application + the real bootloader."""
    in_waiting = 0
    @property
    def baudrate(s): return s.b.host_baud
    @baudrate.setter
    def baudrate(s, v): s.b.host_baud = v
    def __init__(s, flash, board, loss=0.0):
        s.id, s.loss, s.app_has_can = board, loss, True
        s.b = Board(flash.ljust(0x200000, b'\xff'), False); s.b.run(MS * 9000); s.out = bytearray(); s.line = bytearray(); s.boots = 0
    def flash(s): return bytes(s.b.uc.mem_read(FL, 0x200000))
    def cli(s, line):
        f = s.flash()
        if line == 'dfu id': s.out += b'\r\nDFU-ID board:%d boot:2 crc:%08X confirmed:%d version:%s\r\nlast update: x\r\n' % (s.id, struct.unpack_from('<I', f, 0x20010)[0], f[0x20100:0x20104] == bytes(4), f[0x2001C:0x20040].split(b'\0')[0])
        elif line == 'dfu':
            s.out += b'DFU-ENTER: restarting\r\n'; s.b.uc.mem_write(0x2007FFE0, struct.pack('<II', 0x21554644, 0x21554644 ^ 0xFFFFFFFF)); s.b.cause = 0x14000000; s.b.reset()
        else: s.out += b"Command not found: '%s'\r\n" % line.encode()
    def write(s, data):
        for c in data:
            if s.loss and random.random() < s.loss: c ^= 1 << random.randrange(8)
            if s.b.state == 'app':
                if c == 13: line, s.line = s.line.decode('latin1'), bytearray(); s.cli(line)
                else: s.line.append(c)
            else: s.b.urx.append(c if s.b.baud_ok() else 0x5B)
    def read(s, n):
        if s.b.state == 'boot': c, n = s.b.cyc, s.b.resets; s.b.run(MS); clock.now += max(MS, s.b.cyc - c if n == s.b.resets else MS) / MS / 1000
        else: clock.now += 0.01
        if s.b.state == 'app' and s.app_has_can and s.b.cyc >= 0:
            s.b.uc.mem_write(FL + 0x20100, bytes(4))         # healthy application confirms itself
        s.out += s.b.utx; s.b.utx.clear()
        d, s.out = bytes(s.out), bytearray(); return d

def go(port, **k):
    a = argparse.Namespace(image=None, status=False, rollback=None, rescue=False, port=None, force=False, slow=False); a.__dict__.update(k)
    log = []; t = clock.now; df.run(df.Link(port, log.append), a); return log, clock.now - t
def holds(f, img, at=0x20000): return f[at:at + 64] == img[:64] and f[at + 512:at + len(img)] == img[512:]

df.time.sleep = lambda s: None
rd = lambda p: open(p, 'rb').read()
for name, bid, first, path in (('AMS', 1, rd(sys.argv[1]), sys.argv[2]), ('ECU', 2, rd(sys.argv[3]), sys.argv[4])):
    img = rd(path)
    for loss in (0.0, 0.00002):
        random.seed(3); u = Usb(first, bid, loss); log, t = go(u, image=path)
        assert holds(u.flash(), img) and holds(u.flash(), img, 0x80000) and log[-1].startswith('DONE'), log
        print(f'{name} over its own USB, {"clean" if not loss else "noisy"} line: ok in {t:.0f} emulated s |', next(l for l in log if ' sent ' in l), next(l for l in log if 'baud' in l))
    log, t = go(u, rollback=name.lower()); assert log[-1].startswith('DONE'), log
    f = u.flash(); assert f[0x8000:0x8020] != b'\xff' * 32; print(f'{name} rollback over USB: ok')
    # board already in its bootloader (application erased)
    blank = bytearray(first.ljust(0x200000, b'\xff')); blank[0x20000:0x80000] = b'\xff' * 0x60000
    u = Usb(bytes(blank), bid); log, t = go(u, image=path); assert holds(u.flash(), img); print(f'{name} with an erased application: ok')
# a USB chip that only manages 500 kbaud: falls back to 460800; one stuck at 115200: finishes slowly
for limit, word in ((500000, '460800 baud'), (120000, None)):
    u = Usb(rd(sys.argv[1]), 1); u.b.chip_max = limit; log, t = go(u, image=sys.argv[2]); assert holds(u.flash(), rd(sys.argv[2])) and (any(word in l for l in log) if word else not any('baud' in l for l in log)), log
    print(f'USB chip limited to {limit}: ok in {t:.0f} emulated s')
# 75S image on a 60S board: refused before anything is erased, unless forced
import tempfile, zlib
h = bytearray(rd(sys.argv[2])); struct.pack_into('<H', h, 20, 75); struct.pack_into('<I', h, 60, zlib.crc32(bytes(h[:60]))); w = tempfile.NamedTemporaryFile(suffix='.bin'); w.write(h); w.flush()
u = Usb(rd(sys.argv[1]), 1)
try: go(u, image=w.name); raise SystemExit('75S accepted')
except df.Failed as e: assert u.flash()[0x100000:0x100010] == b'\xff' * 16; print('wrong cell count refused:', e)
# restarts on purpose are not crashes: a healthy, never confirmed image stays
u = Usb(rd(sys.argv[1]), 1); u.app_has_can = False; go(u, image=sys.argv[2])
for _ in range(6):
    u.cli('dfu')
    while u.b.state != 'app': u.b.run(MS * 2000)
assert holds(u.flash(), rd(sys.argv[2])); print('six deliberate bootloader visits: new firmware kept')
for _ in range(3): u.b.cause = 0x24000000; u.b.reset(); assert u.b.run(MS * 90000) == 'app'
assert holds(u.flash(), rd(sys.argv[1])[0x20000:]); print('three watchdog crashes: rolled back')
u = Usb(rd(sys.argv[1]), 1)
try: go(u, image=sys.argv[4]); raise SystemExit('ECU image accepted by the AMS')
except df.Failed as e: print('wrong board refused:', e)

# ---- the ECU relay: ecu_ams_flash(data, ECU_AMS_FLASH_USB) out of the ECU ELF
sym = {n: int(a, 16) for a, _, n in (l.split() for l in subprocess.check_output(['arm-none-eabi-nm', sys.argv[5]], text=True).splitlines() if len(l.split()) == 3)}
class EcuRelay:
    def __init__(s, ams):
        s.ams = ams; u = s.uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS); u.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M7)
        img = rd(sys.argv[3]); u.mem_map(FL, 0x200000); u.mem_write(FL, img); u.mem_map(0x20000000, 0x80000); u.mem_map(0, 0x4000)
        if '_sitcm' in sym: k = sym['_siitcm'] - FL; u.mem_write(sym['_sitcm'], img[k:k + sym['_eitcm'] - sym['_sitcm']])
        n = sym['_edata'] - sym['_sdata']; lma = sym['_sidata'] - FL; u.mem_write(sym['_sdata'], img[lma:lma + n])
        s.t = 0.0; s.reg = {}; s.due = 0.0; s.seen = 0.0; s.ring = 0; s.fed = 0; s.urx = bytearray(); s.utx = bytearray(); s.rx = []; s.state = 'run'; s.safe = 0; s.plain = bytearray()
        for base, size in ((0x40000000, 0x10000), (0x40020000, 0x10000), (0xE0000000, 0x10000)): u.mmio_map(base, size, s.rd, base, s.wr, base)
        for f in ('HAL_GetTick', 'HAL_UART_Transmit', 'vTaskSuspendAll', 'cli_printline', 'ecu_force_safe_outputs', 'ecu_watchdog_refresh', 'HAL_NVIC_DisableIRQ', 'HAL_RCC_GetPCLK1Freq'):
            a = sym[f]; u.hook_add(UC_HOOK_CODE, s.stub, f, begin=a, end=a + 1)
        u.reg_write(UC_ARM_REG_SP, 0x20070000); u.reg_write(UC_ARM_REG_MSP, 0x20070000); u.reg_write(UC_ARM_REG_R0, sym['app']); u.reg_write(UC_ARM_REG_R1, 3); u.reg_write(UC_ARM_REG_LR, 0xFFFFFFFF); s.pc = sym['ecu_ams_flash']
    def stub(s, u, a, n, f):
        r = 54000000
        if f == 'HAL_GetTick': s.step(0.02); r = int(s.t)
        if f == 'ecu_watchdog_refresh': s.fedwd = s.t
        if f == 'ecu_force_safe_outputs': s.safe += 1
        if f == 'HAL_UART_Transmit': s.utx += u.mem_read(u.reg_read(UC_ARM_REG_R1), u.reg_read(UC_ARM_REG_R2) & 0xFFFF)
        if f == 'cli_printline':
            p = u.reg_read(UC_ARM_REG_R1); s.utx += bytes(u.mem_read(p, 200)).split(b'\0')[0] + b'\r\n'
        u.reg_write(UC_ARM_REG_R0, r); u.reg_write(UC_ARM_REG_PC, u.reg_read(UC_ARM_REG_LR))
    def step(s, ms):
        """advance both boards together; the AMS runs its own emulator"""
        s.t += ms; clock.now += ms / 1000; s.debt = getattr(s, 'debt', 0) + ms
        if s.debt >= 0.1:
            m = s.ams
            if m.state == 'boot': m.run(int(s.debt * MS))
            s.debt = 0
            if m.state == 'app':
                m.appms = getattr(m, 'appms', 0) + 0.1
                if m.appms >= 100:
                    m.appms = 0; m.alive = getattr(m, 'alive', 0) + 1
                    crc = bytes(m.uc.mem_read(FL + 0x20010, 4)); s.push(0x690, bytes(8)); s.push(0x6F8, bytes([2, 1 if m.alive > 50 else 0, 0, 0]) + crc)
            while m.tx and len(s.rx) < 3: s.push(*m.tx.pop(0))
    def push(s, i, d):
        ids = {(s.reg.get(0x40006640 + 4 * k, 0) >> sh) & 0x7FF for k in (0, 1) for sh in (5, 21)}
        if i in ids and len(s.rx) < 3: s.rx.append((i, d))
    def rd(s, u, off, n, base):
        a = base + off; s.step(0.01)
        if a == 0x40006404: return s.reg.get(0x40006400, 0) & 1
        if a == 0x40006408: return s.reg.get(a, 1 << 26)
        if a == 0x4000640C: return min(3, len(s.rx))
        if s.rx and 0x400065B0 <= a < 0x400065C0: i, d = s.rx[0]; return [i << 21, 8, *struct.unpack('<II', d)][(a - 0x400065B0) // 4]
        if a == 0x4002602C:
            s.due += (s.t - s.seen) * 54e6 / s.reg.get(0x4000480C, 469) / 10000; s.seen = s.t; due = int(s.due)
            while s.fed < due:
                s.fed += 1
                if s.urx: s.uc.mem_write(s.reg[0x40026034] + s.ring % 1024, bytes([s.urx.pop(0)])); s.ring += 1
            return 1024 - s.ring % 1024
        if a == 0x40026028: return s.reg.get(a, 0) & 1
        if a == 0x4000481C: return 0xC0
        return s.reg.get(a, 0)
    def wr(s, u, off, n, v, base):
        a = base + off; v &= 0xFFFFFFFF; s.reg[a] = v
        if a == 0x40026028 and v & 1 == 0: s.reg[a] = 0
        if a == 0x4000640C and v & 0x20: s.rx and s.rx.pop(0); s.reg[a] = 0
        if a == 0x40006408: s.reg[a] = (1 << 26) | (s.reg.get(a, 0) & 0 if v & 1 else 0)
        if a == 0x40006580 and v & 1:
            i, d, m = v >> 21, struct.pack('<II', s.reg[0x40006588], s.reg[0x4000658C]), s.ams
            for _ in range(200):                             # arbitration + the AMS FIFO
                s.step(0.13)
                if m.state != 'boot' or len(m.rx) < 3: break
            if m.state == 'boot' and random.random() >= s.loss: m.rx.append((i, d))
            if m.state == 'app' and i == 0x7E0 and d[0] == s.wakes: m.uc.mem_write(0x2007FFE0, struct.pack('<II', 0x21554644, 0x21554644 ^ 0xFFFFFFFF)); m.cause = 0x14000000; m.reset(); m.tx.clear()
            s.reg[0x40006408] = (1 << 26) | 3
        if a == 0xE000ED0C and v >> 16 == 0x5FA and v & 4: s.state = 'reset'; u.emu_stop()
    loss = 0.0; wakes = 1
    # serial-port face for derflash
    baudrate = 115200; in_waiting = 0; mode = 'cli'; line = b''
    def write(s, data):
        if s.mode == 'relay': s.urx += data; return
        s.line += data
        while b'\r' in s.line:
            l, s.line = s.line.split(b'\r', 1)
            if l == b'dfu id': s.utx += b'DFU-ID board:2 boot:2 crc:00000001 confirmed:1 version:ecu\r\n'
            elif l == b'ams usb': s.mode = 'relay'; s.urx += s.line; s.line = b''
            else: s.utx += b'Command not found\r\n'
    def read(s, n):
        if s.mode == 'relay' and s.state == 'run':
            s.uc.emu_start(s.pc | 1, 0xFFFFFFFE, count=20000); s.pc = s.uc.reg_read(UC_ARM_REG_PC)
        else: clock.now += 0.01
        d, s.utx = bytes(s.utx), bytearray(); return d
image = rd(sys.argv[2])
for loss, wakes, what in ((0.0, 1, 'clean bus'), (0.02, 1, '2 % of CAN frames lost'), (0.0, 9, 'stuck AMS application (interrupt-level rescue)')):
    random.seed(5); m = Board(rd(sys.argv[1]).ljust(0x200000, b'\xff'), False); m.run(MS * 9000)
    e = EcuRelay(m); e.loss, e.wakes = loss, wakes; log, t = go(e, image=sys.argv[2])
    assert holds(bytes(m.uc.mem_read(FL, 0x200000)), image) and e.safe >= 1, log
    assert any('confirmed it' in l for l in log), log
    print(f'AMS through the ECU, {what}: ok in {t:.0f} emulated s'); 
    if not loss and wakes == 1: print('\n'.join('    ' + l for l in log))
