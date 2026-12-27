#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""Run the real ARM bootloader binary (unicorn) against the real ECU sender.
usage: emulate_boot.py AMS-first-install.bin AMS-image.bin sender.so   (two different builds)"""
import ctypes, random, struct, sys
from stm32f767_emu import *
first = open(sys.argv[1], 'rb').read(); image = open(sys.argv[2], 'rb').read()

S = ctypes.CDLL(sys.argv[3]); P8 = ctypes.POINTER(ctypes.c_uint8)
SEND = ctypes.CFUNCTYPE(ctypes.c_bool, ctypes.c_uint32, P8); RECV = ctypes.CFUNCTYPE(ctypes.c_bool, ctypes.POINTER(ctypes.c_uint32), P8, ctypes.c_uint32)
NOW = ctypes.CFUNCTYPE(ctypes.c_uint32); PROG = ctypes.CFUNCTYPE(None, ctypes.c_char_p, ctypes.c_uint32)
class IO(ctypes.Structure): _fields_ = [('s', SEND), ('r', RECV), ('n', NOW), ('p', PROG)]

def update(b):
    t = [0.0]
    def send(i, d):
        for _ in range(50):
            if len(b.rx) < 3: break
            b.run(24000)
        if len(b.rx) < 3: b.rx.append((i, bytes(d[:8])))
        t[0] += 0.13; b.run(11000); return True
    def recv(i, d, ms):
        for _ in range(int(ms) * 4 + 1):
            if b.tx:
                x, y = b.tx.pop(0); i[0] = x
                for k in range(8): d[k] = y[k]
                return True
            c = b.cyc; b.run(24000); t[0] += max(0.25, (b.cyc - c) / 96000)
            if b.state != 'boot': return False
        return False
    io = IO(SEND(send), RECV(recv), NOW(lambda: int(t[0])), PROG(lambda s, p: None))
    return S.dfu_sender_run(ctypes.byref(io), image, 0x690, False), t[0]

old = bytearray(first)
for dual in (False, True):
    b = Board(bytes(old).ljust(0x200000, b'\xff'), dual)
    assert b.run(96000 * 3000) == 'app' and b.vtor == APPV and b.bms_low, b.state
    print('dual' if dual else 'single', 'bank: factory image starts app after %.0f ms' % (b.cyc / 96000), 'sp %08X vtor %08X' % (b.sp, b.vtor))
    # app asks for the bootloader
    b.uc.mem_write(0x2007FFE0, struct.pack('<II', 0x21554644, 0x21554644 ^ 0xFFFFFFFF)); b.reset(); 
    r, ms = update(b); assert r == 0, r
    st = b.run(96000 * 3000); f = bytes(b.uc.mem_read(FL, 0x200000))
    assert st == 'app' and f[0x20000:0x20040] == image[:64] and f[0x20200:0x20200 + len(image) - 512] == image[512:]
    assert f[0x80000:0x80004] == b'DRFW' and f[0x100000:0x100004] == bytes(4) and f[0x20104:0x20108] == b'\xff' * 4
    print('   update ok, about %.1f s without erase-time spread, erased %s' % (ms / 1000, [hex(x) for x in b.erased]))
    assert b.watchdog, 'unconfirmed image started without the watchdog'
    for n in range(6): b.cause = 0x0E000000; b.reset(); assert b.run(96000 * 9000) == 'app'
    assert bytes(b.uc.mem_read(FL + 0x20100, 4)) != bytes(4)   # power-ups do not count
    for n in range(3): b.cause = 0x24000000; b.reset(); assert b.run(96000 * 9000) == 'app'   # watchdog resets do
    assert bytes(b.uc.mem_read(FL + 0x20100, 4)) == bytes(4); print('   unconfirmed image rolled back to the backup')
# app and backup slots destroyed: must stay in the bootloader and accept an update
f = bytearray(bytes(old).ljust(0x200000, b'\xff')); f[0x20000:0x100000] = b'\xff' * 0xE0000
b = Board(bytes(f), False); assert b.run(96000 * 1000) == 'boot'; r, _ = update(b); assert r == 0 and b.run(96000 * 3000) == 'app'
print('empty application and backup slots: stays in bootloader, update works')
