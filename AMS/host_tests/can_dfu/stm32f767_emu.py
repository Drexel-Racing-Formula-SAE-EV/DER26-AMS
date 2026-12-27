# Author: Mahad Faisal* (2026)
"""Enough of an STM32F767 (unicorn) to run the DER26 bootloader binary."""
import struct
from unicorn import *
from unicorn.arm_const import *
FL, APPV = 0x08000000, 0x08020200

class Board:
    tick = 200                                   # cycles per register read; coarser = faster
    def __init__(s, flash, dual, cause=0x0E000000):
        s.urx = bytearray(); s.utx = bytearray(); s.cause = cause; s.flash = bytearray(flash); s.dual = dual; s.erased = []; s.req = b'\0' * 32; s.tx = []; s.rx = []; s.resets = 0; s.reset()
    def reset(s):
        if hasattr(s, 'uc'):
            s.flash = s.uc.mem_read(FL, 0x200000); s.req = bytes(s.uc.mem_read(0x2007FFE0, 32)); s.resets += 1
        u = s.uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        u.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M7) if hasattr(u, 'ctl_set_cpu_model') else None
        u.mem_map(FL, 0x200000); u.mem_write(FL, bytes(s.flash))
        u.mem_map(0x20000000, 0x80000); u.mem_write(0x2007FFE0, s.req)
        s.cyc = 0; s.reg = {}; s.ring = 0; s.fed = 0; s.due = 0.0; s.seen = 0; s.overrun = 0; s.state = 'boot'; s.bms_low = False; s.pg = False; s.locked = True; s.keys = 0; s.sw = 0
        for base in (0x40000000, 0x40020000, 0xE0000000):
            u.mmio_map(base, 0x10000 if base != 0xE0000000 else 0x10000, s.rd, base, s.wr, base)
        u.hook_add(UC_HOOK_MEM_WRITE, s.fw, begin=FL, end=FL + 0x1FFFFF)
        u.hook_add(UC_HOOK_CODE, s.app, begin=APPV, end=0x0807FFFF)
        sp, pc = struct.unpack('<II', bytes(s.flash[:8])); u.reg_write(UC_ARM_REG_MSP, sp); u.reg_write(UC_ARM_REG_SP, sp); s.pc = pc
    def app(s, u, a, n, _):
        assert s.reg.get(0x40023808, 0) & 3 == 0 and s.reg.get(0x40023800, 0) & 0x01010000 == 0 and s.reg.get(0x40023C00, 0) == 0, 'clock not handed back'
        s.watchdog = s.reg.get(0x40003000) is not None and s.reg.get(0x40003008) == 4095
        s.state = 'app'; s.vtor = s.reg.get(0xE000ED08); s.sp = u.reg_read(UC_ARM_REG_SP); u.emu_stop()
    def fw(s, u, t, a, n, v, _):
        assert s.pg and n == 4 and a >= 0x08008000, hex(a)
        old = struct.unpack('<I', bytes(u.mem_read(a, 4)))[0]; assert old == 0xFFFFFFFF or (v & 0xFFFFFFFF) == 0, hex(a)
    def sector(s, n):
        if not s.dual: return (n * 0x8000, 0x8000) if n < 4 else (0x20000, 0x20000) if n == 4 else ((n - 4) * 0x40000, 0x40000)
        b = 0x100000 if n & 16 else 0; n &= 15
        r = (n * 0x4000, 0x4000) if n < 4 else (0x10000, 0x10000) if n == 4 else ((n - 4) * 0x20000, 0x20000)
        return b + r[0], r[1]
    def rd(s, u, off, n, base):
        a = base + off; s.cyc += s.tick
        if a == 0xE0001004: return s.cyc & 0xFFFFFFFF
        if a == 0x40023800: v = s.reg.get(a, 0x83) & ~0x02020000; return v | (0x20000 if v & 0x10000 else 0) | (0x2000000 if v & 0x1000000 else 0)
        if a == 0x40023874: return s.cause
        if a == 0x4002602C: return s.ndtr()
        if a == 0x4000481C: return 0xC0
        if a == 0x4000300C: return 0
        if a == 0x40023808: v = s.reg.get(a, 0); return (v & ~0xC) | ((v & 3) << 2)
        if a == 0x40023C0C: return 0
        if a == 0x40023C10: return 0x80000000 if s.locked else s.reg.get(a, 0)
        if a == 0x40023C14: return 0 if s.dual else 1 << 29
        if a == 0x40006404: return s.reg.get(0x40006400, 0) & 1
        if a == 0x40006408: return 1 << 26
        if a == 0x4000640C: return min(3, len(s.rx))
        if s.rx and 0x400065B0 <= a < 0x400065C0:
            i, d = s.rx[0]; return [i << 21, 8, *struct.unpack('<II', d)][(a - 0x400065B0) // 4]
        return s.reg.get(a, 0)
    def wr(s, u, off, n, v, base):
        a = base + off; v &= 0xFFFFFFFF; s.cyc += 200; s.reg[a] = v
        if a == 0x40004828: s.utx.append(v & 0xFF if s.baud_ok() else 0x5B)
        if a == 0x40021018 and v & 0x10000: s.bms_low = True
        if a == 0x40021018: assert not v & 1, 'BMS_OK raised'
        if a == 0x4000640C and v & 0x20: s.rx.pop(0); s.reg[a] = 0
        if a == 0x40006580 and v & 1:
            assert v >> 21 == 0x7E8; s.tx.append((v >> 21, struct.pack('<II', s.reg[0x40006588], s.reg[0x4000658C])))
        if a == 0x40023C04: s.keys += v in (0x45670123, 0xCDEF89AB); s.locked = s.keys < 2
        if a == 0x40023C10:
            s.pg = bool(v & 1)
            if v & 0x10000:
                assert v & 2 and not s.locked; o, z = s.sector((v >> 3) & 31); assert o >= 0x8000, 'bootloader erased'
                u.mem_write(FL + o, b'\xff' * z); s.erased.append(o); s.cyc += 96000 * 900
            if v & 0x80000000: s.locked, s.keys = True, 0
        if a == 0xE000ED0C and v >> 16 == 0x5FA and v & 4: s.cause = 0x14000000; s.state = 'reset'; u.emu_stop()
    # USB serial: the DMA ring fills at the real 11.5 bytes/ms
    def ndtr(s):
        baud = 24e6 / s.reg.get(0x4000480C, 208); s.due += (s.cyc - s.seen) / 96000 * baud / 10000; s.seen = s.cyc; due = int(s.due)
        while s.fed < due:
            s.fed += 1
            if s.urx: s.uc.mem_write(s.reg[0x40026034] + s.ring % 1024, bytes([s.urx.pop(0)])); s.ring += 1
        return 1024 - s.ring % 1024
    host_baud = 115200; chip_max = 3000000       # what the PC uses / the USB chip manages
    def baud_ok(s): return s.host_baud <= s.chip_max and abs(24e6 / s.reg.get(0x4000480C, 208) / s.host_baud - 1) < 0.03
    def run(s, cycles):
        end = s.cyc + cycles
        while s.cyc < end and s.state == 'boot':
            s.uc.emu_start(s.pc | 1, 0xFFFFFFFE, count=3000); s.pc = s.uc.reg_read(UC_ARM_REG_PC)
            if s.state == 'reset': s.reset()
        return s.state

