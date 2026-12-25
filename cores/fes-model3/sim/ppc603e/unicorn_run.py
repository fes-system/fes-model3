#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Run a FESB segment bundle on Unicorn UC_CPU_PPC32_603E_V4_1.

Used to cross-check directed assembly and C tests (fp.fesb, fptorture.fesb,
mmu.fesb) against Unicorn so both the RTL and Unicorn must reach the same
MAILBOX result at 0x00F00000.
"""
import argparse
import struct
import sys

from unicorn import (
    Uc,
    UC_ARCH_PPC,
    UC_MODE_PPC32,
    UC_MODE_BIG_ENDIAN,
    UC_PROT_ALL,
    UC_HOOK_MEM_WRITE,
)
from unicorn.ppc_const import UC_CPU_PPC32_603E_V4_1, UC_PPC_REG_MSR, UC_PPC_REG_PC

MAILBOX = 0x00F00000


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("fesb")
    ap.add_argument("--expect", default="0x600DCAFE")
    args = ap.parse_args()
    expect = int(args.expect, 0)

    data = open(args.fesb, "rb").read()
    if data[:4] != b"FESB":
        sys.exit("FAIL: invalid FESB magic")
    nsegs = struct.unpack(">I", data[4:8])[0]
    p = 8
    segs = []
    for _ in range(nsegs):
        addr, length = struct.unpack(">II", data[p:p + 8])
        p += 8
        segs.append((addr, data[p:p + length]))
        p += length

    uc = Uc(UC_ARCH_PPC, UC_MODE_PPC32 | UC_MODE_BIG_ENDIAN)
    uc.ctl_set_cpu_model(UC_CPU_PPC32_603E_V4_1)

    mapped = set()
    def ensure(addr, length):
        if length == 0:
            return
        p0 = addr & ~0xFFFF
        p1 = (addr + length - 1) & ~0xFFFF
        for pg in range(p0, p1 + 1, 0x10000):
            if pg not in mapped:
                uc.mem_map(pg, 0x10000, UC_PROT_ALL)
                mapped.add(pg)

    ensure(0x00000000, 0x00100000)
    ensure(MAILBOX, 0x1000)
    ensure(0xFFF00000, 0x10000)
    for addr, blob in segs:
        ensure(addr, len(blob))
        uc.mem_write(addr, blob)
    # Platform flag at 0x0002_0200 = 1 (Unicorn stops on UC_ERR_EXCEPTION rather
    # than dispatching guest exception vectors for FP-unavail / FP-enabled traps).
    uc.mem_write(0x00020200, struct.pack(">I", 1))

    result = [0]
    def on_mb(uc_obj, access, addr, size, val, user):
        if addr == MAILBOX and val != 0:
            result[0] = val & 0xFFFFFFFF
            uc_obj.emu_stop()
    uc.hook_add(UC_HOOK_MEM_WRITE, on_mb, begin=MAILBOX, end=MAILBOX + 4)

    uc.reg_write(UC_PPC_REG_MSR, 0x00000040)
    uc.reg_write(UC_PPC_REG_PC, 0xFFF00100)
    try:
        uc.emu_start(0xFFF00100, 0xFFFFFFFF)
    except Exception:
        if result[0] == 0:
            raise

    got = result[0]
    if got != expect:
        sys.exit(f"FAIL (unicorn {args.fesb}): got=0x{got:08x} expect=0x{expect:08x}")
    print(f"PASS (unicorn {args.fesb}): 0x{got:08x}")


if __name__ == "__main__":
    main()
