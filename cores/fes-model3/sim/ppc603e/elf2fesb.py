#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Pack a big-endian 32-bit ELF's PT_LOAD segments into a compact FESB bundle,
and optionally compute the expected MAILBOX checksum via Unicorn 603e.
"""
import argparse
import struct
import sys


def load_elf_segments(path):
    data = open(path, "rb").read()
    assert data[:4] == b"\x7fELF" and data[4] == 1 and data[5] == 2, "expected ELF32-BE"
    e_phoff = struct.unpack(">I", data[28:32])[0]
    e_phentsize, e_phnum = struct.unpack(">HH", data[42:46])
    segs = []
    for i in range(e_phnum):
        off = e_phoff + i * e_phentsize
        p_type, p_offset, p_vaddr, p_paddr, p_filesz, p_memsz, p_flags, p_align = struct.unpack(">8I", data[off:off + 32])
        if p_type == 1 and p_filesz > 0:
            segs.append((p_paddr, data[p_offset:p_offset + p_filesz]))
    return segs


def run_unicorn_checksum(segs):
    from unicorn import Uc, UC_ARCH_PPC, UC_MODE_PPC32, UC_MODE_BIG_ENDIAN, UC_PROT_ALL
    from unicorn.ppc_const import UC_CPU_PPC32_603E_V4_1, UC_PPC_REG_MSR

    mu = Uc(UC_ARCH_PPC, UC_MODE_PPC32 | UC_MODE_BIG_ENDIAN)
    mu.ctl_set_cpu_model(UC_CPU_PPC32_603E_V4_1)
    mu.mem_map(0x00000000, 0x00080000, UC_PROT_ALL)
    mu.mem_map(0x00F00000, 0x00010000, UC_PROT_ALL)
    mu.mem_map(0xFFF00000, 0x00010000, UC_PROT_ALL)
    for addr, blob in segs:
        mu.mem_write(addr, blob)
    mu.reg_write(UC_PPC_REG_MSR, 0x00000040)
    mu.emu_start(0xFFF00100, 0xFFFFFFFF, count=5000000)
    return struct.unpack(">I", mu.mem_read(0x00F00000, 4))[0]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("elf")
    ap.add_argument("out_fesb")
    ap.add_argument("--unicorn-checksum", action="store_true")
    args = ap.parse_args()

    segs = load_elf_segments(args.elf)
    with open(args.out_fesb, "wb") as f:
        f.write(struct.pack(">4sI", b"FESB", len(segs)))
        for addr, blob in segs:
            f.write(struct.pack(">II", addr, len(blob)))
            f.write(blob)

    if args.unicorn_checksum:
        # Hook/stop when mailbox becomes non-zero by running bounded slice
        from unicorn import Uc, UC_ARCH_PPC, UC_MODE_PPC32, UC_MODE_BIG_ENDIAN, UC_PROT_ALL, UC_HOOK_MEM_WRITE
        from unicorn.ppc_const import UC_CPU_PPC32_603E_V4_1, UC_PPC_REG_MSR

        mu = Uc(UC_ARCH_PPC, UC_MODE_PPC32 | UC_MODE_BIG_ENDIAN)
        mu.ctl_set_cpu_model(UC_CPU_PPC32_603E_V4_1)
        mu.mem_map(0x00000000, 0x00080000, UC_PROT_ALL)
        mu.mem_map(0x00F00000, 0x00010000, UC_PROT_ALL)
        mu.mem_map(0xFFF00000, 0x00010000, UC_PROT_ALL)
        for addr, blob in segs:
            mu.mem_write(addr, blob)
        mu.reg_write(UC_PPC_REG_MSR, 0x00000040)
        got = [None]
        def on_wr(uc, access, address, size, value, user_data):
            if address == 0x00F00000 and value != 0:
                got[0] = value & 0xFFFFFFFF
                uc.emu_stop()
        mu.hook_add(UC_HOOK_MEM_WRITE, on_wr, begin=0x00F00000, end=0x00F00003)
        mu.emu_start(0xFFF00100, 0x00000000, count=2000000)
        if got[0] is None:
            sys.exit("Unicorn did not write mailbox")
        print(f"0x{got[0]:08x}")


if __name__ == "__main__":
    main()
