# SPDX-License-Identifier: GPL-3.0-or-later
"""Build a sparse, self-checking FESB for the 603e fetch and LSU paths."""

from pathlib import Path
import struct
import sys


def d(op, rt, ra, imm):
    return (op << 26) | (rt << 21) | (ra << 16) | (imm & 0xFFFF)


def mtspr(spr, rs):
    return 0x7C0003A6 | (rs << 21) | ((spr & 31) << 16) | ((spr >> 5) << 11)


def load(rt, value):
    return [d(15, rt, 0, value >> 16), d(24, rt, rt, value)]


def branch(pc, dest, link=False):
    return 0x48000000 | ((dest - pc) & 0x03FFFFFC) | link


ISYNC = 0x4C00012C
BLR = 0x4E800020
BCTRL = 0x4E800421
TRAP = 0x7FE00008


def segments():
    # Keep the reset code mapped through IBAT1. IBAT0 maps the same
    # virtual calls to two different physical 128 KiB regions in turn.
    boot = []
    for spr, value in [(530, 0xF0001FFE), (531, 0xF000000A),
                       (528, 0x40000002), (529, 0xA), (1008, 0xC000)]:
        boot.extend([*load(4, value), mtspr(spr, 4), ISYNC])
    boot.extend([d(14, 4, 0, 0x2060), 0x7C800124, ISYNC])  # mtmsr r4 (FP, IP, IR)
    boot.extend([*load(6, 0x40001400), mtspr(9, 6), d(14, 3, 0, 0)])
    for base in (0, 0x20000, 0):
        boot.extend([*load(4, base | 0xA), mtspr(529, 4), ISYNC])
        boot.extend([BCTRL] * 8)
    # Start with 8*(1+2+1) plus 3 from fctiwz. Check that the update
    # forms forwarded the new base and stored the old one. The final
    # sum adds 0x1234, 0x5678 and 0x12340000 from the mapped pages.
    boot.extend([
        *load(5, 0x50000),
        d(37, 5, 5, 4),          # stwu r5,4(r5)
        d(32, 7, 5, 0),          # lwz r7,0(r5)
        d(14, 7, 7, 4),
        d(49, 1, 5, 4),          # lfsu f1,4(r5)
        d(14, 5, 5, -4),
        0x7CA53A78,              # xor r5,r5,r7
        0xFC40081E,              # fctiwz f2,f1
        *load(9, 0x50010),
        0x7C404FAE,              # stfiwx f2,0,r9
        d(32, 8, 9, 0),
        0x7C634214,              # add r3,r3,r8
        0x7C632A14,              # add r3,r3,r5
    ])

    # 32-bit MPC603e ignores the L bit (inst[21]) on integer compares.
    boot.extend([
        *load(16, 0x80000001),
        *load(17, 0x00000001),
    ])
    for inst, mask, exp in [
        ((31 << 26) | (0 << 23) | (1 << 21) | (16 << 16) | (17 << 11) | (0 << 1), 0xE0000000, 0x80000000),  # cmp cr0,L=1,r16,r17
        ((31 << 26) | (6 << 23) | (1 << 21) | (16 << 16) | (17 << 11) | (0 << 1), 0x000000E0, 0x00000080),  # cmp cr6,L=1,r16,r17
        ((31 << 26) | (0 << 23) | (1 << 21) | (16 << 16) | (17 << 11) | (32 << 1), 0xE0000000, 0x40000000), # cmpl cr0,L=1,r16,r17
        (d(11, 1, 16, 0), 0xE0000000, 0x80000000),                                                          # cmpi cr0,L=1,r16,0
        (d(10, 1, 16, 1), 0xE0000000, 0x40000000),                                                          # cmpli cr0,L=1,r16,1
        (d(10, 1, 17, 1), 0xE0000000, 0x20000000),                                                          # cmpli cr0,L=1,r17,1
    ]:
        boot.extend([
            inst,
            0x7DC00026,                                                             # mfcr r14
            *load(15, mask),
            (31 << 26) | (14 << 21) | (14 << 16) | (15 << 11) | (28 << 1),         # and r14,r14,r15
            *load(13, exp),
            0x7F0E6808,                                                             # twne r14,r13
        ])

    # Subtract one after cancelling 4..15 bits. Exactly halfway
    # rounds to even. Adding just one low bit to the double operand
    # must round up, even after shifting by three nibbles.
    boot.extend([*load(9, 0x50020), d(50, 3, 9, 0)])  # lfd f3,0(r9)
    operands = [0x3FF00000, 0]  # 1.0
    for shift in (4, 8, 12, 15):
        for sticky in (0, 1):
            delta = (1 << (52 - shift)) + (1 << (28 - shift)) + sticky
            boot.extend([
                d(50, 4, 9, 4 * len(operands)),
                d(59, 5, 4, (3 << 11) | (20 << 1)),  # fsubs f5,f4,f3
                d(52, 5, 9, -4), d(32, 13, 9, -4),
                *load(15, ((127 - shift) << 23) + sticky),
                0x7F0D7808,  # twne r13,r15
            ])
            operands.extend([0x3FF00000 | (delta >> 32), delta & 0xFFFFFFFF])
    yield 0x50020, operands

    # Two hot loads can finish on successive clocks while a divide
    # holds their consumer in EX. f3 must keep 13, even after f4
    # takes the LSU write port. Exercise each FPU source separately.
    yield 0x50200, [0x41000000, 0x40800000, 0xC0C00000, 0, 0x41500000, 0, 0x41B80000]
    boot.extend([*load(9, 0x50200), d(48, 1, 9, 0), d(48, 2, 9, 4)])
    for op, expected in [
        (d(59, 5, 3, (6 << 11) | (20 << 1)), 0x41300000),  # fsubs f5,f3,f6 = 11
        (d(59, 5, 6, (3 << 11) | (20 << 1)), 0xC1300000),  # fsubs f5,f6,f3 = -11
        (d(59, 5, 6, (3 << 6) | (25 << 1)), 0x41D00000),   # fmuls f5,f6,f3 = 26
    ]:
        # Repeat from I-cache so a line refill cannot hide the collision.
        boot.extend([d(14, 8, 0, 3), mtspr(9, 8)])
        loop = len(boot)
        boot.extend([
            d(48, 3, 9, 8),                               # lfs f3 = -6
            d(59, 6, 1, (2 << 11) | (18 << 1)),          # fdivs f6,f1,f2 = 2
            d(48, 3, 9, 16), d(48, 4, 9, 24), op,
            d(52, 5, 9, 28), d(32, 13, 9, 28),
            *load(15, expected), 0x7F0D7808,              # twne r13,r15
        ])
        boot.append(d(16, 16, 0, (loop - len(boot)) * 4))  # bdnz

    # Check every subnormal leading bit through the store bypass.
    # Load a split single, then a raw double, then both signs of lfs.
    operands = [0x3FF23456, 0x89ABCD80, 0x00000700, 0]
    boot.extend(load(9, 0x50300))
    for op, offset, high, low in [(48, 7, 0xB6CC0000, 0), (50, 0, 0x3FF23456, 0x89ABCD80)]:
        boot.extend([d(op, 3, 9, offset), d(54, 3, 9, -8)])  # load then stfd
        for part, expected in [(-8, high), (-4, low)]:
            boot.extend([d(32, 13, 9, part), *load(15, expected), 0x7F0D7808])

    for i in range(23):
        bits = ((3 << 21) >> i) | ((i & 1) << 31)
        value, = struct.unpack(">f", struct.pack(">I", bits))
        operands.extend([bits, 0, *struct.unpack(">II", struct.pack(">d", value))])
    yield 0x50300, operands
    boot.extend([d(14, 8, 0, 23), mtspr(9, 8)])
    loop = len(boot)
    boot.extend([d(14, 9, 9, 16), d(48, 3, 9, 0), d(54, 3, 9, 0)])
    for part in (0, 4):
        boot.extend([d(32, 13, 9, part), d(32, 15, 9, part + 8), 0x7F0D7808])
    boot.append(d(16, 16, 0, (loop - len(boot)) * 4))  # bdnz

    boot.extend([
        # With VSID and API zero, fill DTLB sets 31 and 0 with
        # nonadjacent physical pages. The tag changes at the wrap.
        *load(6, 0x4001F000), *load(7, 0x40020000),
        *load(8, 0x8009A), mtspr(982, 8), 0x7C0037A4,  # tlbld r6
        *load(8, 0xA009A), mtspr(982, 8), 0x7C003FA4,  # tlbld r7
        ISYNC, *load(11, 0x60000), d(14, 12, 0, 0),
        d(14, 4, 0, 0x2070), 0x7C800124, ISYNC,  # enable DR without a DBAT
        # stmw and lswi step across the boundary with different
        # transfer sizes. Check both words and a split scalar load.
        d(14, 30, 0, 0x1234), d(14, 31, 0, 0x5678),
        d(47, 30, 7, -4),        # stmw r30,-4(r7)
        d(14, 9, 7, -4),
        0x7DC944AA,              # lswi r14,r9,8
        d(32, 16, 7, -2),        # lwz r16,-2(r7)
        0x7C637214,              # add r3,r3,r14
        0x7C637A14,              # add r3,r3,r15
        0x7D838214,              # add r12,r3,r16 (outside the TGPR bank)
        d(37, 5, 11, 4),         # this stwu must take a store TLB miss
        d(14, 11, 11, 4),        # younger update must also be squashed
        TRAP,
    ])
    yield 0xFFF00100, boot
    yield 0xFFF01200, [
        *load(4, 0x8000), mtspr(1008, 4), ISYNC,  # bypass D-cache for mailbox
        *load(10, 0xF00000),
        d(28, 11, 11, 0xFFFF),   # andi. r11,r11,0xffff
        0x7D8C5A14,              # add r12,r12,r11
        d(36, 12, 10, 0), 0x48000000,
    ]
    yield 0x50008, [0x40700000]  # 3.75

    for base, dest, step in [(0, 0x19240, 1), (0x20000, 0x1B820, 2)]:
        yield base + 0x1400, [
            0x7D0802A6,                    # mflr r8
            branch(0x1404, dest, True),    # bl across pages
            mtspr(8, 8), BLR, TRAP,        # immediately return via restored LR
        ]
        yield base + dest, [branch(dest, 0xF70), TRAP]
        yield base + 0xF70, [d(14, 3, 3, step), BLR, TRAP]


def main(path):
    parts = list(segments())
    with Path(path).open("wb") as stream:
        stream.write(struct.pack(">4sI", b"FESB", len(parts)))
        for addr, words in parts:
            stream.write(struct.pack(">II", addr, 4 * len(words)))
            stream.write(struct.pack(f">{len(words)}I", *words))


if __name__ == "__main__":
    main(sys.argv[1])
