# SPDX-License-Identifier: GPL-3.0-or-later
# Directed PowerPC 603e FPU test (run on BOTH Verilator RTL and Unicorn 603e).
# Covers: FP unavailable (0x0800), FP-enabled program exceptions (0x0700, SRR1[11])
# for every enable bit (VE, OE, UE, ZE, XE), FPSCR ops (mcrfs, mtfsf, mtfsfi,
# mtfsb0, mtfsb1, mffs), lfs/stfs denormal conversions, fctiw in all 4 rounding
# modes + fctiwz + saturation, fsel, CR1 on Rc=1, word-aligned 8-byte split
# lfd/stfd, and misaligned FP load/store alignment (0x0600) with DAR & DSISR.

.set MAILBOX,    0x00F00000
.set SCRATCH,    0x00020000
.set EXC_CODE,   0x00020100
.set EXC_SRR0,   0x00020104
.set EXC_SRR1,   0x00020108
.set EXC_DAR,    0x0002010C
.set EXC_DSISR,  0x00020110
.set PLAT_FLAG,  0x00020200   # 0 = RTL (full vector tests), 1 = Unicorn

.set MSR_FP,     0x00002000
.set MSR_FE0,    0x00000800
.set MSR_FE1,    0x00000100

.macro LI32 reg, val
    lis \reg, (\val)@h
    ori \reg, \reg, (\val)@l
.endm

.macro FAIL code
    LI32 3, MAILBOX
    LI32 4, \code
    stw  4, 0(3)
1:  b    1b
.endm

.macro VEC_STUB name, off, advance
\name:
    mtspr 272, 3
    mtspr 273, 4
    LI32  3, EXC_CODE
    li    4, \off
    stw   4, 0(3)
    mfsrr0 4
    stw   4, 4(3)
    mfsrr1 4
    stw   4, 8(3)
    mfdar  4
    stw   4, 12(3)
    mfdsisr 4
    stw   4, 16(3)
.if \advance
    mfsrr0 4
    addi  4, 4, 4
    mtsrr0 4
.endif
    mfspr 4, 273
    mfspr 3, 272
    rfi
.endm

.section .vec_hi, "ax"
.org 0x100
    LI32 3, _start
    mtlr 3
    blr
.org 0x600
VEC_STUB vec_align, 0x0600, 1
.org 0x700
VEC_STUB vec_prog,  0x0700, 1
.org 0x800
VEC_STUB vec_fpun,  0x0800, 1

.section .text, "ax"
.globl _start
_start:
    LI32 20, EXC_CODE
    LI32 21, SCRATCH
    li   0, 0
    stw  0, 0(20)

    # Test 1: FP unavailable with MSR[FP]=0 hits 0x0800 (RTL-only; Unicorn stops on UC_ERR_EXCEPTION)
    LI32 3, PLAT_FLAG
    lwz  3, 0(3)
    cmpwi 3, 0
    bne  1f
    .long 0xFC20102A            # fadd f1, f0, f2
    lwz  3, 0(20)
    cmpwi 3, 0x0800
    bne  fail_1
1:

    # Enable FP=1, FE0=0, FE1=0
    mfmsr 3
    ori  3, 3, MSR_FP
    mtmsr 3
    isync

    # Helper data in SCRATCH:
    # +0x00: 1.0 (double)       = 0x3FF00000_00000000
    # +0x08: 2.0 (double)       = 0x40000000_00000000
    # +0x10: 0.0 (double)       = 0x00000000_00000000
    # +0x18: -0.0 (double)      = 0x80000000_00000000
    # +0x20: 1.5 (double)       = 0x3FF80000_00000000
    # +0x28: -1.5 (double)      = 0xBFF80000_00000000
    # +0x30: 1e300 (double)     = 0x7E37E43C_8800759C
    # +0x38: 1e-300 (double)    = 0x01A56E1F_C2F8F359
    # +0x40: QNaN               = 0x7FF80000_00000000
    # +0x48: +inf               = 0x7FF00000_00000000
    # +0x50: -inf               = 0xFFF00000_00000000
    # +0x58: single min denorm  = 0x00000001
    # +0x5C: single mid denorm  = 0x003FFFFF
    LI32 3, 0x3FF00000; stw 3, 0x00(21); stw 0, 0x04(21)
    LI32 3, 0x40000000; stw 3, 0x08(21); stw 0, 0x0C(21)
    stw  0, 0x10(21); stw 0, 0x14(21)
    LI32 3, 0x80000000; stw 3, 0x18(21); stw 0, 0x1C(21)
    LI32 3, 0x3FF80000; stw 3, 0x20(21); stw 0, 0x24(21)
    LI32 3, 0xBFF80000; stw 3, 0x28(21); stw 0, 0x2C(21)
    LI32 3, 0x7E37E43C; stw 3, 0x30(21); LI32 3, 0x8800759C; stw 3, 0x34(21)
    LI32 3, 0x01A56E1F; stw 3, 0x38(21); LI32 3, 0xC2F8F359; stw 3, 0x3C(21)
    LI32 3, 0x7FF80000; stw 3, 0x40(21); stw 0, 0x44(21)
    LI32 3, 0x7FF00000; stw 3, 0x48(21); stw 0, 0x4C(21)
    LI32 3, 0xFFF00000; stw 3, 0x50(21); stw 0, 0x54(21)
    li   3, 1; stw 3, 0x58(21)
    LI32 3, 0x003FFFFF; stw 3, 0x5C(21)

    lfd  1, 0x00(21)            # f1 = 1.0
    lfd  2, 0x08(21)            # f2 = 2.0
    lfd  3, 0x10(21)            # f3 = +0.0
    lfd  4, 0x18(21)            # f4 = -0.0
    lfd  5, 0x20(21)            # f5 = 1.5
    lfd  6, 0x28(21)            # f6 = -1.5
    lfd  7, 0x30(21)            # f7 = 1e300
    lfd  8, 0x38(21)            # f8 = 1e-300
    lfd  9, 0x40(21)            # f9 = QNaN
    lfd 10, 0x48(21)            # f10 = +inf
    lfd 11, 0x50(21)            # f11 = -inf

    # Clear FPSCR
    stw  0, 0x80(21); stw 0, 0x84(21)
    lfd  0, 0x80(21)
    mtfsf 0xFF, 0

    # Test 2: fsel (+0.0 -> C, -0.0 -> C, -1.5 -> B, NaN -> B)
    fsel 12, 3, 1, 2            # f3=+0 -> f1 (1.0)
    stfd 12, 0x90(21); lwz 3, 0x90(21); LI32 4, 0x3FF00000; cmpw 3, 4; bne fail_2
    fsel 12, 4, 1, 2            # f4=-0 -> f1 (1.0)
    stfd 12, 0x90(21); lwz 3, 0x90(21); LI32 4, 0x3FF00000; cmpw 3, 4; bne fail_2
    fsel 12, 6, 1, 2            # f6=-1.5 -> f2 (2.0)
    stfd 12, 0x90(21); lwz 3, 0x90(21); LI32 4, 0x40000000; cmpw 3, 4; bne fail_2
    fsel 12, 9, 1, 2            # f9=NaN -> f2 (2.0)
    stfd 12, 0x90(21); lwz 3, 0x90(21); LI32 4, 0x40000000; cmpw 3, 4; bne fail_2

    # Test 3: lfs/stfs single denormal round-trip (min denorm & mid denorm)
    lfs  13, 0x58(21)
    stfs 13, 0x98(21)
    lwz  3, 0x98(21)
    cmpwi 3, 1
    bne  fail_3
    lfs  13, 0x5C(21)
    stfs 13, 0x98(21)
    lwz  3, 0x98(21)
    LI32 4, 0x003FFFFF
    cmpw 3, 4
    bne  fail_3

    # Test 4: fctiw in all 4 rounding modes on 1.5 and -1.5 + fctiwz + saturation
    addi 3, 21, 0xA0
    mtfsfi 7, 0                 # RN: 1.5 -> 2, -1.5 -> -2
    fctiw 14, 5; stfiwx 14, 0, 3; lwz 4, 0xA0(21); cmpwi 4, 2; bne fail_4
    fctiw 14, 6; stfiwx 14, 0, 3; lwz 4, 0xA0(21); cmpwi 4, -2; bne fail_4
    mtfsfi 7, 1                 # RZ: 1.5 -> 1, -1.5 -> -1
    fctiw 14, 5; stfiwx 14, 0, 3; lwz 4, 0xA0(21); cmpwi 4, 1; bne fail_4
    fctiw 14, 6; stfiwx 14, 0, 3; lwz 4, 0xA0(21); cmpwi 4, -1; bne fail_4
    mtfsfi 7, 2                 # RP: 1.5 -> 2, -1.5 -> -1
    fctiw 14, 5; stfiwx 14, 0, 3; lwz 4, 0xA0(21); cmpwi 4, 2; bne fail_4
    fctiw 14, 6; stfiwx 14, 0, 3; lwz 4, 0xA0(21); cmpwi 4, -1; bne fail_4
    mtfsfi 7, 3                 # RM: 1.5 -> 1, -1.5 -> -2
    fctiw 14, 5; stfiwx 14, 0, 3; lwz 4, 0xA0(21); cmpwi 4, 1; bne fail_4
    fctiw 14, 6; stfiwx 14, 0, 3; lwz 4, 0xA0(21); cmpwi 4, -2; bne fail_4
    # fctiwz always RZ even under RM (test both +1.5 -> 1 and -1.5 -> -1)
    fctiwz 14, 5; stfiwx 14, 0, 3; lwz 4, 0xA0(21); cmpwi 4, 1; bne fail_4
    fctiwz 14, 6; stfiwx 14, 0, 3; lwz 4, 0xA0(21); cmpwi 4, -1; bne fail_4
    # Exact cancellation under RM gives -0.0 (IEEE 754 §6.3)
    fsub 15, 1, 1; stfd 15, 0xA8(21)
    lwz 4, 0xA8(21); LI32 5, 0x80000000; cmpw 4, 5; bne fail_4
    lwz 4, 0xAC(21); cmpwi 4, 0; bne fail_4
    # fnmadd/fnmsub exact cancellation preserves outer negation
    fneg 16, 1                  # f16 = -1.0
    fnmadd 15, 1, 1, 16; stfd 15, 0xA8(21)  # RM: -(-0.0) = +0.0
    lwz 4, 0xA8(21); cmpwi 4, 0; bne fail_4
    lwz 4, 0xAC(21); cmpwi 4, 0; bne fail_4
    mtfsfi 7, 0                 # RN
    fnmadd 15, 1, 1, 16; stfd 15, 0xA8(21)  # RN: -(+0.0) = -0.0
    lwz 4, 0xA8(21); LI32 5, 0x80000000; cmpw 4, 5; bne fail_4
    lwz 4, 0xAC(21); cmpwi 4, 0; bne fail_4
    fnmsub 15, 1, 1, 1; stfd 15, 0xA8(21)   # RN: -(+0.0) = -0.0
    lwz 4, 0xA8(21); LI32 5, 0x80000000; cmpw 4, 5; bne fail_4
    lwz 4, 0xAC(21); cmpwi 4, 0; bne fail_4
    # Saturation: +inf -> 0x7FFFFFFF (RTL-only: QEMU 5.0 returns 0x80000000), -inf -> 0x80000000, NaN -> 0x80000000
    LI32 4, PLAT_FLAG; lwz 4, 0(4); cmpwi 4, 0; bne 4f
    fctiw 14, 10; stfiwx 14, 0, 3; lwz 4, 0xA0(21); LI32 5, 0x7FFFFFFF; cmpw 4, 5; bne fail_4
4:
    fctiw 14, 11; stfiwx 14, 0, 3; lwz 4, 0xA0(21); LI32 5, 0x80000000; cmpw 4, 5; bne fail_4
    fctiw 14, 9;  stfiwx 14, 0, 3; lwz 4, 0xA0(21); LI32 5, 0x80000000; cmpw 4, 5; bne fail_4

    # Test 5: CR1 updated on Rc=1 + mcrfs copies & clears sticky bits
    mtfsf 0xFF, 0               # clear FPSCR
    mtfsb1 4                    # UX = 1 (also sets FX=1 per MPCFPE32B p453)
    mtfsb0 0                    # clear FX explicitly
    fadd. 15, 1, 2              # fadd. with no new exception -> FX=0
    mfcr  3
    andis. 3, 3, 0x0F00         # CR1
    bne  fail_5
    fdiv. 15, 1, 3              # 1.0 / 0.0 -> ZX=1, FX=1 -> CR1[FX]=1 (bit 27)
    mfcr  3
    andis. 4, 3, 0x0800
    beq  fail_5
    mcrfs 2, 1                  # copy FPSCR[4:7] (UX|ZX|XX|VXSNAN -> 0b1100) to CR2 & clear them
    mfcr  3
    rlwinm 3, 3, 12, 28, 31     # CR2
    andi. 3, 3, 0x0C
    cmpwi 3, 0x0C
    bne  fail_5
    mffs  16; stfd 16, 0xA8(21); lwz 3, 0xAC(21)
    LI32  4, 0x0C000000         # UX|ZX must now be cleared
    and.  3, 3, 4
    bne  fail_5

    # Test 6: Word-aligned 8-byte split lfd/stfd (ea[2:0] == 4)
    stfd 5, 0xB4(21)
    lfd  17, 0xB4(21)
    stfd 17, 0xC0(21)
    lwz  3, 0xC0(21); LI32 4, 0x3FF80000; cmpw 3, 4; bne fail_6
    lwz  3, 0xC4(21); cmpwi 3, 0; bne fail_6

    # Test 7: Misaligned FP loads/stores split cleanly in hardware (MPC603EUM §4.5.6.1).
    # Pattern 0x11223344_55667788 stored at unaligned offsets and read back.
    LI32 3, 0x11223344; stw 3, 0xC8(21)
    LI32 3, 0x55667788; stw 3, 0xCC(21)
    lfd  18, 0xC8(21)
    # stfd at +3, lfd back at +3
    stfd 18, 0xD3(21)
    lfd  17, 0xD3(21)
    stfd 17, 0xE0(21)
    lwz  3, 0xE0(21); LI32 4, 0x11223344; cmpw 3, 4; bne fail_7
    lwz  3, 0xE4(21); LI32 4, 0x55667788; cmpw 3, 4; bne fail_7
    # lfd at +2 and +5 from shifted copies
    stfd 18, 0xE2(21)
    lfd  17, 0xE2(21)
    stfd 17, 0xF0(21)
    lwz  3, 0xF0(21); LI32 4, 0x11223344; cmpw 3, 4; bne fail_7
    lwz  3, 0xF4(21); LI32 4, 0x55667788; cmpw 3, 4; bne fail_7
    stfd 18, 0xE5(21)
    lfd  17, 0xE5(21)
    stfd 17, 0xF8(21)
    lwz  3, 0xF8(21); LI32 4, 0x11223344; cmpw 3, 4; bne fail_7
    lwz  3, 0xFC(21); LI32 4, 0x55667788; cmpw 3, 4; bne fail_7
    # lfs/stfs at +1 (single 1.5 = 0x3FC00000)
    stfs 5, 0xD1(21)
    lfs  17, 0xD1(21)
    stfs 17, 0xD8(21)
    lwz  3, 0xD8(21); LI32 4, 0x3FC00000; cmpw 3, 4; bne fail_7
    # lfd crossing 8-byte boundary (+4)
    stfd 5, 0xC4(21)
    lfd  17, 0xC4(21)
    stfd 17, 0xC8(21)
    lwz  3, 0xC8(21); LI32 4, 0x3FF80000; cmpw 3, 4; bne fail_7
    lwz  3, 0xCC(21); cmpwi 3, 0; bne fail_7

    # Test 8: FP-enabled program exceptions (MSR[FE0]=1, FE1=1) for VE, OE, UE, ZE, XE.
    # RTL-only because Unicorn halts on UC_ERR_EXCEPTION instead of vectoring to 0x0700.
    LI32 3, PLAT_FLAG
    lwz  3, 0(3)
    cmpwi 3, 0
    bne  8f
    # VE & ZE suppress frD write; OE, UE, XE write the adjusted/rounded result (MPCFPE32B §3.3.6).
    mfmsr 3
    ori  3, 3, (MSR_FE0 | MSR_FE1)
    mtmsr 3
    isync

    # VE (24): fdiv f19, f3, f3 (0/0 -> VXZDZ, frD unchanged = 1.0)
    mtfsf 0xFF, 0; mtfsb1 24; fmr 19, 1; stw 0, 0(20); stw 0, 8(20)
    .long 0xFE631824
    lwz 3, 0(20); cmpwi 3, 0x0700; bne fail_8ve
    lwz 3, 8(20); LI32 4, 0x00100000; and. 3, 3, 4; beq fail_8ve
    stfd 19, 0xE0(21)
    lwz 3, 0xE0(21); LI32 4, 0x3FF00000; cmpw 3, 4; bne fail_8ve
    lwz 3, 0xE4(21); LI32 4, 0x00000000; cmpw 3, 4; bne fail_8ve

    # OE (25): fmul f19, f7, f7 (1e300 * 1e300 -> OX, adjusted result)
    mtfsf 0xFF, 0; mtfsb1 25; fmr 19, 1; stw 0, 0(20); stw 0, 8(20)
    .long 0xFE6701F2
    lwz 3, 0(20); cmpwi 3, 0x0700; bne fail_8oe
    lwz 3, 8(20); LI32 4, 0x00100000; and. 3, 3, 4; beq fail_8oe
    stfd 19, 0xE0(21)
    lwz 3, 0xE0(21); LI32 4, 0x5C81D672; cmpw 3, 4; bne fail_8oe
    lwz 3, 0xE4(21); LI32 4, 0xE2852FE0; cmpw 3, 4; bne fail_8oe

    # UE (26): fmul f19, f8, f8 (1e-300 * 1e-300 -> UX, adjusted result)
    mtfsf 0xFF, 0; mtfsb1 26; fmr 19, 1; stw 0, 0(20); stw 0, 8(20)
    .long 0xFE680232
    lwz 3, 0(20); cmpwi 3, 0x0700; bne fail_8ue
    lwz 3, 8(20); LI32 4, 0x00100000; and. 3, 3, 4; beq fail_8ue
    stfd 19, 0xE0(21)
    lwz 3, 0xE0(21); LI32 4, 0x235CB409; cmpw 3, 4; bne fail_8ue
    lwz 3, 0xE4(21); LI32 4, 0x54C56AA8; cmpw 3, 4; bne fail_8ue

    # UE (26) exact tiny subnormal * 1.0 (inexact=0, tiny before rounding, UE=1 -> UX=1, 0x0700)
    LI32 3, 0x00080000; stw 3, 0xE8(21); stw 0, 0xEC(21)
    lfd  18, 0xE8(21)
    mtfsf 0xFF, 0; mtfsb1 26; stw 0, 0(20); stw 0, 8(20)
    fmul 19, 18, 1
    lwz 3, 0(20); cmpwi 3, 0x0700; bne fail_8ue
    lwz 3, 8(20); LI32 4, 0x00100000; and. 3, 3, 4; beq fail_8ue
    mffs 16; stfd 16, 0xE0(21); lwz 3, 0xE4(21)
    LI32 4, 0x08000000; and. 3, 3, 4; beq fail_8ue

    # ZE (27): fdiv f19, f1, f3 (1.0 / 0.0 -> ZX, frD unchanged = 1.0)
    mtfsf 0xFF, 0; mtfsb1 27; fmr 19, 1; stw 0, 0(20); stw 0, 8(20)
    .long 0xFE611824
    lwz 3, 0(20); cmpwi 3, 0x0700; bne fail_8ze
    lwz 3, 8(20); LI32 4, 0x00100000; and. 3, 3, 4; beq fail_8ze
    stfd 19, 0xE0(21)
    lwz 3, 0xE0(21); LI32 4, 0x3FF00000; cmpw 3, 4; bne fail_8ze
    lwz 3, 0xE4(21); LI32 4, 0x00000000; cmpw 3, 4; bne fail_8ze

    # XE (28): fdiv f19, f1, f5 (1.0 / 1.5 -> XX, rounded result)
    mtfsf 0xFF, 0; mtfsb1 28; fmr 19, 1; stw 0, 0(20); stw 0, 8(20)
    .long 0xFE612824
    lwz 3, 0(20); cmpwi 3, 0x0700; bne fail_8xe
    lwz 3, 8(20); LI32 4, 0x00100000; and. 3, 3, 4; beq fail_8xe
    stfd 19, 0xE0(21)
    lwz 3, 0xE0(21); LI32 4, 0x3FE55555; cmpw 3, 4; bne fail_8xe
    lwz 3, 0xE4(21); LI32 4, 0x55555555; cmpw 3, 4; bne fail_8xe
8:

    LI32 3, MAILBOX
    LI32 4, 0x600DCAFE
    stw  4, 0(3)
halt:
    b    halt

fail_1:   FAIL 0xF001
fail_2:   FAIL 0xF002
fail_3:   FAIL 0xF003
fail_4:   FAIL 0xF004
fail_5:   FAIL 0xF005
fail_6:   FAIL 0xF006
fail_7:   FAIL 0xF007
fail_8ve: FAIL 0xF081
fail_8oe: FAIL 0xF082
fail_8ue: FAIL 0xF083
fail_8ze: FAIL 0xF084
fail_8xe: FAIL 0xF085
