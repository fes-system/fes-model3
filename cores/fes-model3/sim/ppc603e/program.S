# SPDX-License-Identifier: GPL-3.0-or-later
# Directed exception, privilege, alignment, timer, and special-instruction test
# for the FES PowerPC 603e integer core.
# Writes 0x600DCAFE to 0x00F00000 on pass, or failing test ID to 0x00F00000.

.set MAILBOX,    0x00F00000
.set IRQ_ACK,    0x00F00004
.set SCRATCH,    0x00020000
.set EXC_CODE,   0x00020100   # last exception vector offset
.set EXC_SRR0,   0x00020104
.set EXC_SRR1,   0x00020108
.set EXC_DAR,    0x0002010C
.set EXC_CNT,    0x00020110
.set EXC_VEC_HI, 0x00020114
.set EXC_DSISR,  0x00020118

.set MSR_IP,     0x00000040
.set MSR_EE,     0x00008000
.set MSR_PR,     0x00004000
.set MSR_FP,     0x00002000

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

# Common vector stub macro (offset saved in EXC_CODE, skips faulting inst if r30==1)
.macro VEC_STUB name, off, advance, is_hi
\name:
    mtspr 272, 3
    mtspr 273, 4
    LI32  3, EXC_CODE
    li    4, \off
    stw   4, 0(3)
    li    4, \is_hi
    stw   4, 20(3)
    mfsrr0 4
    stw   4, 4(3)
    mfsrr1 4
    stw   4, 8(3)
    mfdar  4
    stw   4, 12(3)
    mfdsisr 4
    stw   4, 24(3)
    lwz   4, 16(3)
    addi  4, 4, 1
    stw   4, 16(3)
.if \advance
    mfsrr0 4
    addi  4, 4, 4
    mtsrr0 4
.endif
.if \off == 0x0500
    LI32  3, IRQ_ACK
    li    4, 0
    stw   4, 0(3)
.endif
.if \off == 0x0900
    LI32  4, 0x7FFFFFFF
    mtdec 4
.endif
    mfspr 4, 273
    mfspr 3, 272
    rfi
.endm

# High exception vectors (0xFFF00000)
.section .vec_hi, "ax"
.org 0x100
    LI32 3, _start
    mtlr 3
    blr

.org 0x500
VEC_STUB vec_hi_ext, 0x0500, 0, 1

.org 0x600
VEC_STUB vec_hi_align, 0x0600, 1, 1

.org 0x700
VEC_STUB vec_hi_prog, 0x0700, 1, 1

.org 0x800
VEC_STUB vec_hi_fp, 0x0800, 1, 1

.org 0x900
VEC_STUB vec_hi_dec, 0x0900, 0, 1

.org 0xC00
VEC_STUB vec_hi_sc, 0x0C00, 0, 1

# Low exception vectors (0x00000000, used once MSR[IP]=0)
.section .vec_lo, "ax"
.org 0x500
VEC_STUB vec_lo_ext, 0x0500, 0, 0

.org 0x600
VEC_STUB vec_lo_align, 0x0600, 1, 0

.org 0x700
VEC_STUB vec_lo_prog, 0x0700, 1, 0

.org 0x800
VEC_STUB vec_lo_fp, 0x0800, 1, 0

.org 0x900
VEC_STUB vec_lo_dec, 0x0900, 0, 0

.org 0xC00
VEC_STUB vec_lo_sc, 0x0C00, 0, 0

# Main code at 0x00010000
.section .text, "ax"
.globl _start
_start:
    # Clear EXC_CODE..EXC_CNT
    LI32 20, EXC_CODE
    li   0, 0
    stw  0, 0(20)
    stw  0, 4(20)
    stw  0, 8(20)
    stw  0, 12(20)
    stw  0, 16(20)
    stw  0, 20(20)
    stw  0, 24(20)

    # Test 1: Reset MSR has IP=1
    mfmsr 3
    andi. 4, 3, MSR_IP
    beq   fail_1

    # Test 2: sc with IP=1 hits 0xFFF00C00, SRR0 = next_pc, rfi returns
    stw  0, 0(20)
    stw  0, 20(20)
sc_pc:
    sc
sc_next:
    lwz  3, 0(20)
    cmpwi 3, 0x0C00
    bne  fail_2
    lwz  3, 20(20)
    cmpwi 3, 1
    bne  fail_2c
    lwz  3, 4(20)
    LI32 4, sc_next
    cmpw 3, 4
    bne  fail_2b

    # Test 3: twi trap hits 0x0700 with SRR1 trap bit (0x00020000)
    stw  0, 0(20)
twi_pc:
    twi  4, 0, 0        # eq 0, 0 -> always traps
    lwz  3, 0(20)
    cmpwi 3, 0x0700
    bne  fail_3
    lwz  3, 8(20)
    LI32 4, 0x00020000
    and. 5, 3, 4
    beq  fail_3b
    lwz  3, 4(20)
    LI32 4, twi_pc
    cmpw 3, 4
    bne  fail_3c

    # Test 4: tw trap hits 0x0700
    stw  0, 0(20)
    li   5, 10
    li   6, 5
    tw   8, 5, 6        # gt: 10 > 5 -> trap
    lwz  3, 0(20)
    cmpwi 3, 0x0700
    bne  fail_4

    # Test 5: Illegal opcode hits 0x0700 with SRR1 illegal bit (0x00080000)
    stw  0, 0(20)
    .long 0x00000000
    lwz  3, 0(20)
    cmpwi 3, 0x0700
    bne  fail_5
    lwz  3, 8(20)
    LI32 4, 0x00080000
    and. 5, 3, 4
    beq  fail_5b

    # Test 6: Unknown SPR hits 0x0700 illegal
    stw  0, 0(20)
    mfspr 3, 999
    lwz  3, 0(20)
    cmpwi 3, 0x0700
    bne  fail_6
    lwz  3, 8(20)
    LI32 4, 0x00080000
    and. 5, 3, 4
    beq  fail_6b

    # Test 7: FP opcode with MSR[FP]=0 hits 0x0800 (FP unavailable)
    stw  0, 0(20)
    .long 0xFC20102A    # fadd f1, f0, f2
    lwz  3, 0(20)
    cmpwi 3, 0x0800
    bne  fail_7

    # Test 8: FP opcode with MSR[FP]=1 now executes cleanly (no 0x0700 illegal)
    mfmsr 3
    ori  3, 3, MSR_FP
    mtmsr 3
    isync
    stw  0, 0(20)
    .long 0xFC20102A            # fadd f1, f0, f2
    lwz  3, 0(20)
    cmpwi 3, 0
    bne  fail_8
    mfmsr 3
    LI32 4, ~MSR_FP
    and  3, 3, 4
    mtmsr 3
    isync

    # Test 9: Misaligned lmw hits 0x0600 with DAR == ea + 4 (MPC603EUM §4.5.6.2) and DSISR metadata
    LI32 7, SCRATCH + 2
    stw  0, 0(20)
    stw  0, 24(20)
    lmw  28, 0(7)
    lwz  3, 0(20)
    cmpwi 3, 0x0600
    bne  fail_9
    lwz  3, 12(20)
    addi 4, 7, 4
    cmpw 3, 4
    bne  fail_9b
    lwz  3, 24(20)
    LI32 4, 0x00001F87
    cmpw 3, 4
    bne  fail_9c

    # Test 10: Misaligned stmw hits 0x0600 with DAR == ea + 4 and DSISR metadata
    LI32 7, SCRATCH + 1
    stw  0, 0(20)
    stw  0, 24(20)
    stmw 28, 0(7)
    lwz  3, 0(20)
    cmpwi 3, 0x0600
    bne  fail_10
    lwz  3, 12(20)
    addi 4, 7, 4
    cmpw 3, 4
    bne  fail_10b
    lwz  3, 24(20)
    LI32 4, 0x00005F87
    cmpw 3, 4
    bne  fail_10c

    # Test 10d: Misaligned lwarx and stwcx. hit 0x0600 with DAR == ea + 4 and X-form DSISR metadata
    LI32 7, SCRATCH + 2
    stw  0, 0(20)
    stw  0, 24(20)
    lwarx 9, 0, 7
    lwz  3, 0(20)
    cmpwi 3, 0x0600
    bne  fail_10d
    lwz  3, 12(20)
    addi 4, 7, 4
    cmpw 3, 4
    bne  fail_10d
    lwz  3, 24(20)
    LI32 4, 0x00000120
    cmpw 3, 4
    bne  fail_10d

    LI32 7, SCRATCH + 3
    stw  0, 0(20)
    stw  0, 24(20)
    stwcx. 10, 0, 7
    lwz  3, 0(20)
    cmpwi 3, 0x0600
    bne  fail_10e
    lwz  3, 12(20)
    addi 4, 7, 4
    cmpw 3, 4
    bne  fail_10e
    lwz  3, 24(20)
    LI32 4, 0x00010940
    cmpw 3, 4
    bne  fail_10e

    # Test 11: dcbz raises alignment 0x0600 when DCE=0; with DCE=1 clears 32-byte line
    LI32 7, SCRATCH + 0x40
    LI32 8, 0xDEADBEEF
    li   9, 8
    mtctr 9
11: stw  8, 0(7)
    addi 7, 7, 4
    bdnz 11b
    # With DCE=0, dcbz must raise 0x0600 (alignment) and leave memory untouched.
    stw  0, 0(20)
    LI32 7, SCRATCH + 0x4D
    dcbz 0, 7
    lwz  3, 0(20)
    cmpwi 3, 0x0600
    bne  fail_11
    LI32 7, SCRATCH + 0x40
    lwz  8, 0(7)
    LI32 9, 0xDEADBEEF
    cmpw 8, 9
    bne  fail_11
    LI32 7, SCRATCH + 0x4D
    # Flash-invalidate and enable DCE (HID0[DCE]=0x4000, HID0[DCFI]=0x0400)
    LI32 3, 0x4400
    mtspr 1008, 3
    sync
    isync
    LI32 3, 0x4000
    mtspr 1008, 3
    sync
    isync
    dcbz 0, 7
    LI32 7, SCRATCH + 0x40
    li   9, 8
    mtctr 9
12: lwz  8, 0(7)
    cmpwi 8, 0
    bne  fail_11
    addi 7, 7, 4
    bdnz 12b
    # Flush the dirty zeroed line and disable DCE so later tests run uncached.
    LI32 7, SCRATCH + 0x40
    dcbf 0, 7
    sync
    li   3, 0
    mtspr 1008, 3
    sync
    isync

    # Test 11a: back-to-back producer -> store data and producer -> load base forwarding
    LI32 7, SCRATCH + 0x20
    LI32 8, 0x13572468
    stw  8, 0(7)
    LI32 9, SCRATCH + 0x20
    lwz  10, 0(9)
    cmpw 10, 8
    bne  fail_11a

    # Test 11b: lwarx/stwcx. (matching reservation stores & sets CR0.EQ=1; mismatch does not store & sets CR0.EQ=0)
    LI32 7, SCRATCH + 0x80
    LI32 8, 0xCAFEBABE
    stw  8, 0(7)
    lwarx 9, 0, 7
    cmpw 9, 8
    bne  fail_11b
    LI32 10, 0x12345678
    stwcx. 10, 0, 7
    bne  fail_11b
    lwz  9, 0(7)
    cmpw 9, 10
    bne  fail_11b
    # Second stwcx. without lwarx must fail (CR0.EQ=0) and not overwrite memory
    LI32 11, 0x99999999
    stwcx. 11, 0, 7
    beq  fail_11b
    lwz  9, 0(7)
    cmpw 9, 10
    bne  fail_11b

    # Test 11c: lswi/stswi (NB=0 -> 32 bytes) and lswx/stswx (XER=0 -> no-op)
    LI32 7, SCRATCH + 0xC1   # unaligned
    LI32 20, 0x11223344
    LI32 21, 0x55667788
    LI32 22, 0x99AABBCC
    LI32 23, 0xDDEEFF00
    stswi 20, 7, 16
    li   20, 0
    li   21, 0
    li   22, 0
    li   23, 0
    lswi 20, 7, 16
    LI32 8, 0x11223344
    cmpw 20, 8
    bne  fail_11c
    LI32 8, 0xDDEEFF00
    cmpw 23, 8
    bne  fail_11c
    li   8, 0
    mtxer 8
    LI32 20, 0xABCD1234
    lswx 20, 0, 7            # XER[6:0]=0 -> r20 untouched
    LI32 8, 0xABCD1234
    cmpw 20, 8
    bne  fail_11c

    # Test 11d: External interrupt (write 1 to IRQ_ACK triggers int_n low)
    LI32 20, EXC_CODE
    stw  0, 0(20)
    mfmsr 3
    ori  3, 3, MSR_EE
    mtmsr 3
    isync
    LI32 7, IRQ_ACK
    li   8, 1
    stw  8, 0(7)
    # Wait briefly for interrupt delivery
    li   9, 32
    mtctr 9
13: lwz  3, 0(20)
    cmpwi 3, 0x0500
    beq  14f
    bdnz 13b
    b    fail_11d
14:
    # Test 11e: Decrementer wrap (set DEC=3, wait with MSR[EE]=1)
    stw  0, 0(20)
    li   8, 3
    mtdec 8
    li   9, 256
    mtctr 9
15: lwz  3, 0(20)
    cmpwi 3, 0x0900
    beq  16f
    bdnz 15b
    b    fail_11e
16:
    # Disable EE before user-mode test
    mfmsr 3
    LI32 4, ~MSR_EE
    and  3, 3, 4
    mtmsr 3
    isync

    # Test 12: Relocate vectors to low memory (MSR[IP]=0) and test sc + privilege
    mfmsr 3
    LI32 4, ~MSR_IP
    and  3, 3, 4
    mtmsr 3
    isync
    # Enter user mode (PR=1) via rfi!
    LI32 3, user_entry
    mtsrr0 3
    li   3, MSR_PR
    mtsrr1 3
    rfi

user_entry:
    # Test 13: User-mode privileged mtmsr hits low 0x0700 with priv bit (0x00040000)
    LI32 20, EXC_CODE
    li   0, 0
    stw  0, 0(20)
    mtmsr 3
    lwz  3, 0(20)
    cmpwi 3, 0x0700
    bne  fail_13
    lwz  3, 8(20)
    LI32 4, 0x00040000
    and. 5, 3, 4
    beq  fail_13b

    # Test 14: User-mode privileged mfspr PVR hits 0x0700 priv
    stw  0, 0(20)
    mfspr 3, 287
    lwz  3, 0(20)
    cmpwi 3, 0x0700
    bne  fail_14
    lwz  3, 8(20)
    LI32 4, 0x00040000
    and. 5, 3, 4
    beq  fail_14b

    # Test 15: User-mode privileged rfi hits 0x0700 priv
    stw  0, 0(20)
    rfi
    lwz  3, 0(20)
    cmpwi 3, 0x0700
    bne  fail_15

    # Test 16: User-mode mfspr XER/LR/CTR and mftb succeed!
    li   3, 0x1234
    mtlr 3
    mflr 4
    cmpw 3, 4
    bne  fail_16
    mftb 5

    # Test 17: Low-vector sc hits 0x00000C00 (MSR[IP]=0 relocation check)
    stw  0, 0(20)
    li   3, 1
    stw  3, 20(20)
    sc
    lwz  3, 0(20)
    cmpwi 3, 0x0C00
    bne  fail_17
    lwz  3, 20(20)
    cmpwi 3, 0
    bne  fail_17b

    LI32 3, MAILBOX
    LI32 4, 0x600DCAFE
    stw  4, 0(3)
user_halt:
    b    user_halt

fail_11a: FAIL 0xE11A
fail_11b: FAIL 0xE11B
fail_11c: FAIL 0xE11C
fail_11d: FAIL 0xE11D
fail_11e: FAIL 0xE11E
fail_17:  FAIL 0xE017
fail_17b: FAIL 0xE17B
fail_1:   FAIL 0xE001
fail_2:   FAIL 0xE002
fail_2b:  FAIL 0xE02B
fail_2c:  FAIL 0xE02C
fail_3:   FAIL 0xE003
fail_3b:  FAIL 0xE03B
fail_3c:  FAIL 0xE03C
fail_4:   FAIL 0xE004
fail_5:   FAIL 0xE005
fail_5b:  FAIL 0xE05B
fail_6:   FAIL 0xE006
fail_6b:  FAIL 0xE06B
fail_7:   FAIL 0xE007
fail_8:   FAIL 0xE008
fail_8b:  FAIL 0xE08B
fail_9:   FAIL 0xE009
fail_9b:  FAIL 0xE09B
fail_9c:  FAIL 0xE09C
fail_10:  FAIL 0xE010
fail_10b: FAIL 0xE0AB
fail_10c: FAIL 0xE0AC
fail_10d: FAIL 0xE0AD
fail_10e: FAIL 0xE0AE
fail_11:  FAIL 0xE011
fail_13:  FAIL 0xE013
fail_13b: FAIL 0xE0DB
fail_14:  FAIL 0xE014
fail_14b: FAIL 0xE0EB
fail_15:  FAIL 0xE015
fail_16:  FAIL 0xE016
