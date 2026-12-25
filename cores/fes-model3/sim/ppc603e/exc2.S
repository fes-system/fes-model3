# SPDX-License-Identifier: GPL-3.0-or-later
# Directed PowerPC 603e test for Phase 3a exceptions, TGPR, POW, EAR, and TLB SPRs.
# RTL-only (uses mailbox cmds 0..5 to drive int_n, smi_n, mcp_n, sreset_n).

.set MAILBOX,    0x00F00000
.set MAILBOX_CMD,0x00F00004
.set SCRATCH,    0x00020000
.set EXC_CODE,   0x00020100
.set EXC_SRR0,   0x00020104
.set EXC_SRR1,   0x00020108
.set EXC_DAR,    0x0002010C
.set EXC_DSISR,  0x00020110
.set EXC_COUNT,  0x00020114
.set EXC_HIST,   0x00020120   # ring of up to 8 (code, srr0) pairs
.set EXC_H1,     0x00020160
.set EXC_HID0,   0x00020164
.set EXC_ME_IN,  0x00020168
.set SRESET_RET, 0x0002016C
.set EXC_SE_CLR, 0x00020170   # if != 0, clear IABR in 0x1300 handler

.set MSR_POW,    0x00040000
.set MSR_TGPR,   0x00020000
.set MSR_EE,     0x00008000
.set MSR_ME,     0x00001000
.set MSR_SE,     0x00000400
.set MSR_BE,     0x00000200
.set MSR_IP,     0x00000040

.set HID0_EMCP,  0x80000000
.set HID0_DOZE,  0x00800000
.set HID0_ICE,   0x00008000

.set SPR_EAR,    282
.set SPR_DMISS,  976
.set SPR_DCMP,   977
.set SPR_HASH1,  978
.set SPR_HASH2,  979
.set SPR_IMISS,  980
.set SPR_ICMP,   981
.set SPR_RPA,    982
.set SPR_HID0,   1008
.set SPR_IABR,   1010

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

.macro RECORD_EXC off
    mtspr 272, 3
    mtspr 273, 4
    mtspr 274, 5
    mfcr  4
    mtspr 275, 4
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
    lwz   4, 20(3)
    addi  5, 4, 1
    stw   5, 20(3)
    cmpwi 4, 8
    bge   9f
    slwi  4, 4, 3
    LI32  5, EXC_HIST
    add   5, 5, 4
    li    4, \off
    stw   4, 0(5)
    mfsrr0 4
    stw   4, 4(5)
9:
.endm

.macro END_EXC
    mfspr 4, 275
    mtcr  4
    mfspr 5, 274
    mfspr 4, 273
    mfspr 3, 272
    rfi
.endm

.section .vec_hi, "ax"
.org 0x100
    # Distinguish hard reset (all regs/scratch 0) from sreset using SRESET_RET != 0.
    mtspr 272, 3
    mtspr 273, 4
    LI32  3, SRESET_RET
    lwz   4, 0(3)
    cmpwi 4, 0
    bne   vec_sreset
    LI32  3, _start
    mtlr  3
    blr
vec_sreset:
    # Record SRESET vector, SRR0, SRR1, HID0 (to verify ICE cleared), clear flag, return.
    LI32  3, EXC_CODE
    li    4, 0x0100
    stw   4, 0(3)
    mfsrr0 4
    stw   4, 4(3)
    mfsrr1 4
    stw   4, 8(3)
    mfspr 4, SPR_HID0
    LI32  3, EXC_HID0
    stw   4, 0(3)
    LI32  3, SRESET_RET
    li    4, 0
    stw   4, 0(3)
    mfspr 4, 273
    mfspr 3, 272
    rfi

.org 0x200
    RECORD_EXC 0x0200
    mfmsr 4
    LI32  3, EXC_ME_IN
    stw   4, 0(3)
    END_EXC

.org 0x300
    RECORD_EXC 0x0300
    mfsrr0 4
    addi  4, 4, 4
    mtsrr0 4
    END_EXC

.org 0x500
    RECORD_EXC 0x0500
    # Deassert ext IRQ so handler returns cleanly.
    LI32  3, MAILBOX_CMD
    li    4, 0
    stw   4, 0(3)
    END_EXC

.org 0x600
    RECORD_EXC 0x0600
    mfsrr0 4
    addi  4, 4, 4
    mtsrr0 4
    END_EXC

.org 0x700
    RECORD_EXC 0x0700
    mfsrr0 4
    addi  4, 4, 4
    mtsrr0 4
    END_EXC

.org 0x900
    RECORD_EXC 0x0900
    # Reload positive DEC so it does not re-fire.
    LI32  4, 0x7FFFFFFF
    mtdec 4
    END_EXC

.org 0xD00
    RECORD_EXC 0x0D00
    END_EXC

.org 0x1300
    RECORD_EXC 0x1300
    # Clear IABR so rfi does not re-trigger forever.
    li    4, 0
    mtspr SPR_IABR, 4
    END_EXC

.org 0x1400
    RECORD_EXC 0x1400
    # Deassert SMI so handler returns cleanly.
    LI32  3, MAILBOX_CMD
    li    4, 2
    stw   4, 0(3)
    END_EXC

.section .text, "ax"
.globl _start
_start:
    LI32 20, EXC_CODE
    LI32 21, SCRATCH
    LI32 22, MAILBOX_CMD

    # Clear tracking region
    li   0, 0
    stw  0, 0(20)
    stw  0, 20(20)
    LI32 3, SRESET_RET
    stw  0, 0(3)

    # Enable ME=1, IP=1 (vectors stay at 0xFFF0_0000)
    li   3, (MSR_ME | MSR_IP)
    mtmsr 3
    isync

    # ---- Test 1: mfspr / mtspr of new SPRs (DMISS..ICMP writes are no-ops) ----
    LI32 3, 0x12345678
    mtspr SPR_RPA, 3
    mfspr 4, SPR_RPA
    cmpw 3, 4
    bne  fail_1

    LI32 3, 0xCAFEBABE
    mtspr SPR_EAR, 3
    mfspr 4, SPR_EAR
    cmpw 3, 4
    bne  fail_1
    li   3, 0
    mtspr SPR_EAR, 3

    LI32 3, 0xA5A5A5A4
    mtspr SPR_IABR, 3
    mfspr 4, SPR_IABR
    cmpw 3, 4
    bne  fail_1
    li   3, 0
    mtspr SPR_IABR, 3

    # Writes to DMISS..ICMP must not fault and remain 0 (no-op).
    LI32 3, 0xDEADBEEF
    mtspr SPR_DMISS, 3
    mtspr SPR_DCMP,  3
    mtspr SPR_HASH1, 3
    mtspr SPR_HASH2, 3
    mtspr SPR_IMISS, 3
    mtspr SPR_ICMP,  3
    mfspr 4, SPR_DMISS; cmpwi 4, 0; bne fail_1
    mfspr 4, SPR_DCMP;  cmpwi 4, 0; bne fail_1
    mfspr 4, SPR_HASH1; cmpwi 4, 0; bne fail_1
    mfspr 4, SPR_HASH2; cmpwi 4, 0; bne fail_1
    mfspr 4, SPR_IMISS; cmpwi 4, 0; bne fail_1
    mfspr 4, SPR_ICMP;  cmpwi 4, 0; bne fail_1

    # ---- Test 2: tlbsync is a no-op; tlbia raises illegal 0x0700 ----
    .long 0x7C00046C            # tlbsync
    stw  0, 0(20)
    .long 0x7C0002E4            # tlbia (illegal on 603e)
    lwz  3, 0(20)
    cmpwi 3, 0x0700
    bne  fail_2
    lwz  3, 8(20)
    andis. 4, 3, 0x0008         # SRR1_PROG_ILL
    beq  fail_2

    # ---- Test 3: SE single-step trace over a loop (including taken branch) ----
    stw  0, 0(20)
    stw  0, 20(20)
    li   10, 2                  # 2 iterations
    li   11, 0
    # Prepare SRR0/SRR1 for rfi to enter SE=1 cleanly at loop body.
    LI32 3, se_start
    mtsrr0 3
    li   3, (MSR_ME | MSR_IP | MSR_SE)
    mtsrr1 3
    rfi
se_start:
    addi 11, 11, 1              # traced (1)
    addic. 10, 10, -1           # traced (2)
    bne  se_start               # traced (3) -> taken on iter 1, fall through on iter 2
    li   3, (MSR_ME | MSR_IP)   # traced (7): disables SE when committed
    mtmsr 3                     # executed with SE=1 -> traced (8)? Let's check exact count below
    isync
se_after:
    # Check count: iter1 = 3 insts (addi, addic., bne), iter2 = 3 insts,
    # then `li` (1) + `mtmsr` (1, ran with old SE=1) = 8 total traces.
    lwz  3, 20(20)
    cmpwi 3, 8
    bne  fail_3
    cmpwi 11, 2
    bne  fail_3

    # ---- Test 4: BE branch trace (only branches trap) ----
    stw  0, 0(20)
    stw  0, 20(20)
    LI32 3, be_start
    mtsrr0 3
    li   3, (MSR_ME | MSR_IP | MSR_BE)
    mtsrr1 3
    rfi
be_start:
    addi 11, 11, 1              # NOT a branch
    b    be_mid                 # branch (1)
be_mid:
    addi 11, 11, 1              # NOT a branch
    b    be_end                 # branch (2)
be_end:
    li   3, (MSR_ME | MSR_IP)
    mtmsr 3
    isync
    lwz  3, 20(20)
    cmpwi 3, 2
    bne  fail_4

    # ---- Test 5: IABR hit + Table 4-19 priority (IABR before trace on same inst) ----
    stw  0, 0(20)
    stw  0, 20(20)
    LI32 3, iabr_target
    ori  3, 3, 2                # IABR[1] = enable (BE/IE)
    mtspr SPR_IABR, 3
    isync
    # Enter iabr_target with SE=1 AND IABR matching iabr_target.
    LI32 3, iabr_target
    mtsrr0 3
    li   3, (MSR_ME | MSR_IP | MSR_SE)
    mtsrr1 3
    rfi
iabr_target:
    nop                         # IABR hits FIRST (0x1300), then after rfi executes -> trace (0x0D00)
    li   3, (MSR_ME | MSR_IP)
    mtmsr 3
    isync
    # First entry in EXC_HIST must be 0x1300 @ iabr_target, second must be 0x0D00 @ iabr_target+4.
    LI32 5, EXC_HIST
    lwz  3, 0(5)
    cmpwi 3, 0x1300
    bne  fail_5
    lwz  3, 4(5)
    LI32 4, iabr_target
    cmpw 3, 4
    bne  fail_5
    lwz  3, 8(5)
    cmpwi 3, 0x0D00
    bne  fail_5
    lwz  3, 12(5)
    addi 4, 4, 4
    cmpw 3, 4
    bne  fail_5

    # ---- Test 6: SMI masked by EE=0, then SMI beats EXT when EE=1 ----
    stw  0, 0(20)
    stw  0, 20(20)
    li   3, 3                   # assert smi_n
    stw  3, 0(22)
    li   3, 1                   # assert int_n
    stw  3, 0(22)
    nop
    nop
    nop
    nop
    lwz  3, 20(20)
    cmpwi 3, 0                  # both must be masked with EE=0
    bne  fail_6
    # Enable EE=1: SMI (0x1400) must fire FIRST, then EXT (0x0500) after SMI handler returns!
    LI32 3, (MSR_ME | MSR_IP | MSR_EE)
    mtmsr 3
    isync
    nop
    nop
    nop
    li   3, (MSR_ME | MSR_IP)
    mtmsr 3
    isync
    LI32 5, EXC_HIST
    lwz  3, 0(5)
    cmpwi 3, 0x1400
    bne  fail_6
    lwz  3, 8(5)
    cmpwi 3, 0x0500
    bne  fail_6

    # ---- Test 7: MCP ignored with EMCP=0, then fires 0x0200 with EMCP=1/ME=1 ----
    stw  0, 0(20)
    stw  0, 20(20)
    li   3, 0
    mtspr SPR_HID0, 3
    isync
    li   3, 4                   # pulse mcp_n (EMCP=0 -> ignored)
    stw  3, 0(22)
    nop
    nop
    nop
    nop
    lwz  3, 20(20)
    cmpwi 3, 0
    bne  fail_7
    # Now set EMCP=1 (must NOT see the stale pulse).
    LI32 3, HID0_EMCP
    mtspr SPR_HID0, 3
    isync
    nop
    nop
    lwz  3, 20(20)
    cmpwi 3, 0
    bne  fail_7
    # Pulse mcp_n with EMCP=1, ME=1 -> 0x0200 with SRR1[12] (0x00080000) and MSR[ME] cleared in handler.
    li   3, 4
    stw  3, 0(22)
    nop
    nop
    nop
    nop
    lwz  3, 0(20)
    cmpwi 3, 0x0200
    bne  fail_7
    lwz  3, 8(20)
    andis. 4, 3, 0x0008         # SRR1_MCP
    beq  fail_7
    LI32 3, EXC_ME_IN
    lwz  3, 0(3)
    andi. 4, 3, MSR_ME          # ME must be 0 inside MCP handler
    bne  fail_7
    # Restore ME=1
    li   3, (MSR_ME | MSR_IP)
    mtmsr 3
    isync

    # ---- Test 8: sreset -> 0x0100, clears HID0[ICE], preserves SRR0 ----
    stw  0, 0(20)
    stw  0, 20(20)
    LI32 3, HID0_ICE
    mtspr SPR_HID0, 3
    isync
    LI32 3, 1
    LI32 4, SRESET_RET
    stw  3, 0(4)
    li   3, 5                   # pulse sreset_n
    stw  3, 0(22)
    nop
    nop
    nop
    nop
    nop
    lwz  3, 0(20)
    cmpwi 3, 0x0100
    bne  fail_8
    LI32 3, EXC_HID0
    lwz  3, 0(3)
    andi. 4, 3, HID0_ICE        # ICE must be cleared by soft reset
    bne  fail_8

    # ---- Test 9: POW=1 without HID0 DOZE/NAP/SLEEP does NOT halt ----
    li   3, 0
    mtspr SPR_HID0, 3
    isync
    LI32 3, (MSR_ME | MSR_IP | MSR_POW)
    mtmsr 3
    isync
    # If we reach here without stalling, pass; clear POW.
    li   3, (MSR_ME | MSR_IP)
    mtmsr 3
    isync

    # ---- Test 10: DOZE + POW halted until DEC wakes it with SRR0 = pc+4 ----
    stw  0, 0(20)
    stw  0, 20(20)
    LI32 3, HID0_DOZE
    mtspr SPR_HID0, 3
    isync
    li   3, 30                  # DEC wraps in ~120 cycles
    mtdec 3
    LI32 3, (MSR_ME | MSR_IP | MSR_EE | MSR_POW)
    mtmsr 3
pow_wake_pc:
    isync
    nop
    # Must have woken via 0x0900 with SRR0 == pow_wake_pc.
    lwz  3, 0(20)
    cmpwi 3, 0x0900
    bne  fail_10
    lwz  3, 4(20)
    LI32 4, pow_wake_pc
    cmpw 3, 4
    bne  fail_10
    li   3, (MSR_ME | MSR_IP)
    mtmsr 3
    isync

    # ---- Test 11: TGPR shadow GPR0..3 ----
    LI32 10, 0x11111111
    LI32 11, 0x22222222
    LI32 12, 0x33333333
    LI32 13, 0x44444444
    mr   0, 10
    mr   1, 11
    mr   2, 12
    mr   3, 13
    # Switch TGPR=1 via mtmsr (use r14 as temp so r0..r3 are untouched).
    LI32 14, (MSR_ME | MSR_IP | MSR_TGPR)
    mtmsr 14
    isync
    LI32 14, 0xAAAA0000; mr 0, 14
    LI32 14, 0xBBBB0001; mr 1, 14
    LI32 14, 0xCCCC0002; mr 2, 14
    LI32 14, 0xDDDD0003; mr 3, 14
    # Verify shadow values read back while TGPR=1.
    LI32 14, 0xAAAA0000; cmpw 0, 14; bne fail_11
    LI32 14, 0xBBBB0001; cmpw 1, 14; bne fail_11
    LI32 14, 0xCCCC0002; cmpw 2, 14; bne fail_11
    LI32 14, 0xDDDD0003; cmpw 3, 14; bne fail_11
    # Return to TGPR=0 via rfi (rfi always clears TGPR).
    LI32 14, tgpr_after
    mtsrr0 14
    LI32 14, (MSR_ME | MSR_IP | MSR_TGPR) # bit 14 in SRR1 must NOT restore TGPR!
    mtsrr1 14
    rfi
tgpr_after:
    # Originals must be intact.
    cmpw 0, 10; bne fail_11
    cmpw 1, 11; bne fail_11
    cmpw 2, 12; bne fail_11
    cmpw 3, 13; bne fail_11

    # ---- Test 12: eciwx / ecowx with EAR[E]=0 -> DSI, misaligned -> align, E=1 ok ----
    li   3, 0
    mtspr SPR_EAR, 3
    isync
    stw  0, 0(20)
    eciwx 3, 0, 21
    lwz  3, 0(20)
    cmpwi 3, 0x0300
    bne  fail_12
    lwz  3, 12(20)              # DAR == r21
    cmpw 3, 21
    bne  fail_12
    lwz  3, 16(20)              # DSISR == 0x0010_0000 (bit 11)
    LI32 4, 0x00100000
    cmpw 3, 4
    bne  fail_12

    stw  0, 0(20)
    ecowx 3, 0, 21
    lwz  3, 0(20)
    cmpwi 3, 0x0300
    bne  fail_12
    lwz  3, 16(20)              # DSISR == 0x0210_0000 (bit 6 | bit 11)
    LI32 4, 0x02100000
    cmpw 3, 4
    bne  fail_12

    # Enable EAR[E]=1
    LI32 3, 0x80000000
    mtspr SPR_EAR, 3
    isync
    # Misaligned eciwx -> 0x0600
    addi 6, 21, 1
    stw  0, 0(20)
    eciwx 3, 0, 6
    lwz  3, 0(20)
    cmpwi 3, 0x0600
    bne  fail_12
    lwz  3, 12(20)
    cmpw 3, 6
    bne  fail_12
    # Aligned ecowx / eciwx round-trip
    LI32 5, 0x5A3C9E17
    ecowx 5, 0, 21
    li   4, 0
    eciwx 4, 0, 21
    cmpw 4, 5
    bne  fail_12

    # PASS!
    LI32 3, MAILBOX
    LI32 4, 0x600DCAFE
    stw  4, 0(3)
1:  b    1b

fail_1:  FAIL 0xE001
fail_2:  FAIL 0xE002
fail_3:  FAIL 0xE003
fail_4:  FAIL 0xE004
fail_5:  FAIL 0xE005
fail_6:  FAIL 0xE006
fail_7:  FAIL 0xE007
fail_8:  FAIL 0xE008
fail_10: FAIL 0xE00A
fail_11: FAIL 0xE00B
fail_12: FAIL 0xE00C
