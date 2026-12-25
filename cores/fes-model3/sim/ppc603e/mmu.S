# SPDX-License-Identifier: GPL-3.0-or-later
# Directed PowerPC 603e MMU test (RTL-only).
# Covers:
#   - DBAT remap (0x4000_0000 -> 0x0080_0000) and IBAT remap (0x5000_0000 -> 0x0081_0000)
#   - HTAB + software ITLB/DTLB miss handlers (tlbld/tlbli) per MPC603EUM §5.5.2.2
#   - Exact DMISS/DCMP/IMISS/ICMP/HASH1/HASH2 and SRR1 (CR0, KEY, D/I, WAY, S/L) checks
#   - TGPR shadow preservation of caller's GPR0..3 across TLB miss handlers
#   - C=0 store raising DTLB store miss (0x1200)
#   - PP violation load/store -> DSI (0x0300) with exact DSISR/DAR
#   - Direct-store segment (T=1) integer load, lwarx, stwcx. -> DSI; FP lfd -> align (0x0600)
#   - No-execute segment (N=1) fetch -> ISI (0x0400) with SRR1[3]
#   - tlbie invalidation triggers fresh miss
#   - Page-crossing word & lfd under page translation re-translate page 2 (no 0x0600); under BAT -> no trap
#   - Segment T-bit boundary crossing -> align (0x0600)

.set MAILBOX,    0x00F00000
.set EXC_CODE,   0x00020100
.set EXC_SRR0,   0x00020104
.set EXC_SRR1,   0x00020108
.set EXC_DAR,    0x0002010C
.set EXC_DSISR,  0x00020110
.set TLB_MISSES, 0x00020114
.set TLB_DMISS,  0x00020118
.set TLB_DCMP,   0x0002011C
.set TLB_HASH1,  0x00020120
.set TLB_HASH2,  0x00020124
.set TLB_SRR1,   0x00020128
.set TLB_SET_C,  0x0002012C   # if != 0, set C=1 in PTE when 0x1200 runs

.set HTAB_BASE,  0x00900000   # 64 KiB aligned, HTABMASK = 0

.set MSR_FP,     0x00002000
.set MSR_IP,     0x00000040
.set MSR_IR,     0x00000020
.set MSR_DR,     0x00000010
.set MSR_ME,     0x00001000
.set MSR_PR,     0x00004000

.set SPR_SDR1,   25
.set SPR_DMISS,  976
.set SPR_DCMP,   977
.set SPR_HASH1,  978
.set SPR_HASH2,  979
.set SPR_IMISS,  980
.set SPR_ICMP,   981
.set SPR_RPA,    982

.macro LI32 reg, val
    lis \reg, (\val)@h
    ori \reg, \reg, (\val)@l
.endm

.macro FAIL code
    li   3, MSR_IP | MSR_ME
    mtmsr 3
    isync
    LI32 3, MAILBOX
    LI32 4, \code
    stw  4, 0(3)
1:  b    1b
.endm

.macro RECORD_EXC off
    mtspr 272, 3
    mtspr 273, 4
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
.endm

.macro END_EXC
    mfspr 4, 275
    mtcr  4
    mfspr 4, 273
    mfspr 3, 272
    rfi
.endm

# Minimal software PTEG searcher using TGPR r0..r3 (preserves caller's r0..r3!).
# Leaves r0=PTE0, r1=PTE1, r2=addr, r3=cmp; returns via tlbld/tlbli + rfi.
.section .vec_hi, "ax"
.org 0x100
    LI32 3, _start
    mtlr 3
    blr

.org 0x300
    RECORD_EXC 0x0300
    mfsrr0 4
    addi  4, 4, 4
    mtsrr0 4
    END_EXC

.org 0x400
    RECORD_EXC 0x0400
    # Return to LR instead of faulting PC so N=1 fetch test resumes cleanly!
    mflr  4
    mtsrr0 4
    END_EXC

.org 0x600
    RECORD_EXC 0x0600
    mfsrr0 4
    addi  4, 4, 4
    mtsrr0 4
    END_EXC

.org 0xC00
    # sc returns to supervisor mode for PR=1 BAT test recovery
    mtspr 272, 3
    mfsrr1 3
    LI32  4, MSR_PR
    andc  3, 3, 4
    mtsrr1 3
    mfspr 3, 272
    rfi

.org 0x1000
    # ITLB miss handler (uses TGPR r0..r3 only!)
    mfspr 2, SPR_IMISS
    mfspr 3, SPR_ICMP
    mfspr 0, SPR_HASH1
    # Save trace snapshot
    LI32  1, EXC_CODE
    li    0, 0x1000
    stw   0, 0(1)
    stw   2, (TLB_DMISS - EXC_CODE)(1)
    stw   3, (TLB_DCMP  - EXC_CODE)(1)
    mfspr 0, SPR_HASH1
    stw   0, (TLB_HASH1 - EXC_CODE)(1)
    mfspr 0, SPR_HASH2
    stw   0, (TLB_HASH2 - EXC_CODE)(1)
    mfsrr1 0
    stw   0, (TLB_SRR1  - EXC_CODE)(1)
    lwz   2, (TLB_MISSES - EXC_CODE)(1)
    addi  2, 2, 1
    stw   2, (TLB_MISSES - EXC_CODE)(1)
    # Search primary PTEG (use r2 for base since rA=0 means literal 0!)
    mfspr 2, SPR_HASH1
    lwz   1, 0(2)
    cmpw  1, 3
    bne   itlb_fail
    lwz   1, 4(2)
    mtspr SPR_RPA, 1
    mfspr 2, SPR_IMISS
    tlbli 2
    # Restore CR0 from SRR1[0:3] before rfi
    mfsrr1 0
    mtcrf 0x80, 0
    rfi
itlb_fail:
    FAIL 0x10FF

.org 0x1100
    # DTLB load miss handler (uses TGPR r0..r3 only!)
    mfspr 2, SPR_DMISS
    mfspr 3, SPR_DCMP
    LI32  1, EXC_CODE
    li    0, 0x1100
    stw   0, 0(1)
    stw   2, (TLB_DMISS - EXC_CODE)(1)
    stw   3, (TLB_DCMP  - EXC_CODE)(1)
    mfspr 0, SPR_HASH1
    stw   0, (TLB_HASH1 - EXC_CODE)(1)
    mfspr 0, SPR_HASH2
    stw   0, (TLB_HASH2 - EXC_CODE)(1)
    mfsrr1 0
    stw   0, (TLB_SRR1  - EXC_CODE)(1)
    lwz   2, (TLB_MISSES - EXC_CODE)(1)
    addi  2, 2, 1
    stw   2, (TLB_MISSES - EXC_CODE)(1)
    mfspr 2, SPR_HASH1
    lwz   1, 0(2)
    cmpw  1, 3
    bne   dtlbl_fail
    lwz   1, 4(2)
    mtspr SPR_RPA, 1
    mfspr 2, SPR_DMISS
    tlbld 2
    mfsrr1 0
    mtcrf 0x80, 0
    rfi
dtlbl_fail:
    FAIL 0x11FF

.org 0x1200
    # DTLB store / C=0 miss handler (uses TGPR r0..r3 only!)
    mfspr 2, SPR_DMISS
    mfspr 3, SPR_DCMP
    LI32  1, EXC_CODE
    li    0, 0x1200
    stw   0, 0(1)
    stw   2, (TLB_DMISS - EXC_CODE)(1)
    stw   3, (TLB_DCMP  - EXC_CODE)(1)
    mfspr 0, SPR_HASH1
    stw   0, (TLB_HASH1 - EXC_CODE)(1)
    mfspr 0, SPR_HASH2
    stw   0, (TLB_HASH2 - EXC_CODE)(1)
    mfsrr1 0
    stw   0, (TLB_SRR1  - EXC_CODE)(1)
    lwz   2, (TLB_MISSES - EXC_CODE)(1)
    addi  2, 2, 1
    stw   2, (TLB_MISSES - EXC_CODE)(1)
    mfspr 2, SPR_HASH1
    lwz   1, 0(2)
    cmpw  1, 3
    bne   dtlbs_fail
    lwz   1, 4(2)
    # Optionally set C=1 (bit 7 = 0x80) if TLB_SET_C != 0
    LI32  3, TLB_SET_C
    lwz   3, 0(3)
    cmpwi 3, 0
    beq   1f
    ori   1, 1, 0x0080
    stw   1, 4(2)
1:  mtspr SPR_RPA, 1
    mfspr 2, SPR_DMISS
    tlbld 2
    mfsrr1 0
    mtcrf 0x80, 0
    rfi
dtlbs_fail:
    FAIL 0x12FF

.section .text, "ax"
.globl _start
_start:
    LI32 20, EXC_CODE
    li   0, 0
    stw  0, 0(20)
    stw  0, (TLB_MISSES - EXC_CODE)(20)
    stw  0, (TLB_SET_C  - EXC_CODE)(20)

    # Clear all 32 TLB sets explicitly with tlbie (per MPC603EUM).
    li   3, 32
    li   4, 0
1:  tlbie 4
    addi 4, 4, 0x1000
    addic. 3, 3, -1
    bne  1b
    tlbsync

    # Clear HTAB (64 KiB)
    LI32 3, HTAB_BASE
    li   4, 16384
    mtctr 4
2:  stw  0, 0(3)
    addi 3, 3, 4
    bdnz 2b

    # Set SDR1 = HTAB_BASE (HTABMASK = 0)
    LI32 3, HTAB_BASE
    mtspr SPR_SDR1, 3

    # Identity IBAT0 covering 0x0000_0000..0x0FFF_FFFF (256 MiB, WIMG=0001, RX, Vs=1, Vp=1)
    LI32 3, 0x00001FFF; mtspr 528, 3
    LI32 3, 0x0000000A; mtspr 529, 3
    # IBAT1 covering 0xF000_0000..0xFFFF_FFFF (vectors)
    LI32 3, 0xF0001FFE; mtspr 530, 3
    LI32 3, 0xF000000A; mtspr 531, 3
    # IBAT2 remapping EA 0x5000_0000 -> PA 0x0084_0000 (128 KiB aligned, Vs=1)
    LI32 3, 0x50000002; mtspr 532, 3
    LI32 3, 0x0084000A; mtspr 533, 3

    # DBAT0: 0x0000_0000..0x0FFF_FFFF identity (256 MiB, WIMG=0011, RW, Vs=1, Vp=1)
    LI32 3, 0x00001FFF; mtspr 536, 3
    LI32 3, 0x0000001A; mtspr 537, 3
    # DBAT1: 0x4000_0000 -> PA 0x0080_0000 (128 KiB, WIMG=0011, RW, Vs=1)
    LI32 3, 0x40000002; mtspr 538, 3
    LI32 3, 0x0080001A; mtspr 539, 3

    # Prepare code stub at PA 0x0084_0000: li r15, 0x55AA; blr
    LI32 3, 0x00840000
    LI32 4, 0x39E055AA          # li r15, 0x55AA
    stw  4, 0(3)
    LI32 4, 0x4E800020          # blr
    stw  4, 4(3)

    # Prepare code stub at PA 0x0083_0000 (for ITLB page-table test): li r15, 0x7711; blr
    LI32 3, 0x00830000
    LI32 4, 0x39E07711
    stw  4, 0(3)
    LI32 4, 0x4E800020
    stw  4, 4(3)

    # Segment registers:
    # SR2 (0x2000_xxxx): T=0, Ks=0, Kp=1, N=0, VSID=0x000123
    LI32 3, 0x20000123; mtsr 2, 3
    # SR3 (0x3000_xxxx): T=0, Ks=1, Kp=1, N=0, VSID=0x000456 (KEY=1 in supervisor for PP=00/01 tests!)
    LI32 3, 0x60000456; mtsr 3, 3
    # SR4 (0x4000_xxxx): T=0, Ks=0, Kp=0, N=0, VSID=0x000004 (used when PR=1 misses DBAT1)
    LI32 3, 0x00000004; mtsr 4, 3
    # SR5 (0x5000_xxxx): T=0, Ks=0, Kp=0, N=0, VSID=0x000005 (used for T-bit boundary test)
    LI32 3, 0x00000005; mtsr 5, 3
    # SR6 (0x6000_xxxx): T=1 (direct-store)
    LI32 3, 0x80000006; mtsr 6, 3
    # SR7 (0x7000_xxxx): T=0, N=1 (no-execute)
    LI32 3, 0x10000007; mtsr 7, 3

    # Build PTEs in HTAB (mask = 0):
    #   H = VSID[18:0] ^ {3'b0, EA[27:12]}; HASH1 = HTAB_BASE | ((H & 0x3FF) << 6)
    # 1) EA 0x2000_4000 -> PA 0x0082_0000 (C=1, WIMG=0011, PP=10 RW)
    #    VSID=0x123, EA[27:12]=0x0004 -> H = 0x127 -> off = 0x127 << 6 = 0x49C0
    #    DCMP = 0x8000_0000 | (0x123 << 7) | 0x00 = 0x8000_9180
    #    RPA  = 0x0082_0000 | R(0x100) | C(0x80) | WIMG(0x18) | PP(2) = 0x0082_019A
    LI32 3, (HTAB_BASE + 0x49C0)
    LI32 4, 0x80009180; stw 4, 0(3)
    LI32 4, 0x0082019A; stw 4, 4(3)

    # 2) EA 0x2000_5000 -> PA 0x0082_1000 (C=0, WIMG=0011, PP=10 RW)
    #    H = 0x123 ^ 0x005 = 0x126 -> off = 0x126 << 6 = 0x4980
    #    DCMP = 0x8000_9180; RPA = 0x0082_111A (C=0!)
    LI32 3, (HTAB_BASE + 0x4980)
    LI32 4, 0x80009180; stw 4, 0(3)
    LI32 4, 0x0082111A; stw 4, 4(3)

    # 3) EA 0x2000_8000 -> PA 0x0083_0000 (ITLB test, WIMG=0010, PP=10; G=0, M=1)
    #    H = 0x123 ^ 0x008 = 0x12B -> off = 0x12B << 6 = 0x4AC0
    #    ICMP = 0x8000_9180; RPA = 0x0083_0192 (R=1, C=1, WIMG=0010, PP=10)
    LI32 3, (HTAB_BASE + 0x4AC0)
    LI32 4, 0x80009180; stw 4, 0(3)
    LI32 4, 0x00830192; stw 4, 4(3)

    # 4) EA 0x3000_6000 -> PA 0x0082_2000 (KEY=1, PP=00 -> no access!)
    #    VSID=0x456, EA[27:12]=0x0006 -> H = 0x450 -> H&0x3FF = 0x050 -> off = 0x1400
    #    DCMP = 0x8000_0000 | (0x456 << 7) | 0x00 = 0x8002_2B00
    #    RPA  = 0x0082_2198 (C=1, PP=00)
    LI32 3, (HTAB_BASE + 0x1400)
    LI32 4, 0x80022B00; stw 4, 0(3)
    LI32 4, 0x00822198; stw 4, 4(3)

    # 5) EA 0x2002_4000 -> PA 0x0082_3000 (same set 4, VSID=0x123, API=0, diff PIH=1!)
    #    H = 0x123 ^ 0x0024 = 0x107 -> off = 0x107 << 6 = 0x41C0
    #    DCMP = 0x8000_9180; RPA = 0x0082_319A (R=1, C=1, WIMG=0011, PP=10)
    LI32 3, (HTAB_BASE + 0x41C0)
    LI32 4, 0x80009180; stw 4, 0(3)
    LI32 4, 0x0082319A; stw 4, 4(3)

    # 6) EA 0x3000_7000 -> PA 0x0082_4000 (KEY=1, PP=01 -> read-only!)
    #    VSID=0x456, EA[27:12]=0x0007 -> H = 0x451 -> H&0x3FF = 0x051 -> off = 0x1440
    #    DCMP = 0x8002_2B00; RPA = 0x0082_4199 (R=1, C=1, WIMG=0011, PP=01)
    LI32 3, (HTAB_BASE + 0x1440)
    LI32 4, 0x80022B00; stw 4, 0(3)
    LI32 4, 0x00824199; stw 4, 4(3)

    # 7) EA 0x2000_9000 -> PA 0x0083_0000 (ITLB guarded test, WIMG=0011 G=1, PP=10)
    #    H = 0x123 ^ 0x0009 = 0x12A -> off = 0x12A << 6 = 0x4A80
    #    ICMP = 0x8000_9180; RPA = 0x0083_019A (R=1, C=1, WIMG=0011, PP=10)
    LI32 3, (HTAB_BASE + 0x4A80)
    LI32 4, 0x80009180; stw 4, 0(3)
    LI32 4, 0x0083019A; stw 4, 4(3)

    # 8) EA 0x4000_0000 -> PA 0x0085_0000 (PR=1 DBAT1 bypass test, WIMG=0011, PP=10)
    #    VSID=0x004, EA[27:12]=0x0000 -> H = 0x004 -> off = 0x0100
    #    DCMP = 0x8000_0200; RPA = 0x0085_019A (R=1, C=1, WIMG=0011, PP=10)
    LI32 3, (HTAB_BASE + 0x0100)
    LI32 4, 0x80000200; stw 4, 0(3)
    LI32 4, 0x0085019A; stw 4, 4(3)

    # Enable FP=1, IR=1, DR=1, ME=1, IP=1
    li   3, (MSR_FP | MSR_ME | MSR_IP | MSR_IR | MSR_DR)
    mtmsr 3
    isync

    # ---- Test 1: DBAT remap 0x4000_0000 -> 0x0080_0000 ----
    LI32 3, 0x40000000
    LI32 4, 0xABCD1234
    stw  4, 0(3)
    LI32 5, 0x00800000          # same PA via identity DBAT0
    lwz  6, 0(5)
    cmpw 4, 6
    bne  fail_1

    # ---- Test 2: IBAT remap 0x5000_0000 -> 0x0081_0000 ----
    li   15, 0
    LI32 3, 0x50000000
    mtlr 3
    blrl
    LI32 4, 0x55AA
    cmpw 15, 4
    bne  fail_2

    # ---- Test 3: DTLB load miss + DMISS/DCMP/HASH1/HASH2/SRR1 + TGPR ----
    # Set distinctive CR0 (EQ=1 -> 0b0010) and r0..r3!
    li   0, 0x111
    li   1, 0x222
    li   2, 0x333
    li   3, 0x444
    cmpwi 0, 0                  # CR0 = 0b0010 (EQ)
    LI32 10, 0x20004000
    LI32 11, 0xDEAD5678
    stw  11, 0(10)              # DTLB store miss -> 0x1200 (S/L=1, D/I=0, KEY=0, CR0=0010)
    # Verify caller's r0..r3 untouched by TGPR handler!
    cmpwi 0, 0x111; bne fail_3
    cmpwi 1, 0x222; bne fail_3
    cmpwi 2, 0x333; bne fail_3
    cmpwi 3, 0x444; bne fail_3
    # Verify exact miss SPR snapshots
    lwz  4, 0(20); cmpwi 4, 0x1200; bne fail_3
    lwz  4, (TLB_DMISS - EXC_CODE)(20); cmpw 4, 10; bne fail_3
    lwz  4, (TLB_DCMP  - EXC_CODE)(20); LI32 5, 0x80009180; cmpw 4, 5; bne fail_3
    lwz  4, (TLB_HASH1 - EXC_CODE)(20); LI32 5, (HTAB_BASE + 0x49C0); cmpw 4, 5; bne fail_3
    lwz  4, (TLB_HASH2 - EXC_CODE)(20); LI32 5, (HTAB_BASE | ((~0x127 & 0x3FF) << 6)); cmpw 4, 5; bne fail_3
    # SRR1[31:28]=0100 (GT since r0=0x111>0), [19]=KEY(0), [18]=D/I(0), [17]=WAY(0), [16]=S/L(1)
    lwz  4, (TLB_SRR1  - EXC_CODE)(20); LI32 5, 0xF00F0000; and 4, 4, 5; LI32 5, 0x40010000; cmpw 4, 5; bne fail_3
    li   0, 0                   # reset r0=0 for subsequent Test 6..11 clears
    # Read back via PA 0x0082_0000 (identity DBAT0)
    LI32 5, 0x00820000
    lwz  6, 0(5)
    cmpw 6, 11
    bne  fail_3

    # ---- Test 4: tlbie invalidates set; re-load triggers 0x1100 (S/L=0) ----
    lwz  12, (TLB_MISSES - EXC_CODE)(20)
    tlbie 10
    isync
    lwz  6, 0(10)
    cmpw 6, 11
    bne  fail_4
    lwz  13, (TLB_MISSES - EXC_CODE)(20)
    addi 12, 12, 1
    cmpw 13, 12
    bne  fail_4
    lwz  4, 0(20); cmpwi 4, 0x1100; bne fail_4
    # S/L bit (0x0001_0000) must be 0 on load miss
    lwz  4, (TLB_SRR1 - EXC_CODE)(20); andis. 4, 4, 0x0001; bne fail_4

    # ---- Test 4b: Same set (4), same VSID+API, different PIH (0x2002_4000 vs 0x2000_4000) ----
    LI32 5, 0x00823000
    LI32 6, 0x33445566
    stw  6, 0(5)
    LI32 10, 0x20024000
    lwz  7, 0(10)
    cmpw 7, 6
    bne  fail_4

    # ---- Test 5: ITLB miss via page table (0x2000_8000 -> 0x0083_0000) + TGPR check ----
    li   15, 0
    LI32 3, 0x20008000
    mtlr 3
    li   0, 0x555
    li   1, 0x666
    li   2, 0x777
    li   3, 0x888
    blrl
    cmpwi 0, 0x555; bne fail_5
    cmpwi 1, 0x666; bne fail_5
    cmpwi 2, 0x777; bne fail_5
    cmpwi 3, 0x888; bne fail_5
    li   0, 0
    LI32 4, 0x7711
    cmpw 15, 4
    bne  fail_5
    lwz  4, 0(20); cmpwi 4, 0x1000; bne fail_5
    lwz  4, (TLB_SRR1 - EXC_CODE)(20); andis. 4, 4, 0x0004; beq fail_5 # D/I=1

    # ---- Test 6: C=0 store triggers 0x1200 ----
    LI32 10, 0x20005000
    lwz  6, 0(10)               # load fills DTLB with C=0 via 0x1100
    li   4, 1
    stw  4, (TLB_SET_C - EXC_CODE)(20)
    stw  0, 0(20)
    LI32 6, 0xCAFE1122
    stw  6, 0(10)               # must raise 0x1200!
    lwz  4, 0(20); cmpwi 4, 0x1200; bne fail_6
    lwz  4, (TLB_SRR1 - EXC_CODE)(20); andis. 4, 4, 0x0001; beq fail_6 # S/L=1
    LI32 5, 0x00821000
    lwz  7, 0(5)
    cmpw 7, 6
    bne  fail_6

    # ---- Test 7: PP=00 with KEY=1 -> DSI protection violation (load & store) ----
    LI32 10, 0x30006000
    stw  0, 0(20)
    lwz  6, 0(10)               # DSI DSISR = 0x0800_0000
    lwz  4, 0(20); cmpwi 4, 0x0300; bne fail_7
    lwz  4, 16(20); LI32 5, 0x08000000; cmpw 4, 5; bne fail_7
    lwz  4, 12(20); cmpw 4, 10; bne fail_7

    stw  0, 0(20)
    stw  6, 0(10)               # DSI DSISR = 0x0A00_0000 (PROT | STORE)
    lwz  4, 0(20); cmpwi 4, 0x0300; bne fail_7
    lwz  4, 16(20); LI32 5, 0x0A000000; cmpw 4, 5; bne fail_7

    # ---- Test 7b: PP=01 with KEY=1 -> read OK, store raises DSI 0x0300 ----
    LI32 5, 0x00824000
    LI32 6, 0x5A5A3C3C
    stw  6, 0(5)
    LI32 10, 0x30007000
    stw  0, 0(20)
    lwz  7, 0(10)
    cmpw 7, 6; bne fail_7
    lwz  4, 0(20); cmpwi 4, 0x1100; bne fail_7  # cold DTLB load miss, no DSI
    stw  0, 0(20)
    stw  6, 0(10)
    lwz  4, 0(20); cmpwi 4, 0x0300; bne fail_7
    lwz  4, 16(20); LI32 5, 0x0A000000; cmpw 4, 5; bne fail_7

    # ---- Test 8: Direct-store segment (T=1) ----
    LI32 10, 0x60000010
    stw  0, 0(20)
    lwz  6, 0(10)               # DSI DSISR = 0x8000_0000
    lwz  4, 0(20); cmpwi 4, 0x0300; bne fail_8
    lwz  4, 16(20); LI32 5, 0x80000000; cmpw 4, 5; bne fail_8

    stw  0, 0(20)
    lwarx 6, 0, 10              # DSI DSISR = 0x8400_0000
    lwz  4, 0(20); cmpwi 4, 0x0300; bne fail_8
    lwz  4, 16(20); LI32 5, 0x84000000; cmpw 4, 5; bne fail_8

    stw  0, 0(20)
    stwcx. 6, 0, 10             # DSI DSISR = 0x8600_0000 (before checking reservation!)
    lwz  4, 0(20); cmpwi 4, 0x0300; bne fail_8
    lwz  4, 16(20); LI32 5, 0x86000000; cmpw 4, 5; bne fail_8

    # FP load to direct-store segment -> alignment 0x0600 (MPC603EUM p180)
    stw  0, 0(20)
    lfd  1, 0(10)
    lwz  4, 0(20); cmpwi 4, 0x0600; bne fail_8

    # ---- Test 9: Fetch from N=1 segment -> ISI (0x0400) SRR1[3] ----
    stw  0, 0(20)
    LI32 3, 0x70000000
    mtlr 3
    blrl                        # 0x0400 handler returns to LR (next inst)
    lwz  4, 0(20); cmpwi 4, 0x0400; bne fail_9
    lwz  4, 8(20); andis. 4, 4, 0x1000; beq fail_9

    # ---- Test 9b: Fetch from G=1 page -> ISI (0x0400) SRR1[3] ----
    stw  0, 0(20)
    LI32 3, 0x20009000
    mtlr 3
    blrl                        # 0x0400 handler returns to LR (next inst)
    lwz  4, 0(20); cmpwi 4, 0x0400; bne fail_9
    lwz  4, 8(20); andis. 4, 4, 0x1000; beq fail_9

    # ---- Test 10: Page-crossing accesses under page translation vs BAT ----
    # Note: 0x2000_4FFE crosses page 4 (PA 0x0082_0000) -> page 5 (PA 0x0082_1000).
    # Populate distinct words at the end of PA 0x0082_0000 and start of PA 0x0082_1000 via identity DBAT0.
    li   0, 0
    LI32 5, 0x00820FFC
    LI32 6, 0x11223344
    stw  6, 0(5)
    LI32 5, 0x00821000
    LI32 6, 0x55667788
    stw  6, 0(5)
    # Invalidate page 5 so lwz crossing 0x2000_4FFE -> 0x2000_5000 triggers cold DTLB miss (0x1100), NOT 0x0600!
    LI32 10, 0x20005000
    tlbie 10
    isync
    LI32 10, 0x20004FFE
    stw  0, 0(20)
    lwz  6, 0(10)
    lwz  4, 0(20); cmpwi 4, 0x1100; bne fail_10
    lwz  4, (TLB_DMISS - EXC_CODE)(20); LI32 5, 0x20005000; cmpw 4, 5; bne fail_10
    LI32 5, 0x33445566
    cmpw 6, 5; bne fail_10

    # With both pages warm, lwz across 0x2000_4FFE -> 0x2000_5000 completes with no trap
    stw  0, 0(20)
    lwz  6, 0(10)
    lwz  4, 0(20); cmpwi 4, 0; bne fail_10
    LI32 5, 0x33445566
    cmpw 6, 5; bne fail_10

    # stw across 0x2000_4FFE -> 0x2000_5000 updates both non-contiguous physical pages cleanly
    stw  0, 0(20)
    LI32 6, 0xAABBCCDD
    stw  6, 0(10)
    lwz  4, 0(20); cmpwi 4, 0; bne fail_10
    LI32 5, 0x00820FFC; lwz 7, 0(5); LI32 8, 0x1122AABB; cmpw 7, 8; bne fail_10
    LI32 5, 0x00821000; lwz 7, 0(5); LI32 8, 0xCCDD7788; cmpw 7, 8; bne fail_10

    # stfd/lfd across 0x2000_4FFC -> 0x2000_5000 round-trips with no trap
    LI32 10, 0x20004FFC
    stw  0, 0(20)
    stfd 1, 0(10)
    lfd  2, 0(10)
    lwz  4, 0(20); cmpwi 4, 0; bne fail_10
    fcmpu 0, 1, 2; bne fail_10

    # Under BAT (0x4000_0FFE word, 0x4000_0FFC lfd) -> NO trap!
    LI32 10, 0x40000FFE
    stw  0, 0(20)
    LI32 6, 0x11223344
    stw  6, 0(10)
    lwz  7, 0(10)
    cmpw 6, 7; bne fail_10
    lwz  4, 0(20); cmpwi 4, 0; bne fail_10

    LI32 10, 0x40000FFC
    stfd 1, 0(10)
    lfd  2, 0(10)
    lwz  4, 0(20); cmpwi 4, 0; bne fail_10

    # ---- Test 11: Segment T-bit boundary crossing (0x5FFF_FFFE: SR5 T=0 -> SR6 T=1) ----
    LI32 10, 0x5FFFFFFE
    stw  0, 0(20)
    lwz  6, 0(10)
    lwz  4, 0(20); cmpwi 4, 0x0600; bne fail_11
    lwz  4, 12(20); cmpw 4, 10; bne fail_11

    # ---- Test 12: PR=1 must NOT match DBAT1 (Vs=1, Vp=0); falls through to PTE (PA 0x0085_0000) ----
    LI32 5, 0x00800000
    LI32 6, 0x1111AAAA
    stw  6, 0(5)
    LI32 5, 0x00850000
    LI32 6, 0x2222BBBB
    stw  6, 0(5)
    LI32 10, 0x40000000
    LI32 3, (MSR_FP | MSR_ME | MSR_IP | MSR_IR | MSR_DR | MSR_PR)
    mtmsr 3
    isync
    lwz  7, 0(10)
    sc
    cmpw 7, 6
    bne  fail_12

    # ---- Test 13: lwarx/stwcx. reservation tracks physical address (DTLB & DBAT) ----
    # a) DTLB remap between lwarx and stwcx. on same EA must fail
    LI32 5, 0x00820000
    LI32 6, 0xAAAABBBB
    stw  6, 0(5)
    LI32 5, 0x00825000
    LI32 6, 0xCCCCDDDD
    stw  6, 0(5)
    LI32 10, 0x20004000
    lwarx 7, 0, 10              # reserves PA 0x0082_0000
    LI32 3, (HTAB_BASE + 0x49C4)
    LI32 4, 0x0082519A          # remap 0x2000_4000 -> PA 0x0082_5000
    stw  4, 0(3)
    tlbie 10
    isync
    LI32 7, 0x99998888
    stwcx. 7, 0, 10             # now PA 0x0082_5000 -> must FAIL (EQ=0)
    beq  fail_13
    lwz  8, 0(5)                # PA 0x0082_5000 must be unchanged
    cmpw 8, 6
    bne  fail_13
    # b) DBAT alias: lwarx on 0x4000_0000 (PA 0x0080_0000), stwcx. on 0x0080_0000 -> must SUCCEED
    LI32 10, 0x40000000
    LI32 11, 0x00800000
    lwarx 7, 0, 10
    LI32 7, 0x55667788
    stwcx. 7, 0, 11
    bne  fail_13
    lwz  8, 0(11)
    cmpw 8, 7
    bne  fail_13

    # ---- Test 14: rfi disabling IR (1 -> 0) must not translate 2nd inst ----
    # Stub at PA 0x0086_0000: nop; li r15, 0x6677; blr
    LI32 3, 0x00860000
    LI32 4, 0x60000000          # nop
    stw  4, 0(3)
    LI32 4, 0x39E06677          # li r15, 0x6677
    stw  4, 4(3)
    LI32 4, 0x4E800020          # blr
    stw  4, 8(3)
    # Narrow IBAT0 to 128 KiB so 0x0086_0000 is NOT covered when IR=1
    LI32 3, 0x00000003
    mtspr 528, 3
    isync
    LI32 3, after_ir_off
    mtlr 3
    LI32 3, 0x00860000
    mtsrr0 3
    li   3, (MSR_FP | MSR_ME | MSR_IP)
    mtsrr1 3
    stw  0, 0(20)
    li   15, 0
    rfi
after_ir_off:
    LI32 4, 0x6677
    cmpw 15, 4
    bne  fail_14
    lwz  4, 0(20)
    cmpwi 4, 0
    bne  fail_14

    # PASS! (turn off translation cleanly and report mailbox)
    li   3, (MSR_IP | MSR_ME)
    mtmsr 3
    isync
    LI32 3, MAILBOX
    LI32 4, 0x600DCAFE
    stw  4, 0(3)
1:  b    1b

fail_1:  FAIL 0xB001
fail_2:  FAIL 0xB002
fail_3:  FAIL 0xB003
fail_4:  FAIL 0xB004
fail_5:  FAIL 0xB005
fail_6:  FAIL 0xB006
fail_7:  FAIL 0xB007
fail_8:  FAIL 0xB008
fail_9:  FAIL 0xB009
fail_10: FAIL 0xB00A
fail_11: FAIL 0xB00B
fail_12: FAIL 0xB00C
fail_13: FAIL 0xB00D
fail_14: FAIL 0xB00E
