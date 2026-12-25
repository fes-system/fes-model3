/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Directed test for 16 KiB 4-way VIPT I-cache & D-cache, HID0 controls,
 * WIMG write-through / cache-inhibited, dcbf/dcbst/dcbi/icbi/dcbz rules,
 * privilege check on dcbi, and self-modifying code. */

.set MAILBOX,    0x00F00000
.set EXC_CODE,   0x00020100
.set EXC_SRR0,   0x00020104
.set EXC_SRR1,   0x00020108
.set EXC_DAR,    0x0002010C
.set EXC_DSISR,  0x00020110

.set ARENA,      0x00040000   /* Cacheable WB data arena (DBAT1) */
.set WT_ALIAS,   0x40040000   /* Write-through alias -> PA 0x00040000 (DBAT2) */
.set CI_ALIAS,   0x50040000   /* Cache-inhibited alias -> PA 0x00040000 (DBAT3) */
.set CODE_BUF,   0x00060000   /* Self-modifying code target */

.set HID0_ICE,   0x8000
.set HID0_DCE,   0x4000
.set HID0_ILOCK, 0x2000
.set HID0_DLOCK, 0x1000
.set HID0_ICFI,  0x0800
.set HID0_DCFI,  0x0400

.set MSR_IP,     0x00000040
.set MSR_IR,     0x00000020
.set MSR_DR,     0x00000010
.set MSR_PR,     0x00004000

.macro LI32 reg, val
    lis \reg, (\val)@h
    ori \reg, \reg, (\val)@l
.endm

.macro FAIL code
    li   3, 0
    mtspr 1008, 3
    sync
    isync
    LI32 3, MAILBOX
    LI32 4, \code
    stw  4, 0(3)
1:  b    1b
.endm

.macro SET_HID0 val
    LI32 3, \val
    mtspr 1008, 3
    sync
    isync
.endm

.macro CLR_EXC
    stw  0, 0(20)
    dcbf 0, 20
    sync
.endm

.section .vec_hi, "ax"
.org 0x100
    LI32 3, _start
    mtlr 3
    blr

.org 0x600
    mtspr 272, 3
    mtspr 273, 4
    mfspr 3, 1008
    mtspr 274, 3
    li   4, HID0_DCE
    andc 3, 3, 4
    mtspr 1008, 3
    sync
    isync
    LI32 3, EXC_CODE
    li   4, 0x0600
    stw  4, 0(3)
    mfsrr0 4
    stw  4, 4(3)
    mfsrr1 4
    stw  4, 8(3)
    mfdar  4
    stw  4, 12(3)
    mfdsisr 4
    stw  4, 16(3)
    mfsrr0 4
    addi 4, 4, 4
    mtsrr0 4
    mfspr 3, 274
    mtspr 1008, 3
    sync
    isync
    mfspr 4, 273
    mfspr 3, 272
    rfi

.org 0x700
    mtspr 272, 3
    mtspr 273, 4
    mfspr 3, 1008
    mtspr 274, 3
    li   4, HID0_DCE
    andc 3, 3, 4
    mtspr 1008, 3
    sync
    isync
    LI32 3, EXC_CODE
    li   4, 0x0700
    stw  4, 0(3)
    mfsrr0 4
    stw  4, 4(3)
    mfsrr1 4
    stw  4, 8(3)
    mfsrr0 4
    addi 4, 4, 4
    mtsrr0 4
    mfspr 3, 274
    mtspr 1008, 3
    sync
    isync
    mfspr 4, 273
    mfspr 3, 272
    rfi

.org 0xC00
    /* sc returns to supervisor mode for privilege test recovery */
    mtspr 272, 3
    mfsrr1 3
    LI32 4, MSR_PR
    andc 3, 3, 4
    mtsrr1 3
    mfspr 3, 272
    rfi

.section .text, "ax"
.globl _start
_start:
    LI32 20, EXC_CODE

    /* DBAT0: 0x00F0_0000 (128 KiB, WIMG=0101 CI+G, RW, Vs=1) */
    LI32 3, 0x00F00002; mtspr 536, 3
    LI32 3, 0x00F0002A; mtspr 537, 3
    /* DBAT1: 0x0000_0000 (256 MiB, WIMG=0011 WB, RW, Vs=1, Vp=1) */
    LI32 3, 0x00001FFF; mtspr 538, 3
    LI32 3, 0x0000001A; mtspr 539, 3
    /* DBAT2: 0x4000_0000 -> PA 0x0000_0000 (256 MiB, WIMG=1010 WT, RW, Vs=1) */
    LI32 3, 0x40001FFE; mtspr 540, 3
    LI32 3, 0x00000042; mtspr 541, 3
    /* DBAT3: 0x5000_0000 -> PA 0x0000_0000 (256 MiB, WIMG=0101 CI+G, RW, Vs=1) */
    LI32 3, 0x50001FFE; mtspr 542, 3
    LI32 3, 0x0000002A; mtspr 543, 3

    /* IBAT0: 0x0000_0000 (256 MiB, WIMG=0001, RX, Vs=1, Vp=1) */
    LI32 3, 0x00001FFF; mtspr 528, 3
    LI32 3, 0x0000000A; mtspr 529, 3
    /* IBAT1: 0xF000_0000 (256 MiB, WIMG=0001, RX, Vs=1) */
    LI32 3, 0xF0001FFE; mtspr 530, 3
    LI32 3, 0xF000000A; mtspr 531, 3

    /* Enable IR=DR=1, IP=1 */
    LI32 3, (MSR_IP | MSR_IR | MSR_DR)
    mtmsr 3
    isync

    /* Test 1: dcbz with DCE=0 raises 0x0600 */
    LI32 10, ARENA
    LI32 4, 0x11112222
    stw  4, 0(10)
    CLR_EXC
    dcbz 0, 10
    lwz  3, 0(20)
    cmpwi 3, 0x0600
    bne  fail_1
    lwz  3, 0(10)
    LI32 4, 0x11112222
    cmpw 3, 4
    bne  fail_1

    /* Flash-invalidate and enable ICE + DCE */
    SET_HID0 (HID0_ICE | HID0_DCE | HID0_ICFI | HID0_DCFI)
    SET_HID0 (HID0_ICE | HID0_DCE)

    /* Test 2: WB store stays in cache (CI alias still sees old RAM until dcbst) */
    LI32 10, ARENA + 0x100
    LI32 11, CI_ALIAS + 0x100
    LI32 4, 0xAABBCCDD
    stw  4, 0(10)            /* fills line, writes dirty 0xAABBCCDD */
    lwz  3, 0(11)            /* CI read bypasses D-cache -> sees 0x00000000 in RAM */
    cmpwi 3, 0
    bne  fail_2
    /* dcbst pushes dirty line to RAM and keeps line valid */
    dcbst 0, 10
    sync
    lwz  3, 0(11)            /* CI read now sees 0xAABBCCDD */
    LI32 4, 0xAABBCCDD
    cmpw 3, 4
    bne  fail_2
    /* dcbf flushes and invalidates; overwrite via CI alias then reload sees new RAM value */
    LI32 4, 0x55667788
    stw  4, 0(10)
    dcbf 0, 10
    sync
    lwz  3, 0(11)
    cmpw 3, 4
    bne  fail_2
    LI32 4, 0x99887766
    stw  4, 0(11)            /* write straight to RAM via CI alias */
    lwz  3, 0(10)            /* must miss (dcbf invalidated) and fetch 0x99887766 */
    cmpw 3, 4
    bne  fail_2

    /* Test 3: dcbi discards dirty line without writing back */
    LI32 10, ARENA + 0x140
    LI32 11, CI_ALIAS + 0x140
    LI32 4, 0x12345678
    stw  4, 0(11)            /* RAM = 0x12345678 */
    lwz  3, 0(10)            /* pull into cache */
    LI32 4, 0xBAD0BEEF
    stw  4, 0(10)            /* dirty in cache */
    dcbi 0, 10               /* discard without WB */
    sync
    lwz  3, 0(11)            /* RAM must still be 0x12345678 */
    LI32 4, 0x12345678
    cmpw 3, 4
    bne  fail_3
    lwz  3, 0(10)            /* reload sees 0x12345678 */
    cmpw 3, 4
    bne  fail_3

    /* Test 4: 5-way thrash on same set (stride 4 KiB = 128 sets * 32B) verifies WB dirty eviction */
    LI32 10, ARENA + 0x200
    LI32 11, CI_ALIAS + 0x200
    li   9, 0
4:  li   8, 0x1000
    mullw 8, 8, 9
    add  7, 10, 8
    LI32 4, 0xCAFE0000
    or   4, 4, 9
    stw  4, 0(7)
    addi 9, 9, 1
    cmpwi 9, 6
    blt  4b
    /* Read back all 6 via cached alias (causes more evictions) and verify exact values */
    li   9, 0
5:  li   8, 0x1000
    mullw 8, 8, 9
    add  7, 10, 8
    lwz  3, 0(7)
    LI32 4, 0xCAFE0000
    or   4, 4, 9
    cmpw 3, 4
    bne  fail_4
    addi 9, 9, 1
    cmpwi 9, 6
    blt  5b

    /* Test 5: W=1 write-through alias writes immediately to RAM */
    LI32 10, ARENA + 0x300
    LI32 11, CI_ALIAS + 0x300
    LI32 12, WT_ALIAS + 0x300
    LI32 4, 0x0F1E2D3C
    stw  4, 0(12)            /* WT miss -> no-WA straight to RAM */
    lwz  3, 0(11)
    cmpw 3, 4
    bne  fail_5
    /* Now load into cache via WT alias, then WT store hit updates RAM immediately */
    lwz  3, 0(12)
    LI32 4, 0x3C2D1E0F
    stw  4, 0(12)
    lwz  3, 0(11)
    cmpw 3, 4
    bne  fail_5
    lwz  3, 0(12)
    cmpw 3, 4
    bne  fail_5

    /* Test 6: dcbz hit, miss, dirty eviction, and 0x0600 on W=1, I=1, DLOCK=1 */
    LI32 10, ARENA + 0x400
    LI32 11, CI_ALIAS + 0x400
    LI32 12, WT_ALIAS + 0x400
    LI32 4, 0xDEADBEEF
    stw  4, 0(10)
    stw  4, 28(10)
    dcbz 0, 10               /* hit: clears all 32B */
    lwz  3, 0(10);  cmpwi 3, 0; bne fail_6
    lwz  3, 28(10); cmpwi 3, 0; bne fail_6
    dcbf 0, 10
    sync
    lwz  3, 0(11);  cmpwi 3, 0; bne fail_6
    /* dcbz miss */
    LI32 10, ARENA + 0x440
    LI32 11, CI_ALIAS + 0x440
    LI32 4, 0x44445555
    stw  4, 0(11)
    dcbz 0, 10               /* allocates & zeros without bus read */
    lwz  3, 0(10); cmpwi 3, 0; bne fail_6
    dcbf 0, 10
    sync
    lwz  3, 0(11); cmpwi 3, 0; bne fail_6
    /* dcbz on W=1 raises 0x0600 */
    CLR_EXC
    dcbz 0, 12
    lwz  3, 0(20); cmpwi 3, 0x0600; bne fail_6
    /* dcbz on I=1 raises 0x0600 */
    CLR_EXC
    dcbz 0, 11
    lwz  3, 0(20); cmpwi 3, 0x0600; bne fail_6
    /* dcbz with DLOCK=1 raises 0x0600 */
    SET_HID0 (HID0_ICE | HID0_DCE | HID0_DLOCK)
    CLR_EXC
    dcbz 0, 10
    lwz  3, 0(20); cmpwi 3, 0x0600; bne fail_6
    /* DLOCK=1 miss bypasses cache */
    LI32 10, ARENA + 0x480
    LI32 11, CI_ALIAS + 0x480
    LI32 4, 0x77778888
    stw  4, 0(10)            /* miss under DLOCK -> straight to RAM */
    lwz  3, 0(11)
    cmpw 3, 4
    bne  fail_6
    SET_HID0 (HID0_ICE | HID0_DCE)

    /* Test 7: Self-modifying code (stw + dcbst + sync + icbi + isync) */
    LI32 10, CODE_BUF
    LI32 4, 0x38600011       /* li r3, 0x11 */
    stw  4, 0(10)
    LI32 4, 0x4E800020       /* blr */
    stw  4, 4(10)
    dcbst 0, 10
    sync
    icbi 0, 10
    isync
    mtlr 10
    blrl
    cmpwi 3, 0x11
    bne  fail_7
    /* Patch to li r3, 0x2A */
    LI32 4, 0x3860002A
    stw  4, 0(10)
    dcbst 0, 10
    sync
    icbi 0, 10
    isync
    mtlr 10
    blrl
    cmpwi 3, 0x2A
    bne  fail_7

    /* Test 8: ILOCK=1 serves miss without allocating in I-cache */
    SET_HID0 (HID0_ICE | HID0_DCE | HID0_ILOCK)
    LI32 4, 0x38600033       /* li r3, 0x33 */
    LI32 10, CODE_BUF + 0x40
    stw  4, 0(10)
    LI32 4, 0x4E800020       /* blr */
    stw  4, 4(10)
    dcbst 0, 10
    sync
    mtlr 10
    blrl
    cmpwi 3, 0x33
    bne  fail_8
    /* Patch to 0x44 with NO icbi: since ILOCK prevented fill, unlock must fetch 0x44 */
    LI32 4, 0x38600044
    stw  4, 0(10)
    dcbst 0, 10
    sync
    SET_HID0 (HID0_ICE | HID0_DCE)
    isync
    mtlr 10
    blrl
    cmpwi 3, 0x44
    bne  fail_8

    /* Test 9: dcbi in user mode (MSR[PR]=1) raises privilege 0x0700 */
    LI32 10, ARENA + 0x500
    CLR_EXC
    LI32 3, (MSR_IP | MSR_IR | MSR_DR | MSR_PR)
    mtmsr 3
    isync
    dcbi 0, 10
    sc
    lwz  3, 0(20)
    cmpwi 3, 0x0700
    bne  fail_9

    /* Test 10: HID0[DCFI] discards dirty line without writing back */
    LI32 10, ARENA + 0x540
    LI32 11, CI_ALIAS + 0x540
    LI32 4, 0x13579BDF
    stw  4, 0(10)            /* dirty in D-cache */
    LI32 5, 0x2468ACE0
    stw  5, 0(11)            /* overwrite RAM directly via CI alias */
    lwz  3, 0(10)            /* still hits dirty line */
    cmpw 3, 4
    bne  fail_10
    SET_HID0 (HID0_ICE | HID0_DCE | HID0_DCFI)
    SET_HID0 (HID0_ICE | HID0_DCE)
    lwz  3, 0(10)            /* must miss and reload RAM value */
    cmpw 3, 5
    bne  fail_10

    /* Success! */
    LI32 3, MAILBOX
    LI32 4, 0x600DCAFE
    stw  4, 0(3)
1:  b    1b

fail_1: FAIL 0xC001
fail_2: FAIL 0xC002
fail_3: FAIL 0xC003
fail_4: FAIL 0xC004
fail_5: FAIL 0xC005
fail_6: FAIL 0xC006
fail_7: FAIL 0xC007
fail_8: FAIL 0xC008
fail_9: FAIL 0xC009
fail_10: FAIL 0xC00A
