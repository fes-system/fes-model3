/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Startup for freestanding C torture test (torture.c) with MMU + I/D caches enabled. */
.section .vec_hi, "ax"
.org 0x100
    lis  3, _start@h
    ori  3, 3, _start@l
    mtlr 3
    blr

.org 0x500
    mtspr 272, 3
    mtspr 273, 4
    /* Temporarily clear HID0[DCE] in real mode so MMIO mailbox write bypasses D-cache. */
    mfspr 3, 1008
    mtspr 274, 3
    li   4, 0x4000
    andc 3, 3, 4
    mtspr 1008, 3
    sync
    isync
    lis  3, 0x00008000@h
    ori  3, 3, 0x00008000@l
    stmw 0, 0(3)
    mfcr 4
    stw  4, 128(3)
    mfspr 4, 1
    stw  4, 132(3)
    mfspr 4, 8
    stw  4, 136(3)
    mfspr 4, 9
    stw  4, 140(3)
    lis  3, 0x00F00004@h
    ori  3, 3, 0x00F00004@l
    li   4, 0
    stw  4, 0(3)
    lis  3, 0x00008000@h
    ori  3, 3, 0x00008000@l
    lwz  4, 140(3)
    mtspr 9, 4
    lwz  4, 136(3)
    mtspr 8, 4
    lwz  4, 132(3)
    mtspr 1, 4
    lwz  4, 128(3)
    mtcrf 0xFF, 4
    lwz  0, 0(3)
    lwz  1, 4(3)
    lmw  5, 20(3)
    mfspr 3, 274
    mtspr 1008, 3
    sync
    isync
    mfspr 4, 273
    mfspr 3, 272
    rfi

.section .text.boot, "ax"
.globl _start
_start:
    lis  1, 0x0000FF00@h
    ori  1, 1, 0x0000FF00@l

    /* DBAT0: 0x00F0_0000 (128 KiB, WIMG=0101 CI+G, RW, Vs=1) */
    lis  3, 0x00F00002@h
    ori  3, 3, 0x00F00002@l
    mtspr 536, 3
    lis  3, 0x00F0002A@h
    ori  3, 3, 0x00F0002A@l
    mtspr 537, 3

    /* DBAT1: 0x0000_0000 (256 MiB, WIMG=0011 WB cacheable, RW, Vs=1) */
    lis  3, 0x00001FFE@h
    ori  3, 3, 0x00001FFE@l
    mtspr 538, 3
    lis  3, 0x0000001A@h
    ori  3, 3, 0x0000001A@l
    mtspr 539, 3

    /* IBAT0: 0x0000_0000 (256 MiB, WIMG=0001 cacheable, RX, Vs=1) */
    lis  3, 0x00001FFE@h
    ori  3, 3, 0x00001FFE@l
    mtspr 528, 3
    lis  3, 0x0000000A@h
    ori  3, 3, 0x0000000A@l
    mtspr 529, 3

    /* IBAT1: 0xF000_0000 (256 MiB, covers 0xFFF0_0000 vectors, Vs=1) */
    lis  3, 0xF0001FFE@h
    ori  3, 3, 0xF0001FFE@l
    mtspr 530, 3
    lis  3, 0xF000000A@h
    ori  3, 3, 0xF000000A@l
    mtspr 531, 3

    /* Flash-invalidate and enable both I-cache and D-cache (HID0=0xCC00 -> 0xC000) */
    li   3, 0x0000CC00@l
    mtspr 1008, 3
    sync
    isync
    li   3, 0x0000C000@l
    mtspr 1008, 3
    sync
    isync

    /* Enable MSR[EE]=1, MSR[IP]=1, MSR[IR]=1, MSR[DR]=1 */
    lis  3, 0x00008070@h
    ori  3, 3, 0x00008070@l
    mtmsr 3
    isync
    bl   torture_main
    lis  4, 0x00F00000@h
    ori  4, 4, 0x00F00000@l
    stw  3, 0(4)
1:  b    1b
