/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Minimal startup for freestanding C torture test (torture.c). */
.section .vec_hi, "ax"
.org 0x100
    lis  3, _start@h
    ori  3, 3, _start@l
    mtlr 3
    blr

.org 0x500
    /* Minimal external IRQ handler: save r3..r12, CR, XER, LR, CTR; ack IRQ; rfi */
    mtspr 272, 3
    mtspr 273, 4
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
    mfspr 4, 273
    mfspr 3, 272
    rfi

.section .text.boot, "ax"
.globl _start
_start:
    lis  1, 0x0000FF00@h
    ori  1, 1, 0x0000FF00@l
    /* Enable MSR[EE]=1, MSR[IP]=1 */
    lis  3, 0x00008040@h
    ori  3, 3, 0x00008040@l
    mtmsr 3
    isync
    bl   torture_main
    lis  4, 0x00F00000@h
    ori  4, 4, 0x00F00000@l
    stw  3, 0(4)
1:  b    1b
