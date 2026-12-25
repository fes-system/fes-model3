# SPDX-License-Identifier: GPL-3.0-or-later
# Entry stub for hard-float fptorture.c: enables MSR[FP]=1, sets stack, runs
# torture_main(), writes checksum to MAILBOX (0x00F00000), and spins.

.set MAILBOX, 0x00F00000
.set STACK,   0x0002FFF0
.set MSR_EE,  0x00008000
.set MSR_IP,  0x00000040
.set MSR_FP,  0x00002000

.section .vec_hi, "ax"
.org 0x100
    lis  3, _start@h
    ori  3, 3, _start@l
    mtlr 3
    blr

.org 0x500
    mtspr 272, 3
    mtspr 273, 4
    lis  3, (MAILBOX + 4)@h
    ori  3, 3, (MAILBOX + 4)@l
    li   4, 0
    stw  4, 0(3)
    mfspr 4, 273
    mfspr 3, 272
    rfi

.section .text, "ax"
.globl _start
_start:
    mfmsr 3
    ori  3, 3, (MSR_FP | MSR_EE | MSR_IP)
    mtmsr 3
    isync
    lis  1, STACK@h
    ori  1, 1, STACK@l
    bl   torture_main
    lis  4, MAILBOX@h
    ori  4, 4, MAILBOX@l
    stw  3, 0(4)
1:  b    1b
