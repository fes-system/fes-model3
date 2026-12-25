# SPDX-License-Identifier: GPL-3.0-or-later
# Directed PowerPC 603e checkstop test (MPC603EUM Table 4-11):
# Take one MCP with EMCP=1, ME=1 -> 0x0200 (which clears MSR[ME]).
# Inside the 0x0200 handler, fire a second MCP while ME=0 -> CKSTP_OUT.

.set MAILBOX,     0x00F00000
.set MAILBOX_CMD, 0x00F00004
.set MSR_ME,      0x00001000
.set MSR_IP,      0x00000040
.set HID0_EMCP,   0x80000000
.set SPR_HID0,    1008

.macro LI32 reg, val
    lis \reg, (\val)@h
    ori \reg, \reg, (\val)@l
.endm

.section .vec_hi, "ax"
.org 0x100
    LI32 3, _start
    mtlr 3
    blr

.org 0x200
    # MSR[ME] was cleared automatically on MCP entry.
    # Pulse mcp_n a second time without re-enabling ME -> must assert checkstop!
    LI32 3, MAILBOX_CMD
    li   4, 4
    stw  4, 0(3)
    nop
    nop
    nop
    nop
    nop
    # If we ever leave this handler, signal failure.
    LI32 3, MAILBOX
    LI32 4, 0xDEAD0001
    stw  4, 0(3)
1:  b    1b

.section .text, "ax"
.globl _start
_start:
    li   3, (MSR_ME | MSR_IP)
    mtmsr 3
    isync
    LI32 3, HID0_EMCP
    mtspr SPR_HID0, 3
    isync
    LI32 3, MAILBOX_CMD
    li   4, 4
    stw  4, 0(3)
    nop
    nop
    nop
    nop
    LI32 3, MAILBOX
    LI32 4, 0xDEAD0002
    stw  4, 0(3)
1:  b    1b
