#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Generate PowerPC 603e integer random instruction tests using Unicorn.

Uses Unicorn's UC_CPU_PPC32_603E_V4_1 model as an independent oracle.
Each test loads deterministic random/corner values into r0..r31, CR, XER, LR,
and CTR, executes one integer instruction inside a scratch slot, and stores
all GPRs, CR, XER, LR, CTR, and the touched arena slice. Both Unicorn and the
Verilator RTL run the exact same binary image.

Output format (big-endian):
  Header: magic='P603', version=1, ntests, out_stride
  Tests execute from reset at 0xFFF0_0100 and write results starting at OUT.
"""
import argparse
import os
import random
import struct
import sys

from unicorn import (
    Uc,
    UC_ARCH_PPC,
    UC_MODE_PPC32,
    UC_MODE_BIG_ENDIAN,
    UC_PROT_ALL,
)
from unicorn.ppc_const import UC_CPU_PPC32_603E_V4_1, UC_PPC_REG_PC, UC_PPC_REG_MSR

# Memory layout (matches sim_main.cpp)
CODE_BASE   = 0x00010000
CODE_SIZE   = 0x00080000
VEC_HI_BASE = 0xFFF00000
VEC_HI_SIZE = 0x00010000
DESC_BASE   = 0x00100000
ARENA_BASE  = 0x00800000
ARENA_SIZE  = 0x00004000
OUT_BASE    = 0x00A00000
IRQ_STACK   = 0x00008000
MAILBOX     = 0x00F00000
SLOT_ADDR   = CODE_BASE + 0x800
BR_SLOT     = CODE_BASE + 0x820
BR_TAKEN    = CODE_BASE + 0x82C

# Record written per test: 32 GPRs (128B) + CR (4) + XER (4) + LR (4) + CTR (4) +
# FNV-1a over the 256-byte arena window around ea (4B) = 148 bytes.
OUT_STRIDE = 148  # 32*4 + 4(cr) + 4(xer) + 4(lr) + 4(ctr) + 4(mem_fnv)

CORNERS = [
    0x00000000, 0x00000001, 0x00000002, 0x0000001F,
    0x00000020, 0x00000021, 0x0000003F, 0x00007FFF,
    0x00008000, 0x0000FFFF, 0x00010000, 0x7FFFFFFE,
    0x7FFFFFFF, 0x80000000, 0x80000001, 0xFFFFFFFE,
    0xFFFFFFFF,
]

# --- PPC instruction encoders (big-endian 32-bit) ---
def _d(op, rd, ra, simm):
    return ((op & 63) << 26) | ((rd & 31) << 21) | ((ra & 31) << 16) | (simm & 0xFFFF)

def _x(op, rd, ra, rb, xo, rc=0):
    return ((op & 63) << 26) | ((rd & 31) << 21) | ((ra & 31) << 16) | ((rb & 31) << 11) | ((xo & 1023) << 1) | (rc & 1)

def _xo(op, rd, ra, rb, xo, oe=0, rc=0):
    return ((op & 63) << 26) | ((rd & 31) << 21) | ((ra & 31) << 16) | ((rb & 31) << 11) | ((oe & 1) << 10) | ((xo & 511) << 1) | (rc & 1)

def _m(op, rs, ra, sh_rb, mb, me, rc=0):
    return ((op & 63) << 26) | ((rs & 31) << 21) | ((ra & 31) << 16) | ((sh_rb & 31) << 11) | ((mb & 31) << 6) | ((me & 31) << 1) | (rc & 1)

def _b(op, bo, bi, bd, aa=0, lk=0):
    return ((op & 63) << 26) | ((bo & 31) << 21) | ((bi & 31) << 16) | (bd & 0xFFFC) | ((aa & 1) << 1) | (lk & 1)

def _i(li, aa=0, lk=0):
    return (18 << 26) | (li & 0x03FFFFFC) | ((aa & 1) << 1) | (lk & 1)

def _xl(bo, bi, bb, xo, lk=0):
    return (19 << 26) | ((bo & 31) << 21) | ((bi & 31) << 16) | ((bb & 31) << 11) | ((xo & 1023) << 1) | (lk & 1)

def _spr_enc(spr):
    return ((spr & 0x1F) << 5) | ((spr >> 5) & 0x1F)

def _mfspr(rd, spr):
    return _x(31, rd, _spr_enc(spr) >> 5, _spr_enc(spr) & 31, 339)

def _mtspr(spr, rs):
    return _x(31, rs, _spr_enc(spr) >> 5, _spr_enc(spr) & 31, 467)

def _mtcrf(crm, rs):
    return (31 << 26) | ((rs & 31) << 21) | ((crm & 0xFF) << 12) | (144 << 1)

def _mfcr(rd):
    return _x(31, rd, 0, 0, 19)

def _li(rd, val):
    return _d(14, rd, 0, val)

def _lis(rd, val):
    return _d(15, rd, 0, val)

def _ori(ra, rs, uimm):
    return _d(24, rs, ra, uimm)

def _load32(rd, val):
    hi = (val >> 16) & 0xFFFF
    lo = val & 0xFFFF
    if hi == 0 and (lo & 0x8000) == 0:
        return [_li(rd, lo)]
    if lo == 0:
        return [_lis(rd, hi)]
    return [_lis(rd, hi), _ori(rd, rd, lo)]

def asm(words):
    return b"".join(struct.pack(">I", w & 0xFFFFFFFF) for w in words)

# Registers reserved by the test runner:
#   r1 = IRQ stack / runner scratch, r2 = DESC ptr, r3 = OUT ptr, r4 = count,
#   r5 = ARENA ptr, r6..r8 = runner scratch.
# Instructions operate mostly on r9..r31 (all initialized deterministically per test).
# After executing the instruction, ALL r0..r31 + CR + XER + LR + CTR are saved.
#
# For branches (b/bc/bclr/bcctr), we test them using a 2-slot trampoline so
# trampoline so fall-through writes r10=0x1111 and taken branch writes r10=0x2222,
# recording exact LR, CTR, and r10!

def build_runner_code():
    """Build the PPC assembly that runs descriptors from DESC_BASE into OUT_BASE.

    Descriptor format (12 words = 48 bytes each):
      [0] inst       : 32-bit instruction word (0 = branch test encoded via kind)
      [1] kind       : 0=normal single inst, 1=branch (uses next-PC/target trampolines),
                       2=lwarx/stwcx sequence (word [0]=addr_reg_val, [2]=hit flag)
      [2] r_seed     : PRNG seed for r9..r31
      [3] val_a      : override for r12 (or base addr for LSU)
      [4] val_b      : override for r13 (or index for LSU)
      [5] val_s      : override for r14
      [6] cr_init    : initial CR
      [7] xer_init   : initial XER
      [8] lr_init    : initial LR
      [9] ctr_init   : initial CTR
      [10] mem_off   : offset into ARENA (0..ARENA_SIZE-512) for LSU mem hash (0xFFFFFFFF=none)
      [11] mask_flags: bit0=mask r11 (div undef), bit1=mask CR0[LT,GT,EQ] (mulhw./divw undef)
    """
    # Place slot at fixed address SLOT_ADDR (CODE_BASE + 0x800) so branches can target BR_TAKEN
    # and we self-modify the single instruction at SLOT_ADDR followed by isync.

    # --- High reset stub at VEC_HI_BASE + 0x100 ---
    reset_stub = _load32(2, CODE_BASE) + [_mtspr(8, 2), _xl(20, 0, 0, 16, 0)] # blr -> CODE_BASE

    # --- External interrupt handler at VEC_HI_BASE + 0x500 ---
    # Saves r0..r31, CR, XER, LR, CTR to IRQ_STACK, clears mailbox IRQ ack, restores, rfi.
    # Stash r2 into SPRG0, r3 into SPRG1, r4 into SPRG2.
    irq = []
    irq += [_mtspr(272, 2), _mtspr(273, 3), _mtspr(274, 4)]
    irq += _load32(2, IRQ_STACK)
    irq += [_d(47, 0, 2, 0)]            # stmw r0, 0(r2)   (saves r0..r31; r2..r4 saved via SPRG)
    irq += [_mfcr(3), _d(36, 3, 2, 128)]
    irq += [_mfspr(3, 1), _d(36, 3, 2, 132)]
    irq += [_mfspr(3, 8), _d(36, 3, 2, 136)]
    irq += [_mfspr(3, 9), _d(36, 3, 2, 140)]
    # Clear external IRQ in testbench via write to MAILBOX + 4
    irq += _load32(3, MAILBOX + 4) + [_li(4, 0), _d(36, 4, 3, 0)]
    # Restore CR, XER, LR, CTR
    irq += [_d(32, 3, 2, 140), _mtspr(9, 3)]
    irq += [_d(32, 3, 2, 136), _mtspr(8, 3)]
    irq += [_d(32, 3, 2, 132), _mtspr(1, 3)]
    irq += [_d(32, 3, 2, 128), _mtcrf(0xFF, 3)]
    # Restore GPRs (r0, r1, r5..r31 via loop/loads, then r2..r4 from SPRG)
    irq += [_d(32, 0, 2, 0), _d(32, 1, 2, 4)]
    irq += [_d(46, 5, 2, 20)]           # lmw r5, 20(r2)
    irq += [_mfspr(4, 274), _mfspr(3, 273), _mfspr(2, 272)]
    irq += [_xl(0, 0, 0, 50, 0)]        # rfi

    # --- Main runner at CODE_BASE ---
    # Keep state in SPRG0=desc_ptr, SPRG1=out_ptr, SPRG2=remaining, SPRG3=temp_r15_save?
    # Simpler: put runner state in low RAM scratch at 0x0000_8200 so GPRs r0..r31 are free during test!
    STATE = 0x00008200
    # STATE+0: desc_ptr, +4: out_ptr, +8: count, +12: slot_addr, +16: mask_flags, +20: mem_off
    # STATE+24: save_r3..etc
    # We'll use a clean label-based mini-assembler!
    labels = {}
    code = []
    fixups = []

    def label(name):
        labels[name] = len(code)

    def emit(w):
        code.append(w & 0xFFFFFFFF)

    def emit_all(ws):
        for w in ws:
            emit(w)

    def branch_to(name, bo=20, bi=0, lk=0, op=18):
        fixups.append((len(code), name, op, bo, bi, lk))
        emit(0)

    # Init state
    emit_all(_load32(2, STATE))
    emit_all(_load32(3, DESC_BASE))
    emit(_d(36, 3, 2, 0))          # desc_ptr
    emit_all(_load32(3, OUT_BASE))
    emit(_d(36, 3, 2, 4))          # out_ptr
    emit_all(_load32(3, 0x12345678)) # patched with ntests at index PATCH_NTESTS
    labels["PATCH_NTESTS"] = len(code) - 1
    # Ensure exact 2-word load for patching:
    code.pop(); code.pop()
    emit(_lis(3, 0)); labels["NTESTS_HI"] = len(code) - 1
    emit(_ori(3, 3, 0)); labels["NTESTS_LO"] = len(code) - 1
    emit(_d(36, 3, 2, 8))          # count
    # Enable external interrupts (MSR[EE]=1, MSR[IP]=1)
    emit_all(_load32(3, 0x00008040))
    emit(_x(31, 3, 0, 0, 146))     # mtmsr r3
    emit(_xl(0, 0, 0, 150, 0))     # isync

    label("loop")
    emit_all(_load32(2, STATE))
    emit(_d(32, 4, 2, 8))          # r4 = count
    emit(_d(10, 0, 4, 0))          # cmpli cr0, r4, 0
    branch_to("done", bo=12, bi=2, op=16) # beq done

    emit(_d(32, 3, 2, 0))          # r3 = desc_ptr
    emit(_d(32, 5, 3, 0))          # r5 = inst
    emit(_d(32, 6, 3, 4))          # r6 = kind
    emit(_d(32, 7, 3, 40))         # r7 = mem_off
    emit(_d(36, 7, 2, 20))         # save mem_off
    emit(_d(32, 7, 3, 44))         # r7 = mask_flags
    emit(_d(36, 7, 2, 16))         # save mask_flags

    # Seed r15..r31 with xorshift32 from desc[2]
    emit(_d(32, 8, 3, 8))          # r8 = seed
    for r in range(15, 32):
        # x ^= x << 13; x ^= x >> 17; x ^= x << 5
        emit(_m(21, 8, 9, 13, 0, 18))   # slwi r9, r8, 13
        emit(_x(31, 8, 8, 9, 316))      # xor r8, r8, r9
        emit(_m(21, 8, 9, 15, 17, 31))  # srwi r9, r8, 17
        emit(_x(31, 8, 8, 9, 316))      # xor r8, r8, r9
        emit(_m(21, 8, 9, 5, 0, 26))    # slwi r9, r8, 5
        emit(_x(31, 8, 8, 9, 316))      # xor r8, r8, r9
        emit(_x(31, 8, r, 8, 444))      # mr r, r8

    # Also clear r9, r10, r11, r0 to deterministic values from seed
    emit(_li(9, 0x1111))
    emit(_li(10, 0x2222))
    emit(_li(11, 0x3333))
    emit(_li(0, 0x4444))

    # Load explicit overrides into r12, r13, r14
    emit(_d(32, 12, 3, 12))
    emit(_d(32, 13, 3, 16))
    emit(_d(32, 14, 3, 20))

    # Load CR, XER, LR, CTR
    emit(_d(32, 7, 3, 24)); emit(_mtcrf(0xFF, 7))
    emit(_d(32, 7, 3, 28)); emit(_mtspr(1, 7))
    emit(_d(32, 7, 3, 32)); emit(_mtspr(8, 7))
    emit(_d(32, 7, 3, 36)); emit(_mtspr(9, 7))

    # Check kind: 0 = normal single instruction, 1 = branch test
    emit(_d(10, 0, 6, 1))
    branch_to("do_branch", bo=12, bi=2, op=16)

    # Normal: patch SLOT_ADDR with r5 (inst), isync, branch to SLOT_ADDR (which returns via b after_slot)
    emit_all(_load32(6, SLOT_ADDR))
    emit(_d(36, 5, 6, 0))          # stw r5, 0(r6)
    emit(_x(31, 0, 6, 0, 982))     # icbi 0, r6
    emit(_xl(0, 0, 0, 150, 0))     # isync
    # Also set r6, r7, r8, r1 to deterministic values before the test instruction
    emit_all(_load32(6, 0x5A5A1234))
    emit_all(_load32(7, 0xA5A54321))
    emit_all(_load32(8, 0x13579BDF))
    emit_all(_load32(1, 0x2468ACE0))
    # Clear r2..r5 only? No, keep r2..r5 clean too by putting STATE addr back after!
    emit_all(_load32(2, ARENA_BASE))
    emit(_li(3, 0x77))
    emit(_li(4, -5))
    emit(_li(5, 0x0F0F))
    # _load32 uses li/lis/ori which preserve CR, XER, LR, and CTR.
    # Jump to SLOT_ADDR
    branch_to("slot_entry", op=18)

    label("after_inst")
    # Save ALL GPRs (r0..r31), CR, XER, LR, CTR into out_ptr.
    # Keep SPRG0..2 exclusively for the IRQ handler so random interrupts cannot
    # clobber saved r2/r3 here: stash r2 in SPRG3 and r3 at absolute addr 0x0000_7FF0
    # (using rA=0 literal base, valid because 0x7FF0 fits in signed 16-bit disp).
    emit(_mtspr(275, 2))            # SPRG3 = real r2
    emit(_d(36, 3, 0, 0x7FF0))      # [0x7FF0] = real r3
    emit_all(_load32(2, STATE))
    emit(_d(32, 2, 2, 4))           # r2 = out_ptr
    emit(_d(47, 0, 2, 0))           # stmw r0, 0(r2)
    emit(_mfspr(3, 275)); emit(_d(36, 3, 2, 8))   # real r2
    emit(_d(32, 3, 0, 0x7FF0)); emit(_d(36, 3, 2, 12)) # real r3
    emit(_mfcr(3));       emit(_d(36, 3, 2, 128))
    emit(_mfspr(3, 1))
    emit_all(_load32(4, 0xE000007F)) # XER bits 3..24 are reserved (MPCFPE32B Table 2-3)
    emit(_x(31, 3, 3, 4, 28))
    emit(_d(36, 3, 2, 132))
    emit(_mfspr(3, 8));   emit(_d(36, 3, 2, 136))
    emit(_mfspr(3, 9));   emit(_d(36, 3, 2, 140))

    # Apply architectural undefined-result masks
    emit_all(_load32(4, STATE))
    emit(_d(32, 5, 4, 16))         # r5 = mask_flags
    emit(_d(28, 5, 6, 1))          # andi. r6, r5, 1 (mask r11)
    branch_to("no_mask_r11", bo=12, bi=2, op=16)
    emit(_li(6, 0))
    emit(_d(36, 6, 2, 11 * 4))
    label("no_mask_r11")
    emit(_d(28, 5, 6, 2))          # andi. r6, r5, 2 (mask CR0[LT,GT,EQ])
    branch_to("no_mask_cr0", bo=12, bi=2, op=16)
    emit(_d(32, 6, 2, 128))
    emit(_m(21, 6, 6, 0, 3, 31))    # clear top 3 bits (keep CR0[SO] and CR1..CR7)
    emit(_d(36, 6, 2, 128))
    label("no_mask_cr0")

    # Compute FNV-1a hash over 256 bytes of ARENA at mem_off (if mem_off != 0xFFFFFFFF)
    emit(_d(32, 5, 4, 20))         # r5 = mem_off
    emit(_d(11, 0, 5, -1))         # cmpi cr0, r5, -1
    emit(_li(6, 0))
    branch_to("save_fnv", bo=12, bi=2, op=16)
    emit_all(_load32(7, ARENA_BASE))
    emit(_xo(31, 7, 7, 5, 266))    # add r7, r7, r5
    emit_all(_load32(6, 0x811C9DC5)) # FNV offset basis
    emit_all(_load32(8, 0x01000193)) # FNV prime
    emit(_li(9, 256))
    emit(_mtspr(9, 9))
    label("fnv_loop")
    emit(_d(34, 10, 7, 0))         # lbz r10, 0(r7)
    emit(_x(31, 6, 6, 10, 316))    # xor r6, r6, r10
    emit(_xo(31, 6, 6, 8, 235))    # mullw r6, r6, r8
    emit(_d(14, 7, 7, 1))          # addi r7, r7, 1
    branch_to("fnv_loop", bo=16, bi=0, op=16) # bdnz
    # Reset touched 256B arena back to deterministic pattern so tests are independent
    emit_all(_load32(7, ARENA_BASE))
    emit(_xo(31, 7, 7, 5, 266))
    emit(_li(9, 64))
    emit(_mtspr(9, 9))
    emit_all(_load32(10, 0xA55A3CC3))
    label("clr_loop")
    emit(_d(36, 10, 7, 0))
    emit(_d(14, 7, 7, 4))
    branch_to("clr_loop", bo=16, bi=0, op=16)

    label("save_fnv")
    emit(_d(36, 6, 2, 144))

    # Advance desc_ptr (+48), out_ptr (+OUT_STRIDE), count (-1)
    emit_all(_load32(4, STATE))
    emit(_d(32, 3, 4, 0))
    emit(_d(14, 3, 3, 48))
    emit(_d(36, 3, 4, 0))
    emit(_d(32, 3, 4, 4))
    emit(_d(14, 3, 3, OUT_STRIDE))
    emit(_d(36, 3, 4, 4))
    emit(_d(32, 3, 4, 8))
    emit(_d(14, 3, 3, -1))
    emit(_d(36, 3, 4, 8))
    branch_to("loop")

    # Branch test handler (kind == 1): writes branch into BR_SLOT.
    # For b/bc, offset targets BR_TAKEN (+12B). For bclr/bcctr, LR/CTR point to BR_TAKEN.
    # Fallthrough sets r10=0x1111; taken sets r10=0x2222; both return to after_inst.
    # Note: branch_test preserves exact LR/CTR after the branch!
    label("do_branch")
    emit_all(_load32(6, BR_SLOT))
    emit(_d(36, 5, 6, 0))
    emit(_x(31, 0, 6, 0, 982))     # icbi
    emit(_xl(0, 0, 0, 150, 0))     # isync
    emit(_li(10, 0x0000))
    branch_to("br_slot_entry", op=18)

    label("done")
    emit_all(_load32(2, MAILBOX))
    emit_all(_load32(3, 0x600DCAFE))
    emit(_d(36, 3, 2, 0))
    label("halt")
    branch_to("halt")

    # Pad to SLOT_ADDR = CODE_BASE + 0x200
    slot_idx = (SLOT_ADDR - CODE_BASE) // 4
    assert len(code) <= slot_idx, f"Runner code ({len(code)} words) exceeds slot offset ({slot_idx})"
    while len(code) < slot_idx:
        emit(0x60000000) # nop

    label("slot_entry")
    emit(0x60000000) # overwritten at runtime with test instruction!
    branch_to("after_inst")

    # Pad to BR_SLOT = CODE_BASE + 0x220
    br_slot_idx = (BR_SLOT - CODE_BASE) // 4
    while len(code) < br_slot_idx:
        emit(0x60000000)
    label("br_slot_entry")
    emit(0x60000000)               # +0: overwritten with b/bc/bclr/bcctr
    emit(_li(10, 0x1111))          # +4: fallthrough
    branch_to("after_inst")        # +8: return
    # +12 (BR_TAKEN): taken target
    emit(_li(10, 0x2222))
    branch_to("after_inst")

    # Patch internal branches
    for idx, name, op, bo, bi, lk in fixups:
        target = labels[name]
        off = (target - idx) * 4
        if op == 18:
            code[idx] = _i(off, aa=0, lk=lk)
        else:
            code[idx] = _b(16, bo, bi, off, aa=0, lk=lk)

    return code, labels, reset_stub, irq


def generate_tests(ntests, seed):
    rng = random.Random(seed)
    tests = []

    def rval():
        if rng.random() < 0.35:
            return rng.choice(CORNERS)
        return rng.getrandbits(32)

    def rsimm():
        if rng.random() < 0.3:
            return rng.choice([0, 1, -1, 0x7FFF, -0x8000, 0x1234, -0x1234]) & 0xFFFF
        return rng.getrandbits(16)

    def rreg():
        return rng.randrange(15, 32) # avoid r0..r14 clobbers except explicit r11/r12/r13/r14

    def rop_pair():
        return rval(), rval()

    # Every single integer instruction class (excluding privileged/except/branch which are tested in program.S / separate).
    def make_one(idx):
        # Round-robin first to guarantee full coverage of every op, then random!
        cats = [
            "add", "addc", "adde", "addme", "addze",
            "subf", "subfc", "subfe", "subfme", "subfze",
            "neg", "addi", "addis", "addic", "addic.", "subfic",
            "mulli", "mullw", "mulhw", "mulhwu",
            "divw", "divwu",
            "and", "andc", "or", "orc", "xor", "nand", "nor", "eqv",
            "andi.", "andis.", "ori", "oris", "xori", "xoris",
            "extsb", "extsh", "cntlzw",
            "rlwinm", "rlwimi", "rlwnm",
            "slw", "srw", "sraw", "srawi",
            "cmp", "cmpi", "cmpl", "cmpli",
            "crlog", "mcrf", "mcrxr", "mfcr", "mtcrf",
            "load_d", "load_x", "store_d", "store_x",
            "lmw", "stmw", "lswi", "stswi", "lswx", "stswx", "dcbz",
            "mfspr_u", "mtspr_u", "branch",
        ]
        cat = cats[idx % len(cats)] if idx < len(cats) * 10 else rng.choice(cats)
        kind = 0
        va, vb, vs = rval(), rval(), rval()
        cr = rng.getrandbits(32)
        xer = (rng.getrandbits(3) << 29) | rng.choice([0, 1, 2, 3, 4, 7, 8, 12, 16, 32])
        lr = rng.getrandbits(32)
        ctr = rng.getrandbits(32)
        mem_off = 0xFFFFFFFF
        mask_flags = 0
        rc = rng.getrandbits(1)
        oe = rng.getrandbits(1)
        rd = 11
        ra, rb, rs = 12, 13, 14

        if cat == "add":       inst = _xo(31, rd, ra, rb, 266, oe, rc)
        elif cat == "addc":    inst = _xo(31, rd, ra, rb, 10,  oe, rc)
        elif cat == "adde":    inst = _xo(31, rd, ra, rb, 138, oe, rc)
        elif cat == "addme":   inst = _xo(31, rd, ra, 0,  234, oe, rc)
        elif cat == "addze":   inst = _xo(31, rd, ra, 0,  202, oe, rc)
        elif cat == "subf":    inst = _xo(31, rd, ra, rb, 40,  oe, rc)
        elif cat == "subfc":   inst = _xo(31, rd, ra, rb, 8,   oe, rc)
        elif cat == "subfe":   inst = _xo(31, rd, ra, rb, 136, oe, rc)
        elif cat == "subfme":  inst = _xo(31, rd, ra, 0,  232, oe, rc)
        elif cat == "subfze":  inst = _xo(31, rd, ra, 0,  200, oe, rc)
        elif cat == "neg":     inst = _xo(31, rd, ra, 0,  104, oe, rc)
        elif cat == "addi":    inst = _d(14, rd, 0 if rng.random() < 0.2 else ra, rsimm())
        elif cat == "addis":   inst = _d(15, rd, 0 if rng.random() < 0.2 else ra, rsimm())
        elif cat == "addic":   inst = _d(12, rd, ra, rsimm())
        elif cat == "addic.":  inst = _d(13, rd, ra, rsimm())
        elif cat == "subfic":  inst = _d(8,  rd, ra, rsimm())
        elif cat == "mulli":   inst = _d(7,  rd, ra, rsimm())
        elif cat == "mullw":   inst = _xo(31, rd, ra, rb, 235, oe, rc)
        elif cat == "mulhw":
            inst = _x(31, rd, ra, rb, 75, rc)
            # On 603e MPC603EUM notes CR0[LT,GT,EQ] is undefined when Rc=1 on mulhw/mulhwu.
            # Check in compare step; we mask CR0[0:2] if Rc=1 for safety.
            if rc: mask_flags |= 2
        elif cat == "mulhwu":
            inst = _x(31, rd, ra, rb, 11, rc)
            if rc: mask_flags |= 2
        elif cat == "divw":
            inst = _xo(31, rd, ra, rb, 491, oe, rc)
            if vb == 0 or (va == 0x80000000 and vb == 0xFFFFFFFF):
                mask_flags |= 3
        elif cat == "divwu":
            inst = _xo(31, rd, ra, rb, 459, oe, rc)
            if vb == 0:
                mask_flags |= 3
        elif cat == "and":     inst = _x(31, rs, rd, rb, 28,  rc)
        elif cat == "andc":    inst = _x(31, rs, rd, rb, 60,  rc)
        elif cat == "or":      inst = _x(31, rs, rd, rb, 444, rc)
        elif cat == "orc":     inst = _x(31, rs, rd, rb, 412, rc)
        elif cat == "xor":     inst = _x(31, rs, rd, rb, 316, rc)
        elif cat == "nand":    inst = _x(31, rs, rd, rb, 476, rc)
        elif cat == "nor":     inst = _x(31, rs, rd, rb, 124, rc)
        elif cat == "eqv":     inst = _x(31, rs, rd, rb, 284, rc)
        elif cat == "andi.":   inst = _d(28, rs, rd, rsimm())
        elif cat == "andis.":  inst = _d(29, rs, rd, rsimm())
        elif cat == "ori":     inst = _d(24, rs, rd, rsimm())
        elif cat == "oris":    inst = _d(25, rs, rd, rsimm())
        elif cat == "xori":    inst = _d(26, rs, rd, rsimm())
        elif cat == "xoris":   inst = _d(27, rs, rd, rsimm())
        elif cat == "extsb":   inst = _x(31, rs, rd, 0, 954, rc)
        elif cat == "extsh":   inst = _x(31, rs, rd, 0, 922, rc)
        elif cat == "cntlzw":  inst = _x(31, rs, rd, 0, 26,  rc)
        elif cat == "rlwinm":  inst = _m(21, rs, rd, rng.randrange(32), rng.randrange(32), rng.randrange(32), rc)
        elif cat == "rlwimi":  inst = _m(20, rs, rd, rng.randrange(32), rng.randrange(32), rng.randrange(32), rc)
        elif cat == "rlwnm":   inst = _m(23, rs, rd, rb, rng.randrange(32), rng.randrange(32), rc)
        elif cat == "slw":
            vb = rng.choice([vb, rng.randrange(64), 31, 32, 33, 63])
            inst = _x(31, rs, rd, rb, 24, rc)
        elif cat == "srw":
            vb = rng.choice([vb, rng.randrange(64), 31, 32, 33, 63])
            inst = _x(31, rs, rd, rb, 536, rc)
        elif cat == "sraw":
            vb = rng.choice([vb, rng.randrange(64), 31, 32, 33, 63])
            inst = _x(31, rs, rd, rb, 792, rc)
        elif cat == "srawi":   inst = _x(31, rs, rd, rng.randrange(32), 824, rc)
        elif cat == "cmp":     inst = _x(31, rng.randrange(8) << 2, ra, rb, 0)
        elif cat == "cmpl":    inst = _x(31, rng.randrange(8) << 2, ra, rb, 32)
        elif cat == "cmpi":    inst = _d(11, rng.randrange(8) << 2, ra, rsimm())
        elif cat == "cmpli":   inst = _d(10, rng.randrange(8) << 2, ra, rsimm())
        elif cat == "crlog":
            xo = rng.choice([33, 129, 193, 225, 257, 289, 417, 449])
            inst = _xl(rng.randrange(32), rng.randrange(32), rng.randrange(32), xo)
        elif cat == "mcrf":    inst = _xl(rng.randrange(8) << 2, rng.randrange(8) << 2, 0, 0)
        elif cat == "mcrxr":   inst = _x(31, rng.randrange(8) << 2, 0, 0, 512)
        elif cat == "mfcr":    inst = _mfcr(rd)
        elif cat == "mtcrf":   inst = _mtcrf(rng.getrandbits(8), rs)
        elif cat == "load_d":
            op = rng.choice([32, 33, 34, 35, 40, 41, 42, 43]) # lwz/u, lbz/u, lhz/u, lha/u
            off = rng.randrange(0, 128)
            disp = rng.randrange(-16, 17)
            va = ARENA_BASE + off + 32
            mem_off = 0
            inst = _d(op, rd, ra, disp)
        elif cat == "load_x":
            xo = rng.choice([23, 55, 87, 119, 279, 311, 343, 375, 534, 790])
            off = rng.randrange(0, 96)
            va = ARENA_BASE + 16
            vb = off
            mem_off = 0
            inst = _x(31, rd, ra, rb, xo)
        elif cat == "store_d":
            op = rng.choice([36, 37, 38, 39, 44, 45]) # stw/u, stb/u, sth/u
            off = rng.randrange(0, 96)
            disp = rng.randrange(-16, 17)
            va = ARENA_BASE + off + 16
            mem_off = 0
            inst = _d(op, rs, ra, disp)
        elif cat == "store_x":
            xo = rng.choice([151, 183, 215, 247, 407, 439, 662, 918])
            off = rng.randrange(0, 96)
            va = ARENA_BASE + 16
            vb = off
            mem_off = 0
            inst = _x(31, rs, ra, rb, xo)
        elif cat == "lmw":
            r_start = rng.randrange(20, 32)
            va = ARENA_BASE + rng.randrange(0, 16) * 4 # aligned
            mem_off = 0
            inst = _d(46, r_start, ra, 0)
        elif cat == "stmw":
            r_start = rng.randrange(20, 32)
            va = ARENA_BASE + rng.randrange(0, 16) * 4 # aligned
            mem_off = 0
            inst = _d(47, r_start, ra, 0)
        elif cat == "lswi":
            r_start = rng.randrange(20, 24)
            nb = rng.choice([0, 1, 2, 3, 4, 5, 7, 8, 12, 16]) # 0 -> 32B
            va = ARENA_BASE + rng.randrange(0, 64)
            mem_off = 0
            inst = _x(31, r_start, ra, nb, 597)
        elif cat == "stswi":
            r_start = rng.randrange(20, 24)
            nb = rng.choice([0, 1, 2, 3, 4, 5, 7, 8, 12, 16])
            va = ARENA_BASE + rng.randrange(0, 64)
            mem_off = 0
            inst = _x(31, r_start, ra, nb, 725)
        elif cat == "lswx":
            r_start = rng.randrange(20, 24)
            xer = (xer & ~0x7F) | rng.choice([0, 1, 2, 3, 4, 5, 7, 9, 12, 16])
            va = ARENA_BASE + 8
            vb = rng.randrange(0, 48)
            mem_off = 0
            inst = _x(31, r_start, ra, rb, 533)
        elif cat == "stswx":
            r_start = rng.randrange(20, 24)
            xer = (xer & ~0x7F) | rng.choice([0, 1, 2, 3, 4, 5, 7, 9, 12, 16])
            va = ARENA_BASE + 8
            vb = rng.randrange(0, 48)
            mem_off = 0
            inst = _x(31, r_start, ra, rb, 661)
        elif cat == "dcbz":
            va = ARENA_BASE + 32
            vb = rng.randrange(0, 64)
            mem_off = 0
            inst = _x(31, 0, ra, rb, 1014)
        elif cat == "mfspr_u":
            inst = _mfspr(rd, rng.choice([1, 8, 9]))
        elif cat == "mtspr_u":
            inst = _mtspr(rng.choice([1, 8, 9]), rs)
        elif cat == "branch":
            kind = 1
            btype = rng.choice(["b", "ba", "bc", "bca", "bclr", "bcctr"])
            lk = rng.getrandbits(1)
            bo = rng.choice([0, 2, 4, 8, 10, 12, 16, 18, 20])
            bi = rng.randrange(32)
            ctr = rng.choice([0, 1, 2, 3, rng.getrandbits(32)])
            if btype == "b":
                inst = _i(BR_TAKEN - BR_SLOT, aa=0, lk=lk)
            elif btype == "ba":
                inst = _i(BR_TAKEN, aa=1, lk=lk)
            elif btype == "bc":
                inst = _b(16, bo, bi, BR_TAKEN - BR_SLOT, aa=0, lk=lk)
            elif btype == "bca":
                inst = _b(16, bo, bi, 0x082C, aa=1, lk=lk)
            elif btype == "bclr":
                lr = BR_TAKEN
                inst = _xl(bo, bi, 0, 16, lk=lk)
            else:
                ctr = BR_TAKEN
                bo = rng.choice([4, 12, 20])
                inst = _xl(bo, bi, 0, 528, lk=lk)
        else:
            inst = 0x60000000

        return (inst, kind, rng.getrandbits(32), va, vb, vs, cr, xer, lr, ctr, mem_off, mask_flags)

    for i in range(ntests):
        tests.append(make_one(i))
    return tests


def main():
    if "--fp" in sys.argv[1:]:
        sys.argv.remove("--fp")
        import fpgen
        fpgen.main()
        return
    ap = argparse.ArgumentParser()
    ap.add_argument("out_image")
    ap.add_argument("out_expected")
    ap.add_argument("--count", type=int, default=20000)
    ap.add_argument("--seed", type=int, default=1)
    args = ap.parse_args()

    code_words, labels, reset_stub, irq = build_runner_code()
    # Patch ntests into runner code
    code_words[labels["NTESTS_HI"]] = _lis(3, (args.count >> 16) & 0xFFFF)
    code_words[labels["NTESTS_LO"]] = _ori(3, 3, args.count & 0xFFFF)

    tests = generate_tests(args.count, args.seed)
    desc_bytes = b"".join(struct.pack(">12I", *t) for t in tests)
    code_bytes = asm(code_words)
    reset_bytes = asm(reset_stub)
    irq_bytes = asm(irq)

    # Initial deterministic arena pattern (matches runner reset loop 0xA55A3CC3)
    arena_bytes = struct.pack(">I", 0xA55A3CC3) * (ARENA_SIZE // 4)

    # Run on Unicorn PPC 603e
    mu = Uc(UC_ARCH_PPC, UC_MODE_PPC32 | UC_MODE_BIG_ENDIAN)
    mu.ctl_set_cpu_model(UC_CPU_PPC32_603E_V4_1)

    desc_map_size = ((len(desc_bytes) + 0xFFFF) // 0x10000) * 0x10000
    out_map_size  = ((args.count * OUT_STRIDE + 0xFFFF) // 0x10000) * 0x10000

    mu.mem_map(0x00000000, 0x00010000, UC_PROT_ALL)
    mu.mem_map(CODE_BASE, CODE_SIZE, UC_PROT_ALL)
    mu.mem_map(DESC_BASE, desc_map_size, UC_PROT_ALL)
    mu.mem_map(ARENA_BASE, ARENA_SIZE, UC_PROT_ALL)
    mu.mem_map(OUT_BASE, out_map_size, UC_PROT_ALL)
    mu.mem_map(MAILBOX, 0x10000, UC_PROT_ALL)
    mu.mem_map(VEC_HI_BASE, VEC_HI_SIZE, UC_PROT_ALL)

    mu.mem_write(CODE_BASE, code_bytes)
    mu.mem_write(DESC_BASE, desc_bytes)
    mu.mem_write(ARENA_BASE, arena_bytes)
    mu.mem_write(VEC_HI_BASE + 0x100, reset_bytes)
    mu.mem_write(VEC_HI_BASE + 0x500, irq_bytes)
    # Absolute 16-bit target trampoline for bca (aa=1) at 0x082C -> sets r10=0x2222 and jumps to after_inst.
    after_inst_pc = CODE_BASE + labels["after_inst"] * 4
    bca_tramp = [_li(10, 0x2222), _i(after_inst_pc, aa=1, lk=0)]
    mu.mem_write(0x082C, asm(bca_tramp))
    mu.reg_write(UC_PPC_REG_MSR, 0x00000040)

    # Run until mailbox write or halt loop
    halt_addr = CODE_BASE + labels["halt"] * 4
    print(f"Running {args.count} tests on Unicorn 603e (halt={halt_addr:#x})...", file=sys.stderr)
    mu.emu_start(VEC_HI_BASE + 0x100, halt_addr, count=args.count * 3000 + 200000)

    mb = struct.unpack(">I", mu.mem_read(MAILBOX, 4))[0]
    if mb != 0x600DCAFE:
        pc = mu.reg_read(UC_PPC_REG_PC)
        raise RuntimeError(f"Unicorn did not finish cleanly: mailbox={mb:#x} pc={pc:#x}")

    expected = bytes(mu.mem_read(OUT_BASE, args.count * OUT_STRIDE))

    # Write flat image bundle (include bca trampoline in irq slot? Add explicit 8B seg after arena):
    tramp_bytes = asm(bca_tramp)
    with open(args.out_image, "wb") as f:
        f.write(struct.pack(">4s8I", b"P603", args.count, OUT_STRIDE,
                            len(code_bytes), len(reset_bytes), len(irq_bytes),
                            len(desc_bytes), len(arena_bytes), len(tramp_bytes)))
        f.write(code_bytes)
        f.write(reset_bytes)
        f.write(irq_bytes)
        f.write(desc_bytes)
        f.write(arena_bytes)
        f.write(tramp_bytes)

    with open(args.out_expected, "wb") as f:
        f.write(expected)

    print(f"Wrote {args.out_image} ({os.path.getsize(args.out_image)} B) and {args.out_expected} ({len(expected)} B)", file=sys.stderr)


if __name__ == "__main__":
    main()
