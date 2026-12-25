#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Generate PowerPC 603e floating-point random instruction tests.

Primary oracle: Unicorn UC_CPU_PPC32_603E_V4_1.
Arbiter/override oracle: fpref.py (exact fractions.Fraction IEEE 754) for:
  - single-precision fused multiply-add (fmadds/fmsubs/fnmadds/fnmsubs),
    where QEMU 5.0 rounds twice instead of once;
  - fres and frsqrte (written from fpref.py; compare.py applies a relative
    tolerance < 2^-5 and masks FR/FI/XX).

Every generated P603 image uses the exact same header/layout as gen.py so
sim_main.cpp runs it unchanged (with out_stride = 264 bytes).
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

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fpref  # noqa: E402
from gen import (  # noqa: E402
    CODE_BASE, CODE_SIZE, VEC_HI_BASE, VEC_HI_SIZE, DESC_BASE,
    ARENA_BASE, ARENA_SIZE, OUT_BASE, IRQ_STACK, MAILBOX, SLOT_ADDR,
    _d, _x, _spr_enc, _mfspr, _mtspr, _mtcrf, _mfcr, _li, _lis, _ori,
    _load32, _xl, asm,
)

FP_OUT_STRIDE = 264  # 32*8 (FPRs) + 4 (FPSCR) + 4 (CR)
FP_OUT_BASE = 0x01000000  # avoid MAILBOX at 0x00F00000 for 20k * 264B (>5 MiB)
FP_DESC_STRIDE = 48  # 12 * uint32

# Descriptor layout (48 bytes = 12 words):
#   [0] inst
#   [1] op_code (index into OP_NAMES, for fpref/compare)
#   [2] va_hi   (f12 = frA)
#   [3] va_lo
#   [4] vb_hi   (f13 = frB)
#   [5] vb_lo
#   [6] vc_hi   (f14 = frC)
#   [7] vc_lo
#   [8] fpscr_init
#   [9] cr_init
#   [10] mask_flags (bit0 = tol fres/frsqrte + mask FR/FI/XX, bit1 = single-prec)
#   [11] seed

def _a(op, frd, fra, frb, frc, xo, rc=0):
    return ((op & 63) << 26) | ((frd & 31) << 21) | ((fra & 31) << 16) | \
           ((frb & 31) << 11) | ((frc & 31) << 6) | ((xo & 31) << 1) | (rc & 1)

def _fx(op, frd, fra, frb, xo, rc=0):
    return ((op & 63) << 26) | ((frd & 31) << 21) | ((fra & 31) << 16) | \
           ((frb & 31) << 11) | ((xo & 1023) << 1) | (rc & 1)

def _mtfsf(fm, frb, rc=0):
    return (63 << 26) | ((fm & 0xFF) << 17) | ((frb & 31) << 11) | (711 << 1) | (rc & 1)

def _mtfsfi(crfd, imm4, rc=0):
    return (63 << 26) | ((crfd & 7) << 23) | ((imm4 & 15) << 12) | (134 << 1) | (rc & 1)

def _stfd(frs, ra, d):
    return _d(54, frs, ra, d)

def _lfd(frd, ra, d):
    return _d(50, frd, ra, d)

def _mffs(frd, rc=0):
    return _fx(63, frd, 0, 0, 583, rc)

DOUBLE_SPECIALS = [
    0x0000_0000_0000_0000, 0x8000_0000_0000_0000,  # +0, -0
    0x7FF0_0000_0000_0000, 0xFFF0_0000_0000_0000,  # +inf, -inf
    0x7FF8_0000_0000_0000, 0xFFF8_1234_5678_9ABC,  # QNaNs
    0x7FF0_0000_0000_0001, 0xFFF4_0000_0000_0005,  # SNaNs
    0x0000_0000_0000_0001, 0x8000_0000_0000_0001,  # min denorm
    0x000F_FFFF_FFFF_FFFF, 0x800F_FFFF_FFFF_FFFF,  # max denorm
    0x0010_0000_0000_0000, 0x8010_0000_0000_0000,  # min normal
    0x7FEF_FFFF_FFFF_FFFF, 0xFFEF_FFFF_FFFF_FFFF,  # max normal
    0x3FE0_0000_0000_0000, 0xBFE0_0000_0000_0000,  # +/-0.5
    0x3FF0_0000_0000_0000, 0xBFF0_0000_0000_0000,  # +/-1.0
    0x3FF8_0000_0000_0000, 0x4004_0000_0000_0000,  # 1.5, 2.5
    0x4000_0000_0000_0000, 0xC000_0000_0000_0000,  # +/-2.0
    0x41DF_FFFF_FFFF_FFFF, 0xC1E0_0000_0000_0000,  # near INT_MAX / INT_MIN
    0x41DF_FFFF_FFC0_0000, 0xC1E0_0000_0040_0000,  # exact INT bounds
    0x4000_0000_0000_0001, 0x3F80_0000_0000_0000,  # tiny bump, 2^-7
    0x380F_FFFF_FFFF_FFFF, 0x3810_0000_0000_0000,  # single denorm/normal boundary
    0x47EF_FFFF_E000_0000, 0x47EF_FFFF_F000_0000,  # single max & halfway
]

SINGLE_SPECIALS_32 = [
    0x0000_0000, 0x8000_0000,  # +/-0
    0x7F80_0000, 0xFF80_0000,  # +/-inf
    0x7FC0_0000, 0xFFC1_2345,  # QNaNs
    0x7F80_0001, 0xFFA0_0001,  # SNaNs
    0x0000_0001, 0x8000_0001,  # min single denorm
    0x007F_FFFF, 0x807F_FFFF,  # max single denorm
    0x0080_0000, 0x8080_0000,  # min single normal
    0x7F7F_FFFF, 0xFF7F_FFFF,  # max single normal
    0x3F00_0000, 0xBF00_0000,  # +/-0.5
    0x3F80_0000, 0xBF80_0000,  # +/-1.0
    0x3FC0_0000, 0x4020_0000,  # 1.5, 2.5
    0x4000_0000, 0xC000_0000,  # +/-2.0
    0x4049_0FDB, 0xC049_0FDB,  # +/-pi
]


def rand_double(rng: random.Random) -> int:
    c = rng.random()
    if c < 0.25:
        return rng.choice(DOUBLE_SPECIALS)
    if c < 0.45:
        # Near-exponent pairs to exercise alignment/cancellation/rounding
        s = rng.getrandbits(1)
        e = rng.randint(1015, 1030)
        f = rng.getrandbits(52)
        return (s << 63) | (e << 52) | f
    if c < 0.55:
        # Subnormal / near-subnormal
        s = rng.getrandbits(1)
        e = rng.choice([0, 0, 1, 2, 2046])
        f = rng.getrandbits(52)
        return (s << 63) | (e << 52) | f
    return rng.getrandbits(64)


def rand_single_as_double(rng: random.Random) -> int:
    c = rng.random()
    if c < 0.30:
        w = rng.choice(SINGLE_SPECIALS_32)
    elif c < 0.55:
        s = rng.getrandbits(1)
        e = rng.randint(120, 134)
        f = rng.getrandbits(23)
        w = (s << 31) | (e << 23) | f
    elif c < 0.65:
        s = rng.getrandbits(1)
        e = rng.choice([0, 0, 1, 254])
        f = rng.getrandbits(23)
        w = (s << 31) | (e << 23) | f
    else:
        w = rng.getrandbits(32)
    return fpref.single_to_double_bits(w)


# Op table: (name, is_single, fpref_override, tol_mode)
# fpref_override: 'fma_s' -> override Unicorn with fpref.fp_op; 'est' -> fres/frsqrte
FP_OPS = [
    ("fadd",    False, None,    False),
    ("fsub",    False, None,    False),
    ("fmul",    False, None,    False),
    ("fdiv",    False, None,    False),
    ("fmadd",   False, None,    False),
    ("fmsub",   False, None,    False),
    ("fnmadd",  False, None,    False),
    ("fnmsub",  False, None,    False),
    ("fadds",   True,  None,    False),
    ("fsubs",   True,  None,    False),
    ("fmuls",   True,  None,    False),
    ("fdivs",   True,  None,    False),
    ("fmadds",  True,  "fma_s", False),
    ("fmsubs",  True,  "fma_s", False),
    ("fnmadds", True,  "fma_s", False),
    ("fnmsubs", True,  "fma_s", False),
    ("fres",    True,  "est",   True),
    ("frsqrte", False, "est",   True),
    ("fsel",    False, None,    False),
    ("frsp",    False, None,    False),
    ("fctiw",   False, None,    False),
    ("fctiwz",  False, None,    False),
    ("fmr",     False, None,    False),
    ("fneg",    False, None,    False),
    ("fabs",    False, None,    False),
    ("fnabs",   False, None,    False),
    ("fcmpu",   False, None,    False),
    ("fcmpo",   False, None,    False),
    ("mffs",    False, None,    False),
    ("mtfsf",   False, None,    False),
    ("mtfsfi",  False, None,    False),
    ("mtfsb0",  False, None,    False),
    ("mtfsb1",  False, None,    False),
    ("mcrfs",   False, None,    False),
]
OP_NAMES = [x[0] for x in FP_OPS]


def encode_fp_inst(rng: random.Random, op_idx: int) -> tuple[int, str, bool, object, bool]:
    name, is_s, ovr, tol = FP_OPS[op_idx]
    rc = rng.randint(0, 1)
    # Fixed registers: frD=11, frA=12, frB=13, frC=14 (for all compute ops).
    frd, fra, frb, frc = 11, 12, 13, 14
    if name == "fadd":    w = _a(63, frd, fra, frb, 0,   21, rc)
    elif name == "fsub":  w = _a(63, frd, fra, frb, 0,   20, rc)
    elif name == "fmul":  w = _a(63, frd, fra, 0,   frc, 25, rc)
    elif name == "fdiv":  w = _a(63, frd, fra, frb, 0,   18, rc)
    elif name == "fmadd": w = _a(63, frd, fra, frb, frc, 29, rc)
    elif name == "fmsub": w = _a(63, frd, fra, frb, frc, 28, rc)
    elif name == "fnmadd":w = _a(63, frd, fra, frb, frc, 31, rc)
    elif name == "fnmsub":w = _a(63, frd, fra, frb, frc, 30, rc)
    elif name == "fadds": w = _a(59, frd, fra, frb, 0,   21, rc)
    elif name == "fsubs": w = _a(59, frd, fra, frb, 0,   20, rc)
    elif name == "fmuls": w = _a(59, frd, fra, 0,   frc, 25, rc)
    elif name == "fdivs": w = _a(59, frd, fra, frb, 0,   18, rc)
    elif name == "fmadds":w = _a(59, frd, fra, frb, frc, 29, rc)
    elif name == "fmsubs":w = _a(59, frd, fra, frb, frc, 28, rc)
    elif name == "fnmadds":w= _a(59, frd, fra, frb, frc, 31, rc)
    elif name == "fnmsubs":w= _a(59, frd, fra, frb, frc, 30, rc)
    elif name == "fres":  w = _a(59, frd, 0,   frb, 0,   24, rc)
    elif name == "frsqrte":w= _a(63, frd, 0,   frb, 0,   26, rc)
    elif name == "fsel":  w = _a(63, frd, fra, frb, frc, 23, rc)
    elif name == "frsp":  w = _fx(63, frd, 0, frb, 12, rc)
    elif name == "fctiw": w = _fx(63, frd, 0, frb, 14, rc)
    elif name == "fctiwz":w = _fx(63, frd, 0, frb, 15, rc)
    elif name == "fmr":   w = _fx(63, frd, 0, frb, 72, rc)
    elif name == "fneg":  w = _fx(63, frd, 0, frb, 40, rc)
    elif name == "fabs":  w = _fx(63, frd, 0, frb, 264, rc)
    elif name == "fnabs": w = _fx(63, frd, 0, frb, 136, rc)
    elif name == "fcmpu": w = _fx(63, rng.randint(0, 7) << 2, fra, frb, 0, 0)
    elif name == "fcmpo": w = _fx(63, rng.randint(0, 7) << 2, fra, frb, 32, 0)
    elif name == "mffs":  w = _mffs(frd, rc)
    elif name == "mtfsf": w = _mtfsf(rng.randint(0, 255), frb, rc)
    elif name == "mtfsfi":w = _mtfsfi(rng.randint(0, 7), rng.randint(0, 15), rc)
    elif name == "mtfsb0":w = _fx(63, rng.randint(0, 31), 0, 0, 70, rc)
    elif name == "mtfsb1":w = _fx(63, rng.randint(0, 31), 0, 0, 38, rc)
    elif name == "mcrfs": w = _fx(63, rng.randint(0, 7) << 2, rng.randint(0, 7) << 2, 0, 64, 0)
    else:
        raise ValueError(name)
    return w, name, is_s, ovr, tol


def build_fp_runner():
    # High reset stub -> CODE_BASE
    reset_stub = _load32(2, CODE_BASE) + [_mtspr(8, 2), _xl(20, 0, 0, 16, 0)]

    # IRQ handler (uses SPRG0..2 exclusively, touches NO FPRs or FPSCR!)
    irq = []
    irq += [_mtspr(272, 2), _mtspr(273, 3), _mtspr(274, 4)]
    irq += _load32(2, IRQ_STACK)
    irq += [_d(47, 0, 2, 0)]
    irq += [_mfcr(3), _d(36, 3, 2, 128)]
    irq += [_mfspr(3, 1), _d(36, 3, 2, 132)]
    irq += [_mfspr(3, 8), _d(36, 3, 2, 136)]
    irq += [_mfspr(3, 9), _d(36, 3, 2, 140)]
    irq += _load32(3, MAILBOX + 4) + [_li(4, 0), _d(36, 4, 3, 0)]
    irq += [_d(32, 3, 2, 140), _mtspr(9, 3)]
    irq += [_d(32, 3, 2, 136), _mtspr(8, 3)]
    irq += [_d(32, 3, 2, 132), _mtspr(1, 3)]
    irq += [_d(32, 3, 2, 128), _mtcrf(0xFF, 3)]
    irq += [_d(32, 0, 2, 0), _d(32, 1, 2, 4)]
    irq += [_d(46, 5, 2, 20)]
    irq += [_mfspr(4, 274), _mfspr(3, 273), _mfspr(2, 272)]
    irq += [_xl(0, 0, 0, 50, 0)]

    STATE = 0x0000_8200
    FP_TMP = 0x0000_8400  # 8 bytes for mtfsf/mffs scratch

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
    emit(_d(36, 3, 2, 0))
    emit_all(_load32(3, FP_OUT_BASE))
    emit(_d(36, 3, 2, 4))
    emit(_lis(3, 0)); labels["NTESTS_HI"] = len(code) - 1
    emit(_ori(3, 3, 0)); labels["NTESTS_LO"] = len(code) - 1
    emit(_d(36, 3, 2, 8))

    # Enable FP=1, EE=1, IP=1, FE0=FE1=0 (0x0000_A040)
    emit_all(_load32(3, 0x0000_A040))
    emit(_x(31, 3, 0, 0, 146))     # mtmsr r3
    emit(_xl(0, 0, 0, 150, 0))     # isync

    # Initialize all 32 FPRs to deterministic constants (ARENA_BASE holds 256B zero/init table).
    emit_all(_load32(2, ARENA_BASE))
    for i in range(32):
        emit(_lfd(i, 2, i * 8))

    label("loop")
    emit_all(_load32(2, STATE))
    emit(_d(32, 4, 2, 8))          # count
    emit(_d(10, 0, 4, 0))          # cmpli cr0, r4, 0
    branch_to("done", bo=12, bi=2, op=16)

    emit(_d(32, 3, 2, 0))          # r3 = desc_ptr
    emit(_d(32, 5, 3, 0))          # r5 = inst

    # Load f11 = constant sentinel, f12 = va, f13 = vb, f14 = vc
    emit_all(_load32(6, ARENA_BASE))
    emit(_lfd(11, 6, 11 * 8))
    emit(_lfd(12, 3, 8))
    emit(_lfd(13, 3, 16))
    emit(_lfd(14, 3, 24))

    # Load FPSCR from desc[8] via FP_TMP
    emit_all(_load32(6, FP_TMP))
    emit(_li(7, 0))
    emit(_d(36, 7, 6, 0))
    emit(_d(32, 7, 3, 32))
    emit(_d(36, 7, 6, 4))
    emit(_lfd(15, 6, 0))
    emit(_mtfsf(0xFF, 15, 0))

    # Load CR from desc[9]
    emit(_d(32, 7, 3, 36))
    emit(_mtcrf(0xFF, 7))

    # Patch SLOT_ADDR with r5 and execute
    emit_all(_load32(6, SLOT_ADDR))
    emit(_d(36, 5, 6, 0))
    emit(_x(31, 0, 6, 0, 982))     # icbi 0, r6
    emit(_xl(0, 0, 0, 150, 0))     # isync
    branch_to("slot_entry", op=18)

    label("after_inst")
    # Save all 32 FPRs + FPSCR + CR to out_ptr (keep SPRG0..2 for IRQ!)
    emit(_mtspr(275, 2))
    emit(_d(36, 3, 0, 0x7FF0))
    emit_all(_load32(2, STATE))
    emit(_d(32, 2, 2, 4))          # r2 = out_ptr
    for i in range(32):
        emit(_stfd(i, 2, i * 8))
    emit(_mffs(0, 0))
    emit_all(_load32(6, FP_TMP))
    emit(_stfd(0, 6, 0))
    emit(_d(32, 7, 6, 4))
    emit(_d(36, 7, 2, 256))        # FPSCR
    emit(_mfcr(7))
    emit(_d(36, 7, 2, 260))        # CR

    # Restore f0 from ARENA_BASE so next test starts clean
    emit_all(_load32(6, ARENA_BASE))
    emit(_lfd(0, 6, 0))

    # Advance desc_ptr (+48), out_ptr (+264), dec count
    emit_all(_load32(2, STATE))
    emit(_d(32, 3, 2, 0)); emit(_d(14, 3, 3, FP_DESC_STRIDE)); emit(_d(36, 3, 2, 0))
    emit(_d(32, 3, 2, 4)); emit(_d(14, 3, 3, FP_OUT_STRIDE));  emit(_d(36, 3, 2, 4))
    emit(_d(32, 3, 2, 8)); emit(_d(14, 3, 3, -1));             emit(_d(36, 3, 2, 8))
    branch_to("loop", op=18)

    label("done")
    emit_all(_load32(2, MAILBOX))
    emit_all(_load32(3, 0x600DCAFE))
    emit(_d(36, 3, 2, 0))
    label("halt")
    branch_to("halt", op=18)

    slot_word_idx = (SLOT_ADDR - CODE_BASE) // 4
    labels["slot_entry"] = slot_word_idx
    for idx, name, op, bo, bi, lk in fixups:
        tgt = labels[name]
        rel = (tgt - idx) * 4
        if op == 18:
            code[idx] = (18 << 26) | (rel & 0x03FFFFFC) | lk
        else:
            code[idx] = (16 << 26) | (bo << 21) | (bi << 16) | (rel & 0xFFFC) | lk

    assert len(code) <= slot_word_idx, f"FP runner overflowed slot ({len(code)} > {slot_word_idx})"
    while len(code) < slot_word_idx:
        code.append(0x60000000)
    code.append(0x60000000) # SLOT_ADDR placeholder
    after_idx = labels["after_inst"]
    code.append((18 << 26) | (((after_idx - (slot_word_idx + 1)) * 4) & 0x03FFFFFC))
    return code, reset_stub, irq, labels


def build_descriptors(count: int, seed: int):
    rng = random.Random(seed)
    descs = bytearray()
    meta = []
    for i in range(count):
        op_idx = i % len(FP_OPS)
        inst, name, is_s, ovr, tol = encode_fp_inst(rng, op_idx)
        if is_s and name != "fres":
            va = rand_single_as_double(rng)
            vb = rand_single_as_double(rng)
            vc = rand_single_as_double(rng)
        else:
            va = rand_double(rng)
            vb = rand_double(rng)
            vc = rand_double(rng)
        # Keep FE0=FE1=0 and all enables 0 (VE..XE=0) for random arithmetic;
        # occasionally set sticky bits or NI so clearing/preserving/mcrfs/mtfs* get exercised.
        rn = rng.randint(0, 3)
        ni = rng.randint(0, 1) << 2
        if name in ("mtfsf", "mtfsfi", "mtfsb0", "mtfsb1", "mcrfs", "mffs"):
            # Random sticky/FPRF/RN, enables stay 0 to avoid traps
            fpscr_init = fpref.recompute_fpscr_summary((rng.getrandbits(32) & 0x9FF8_F707) | rn)
        else:
            sticky = (rng.getrandbits(32) & 0x1FF8_0700) if (rng.random() < 0.25) else 0
            fpscr_init = fpref.recompute_fpscr_summary(sticky | ni | rn)
        cr_init = rng.getrandbits(32)
        mflags = (1 if tol else 0) | (2 if is_s else 0)
        descs += struct.pack(
            ">12I",
            inst, op_idx,
            (va >> 32) & 0xFFFFFFFF, va & 0xFFFFFFFF,
            (vb >> 32) & 0xFFFFFFFF, vb & 0xFFFFFFFF,
            (vc >> 32) & 0xFFFFFFFF, vc & 0xFFFFFFFF,
            fpscr_init, cr_init, mflags, rng.getrandbits(32),
        )
        meta.append((inst, name, va, vb, vc, fpscr_init, cr_init, ovr, tol))
    return bytes(descs), meta


def run_unicorn(image_bytes: bytes, ntests: int, meta, halt_pc: int) -> bytes:
    _, cnt, stride, cl, rl, il, dl, al, tl = struct.unpack(">4s8I", image_bytes[:36])
    p = 36
    code_b = image_bytes[p:p + cl]; p += cl
    rst_b = image_bytes[p:p + rl]; p += rl
    irq_b = image_bytes[p:p + il]; p += il
    desc_b = image_bytes[p:p + dl]; p += dl
    arena_b = image_bytes[p:p + al]; p += al
    tramp_b = image_bytes[p:p + tl]; p += tl

    uc = Uc(UC_ARCH_PPC, UC_MODE_PPC32 | UC_MODE_BIG_ENDIAN)
    uc.ctl_set_cpu_model(UC_CPU_PPC32_603E_V4_1)
    uc.mem_map(0x00000000, 0x00010000, UC_PROT_ALL)
    uc.mem_map(CODE_BASE, CODE_SIZE, UC_PROT_ALL)
    uc.mem_map(VEC_HI_BASE, VEC_HI_SIZE, UC_PROT_ALL)
    uc.mem_map(DESC_BASE, ((len(desc_b) + 0xFFFF) & ~0xFFFF), UC_PROT_ALL)
    uc.mem_map(ARENA_BASE, ARENA_SIZE, UC_PROT_ALL)
    uc.mem_map(FP_OUT_BASE, ((ntests * stride + 0xFFFF) & ~0xFFFF), UC_PROT_ALL)
    uc.mem_map(MAILBOX, 0x1000, UC_PROT_ALL)

    uc.mem_write(CODE_BASE, code_b)
    uc.mem_write(VEC_HI_BASE + 0x100, rst_b)
    uc.mem_write(VEC_HI_BASE + 0x500, irq_b)
    uc.mem_write(DESC_BASE, desc_b)
    uc.mem_write(ARENA_BASE, arena_b)
    uc.mem_write(0x082C, tramp_b)
    uc.reg_write(UC_PPC_REG_MSR, 0x0000_0040)
    uc.reg_write(UC_PPC_REG_PC, VEC_HI_BASE + 0x100)

    uc.emu_start(VEC_HI_BASE + 0x100, halt_pc, timeout=0, count=0)
    mb = struct.unpack(">I", uc.mem_read(MAILBOX, 4))[0]
    if mb != 0x600DCAFE:
        raise RuntimeError(f"Unicorn FP runner ended with mailbox=0x{mb:08x}")

    out = bytearray(uc.mem_read(FP_OUT_BASE, ntests * stride))

    # Cross-check fpref.py against Unicorn for every modeled FP op and apply
    # only the ruled MPCFPE32B overrides where QEMU 5.0 is provably wrong:
    #   - fused single-precision ops (QEMU 5.0 rounds twice)
    #   - fres / frsqrte (compare.py applies relative tolerance < 2^-5)
    #   - fctiw/fctiwz positive overflow/+inf (QEMU 5.0 returns 0x80000000 vs 0x7FFFFFFF)
    #   - frsp NaN payload lower 29 bits (QEMU 5.0 clears them)
    #   - FPSCR[FR] and FPSCR[FX] (QEMU 5.0 drops FR and sets FX on already-1 flags)
    #   - mtfsf FPSCR[FI] (QEMU 5.0 does not write FI from frB)
    # Any OTHER value disagreement aborts generation so Unicorn stays independent!
    from collections import Counter
    ov_counts = Counter()
    val_errors = 0
    FPREF_OPS = {
        "fadd", "fsub", "fmul", "fdiv", "fmadd", "fmsub", "fnmadd", "fnmsub",
        "fadds", "fsubs", "fmuls", "fdivs", "fmadds", "fmsubs", "fnmadds", "fnmsubs",
        "fres", "frsqrte", "frsp", "fctiw", "fctiwz",
    }
    for i, (inst, name, va, vb, vc, fpscr_init, cr_init, ovr, tol) in enumerate(meta):
        base = i * stride
        uni_res = struct.unpack_from(">Q", out, base + 11 * 8)[0]
        uni_fpscr = struct.unpack_from(">I", out, base + 256)[0]
        old_cr = struct.unpack_from(">I", out, base + 260)[0]

        if name == "mtfsf":
            fm = (inst >> 17) & 0xFF
            new_fpscr = uni_fpscr
            if fm & 0x10:  # nibble 3 (PPC bits 12..15: VXVC, FR, FI, FPRF[4]) -> FI is bit 17
                fi_val = (vb >> 17) & 1
                if ((new_fpscr >> 17) & 1) != fi_val:
                    new_fpscr = (new_fpscr & ~(1 << 17)) | (fi_val << 17)
                    ov_counts["mtfsf_fi"] += 1
            new_fpscr = fpref.recompute_fpscr_summary(new_fpscr)
            struct.pack_into(">I", out, base + 256, new_fpscr)
            if inst & 1:
                new_cr = (old_cr & 0xF0FF_FFFF) | (((new_fpscr >> 28) & 0xF) << 24)
                struct.pack_into(">I", out, base + 260, new_cr)
            continue

        if name == "mtfsfi":
            crfd = (inst >> 23) & 7
            imm4 = (inst >> 12) & 0xF
            new_fpscr = uni_fpscr
            if crfd == 3:
                fi_val = (imm4 >> 1) & 1  # PPC bit 14 = IMM[2]
                if ((new_fpscr >> 17) & 1) != fi_val:
                    new_fpscr = (new_fpscr & ~(1 << 17)) | (fi_val << 17)
                    ov_counts["mtfsfi_fi"] += 1
            new_fpscr = fpref.recompute_fpscr_summary(new_fpscr)
            struct.pack_into(">I", out, base + 256, new_fpscr)
            if inst & 1:
                new_cr = (old_cr & 0xF0FF_FFFF) | (((new_fpscr >> 28) & 0xF) << 24)
                struct.pack_into(">I", out, base + 260, new_cr)
            continue

        if name == "mtfsb1":
            crbd = (inst >> 21) & 31
            new_fpscr = uni_fpscr
            if crbd == 14 and not (new_fpscr & (1 << 17)):
                new_fpscr |= (1 << 17)
                ov_counts["mtfsb1_fi"] += 1
            elif crbd == 29 and not (new_fpscr & (1 << 2)):
                new_fpscr |= (1 << 2)
                ov_counts["mtfsb1_ni"] += 1
            new_fpscr = fpref.recompute_fpscr_summary(new_fpscr)
            struct.pack_into(">I", out, base + 256, new_fpscr)
            if inst & 1:
                new_cr = (old_cr & 0xF0FF_FFFF) | (((new_fpscr >> 28) & 0xF) << 24)
                struct.pack_into(">I", out, base + 260, new_cr)
            continue

        if name in ("fcmpu", "fcmpo"):
            new_fpscr = uni_fpscr
            ef_c = 0
            if fpref.is_snan(va) or fpref.is_snan(vb):
                ef_c |= fpref.FPSCR_VXSNAN
            if name == "fcmpo" and (fpref.is_nan(va) or fpref.is_nan(vb)):
                if not (fpref.is_snan(va) or fpref.is_snan(vb)) or not (fpscr_init & fpref.FPSCR_VE):
                    ef_c |= fpref.FPSCR_VXVC
            added_c = ef_c & ~(fpscr_init & fpref.STICKY_EXC)
            exp_fx = 1 if (added_c or (fpscr_init & fpref.FPSCR_FX)) else 0
            if ((new_fpscr >> 31) & 1) != exp_fx:
                new_fpscr = (new_fpscr & ~fpref.FPSCR_FX) | (exp_fx << 31)
                ov_counts["fcmp_fx"] += 1
            # MPCFPE32B p378: fcmpo updates FPCC (bits 16..19) only, not C (bit 15 / V16).
            if name == "fcmpo" and (fpref.is_nan(va) or fpref.is_nan(vb)) and (new_fpscr & (1 << 16)):
                new_fpscr &= ~(1 << 16)
                ov_counts["fcmpo_c"] += 1
            new_fpscr = fpref.recompute_fpscr_summary(new_fpscr)
            struct.pack_into(">I", out, base + 256, new_fpscr)
            continue

        if name not in FPREF_OPS:
            continue

        fp_res, fp_fpscr = fpref.fp_op(name, va, vb, vc, fpscr_init)
        is_fctiw = name in ("fctiw", "fctiwz")

        # Strict value cross-check against Unicorn
        documented_val_ovr = (
            ovr in ("fma_s", "est")
            or (is_fctiw and (fp_res & 0xFFFFFFFF) == 0x7FFF_FFFF and (uni_res & 0xFFFFFFFF) == 0x8000_0000)
            or (name == "frsp" and fpref.is_nan(vb) and (uni_res & 0xFFFF_FFFF_E000_0000) == (fp_res & 0xFFFF_FFFF_E000_0000))
        )
        uni_cmp = (uni_res & 0xFFFFFFFF) if is_fctiw else uni_res
        fp_cmp = (fp_res & 0xFFFFFFFF) if is_fctiw else fp_res
        if uni_cmp != fp_cmp:
            if documented_val_ovr:
                ov_counts[f"val_{name}"] += 1
                struct.pack_into(">Q", out, base + 11 * 8, fp_res)
            else:
                print(f"ORACLE DISAGREEMENT i={i} {name} a={va:016x} b={vb:016x} c={vc:016x} fpscr={fpscr_init:08x}: uni={uni_res:016x} fpref={fp_res:016x}")
                val_errors += 1
                if val_errors >= 20:
                    break
        elif ovr == "est":
            struct.pack_into(">Q", out, base + 11 * 8, fp_res)

        # Replace FPSCR entirely for fused single / est / fctiw(+inf),
        # otherwise take ONLY FR (bit 18) and FX (bit 31) from fpref.py.
        if ovr in ("fma_s", "est") or (is_fctiw and documented_val_ovr and uni_cmp != fp_cmp):
            new_fpscr = fp_fpscr
        else:
            new_fpscr = uni_fpscr
            if (new_fpscr ^ fp_fpscr) & fpref.FPSCR_FR:
                new_fpscr = (new_fpscr & ~fpref.FPSCR_FR) | (fp_fpscr & fpref.FPSCR_FR)
                ov_counts["fpscr_fr"] += 1
            if (new_fpscr ^ fp_fpscr) & fpref.FPSCR_FX:
                new_fpscr = (new_fpscr & ~fpref.FPSCR_FX) | (fp_fpscr & fpref.FPSCR_FX)
                ov_counts["fpscr_fx"] += 1
            new_fpscr = fpref.recompute_fpscr_summary(new_fpscr)

        struct.pack_into(">I", out, base + 256, new_fpscr)
        if inst & 1:  # Rc=1 -> CR1 = FPSCR[0:3]
            new_cr = (old_cr & 0xF0FF_FFFF) | (((new_fpscr >> 28) & 0xF) << 24)
            struct.pack_into(">I", out, base + 260, new_cr)

    if val_errors:
        raise RuntimeError(f"Unicorn vs fpref.py value cross-check failed: {val_errors} disagreement(s)")
    print("Unicorn FP run complete; overrides:", dict(sorted(ov_counts.items())))
    return bytes(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("image")
    ap.add_argument("expected")
    ap.add_argument("--count", type=int, default=20000)
    ap.add_argument("--seed", type=int, default=11)
    args = ap.parse_args()

    code, rst, irq, labels = build_fp_runner()
    hi = (args.count >> 16) & 0xFFFF
    lo = args.count & 0xFFFF
    code[labels["NTESTS_HI"]] = _lis(3, hi)
    code[labels["NTESTS_LO"]] = _ori(3, 3, lo)

    descs, meta = build_descriptors(args.count, args.seed)
    # Deterministic FPR initial values in ARENA_BASE (256 bytes = 32 doubles)
    arena = bytearray(ARENA_SIZE)
    init_rng = random.Random(0x603E_F001)
    for i in range(32):
        v = 0x3FF0_0000_0000_0000 + (i << 40) if i != 0 else 0
        if i == 11:
            v = 0x7FF8_0000_DEAD_BEEF
        struct.pack_into(">Q", arena, i * 8, v if i < 16 else init_rng.getrandbits(64))

    cb = asm(code)
    rb = asm(rst)
    ib = asm(irq)
    tb = b""
    hdr = struct.pack(">4s8I", b"P603", args.count, FP_OUT_STRIDE,
                      len(cb), len(rb), len(ib), len(descs), len(arena), len(tb))
    image_bytes = hdr + cb + rb + ib + descs + bytes(arena) + tb
    with open(args.image, "wb") as f:
        f.write(image_bytes)

    halt_pc = CODE_BASE + labels["halt"] * 4
    expected = run_unicorn(image_bytes, args.count, meta, halt_pc)
    with open(args.expected, "wb") as f:
        f.write(expected)
    print(f"wrote {args.image} ({len(image_bytes)} B) and {args.expected} ({len(expected)} B)")


if __name__ == "__main__":
    main()
