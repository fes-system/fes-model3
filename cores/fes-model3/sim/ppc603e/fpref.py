#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Exact fractions.Fraction IEEE 754 / PowerPC 603e FP reference oracle.

Used by gen.py wherever Unicorn/QEMU 5.0 is not IEEE-exact (notably single-
precision fused multiply-add, which QEMU rounds twice, and fres/frsqrte) and
as an independent arbiter during mismatch analysis.

Self-test: python3 fpref.py --selftest
"""
from __future__ import annotations

import argparse
from fractions import Fraction
import math
import random
import struct
import sys

# FPSCR bit masks (PowerPC bit 0 = MSB 0x8000_0000).
FPSCR_FX     = 0x8000_0000
FPSCR_FEX    = 0x4000_0000
FPSCR_VX     = 0x2000_0000
FPSCR_OX     = 0x1000_0000
FPSCR_UX     = 0x0800_0000
FPSCR_ZX     = 0x0400_0000
FPSCR_XX     = 0x0200_0000
FPSCR_VXSNAN = 0x0100_0000
FPSCR_VXISI  = 0x0080_0000
FPSCR_VXIDI  = 0x0040_0000
FPSCR_VXZDZ  = 0x0020_0000
FPSCR_VXIMZ  = 0x0010_0000
FPSCR_VXVC   = 0x0008_0000
FPSCR_FR     = 0x0004_0000
FPSCR_FI     = 0x0002_0000
FPSCR_FPRF   = 0x0001_F000
FPSCR_VXSOFT = 0x0000_0400
FPSCR_VXSQRT = 0x0000_0200
FPSCR_VXCVI  = 0x0000_0100
FPSCR_VE     = 0x0000_0080
FPSCR_OE     = 0x0000_0040
FPSCR_UE     = 0x0000_0020
FPSCR_ZE     = 0x0000_0010
FPSCR_XE     = 0x0000_0008
FPSCR_NI     = 0x0000_0004
FPSCR_RN     = 0x0000_0003

VX_BITS = (FPSCR_VXSNAN | FPSCR_VXISI | FPSCR_VXIDI | FPSCR_VXZDZ |
           FPSCR_VXIMZ | FPSCR_VXVC | FPSCR_VXSOFT | FPSCR_VXSQRT |
           FPSCR_VXCVI)
STICKY_EXC = (FPSCR_OX | FPSCR_UX | FPSCR_ZX | FPSCR_XX | VX_BITS)

RN_NEAREST = 0
RN_ZERO    = 1
RN_PINF    = 2
RN_MINF    = 3

DEFAULT_QNAN = 0x7FF8_0000_0000_0000
POS_INF = 0x7FF0_0000_0000_0000
NEG_INF = 0xFFF0_0000_0000_0000
POS_ZERO = 0x0000_0000_0000_0000
NEG_ZERO = 0x8000_0000_0000_0000


def recompute_fpscr_summary(fpscr: int) -> int:
    fpscr &= ~0x0000_0800  # reserved bit 20 is always 0
    vx = 1 if (fpscr & VX_BITS) else 0
    fex = 1 if (
        (vx and (fpscr & FPSCR_VE)) or
        ((fpscr & FPSCR_OX) and (fpscr & FPSCR_OE)) or
        ((fpscr & FPSCR_UX) and (fpscr & FPSCR_UE)) or
        ((fpscr & FPSCR_ZX) and (fpscr & FPSCR_ZE)) or
        ((fpscr & FPSCR_XX) and (fpscr & FPSCR_XE))
    ) else 0
    fpscr = (fpscr & ~(FPSCR_VX | FPSCR_FEX))
    if vx:
        fpscr |= FPSCR_VX
    if fex:
        fpscr |= FPSCR_FEX
    return fpscr


def classify_bits(bits: int) -> int:
    """Return 5-bit FPRF code (MPCFPE32B Table 2-5)."""
    s = (bits >> 63) & 1
    e = (bits >> 52) & 0x7FF
    f = bits & 0x000F_FFFF_FFFF_FFFF
    if e == 0x7FF:
        if f != 0:
            return 0b10001  # QNaN
        return 0b01001 if s else 0b00101  # -inf / +inf
    if e == 0:
        if f == 0:
            return 0b10010 if s else 0b00010  # -0 / +0
        return 0b11000 if s else 0b10100  # -denorm / +denorm
    return 0b01000 if s else 0b00100  # -norm / +norm


def is_nan(b: int) -> bool:
    return ((b >> 52) & 0x7FF) == 0x7FF and (b & 0x000F_FFFF_FFFF_FFFF) != 0


def is_snan(b: int) -> bool:
    return is_nan(b) and ((b >> 51) & 1) == 0


def is_inf(b: int) -> bool:
    return ((b >> 52) & 0x7FF) == 0x7FF and (b & 0x000F_FFFF_FFFF_FFFF) == 0


def is_zero(b: int) -> bool:
    return (b & 0x7FFF_FFFF_FFFF_FFFF) == 0


def sign_of(b: int) -> int:
    return (b >> 63) & 1


def quiet_nan(b: int) -> int:
    return b | 0x0008_0000_0000_0000


def bits_to_fraction(b: int) -> Fraction:
    s = -1 if ((b >> 63) & 1) else 1
    e = (b >> 52) & 0x7FF
    f = b & 0x000F_FFFF_FFFF_FFFF
    if e == 0:
        if f == 0:
            return Fraction(0)
        return Fraction(s * f) * (Fraction(1, 2) ** 1074)
    return Fraction(s * ((1 << 52) | f)) * (Fraction(2) ** (e - 1075)) if e >= 1075 else Fraction(s * ((1 << 52) | f), 1 << (1075 - e))


def _floor_log2_pos(val: Fraction) -> int:
    """Exact floor(log2(val)) for val > 0."""
    n, d = val.numerator, val.denominator
    e = n.bit_length() - d.bit_length()
    if e >= 0:
        if n < (d << e):
            e -= 1
    else:
        if (n << (-e)) < d:
            e -= 1
    return e


def _round_div(num: int, den: int, neg: bool, rn: int) -> tuple[int, bool, bool]:
    """Round non-negative rational num/den to integer. Returns (q, inc, inexact)."""
    q, r = divmod(num, den)
    if r == 0:
        return q, False, False
    inc = False
    if rn == RN_NEAREST:
        two_r = r << 1
        if two_r > den or (two_r == den and (q & 1)):
            inc = True
    elif rn == RN_PINF:
        inc = not neg
    elif rn == RN_MINF:
        inc = neg
    # RN_ZERO: never increment
    return (q + 1 if inc else q), inc, True


def round_fraction(val: Fraction, zero_sign: int, rn: int, single: bool,
                   oe: bool = False, ue: bool = False) -> tuple[int, int, int, int]:
    """Round exact Fraction to IEEE double bits (rounded to single if single=True).

    Returns (bits, exc_flags, fr, fi).
    exc_flags holds FPSCR_OX/UX/XX bits.
    """
    if single:
        emin, emax, prec = -126, 127, 24
        bias, shift = 1023, 29
        fmax = ((1 << 24) - 1) << (emax - 23 + 1023 - (1023 - 52))
    else:
        emin, emax, prec = -1022, 1023, 53
        bias, shift = 1023, 0

    if val == 0:
        return (NEG_ZERO if zero_sign else POS_ZERO), 0, 0, 0

    neg = val < 0
    aval = -val if neg else val
    e = _floor_log2_pos(aval)
    flags = 0
    fr = 0
    fi = 0

    # PowerPC tinyness-before-rounding check (MPCFPE32B 3.3.6).
    tiny_before = (e < emin)

    # Effective exponent for rounding precision (subnormal when e < emin).
    exp_eff = emin if e < emin else e
    # Scale aval by 2^(prec - 1 - exp_eff)
    scale = (prec - 1) - exp_eff
    if scale >= 0:
        num = aval.numerator << scale
        den = aval.denominator
    else:
        num = aval.numerator
        den = aval.denominator << (-scale)

    q, inc, inexact = _round_div(num, den, neg, rn)
    if inexact:
        fi = 1
        flags |= FPSCR_XX
    if inc:
        fr = 1

    # Handle carry out of mantissa (e.g., 1.111... rounded up to 2.000...).
    if e < emin:
        if q == (1 << (prec - 1)):
            # Rounded up to smallest normal.
            exp_final = emin
            sig = q
        else:
            exp_final = emin - 1  # subnormal
            sig = q
    else:
        if q == (1 << prec):
            exp_final = e + 1
            sig = q >> 1
        else:
            exp_final = e
            sig = q

    if tiny_before and (inexact or ue):
        flags |= FPSCR_UX

    if exp_final > emax:
        flags |= FPSCR_OX | FPSCR_XX
        fi = 1
        if oe:
            # Overflow trap enabled: adjust exponent down by 1536 (double) or 192 (single).
            adj = 192 if single else 1536
            exp_final -= adj
            b_exp = exp_final + 1023
            b_frac = (sig & ((1 << (prec - 1)) - 1)) << shift
            return ((1 << 63) if neg else 0) | (b_exp << 52) | b_frac, flags, fr, fi
        # Overflow without trap: infinity or max finite depending on RN.
        to_inf = (
            rn == RN_NEAREST or
            (rn == RN_PINF and not neg) or
            (rn == RN_MINF and neg)
        )
        if to_inf:
            fr = 1
            return (NEG_INF if neg else POS_INF), flags, fr, fi
        fr = 0
        if single:
            b_exp = emax + 1023
            b_frac = ((1 << 23) - 1) << 29
        else:
            b_exp = emax + 1023
            b_frac = (1 << 52) - 1
        return ((1 << 63) if neg else 0) | (b_exp << 52) | b_frac, flags, fr, fi

    if ue and tiny_before:
        # Underflow trap enabled: adjust exponent up by 1536 (double) or 192 (single).
        # Re-round at normal precision for exact MPCFPE32B UE=1 behaviour.
        scale2 = (prec - 1) - e
        if scale2 >= 0:
            num2 = aval.numerator << scale2
            den2 = aval.denominator
        else:
            num2 = aval.numerator
            den2 = aval.denominator << (-scale2)
        q2, inc2, inexact2 = _round_div(num2, den2, neg, rn)
        if q2 == (1 << prec):
            e2 = e + 1
            sig2 = q2 >> 1
        else:
            e2 = e
            sig2 = q2
        adj = 192 if single else 1536
        b_exp = e2 + adj + 1023
        b_frac = (sig2 & ((1 << (prec - 1)) - 1)) << shift
        fi = 1 if inexact2 else 0
        fr = 1 if inc2 else 0
        if inexact2:
            flags |= FPSCR_XX
        else:
            flags &= ~FPSCR_XX
        return ((1 << 63) if neg else 0) | (b_exp << 52) | b_frac, flags, fr, fi

    if sig == 0:
        return (NEG_ZERO if neg else POS_ZERO), flags, fr, fi

    if exp_final < emin:
        # Subnormal double representation (always normal when stored as double if single).
        if single:
            # Find exact exponent of subnormal single value in double format.
            # Value = sig * 2^(emin - (prec - 1))
            val_exp = (emin - (prec - 1)) + sig.bit_length() - 1
            b_exp = val_exp + 1023
            b_frac = (sig << (52 - (sig.bit_length() - 1))) & 0x000F_FFFF_FFFF_FFFF
        else:
            b_exp = 0
            b_frac = sig
    else:
        b_exp = exp_final + 1023
        b_frac = (sig & ((1 << (prec - 1)) - 1)) << shift

    return ((1 << 63) if neg else 0) | (b_exp << 52) | b_frac, flags, fr, fi


def _apply_exc(fpscr: int, new_flags: int, fr: int, fi: int, res_bits: int,
               update_fprf: bool = True, update_frfi: bool = True) -> int:
    old_sticky = fpscr & STICKY_EXC
    added = new_flags & ~old_sticky
    fpscr |= new_flags
    if added or (new_flags & FPSCR_FX):
        fpscr |= FPSCR_FX
    if update_frfi:
        fpscr &= ~(FPSCR_FR | FPSCR_FI)
        if fr:
            fpscr |= FPSCR_FR
        if fi:
            fpscr |= FPSCR_FI
    if update_fprf:
        fpscr = (fpscr & ~FPSCR_FPRF) | (classify_bits(res_bits) << 12)
    return recompute_fpscr_summary(fpscr)


def _pick_nan(ops: list[int]) -> int:
    for b in ops:
        if is_nan(b):
            return quiet_nan(b)
    return DEFAULT_QNAN


def fp_op(op: str, a: int, b: int, c: int, fpscr: int) -> tuple[int, int]:
    """Execute one PowerPC 603e FP arithmetic/convert/round op.

    Operand mapping follows MPCFPE32B:
      fadd/fsub/fdiv/fadds/fsubs/fdivs: (a, b)
      fmul/fmuls: (a, c)
      fmadd/fmsub/fnmadd/fnmsub (+s): (a, c, b)  -> a*c +/- b
      frsp/fctiw/fctiwz/fres/frsqrte: (b)
    Returns (result_bits, new_fpscr).
    """
    rn = fpscr & FPSCR_RN
    oe = bool(fpscr & FPSCR_OE)
    ue = bool(fpscr & FPSCR_UE)
    ve = bool(fpscr & FPSCR_VE)
    single = op.endswith("s") and op not in ("fres", "fsel", "mffs", "mcrfs")

    # Determine active operands for NaN/SNaN checks.
    if op in ("fadd", "fadds", "fsub", "fsubs", "fdiv", "fdivs"):
        ops = [a, b]
    elif op in ("fmul", "fmuls"):
        ops = [a, c]
    elif op in ("fmadd", "fmadds", "fmsub", "fmsubs", "fnmadd", "fnmadds", "fnmsub", "fnmsubs"):
        ops = [a, b, c]
    elif op in ("frsp", "fctiw", "fctiwz", "fres", "frsqrte"):
        ops = [b]
    else:
        raise ValueError(f"unsupported op {op}")

    flags = 0
    any_snan = any(is_snan(x) for x in ops)
    any_nan = any(is_nan(x) for x in ops)
    if any_snan:
        flags |= FPSCR_VXSNAN

    # PowerPC invalid-op handling with VE=1 suppresses result write? (Caller checks.)
    if any_nan:
        if op in ("fctiw", "fctiwz"):
            return 0x8000_0000, _apply_exc(fpscr, flags | FPSCR_VXCVI, 0, 0, 0x8000_0000, update_fprf=False)
        res = _pick_nan(ops)
        return res, _apply_exc(fpscr, flags, 0, 0, res)

    # Single-precision shortcut: fadd/fsub/fmul/fdiv/fmadd/fmsub/fnmadd/fnmsub
    if op in ("fadd", "fadds", "fsub", "fsubs"):
        is_sub = op.startswith("fsub")
        sb = sign_of(b) ^ (1 if is_sub else 0)
        b_eff = (b & 0x7FFF_FFFF_FFFF_FFFF) | (sb << 63)
        if is_inf(a) and is_inf(b_eff):
            if sign_of(a) != sign_of(b_eff):
                return DEFAULT_QNAN, _apply_exc(fpscr, flags | FPSCR_VXISI, 0, 0, DEFAULT_QNAN)
            return a, _apply_exc(fpscr, flags, 0, 0, a)
        if is_inf(a):
            return a, _apply_exc(fpscr, flags, 0, 0, a)
        if is_inf(b_eff):
            return b_eff, _apply_exc(fpscr, flags, 0, 0, b_eff)
        if is_zero(a) and is_zero(b_eff):
            if sign_of(a) == sign_of(b_eff):
                zs = sign_of(a)
            else:
                zs = 1 if rn == RN_MINF else 0
            res = NEG_ZERO if zs else POS_ZERO
            return res, _apply_exc(fpscr, flags, 0, 0, res)
        val = bits_to_fraction(a) + bits_to_fraction(b_eff)
        zs = 1 if rn == RN_MINF else 0
        res, fl, fr, fi = round_fraction(val, zs, rn, single, oe, ue)
        return res, _apply_exc(fpscr, flags | fl, fr, fi, res)

    if op in ("fmul", "fmuls"):
        zs = sign_of(a) ^ sign_of(c)
        if (is_inf(a) and is_zero(c)) or (is_zero(a) and is_inf(c)):
            return DEFAULT_QNAN, _apply_exc(fpscr, flags | FPSCR_VXIMZ, 0, 0, DEFAULT_QNAN)
        if is_inf(a) or is_inf(c):
            res = NEG_INF if zs else POS_INF
            return res, _apply_exc(fpscr, flags, 0, 0, res)
        if is_zero(a) or is_zero(c):
            res = NEG_ZERO if zs else POS_ZERO
            return res, _apply_exc(fpscr, flags, 0, 0, res)
        val = bits_to_fraction(a) * bits_to_fraction(c)
        res, fl, fr, fi = round_fraction(val, zs, rn, single, oe, ue)
        return res, _apply_exc(fpscr, flags | fl, fr, fi, res)

    if op in ("fdiv", "fdivs", "fres"):
        if op == "fres":
            # 603e fres behaves like fdivs(1.0, b) for sign/inf/zero/exact
            da, db = 0x3FF0_0000_0000_0000, b
            dsing = True
        else:
            da, db, dsing = a, b, single
        zs = sign_of(da) ^ sign_of(db)
        if is_zero(da) and is_zero(db):
            return DEFAULT_QNAN, _apply_exc(fpscr, flags | FPSCR_VXZDZ, 0, 0, DEFAULT_QNAN)
        if is_inf(da) and is_inf(db):
            return DEFAULT_QNAN, _apply_exc(fpscr, flags | FPSCR_VXIDI, 0, 0, DEFAULT_QNAN)
        if is_zero(db):
            res = NEG_INF if zs else POS_INF
            return res, _apply_exc(fpscr, flags | FPSCR_ZX, 0, 0, res)
        if is_inf(db) or is_zero(da):
            res = NEG_ZERO if zs else POS_ZERO
            return res, _apply_exc(fpscr, flags, 0, 0, res)
        if is_inf(da):
            res = NEG_INF if zs else POS_INF
            return res, _apply_exc(fpscr, flags, 0, 0, res)
        val = bits_to_fraction(da) / bits_to_fraction(db)
        res, fl, fr, fi = round_fraction(val, zs, rn, dsing, oe, ue)
        return res, _apply_exc(fpscr, flags | fl, fr, fi, res)

    if op == "frsqrte":
        sb = sign_of(b)
        if is_zero(b):
            res = NEG_INF if sb else POS_INF
            return res, _apply_exc(fpscr, flags | FPSCR_ZX, 0, 0, res)
        if sb:
            return DEFAULT_QNAN, _apply_exc(fpscr, flags | FPSCR_VXSQRT, 0, 0, DEFAULT_QNAN)
        if is_inf(b):
            return POS_ZERO, _apply_exc(fpscr, flags, 0, 0, POS_ZERO)
        # Approximate 1/sqrt(b) using high-precision Python float (caller uses tol).
        fv = struct.unpack(">d", struct.pack(">Q", b))[0]
        rv = 1.0 / math.sqrt(fv)
        res = struct.unpack(">Q", struct.pack(">d", rv))[0]
        return res, _apply_exc(fpscr, flags, 0, 0, res)

    if op in ("fmadd", "fmadds", "fmsub", "fmsubs", "fnmadd", "fnmadds", "fnmsub", "fnmsubs"):
        neg_all = op.startswith("fnm")
        is_sub = ("msub" in op) or ("nmsub" in op)
        prod_inf = is_inf(a) or is_inf(c)
        prod_zero = is_zero(a) or is_zero(c)
        if (is_inf(a) and is_zero(c)) or (is_zero(a) and is_inf(c)):
            return DEFAULT_QNAN, _apply_exc(fpscr, flags | FPSCR_VXIMZ, 0, 0, DEFAULT_QNAN)
        ps = sign_of(a) ^ sign_of(c)
        bs = sign_of(b) ^ (1 if is_sub else 0)
        if prod_inf and is_inf(b) and (ps != bs):
            return DEFAULT_QNAN, _apply_exc(fpscr, flags | FPSCR_VXISI, 0, 0, DEFAULT_QNAN)
        if prod_inf:
            rs = ps ^ (1 if neg_all else 0)
            res = NEG_INF if rs else POS_INF
            return res, _apply_exc(fpscr, flags, 0, 0, res)
        if is_inf(b):
            rs = bs ^ (1 if neg_all else 0)
            res = NEG_INF if rs else POS_INF
            return res, _apply_exc(fpscr, flags, 0, 0, res)
        if prod_zero and is_zero(b):
            if ps == bs:
                rs = ps
            else:
                rs = 1 if rn == RN_MINF else 0
            rs ^= (1 if neg_all else 0)
            res = NEG_ZERO if rs else POS_ZERO
            return res, _apply_exc(fpscr, flags, 0, 0, res)
        val = bits_to_fraction(a) * bits_to_fraction(c)
        if is_sub:
            val = val - bits_to_fraction(b)
        else:
            val = val + bits_to_fraction(b)
        if neg_all:
            val = -val
        zs = (1 if rn == RN_MINF else 0) ^ (1 if neg_all else 0)
        res, fl, fr, fi = round_fraction(val, zs, rn, single, oe, ue)
        return res, _apply_exc(fpscr, flags | fl, fr, fi, res)

    if op == "frsp":
        if is_inf(b) or is_zero(b):
            return b, _apply_exc(fpscr, flags, 0, 0, b)
        val = bits_to_fraction(b)
        res, fl, fr, fi = round_fraction(val, sign_of(b), rn, True, oe, ue)
        return res, _apply_exc(fpscr, flags | fl, fr, fi, res)

    if op in ("fctiw", "fctiwz"):
        rm = RN_ZERO if op == "fctiwz" else rn
        if is_inf(b):
            ival = 0x8000_0000 if sign_of(b) else 0x7FFF_FFFF
            return ival, _apply_exc(fpscr, flags | FPSCR_VXCVI, 0, 0, ival, update_fprf=False)
        if is_zero(b):
            return 0, _apply_exc(fpscr, flags, 0, 0, 0, update_fprf=False)
        val = bits_to_fraction(b)
        neg = val < 0
        aval = -val if neg else val
        q, inc, inexact = _round_div(aval.numerator, aval.denominator, neg, rm)
        signed = -q if neg else q
        if signed > 0x7FFF_FFFF:
            return 0x7FFF_FFFF, _apply_exc(fpscr, flags | FPSCR_VXCVI, 0, 0, 0x7FFF_FFFF, update_fprf=False)
        if signed < -0x8000_0000:
            return 0x8000_0000, _apply_exc(fpscr, flags | FPSCR_VXCVI, 0, 0, 0x8000_0000, update_fprf=False)
        fl = FPSCR_XX if inexact else 0
        return signed & 0xFFFF_FFFF, _apply_exc(fpscr, flags | fl, 1 if inc else 0, 1 if inexact else 0,
                                               signed & 0xFFFF_FFFF, update_fprf=False)

    raise ValueError(f"unhandled op {op}")


def double_to_single_bits(b: int) -> int:
    """Architected stfs conversion (MPCFPE32B Appendix D.7)."""
    s = (b >> 63) & 1
    e = (b >> 52) & 0x7FF
    f = b & 0x000F_FFFF_FFFF_FFFF
    if e > 896 or (e == 0 and f == 0):
        # WORD[0:1] = frS[0:1], WORD[2:31] = frS[5:34]
        return (((b >> 62) & 0x3) << 30) | ((b >> 29) & 0x3FFF_FFFF)
    if 874 <= e <= 896:
        mant = (1 << 52) | f
        shift = (897 - e) + 29
        return (s << 31) | ((mant >> shift) & 0x7F_FFFF)
    return s << 31


def single_to_double_bits(w: int) -> int:
    """Architected lfs conversion (MPCFPE32B Appendix D.6)."""
    s = (w >> 31) & 1
    e = (w >> 23) & 0xFF
    f = w & 0x7F_FFFF
    if e == 0:
        if f == 0:
            return s << 63
        # Normalize single denormal into double normal.
        exp_d = 1023 - 126
        while (f & 0x80_0000) == 0:
            f <<= 1
            exp_d -= 1
        f &= 0x7F_FFFF
        return (s << 63) | (exp_d << 52) | (f << 29)
    if e == 0xFF:
        return (s << 63) | (0x7FF << 52) | (f << 29)
    return (s << 63) | ((e + 1023 - 127) << 52) | (f << 29)


def _selftest(n: int = 100_000) -> int:
    rng = random.Random(20261225)
    specials = [
        0x0000_0000_0000_0000, 0x8000_0000_0000_0000,
        0x0000_0000_0000_0001, 0x8000_0000_0000_0001,
        0x000F_FFFF_FFFF_FFFF, 0x0010_0000_0000_0000,
        0x3FF0_0000_0000_0000, 0xBFF0_0000_0000_0000,
        0x7FEF_FFFF_FFFF_FFFF, 0xFFEF_FFFF_FFFF_FFFF,
        0x7FF0_0000_0000_0000, 0xFFF0_0000_0000_0000,
        0x7FF8_0000_0000_0000,
    ]
    def rand_d() -> int:
        if rng.random() < 0.08:
            return rng.choice(specials)
        return rng.getrandbits(64)

    def to_f(b: int) -> float:
        return struct.unpack(">d", struct.pack(">Q", b))[0]

    def from_f(v: float) -> int:
        return struct.unpack(">Q", struct.pack(">d", v))[0]

    mismatches = 0
    for i in range(n):
        ab, bb = rand_d(), rand_d()
        if is_nan(ab) or is_nan(bb):
            continue
        af, bf = to_f(ab), to_f(bb)
        for op, py_fn in (
            ("fadd", lambda x, y: x + y),
            ("fsub", lambda x, y: x - y),
            ("fmul", lambda x, y: x * y),
            ("fdiv", lambda x, y: x / y),
        ):
            try:
                py_v = py_fn(af, bf)
                py_b = from_f(py_v)
            except ZeroDivisionError:
                if is_zero(ab):
                    py_b = DEFAULT_QNAN
                else:
                    py_b = NEG_INF if (sign_of(ab) ^ sign_of(bb)) else POS_INF
            got, _ = fp_op(op, ab, bb if op != "fmul" else 0, bb if op == "fmul" else 0, 0)
            if is_nan(py_b) and is_nan(got):
                continue
            if got != py_b:
                print(f"FAIL {op} i={i}: a={ab:#x} b={bb:#x} got={got:#x} py={py_b:#x}")
                mismatches += 1
                if mismatches >= 10:
                    return 1

        if hasattr(math, "fma") and (i % 4 == 0):
            cb = rand_d()
            if not is_nan(cb):
                cf = to_f(cb)
                try:
                    py_v = math.fma(af, cf, bf)
                    py_b = from_f(py_v)
                except ValueError:
                    py_b = DEFAULT_QNAN
                except OverflowError:
                    ps = sign_of(ab) ^ sign_of(cb)
                    py_b = NEG_INF if (ps if not is_inf(bb) else sign_of(bb)) else POS_INF
                got, _ = fp_op("fmadd", ab, bb, cb, 0)
                if not (is_nan(py_b) and is_nan(got)) and got != py_b:
                    print(f"FAIL fmadd i={i}: a={ab:#x} c={cb:#x} b={bb:#x} got={got:#x} py={py_b:#x}")
                    mismatches += 1
                    if mismatches >= 10:
                        return 1

    print(f"PASS (fpref selftest): {n} random double pairs checked (add/sub/mul/div"
          + (" + math.fma" if hasattr(math, "fma") else "") + ")")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--count", type=int, default=100_000)
    args = ap.parse_args()
    if args.selftest:
        return _selftest(args.count)
    ap.print_help()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
