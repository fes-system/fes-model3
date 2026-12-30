# SPDX-License-Identifier: GPL-3.0-or-later
"""Arithmetic and latency checks for both FPU issue schedules."""

from random import Random

from fpref import FPSCR_UE, FPSCR_XE, fp_op


# fp_op_t in ppc603e_fp_cvt.sv
SINGLE = {"fadds": 2, "fsubs": 4, "fmuls": 6, "fmadds": 10, "fmsubs": 12,
       "fnmadds": 14, "fnmsubs": 16, "frsp": 20}
OPS = {**SINGLE, "fdiv": 7, "fmadd": 9}
ONE = 1023 << 52
SIGN = 1 << 63


def case(name, a, b, c, fpscr, cycles=0):
    result, status = fp_op(name, a, b, c, fpscr)
    # The 150 MHz schedule registers the multiplier operands before issue.
    product = name in ("fmuls", "fmadds", "fmsubs", "fnmadds", "fnmsubs")
    staged = cycles + 1 if cycles and product else cycles
    fields = (OPS[name], a, b, c, fpscr, result, status, cycles, staged)
    print(*(format(n, "x") for n in fields))


def operand(rand):
    fraction = rand.getrandbits(52)
    if rand.getrandbits(1):
        fraction &= ~((1 << 29) - 1)
    return (rand.getrandbits(1) << 63) | (rand.randrange(991, 1056) << 52) | fraction


def main():
    rand = Random(623)
    # Latency bounds for both schedules include the edge which accepts the inputs.
    case("fadds", ONE, ONE, 0, 0, 2)
    case("fsubs", ONE + (1 << 43), ONE, 0, 0, 3)
    case("fmuls", ONE, 0, ONE, 0, 2)
    case("fmadds", ONE, ONE, ONE, 0, 3)
    case("fnmadds", ONE, SIGN, ONE, 0, 2)
    for rn in range(4):
        # Exact midpoint at the guard digit of a sum near 2. Carry
        # through every possible run of low ones, into the exponent
        # for length 23. Include either side of the midpoint.
        for sign in (0, SIGN):
            for ones in range(24):
                a = ONE + (((1 << ones) - 1) << 29)
                for delta in (-1, 0, 1):
                    b = a + (1 << 29) + delta
                    case("fadds", sign | a, sign | b, 0, rn, 2)
        # Even with the +192 adjustment the result can be below -126.
        # The normal precision carry must not enter subnormal repacking.
        # 2^-1074 * (1 - 2^-53) carries on rounding to nearest.
        case("fmuls", 1, 0, ONE - 1, FPSCR_UE | rn)
        case("fmadds", 1, 1, SIGN | ((1023 - 64) << 52), FPSCR_UE | rn)
        case("frsp", 0, 1, 0, FPSCR_UE | rn)
        case("fmuls", 1, 0, ONE, FPSCR_UE | rn)
        # Check each leading-bit position and simultaneous normalization
        # of operands with different exponents. Include both precisions.
        for i in range(52):
            tiny = 1 << i
            other = 1 << (51 - i)
            case("fdiv", tiny, other, 0, rn)
            case("fmadd", tiny, SIGN | other, 1 << ((i * 5) % 52), FPSCR_UE | rn)
            case("fmadds", tiny, other, ONE, FPSCR_UE | rn)
            case("fmuls", ONE - 1, 0, tiny, rn)
        # Exact ties with either product leading bit. 1.5 times an odd
        # low digit gives a half unit. Above 2 the unit doubles, so use
        # even digits. Vary only the low double bit to test sticky.
        for sign in (0, SIGN):
            a = (ONE + (1 << 51)) | sign
            for high in (0, 1):
                for odd in (1, 3):
                    c = ONE + (high << 51) + (odd << (29 + high))
                    for delta in (-1, 0, 1):
                        for op in ("fmuls", "fmadds", "fnmadds", "fmsubs", "fnmsubs"):
                            case(op, a, SIGN, c + delta, rn | FPSCR_XE, 2 if not delta else 0)
        # Positive and negative exact cancellation, including -0.
        case("fsubs", ONE, ONE, 0, rn, 2)
        case("fnmsubs", ONE, ONE, ONE, rn, 3)
        for shift in range(1, 53):
            case("fsubs", ONE, ONE + (1 << (52 - shift)), 0, rn)
            case("fmsubs", ONE + (1 << (52 - shift)), ONE, ONE - 2, rn)
        for sign in (0, SIGN):
            for exponent in (-149, -127, -126, -123, -111, 0, 125, 126, 127):
                base = ((1023 + exponent) << 52) | sign
                for delta in (-1, 0, 1):
                    # Just below, at and above half an ULP with a carry.
                    case("fmuls", base + (1 << 52) - (1 << 28) + delta, 0, ONE, rn)
        for _ in range(1024):
            case(rand.choice(tuple(SINGLE)), operand(rand), operand(rand), operand(rand), rn | FPSCR_XE)


if __name__ == "__main__":
    main()
