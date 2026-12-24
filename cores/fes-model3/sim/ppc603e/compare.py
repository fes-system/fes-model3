#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Compare Verilator PPC 603e output dump against Unicorn expected dump."""
import math
import struct
import sys

OUT_STRIDE = 148
FP_OUT_STRIDE = 264
NAMES = [f"r{i}" for i in range(32)] + ["CR", "XER", "LR", "CTR", "MEM_FNV"]
FP_EST_MASK = 0x8206_0000  # FX (bit 0), XX (bit 6), FR (bit 13), FI (bit 14) on fres/frsqrte
FP_EST_TOL = 1.0 / 32.0    # relative error < 2^-5


def _fp_close(got_u64: int, exp_u64: int) -> bool:
    if got_u64 == exp_u64:
        return True
    ge = (got_u64 >> 52) & 0x7FF
    ee = (exp_u64 >> 52) & 0x7FF
    gf = got_u64 & 0x000F_FFFF_FFFF_FFFF
    ef = exp_u64 & 0x000F_FFFF_FFFF_FFFF
    # NaN matches NaN; inf matches inf with same sign; zero matches zero with same sign
    if ee == 0x7FF and ef != 0:
        return ge == 0x7FF and gf != 0
    if ee == 0x7FF or ge == 0x7FF:
        return got_u64 == exp_u64
    gv = struct.unpack(">d", struct.pack(">Q", got_u64))[0]
    ev = struct.unpack(">d", struct.pack(">Q", exp_u64))[0]
    if ev == 0.0:
        return gv == 0.0 and ((got_u64 ^ exp_u64) >> 63) == 0
    # Subnormal/overflow estimate edge cases: allow up to 2^-5 relative error
    return abs(gv - ev) / abs(ev) < FP_EST_TOL


def compare_fp(actual: bytes, expected: bytes, img: bytes | None) -> None:
    if len(actual) != len(expected):
        sys.exit(f"FAIL (fp): size mismatch actual={len(actual)} expected={len(expected)}")
    ntests = len(expected) // FP_OUT_STRIDE
    descs = None
    if img:
        _, cnt, _, cl, rl, il, dl, _, _ = struct.unpack(">4s8I", img[:36])
        doff = 36 + cl + rl + il
        descs = img[doff:doff + dl]

    bad = 0
    for i in range(ntests):
        off = i * FP_OUT_STRIDE
        a = actual[off:off + FP_OUT_STRIDE]
        e = expected[off:off + FP_OUT_STRIDE]
        if a == e:
            continue
        af = struct.unpack(">32Q2I", a)
        ef = struct.unpack(">32Q2I", e)
        is_tol = False
        op_idx = -1
        d = None
        if descs:
            d = struct.unpack(">12I", descs[i * 48:(i + 1) * 48])
            op_idx = d[1]
            is_tol = bool(d[10] & 1)
        # Op indices match fpgen.FP_OPS: fctiw=20, fctiwz=21, mtfsf=29, mtfsfi=30, mtfsb0=31, mtfsb1=32
        is_fctiw = op_idx in (20, 21)
        is_mtfs = op_idx in (29, 30, 31, 32)
        diffs = []
        for k in range(32):
            if af[k] != ef[k]:
                if is_tol and k == 11 and _fp_close(af[k], ef[k]):
                    continue
                if is_fctiw and k == 11 and (af[k] & 0xFFFFFFFF) == (ef[k] & 0xFFFFFFFF):
                    # MPCFPE32B Appendix D.4.2: upper 32 bits of fctiw* frD are undefined.
                    continue
                diffs.append(f"f{k}: got={af[k]:016x} exp={ef[k]:016x}")
        afp, efp = af[32], ef[32]
        acr, ecr = af[33], ef[33]
        if is_tol:
            afp_m = afp & ~FP_EST_MASK
            efp_m = efp & ~FP_EST_MASK
            if afp_m != efp_m:
                diffs.append(f"FPSCR: got={afp:08x} exp={efp:08x}")
            if (acr & 0xF0FF_FFFF) != (ecr & 0xF0FF_FFFF):
                diffs.append(f"CR: got={acr:08x} exp={ecr:08x}")
        else:
            fpscr_mask = 0
            if is_fctiw:
                fpscr_mask |= 0x0001_F000  # MPCFPE32B Appendix D.4.2: FPRF undefined on fctiw*
            if is_mtfs:
                fpscr_mask |= 0x0000_0800  # FPSCR bit 20 is reserved
            if (afp & ~fpscr_mask) != (efp & ~fpscr_mask):
                diffs.append(f"FPSCR: got={afp:08x} exp={efp:08x}")
            if acr != ecr:
                diffs.append(f"CR: got={acr:08x} exp={ecr:08x}")
        if diffs:
            info = ""
            if d:
                va = (d[2] << 32) | d[3]
                vb = (d[4] << 32) | d[5]
                vc = (d[6] << 32) | d[7]
                info = f" inst={d[0]:08x} op={d[1]} a={va:016x} b={vb:016x} c={vc:016x} fpscr={d[8]:08x}"
            print(f"MISMATCH fp test {i}{info}: " + ", ".join(diffs[:4]))
            bad += 1
            if bad >= 20:
                print("... stopping after 20 mismatches")
                break
    if bad:
        sys.exit(f"FAIL (fp): {bad} mismatch(es) in {ntests} tests")
    print(f"PASS (fp): {ntests} of {ntests} FP random tests match oracle")


def main():
    args = sys.argv[1:]
    fp_mode = False
    if "--fp" in args:
        fp_mode = True
        args.remove("--fp")
    if len(args) < 2:
        sys.exit(f"usage: {sys.argv[0]} [--fp] ACTUAL EXPECTED [IMAGE]")
    actual = open(args[0], "rb").read()
    expected = open(args[1], "rb").read()
    img = open(args[2], "rb").read() if len(args) >= 3 else None
    if fp_mode:
        compare_fp(actual, expected, img)
        return
    if len(actual) != len(expected):
        sys.exit(f"FAIL: size mismatch actual={len(actual)} expected={len(expected)}")
    ntests = len(expected) // OUT_STRIDE
    descs = None
    if img:
        _, cnt, _, cl, rl, il, dl, _, _ = struct.unpack(">4s8I", img[:36])
        doff = 36 + cl + rl + il
        descs = img[doff:doff + dl]

    bad = 0
    for i in range(ntests):
        off = i * OUT_STRIDE
        a = actual[off:off + OUT_STRIDE]
        e = expected[off:off + OUT_STRIDE]
        if a != e:
            av = struct.unpack(">37I", a)
            ev = struct.unpack(">37I", e)
            diffs = [f"{NAMES[k]}: got={av[k]:08x} exp={ev[k]:08x}" for k in range(37) if av[k] != ev[k]]
            inst_s = ""
            if descs:
                d = struct.unpack(">12I", descs[i * 48:(i + 1) * 48])
                inst_s = f" inst={d[0]:08x} va={d[3]:08x} vb={d[4]:08x} vs={d[5]:08x} xer={d[7]:08x} mask={d[11]}"
            print(f"MISMATCH test {i}{inst_s}: " + ", ".join(diffs[:6]))
            bad += 1
            if bad >= 20:
                print("... stopping after 20 mismatches")
                break
    if bad:
        sys.exit(f"FAIL: {bad} mismatch(es) in {ntests} tests")
    print(f"PASS: {ntests} of {ntests} random tests match Unicorn 603e")


if __name__ == "__main__":
    main()
