#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Compare Verilator PPC 603e output dump against Unicorn expected dump."""
import struct
import sys

OUT_STRIDE = 148
NAMES = [f"r{i}" for i in range(32)] + ["CR", "XER", "LR", "CTR", "MEM_FNV"]


def main():
    if len(sys.argv) < 3:
        sys.exit(f"usage: {sys.argv[0]} ACTUAL EXPECTED [IMAGE]")
    actual = open(sys.argv[1], "rb").read()
    expected = open(sys.argv[2], "rb").read()
    if len(actual) != len(expected):
        sys.exit(f"FAIL: size mismatch actual={len(actual)} expected={len(expected)}")
    ntests = len(expected) // OUT_STRIDE
    descs = None
    if len(sys.argv) >= 4:
        img = open(sys.argv[3], "rb").read()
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
