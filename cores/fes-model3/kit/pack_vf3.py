#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Pack a local Virtua Fighter 3 (vf3.zip) MAME ROM set into Model 3 Bank B segment files.

Emits raw little-endian Bank B images (zero hardcoded paths; never commit output ROMs):
  - fixed_crom.bin    -> Bank B 0x0080_0000 (8 MiB)
  - vrom.bin          -> Bank B 0x0400_0000 (32 MiB)
  - banked_crom.bin   -> Bank B 0x0800_0000 (64 MiB; second 64 MiB mirrors it)
  - sound_prg.bin     -> Bank B 0x0620_0000 (512 KiB)
  - sound_samples.bin -> Bank B 0x0700_0000 (8 MiB; mirrored at 0x0780_0000)
"""
from __future__ import annotations

from argparse import ArgumentParser
from pathlib import Path
import zipfile


def load_be_interleave(zf: zipfile.ZipFile, files: list[str], dst: bytearray, base_off: int) -> None:
    for f_idx, name in enumerate(files):
        d = zf.read(name)
        mv = memoryview(d)
        # Swap each 16-bit halfword and interleave 4 chips across each 64-bit word
        for i in range(0, len(d) - 1, 2):
            o = base_off + (i // 2) * 8 + f_idx * 2
            dst[o + 0] = mv[i + 1]
            dst[o + 1] = mv[i + 0]


def main() -> int:
    p = ArgumentParser(description=__doc__)
    p.add_argument("--zip", type=Path, required=True, help="Path to local vf3.zip")
    p.add_argument("--out", type=Path, required=True, help="Output directory for Bank B bins")
    args = p.parse_args()

    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)

    fixed_crom = bytearray(0x800000)   # 8 MiB
    banked_crom = bytearray(0x4000000) # 64 MiB (mirror 0x0C00_0000 = 0x0800_0000 on load)
    vrom = bytearray(0x2000000)        # 32 MiB

    with zipfile.ZipFile(args.zip, "r") as zf:
        load_be_interleave(zf, ["epr-19230d.20", "epr-19229d.19", "epr-19228d.18", "epr-19227d.17"],
                           fixed_crom, 0x600000)
        load_be_interleave(zf, ["mpr-19196.4", "mpr-19195.3", "mpr-19194.2", "mpr-19193.1"],
                           banked_crom, 0x0000000)
        load_be_interleave(zf, ["mpr-19200.8", "mpr-19199.7", "mpr-19198.6", "mpr-19197.5"],
                           banked_crom, 0x1000000)
        load_be_interleave(zf, ["mpr-19204.12", "mpr-19203.11", "mpr-19202.10", "mpr-19201.9"],
                           banked_crom, 0x2000000)
        load_be_interleave(zf, ["mpr-19208.16", "mpr-19207.15", "mpr-19206.14", "mpr-19205.13"],
                           banked_crom, 0x3000000)
        fixed_crom[0:0x600000] = banked_crom[0:0x600000]
        for f_idx in range(16):
            name = f"mpr-{19211 + f_idx}.{26 + f_idx}"
            d = zf.read(name)
            for i in range(0, len(d) - 1, 2):
                o = (i // 2) * 32 + f_idx * 2
                vrom[o + 0] = d[i + 0]
                vrom[o + 1] = d[i + 1]

        sound_prg = zf.read("epr-19231.21")
        sound_samples = zf.read("mpr-19209.22") + zf.read("mpr-19210.24")

    (out / "fixed_crom.bin").write_bytes(fixed_crom)
    (out / "vrom.bin").write_bytes(vrom)
    (out / "banked_crom.bin").write_bytes(banked_crom)
    (out / "sound_prg.bin").write_bytes(sound_prg)
    (out / "sound_samples.bin").write_bytes(sound_samples)
    print(f"Packed VF3 Bank B images into {out}")
    print(f"  fixed_crom.bin    : {len(fixed_crom)} bytes (reset @ 0x700100 = {fixed_crom[0x700100:0x700104].hex()})")
    print(f"  vrom.bin          : {len(vrom)} bytes")
    print(f"  banked_crom.bin   : {len(banked_crom)} bytes")
    print(f"  sound_prg.bin     : {len(sound_prg)} bytes")
    print(f"  sound_samples.bin : {len(sound_samples)} bytes")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
