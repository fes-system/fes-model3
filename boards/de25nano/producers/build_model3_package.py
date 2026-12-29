#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Build the standard DE25 Sega Model 3 Step 1.0 package; retain candidates and never program hardware.

The machine and its gates are in build_machine_package.py. Model 3 uses Bank B
LPDDR4 for guest ROM/RAM/texture memory, an HPS DDR capture window for CPU-HDMI
scanout, and the 64-byte fes.fabric.de25-model3-loader endpoint.
"""
from __future__ import annotations

QUARTUS_NEEDS_VENDOR = "de25"
from pathlib import Path
import sys

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[3]))

from boards.de25nano.producers.build_machine_package import ABI, Machine, SourceNotice
from boards.de25nano.producers.build_menu_package import execution_environment, execution_inputs  # noqa: F401

RECIPE = "boards/de25nano/producers/build_model3_package.py"
SEED = 2
SOURCE_NOTICE = SourceNotice(
    license="GPL-3.0-or-later",
    summary=(
        "FES Sega Model 3 Step 1.0 RTL (GPL-3.0-or-later) from https://github.com/fes-system/fes-model3: "
        "clean-room PowerPC 603e, Real3D, SCSP, Tilegen, peripherals, and DE25 LPDDR4/CPU-HDMI integration.",
        "Game ROMs are uploaded at launch from the user's library and are not part of this package.",
    ),
)

MACHINE = Machine(
    recipe=RECIPE,
    directory="model3",
    core_id="fes.model3",
    rom_id=None,
    name="Sega Model 3",
    version="0.1.0",
    descriptions={
        "step1": (
            "Standard DE25 Sega Model 3 Step 1.0/1.5 core with clean-room 150 MHz PowerPC 603e, "
            "Real3D renderer, SCSP + shared m68000 sound board, Bank B LPDDR4 memory, and shared CPU-HDMI scanout."
        ),
    },
    interfaces=(
        ("fes.memory.hps-ddr", 1, 0),
        ("fes.fabric.de25-model3-loader", 1, 0),
        ("fes.capture.de25-native", 1, 0, False),
    ),
    abi_minor=0,
    source_notice=SOURCE_NOTICE,
)


def _require_clean_source(root, *, identity_version=2, pinned_inputs=(RECIPE, ABI)):
    return MACHINE.require_clean_source(root)


def _authenticate_tools(root, *, cache_root=None):
    return MACHINE.authenticate(root)


def create_build_record(*arguments, seed=SEED, **keywords):
    return MACHINE.create_build_record(*arguments, seed=seed, **keywords)


manifest = MACHINE.manifest


def build(*arguments, seed=SEED, **keywords):
    return MACHINE.build(*arguments, seed=seed, **keywords)


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if not any(argument == "--seed" or argument.startswith("--seed=") for argument in argv):
        argv += ["--seed", str(SEED)]
    MACHINE.main(__doc__, argv)


if __name__ == "__main__":
    main()
