# SPDX-License-Identifier: GPL-3.0-or-later
# The Sega Model 3 family's make targets. FES's misteross Makefile includes this file.

.PHONY: sim-fes-model3 sim-fes-model3-periph sim-fes-model3-sound sim-fes-model3-real3d sim-fes-model3-sys sim-fes-model3-de25 sim-fes-model3-ppc603e
sim-fes-model3: sim-fes-model3-periph sim-fes-model3-sound sim-fes-model3-real3d sim-fes-model3-sys sim-fes-model3-de25 sim-fes-model3-ppc603e

sim-fes-model3-periph:
	$(require_local_sim)
	$(MAKE) -C cores/fes-model3/sim/periph test VERILATOR="$(VERILATOR)" BUILD="../../../../build/sim/fes-model3/periph"

sim-fes-model3-sound:
	$(require_local_sim)
	$(MAKE) -C cores/fes-model3/sim/sound test VERILATOR="$(VERILATOR)" BUILD="../../../../build/sim/fes-model3/sound"

sim-fes-model3-real3d:
	$(require_local_sim)
	$(MAKE) -C cores/fes-model3/sim/real3d test VERILATOR="$(VERILATOR)" BUILD="../../../../build/sim/fes-model3/real3d"

sim-fes-model3-sys:
	$(require_local_sim)
	$(MAKE) -C cores/fes-model3/sim/sys test VERILATOR="$(VERILATOR)" BUILD="../../../../build/sim/fes-model3/sys"

sim-fes-model3-de25:
	$(require_local_sim)
	$(MAKE) -C cores/fes-model3/sim/de25 test VERILATOR="$(VERILATOR)" BUILD="../../../../build/sim/fes-model3/de25"

sim-fes-model3-ppc603e:
	$(require_local_sim)
	$(MAKE) -C cores/fes-model3/sim/ppc603e test VERILATOR="$(VERILATOR)" BUILD="../../../../build/sim/fes-model3/ppc603e"
