# SPDX-License-Identifier: GPL-3.0-or-later
# Simulations of the FES PowerPC 603e integer core.
# Run from anywhere: make -C <this directory> TARGET
#   test    lint + random (4 modes) + except + prog (no network, Unicorn, or Docker)
#   lint    Verilator --lint-only -Wall
#   random  20,000 random instructions against Unicorn 603e under 4 bus/IRQ/tb modes
#   except  directed exception, privilege, alignment, DEC, EXT IRQ, dcbz, lwarx, lsw*
#   prog    freestanding C torture program under random waits and interrupts
#   images  rebuilds images.tar.xz (needs UNICORN_PY and DOCKER_CROSS)

VERILATOR ?= verilator
RTL       := ../../rtl/ppc603e
BUILD     ?= build
JOBS      ?= $(shell nproc)
PYTHON    ?= python3
UNICORN_PY ?= python3
DOCKER_CROSS ?= fes-model3-ppc-cross:local
COUNT     ?= 20000
SEED      ?= 1

SRCS := $(addprefix $(RTL)/, \
	ppc603e_pkg.sv ppc603e_regfile.sv ppc603e_alu.sv ppc603e_rotate.sv \
	ppc603e_muldiv.sv ppc603e_decode.sv ppc603e_spr.sv ppc603e_except.sv \
	ppc603e_lsu.sv ppc603e.sv)
VFLAGS := -Wall -Wno-DECLFILENAME -Wno-UNUSEDSIGNAL -Wno-UNUSEDPARAM --top-module ppc603e
SIM    := $(BUILD)/sim/Vppc603e
IMAGES := $(BUILD)/images

.PHONY: test lint random except prog images clean

test: lint random except prog

lint:
	$(VERILATOR) --lint-only $(VFLAGS) $(SRCS)

$(SIM): $(SRCS) sim_main.cpp
	@mkdir -p $(BUILD)
	$(VERILATOR) --cc --exe --build -j $(JOBS) -O3 --x-assign fast --x-initial fast \
		--no-timing $(VFLAGS) -CFLAGS "-O2 -std=c++17" \
		--Mdir $(BUILD)/sim $(SRCS) $(abspath sim_main.cpp) > $(BUILD)/sim.log || { tail -40 $(BUILD)/sim.log; exit 1; }

$(IMAGES)/random.bin: images.tar.xz
	@mkdir -p $(IMAGES)
	$(PYTHON) -c "import tarfile; t=tarfile.open('$<'); t.extractall('$(IMAGES)', **({'filter':'data'} if hasattr(tarfile,'data_filter') else {}))"
	@touch $@

random: $(SIM) $(IMAGES)/random.bin
	$(SIM) random $(IMAGES)/random.bin $(IMAGES)/out1.bin --seed 1 --max 50000000
	$(PYTHON) compare.py $(IMAGES)/out1.bin $(IMAGES)/random.expected $(IMAGES)/random.bin
	$(SIM) random $(IMAGES)/random.bin $(IMAGES)/out2.bin --waits --seed 2 --max 80000000
	$(PYTHON) compare.py $(IMAGES)/out2.bin $(IMAGES)/random.expected $(IMAGES)/random.bin
	$(SIM) random $(IMAGES)/random.bin $(IMAGES)/out3.bin --waits --irq --seed 3 --max 80000000
	$(PYTHON) compare.py $(IMAGES)/out3.bin $(IMAGES)/random.expected $(IMAGES)/random.bin
	$(SIM) random $(IMAGES)/random.bin $(IMAGES)/out4.bin --waits --irq --tb --seed 4 --max 80000000
	$(PYTHON) compare.py $(IMAGES)/out4.bin $(IMAGES)/random.expected $(IMAGES)/random.bin

except: $(SIM) $(IMAGES)/random.bin
	$(SIM) except $(IMAGES)/except.fesb --max 500000

prog: $(SIM) $(IMAGES)/random.bin
	$(SIM) prog $(IMAGES)/prog.fesb --expect $$(cat $(IMAGES)/prog.checksum) --max 5000000
	$(SIM) prog $(IMAGES)/prog.fesb --expect $$(cat $(IMAGES)/prog.checksum) --waits --irq --tb --seed 7 --max 10000000

images:
	@mkdir -p $(IMAGES)
	$(UNICORN_PY) gen.py $(IMAGES)/random.bin $(IMAGES)/random.expected --count $(COUNT) --seed $(SEED)
	docker run --rm -u $$(id -u):$$(id -g) -v $(CURDIR):/work -w /work $(DOCKER_CROSS) \
		powerpc-linux-gnu-gcc -mcpu=603e -msoft-float -O2 -ffreestanding -fno-builtin -nostdlib \
		-Wl,-T,link.ld -Wl,--build-id=none -Wl,-z,noexecstack \
		-o $(BUILD)/images/except.elf program.S
	$(PYTHON) elf2fesb.py $(IMAGES)/except.elf $(IMAGES)/except.fesb
	docker run --rm -u $$(id -u):$$(id -g) -v $(CURDIR):/work -w /work $(DOCKER_CROSS) \
		powerpc-linux-gnu-gcc -mcpu=603e -msoft-float -O2 -ffreestanding -fno-builtin -nostdlib \
		-Wl,-T,prog_link.ld -Wl,--build-id=none -Wl,-z,noexecstack \
		-o $(BUILD)/images/prog.elf prog_start.S torture.c -lgcc
	$(UNICORN_PY) elf2fesb.py $(IMAGES)/prog.elf $(IMAGES)/prog.fesb --unicorn-checksum > $(IMAGES)/prog.checksum
	tar -C $(IMAGES) -cJf images.tar.xz random.bin random.expected except.fesb prog.fesb prog.checksum
	@ls -lh images.tar.xz

clean:
	rm -rf $(BUILD)
