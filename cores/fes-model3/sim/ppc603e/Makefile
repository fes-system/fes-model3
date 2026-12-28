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
	ppc603e_fp_cvt.sv ppc603e_pkg.sv ppc603e_mmu.sv ppc603e_sdpram.sv ppc603e_regfile.sv ppc603e_fpr.sv \
	ppc603e_fp_mul.sv ppc603e_fp_div.sv ppc603e_fp_rsqrte.sv ppc603e_fpu.sv \
	ppc603e_icache.sv ppc603e_dcache.sv \
	ppc603e_alu.sv ppc603e_rotate.sv ppc603e_muldiv.sv ppc603e_decode.sv \
	ppc603e_spr.sv ppc603e_except.sv ppc603e_lsu.sv ppc603e.sv)
VFLAGS := -Wall -Wno-DECLFILENAME -Wno-UNUSEDSIGNAL -Wno-UNUSEDPARAM --top-module ppc603e
DC_SIM := $(BUILD)/dcache/Vppc603e_dcache
DIV_SIM := $(BUILD)/fp_div/Vppc603e_fp_div
IC_SIM := $(BUILD)/icache/Vppc603e_icache
TB_SPR_SIM := $(BUILD)/tb_spr/Vppc603e
SIM    := $(BUILD)/sim/Vppc603e
IMAGES := $(BUILD)/images
FP_COUNT ?= 20000
FP_SEED  ?= 11

.PHONY: test lint random fprandom except exc2 ckstp fp mmu cache icache dcache fp-div fpu tb-spr pipeline prog prog-mmu prog-mmu-cache fptorture fptorture-mmu fpref-selftest images clean

test: lint fpref-selftest random fprandom except exc2 ckstp fp mmu cache icache dcache fp-div fpu tb-spr pipeline prog prog-mmu prog-mmu-cache fptorture fptorture-mmu

fpref-selftest:
	$(PYTHON) fpref.py --selftest

lint:
	$(VERILATOR) --lint-only $(VFLAGS) $(SRCS)

$(BUILD)/fpu-cases: fpu_cases.py fpref.py
	@mkdir -p $(BUILD)
	$(PYTHON) fpu_cases.py > $@.tmp && mv $@.tmp $@

$(BUILD)/fpu%/Vppc603e_fpu: $(filter $(RTL)/ppc603e_fp_%.sv $(RTL)/ppc603e_fpu.sv,$(SRCS)) tb_fpu.cpp
	@mkdir -p $(BUILD)
	$(VERILATOR) --cc --exe --build -j $(JOBS) -O3 --no-timing $(VFLAGS:ppc603e=ppc603e_fpu) \
		"-GFOLD_SINGLE=1'b$*" -CFLAGS "-DFOLDED=$*" --Mdir $(BUILD)/fpu$* \
		$(filter %.sv,$^) $(abspath tb_fpu.cpp) > $(BUILD)/fpu$*.log || { tail -40 $(BUILD)/fpu$*.log; exit 1; }

fpu: $(BUILD)/fpu-cases $(BUILD)/fpu0/Vppc603e_fpu $(BUILD)/fpu1/Vppc603e_fpu
	$(BUILD)/fpu0/Vppc603e_fpu < $<
	$(BUILD)/fpu1/Vppc603e_fpu < $<

$(DIV_SIM): $(RTL)/ppc603e_fp_div.sv tb_fp_div.cpp
	@mkdir -p $(BUILD)
	$(VERILATOR) --cc --exe --build -j $(JOBS) -O3 --no-timing $(VFLAGS:ppc603e=ppc603e_fp_div) \
		--Mdir $(BUILD)/fp_div $(filter %.sv,$^) $(abspath tb_fp_div.cpp) > $(BUILD)/fp_div.log || { tail -40 $(BUILD)/fp_div.log; exit 1; }

fp-div: $(DIV_SIM)
	$(DIV_SIM)

$(IC_SIM): $(RTL)/ppc603e_sdpram.sv $(RTL)/ppc603e_icache.sv tb_icache.cpp
	@mkdir -p $(BUILD)
	$(VERILATOR) --cc --exe --build -j $(JOBS) -O3 --no-timing $(VFLAGS:ppc603e=ppc603e_icache) \
		--Mdir $(BUILD)/icache $(filter %.sv,$^) $(abspath tb_icache.cpp) > $(BUILD)/icache.log || { tail -40 $(BUILD)/icache.log; exit 1; }

icache: $(IC_SIM)
	$(IC_SIM)

$(DC_SIM): $(RTL)/ppc603e_sdpram.sv $(RTL)/ppc603e_dcache.sv tb_dcache.cpp
	@mkdir -p $(BUILD)
	$(VERILATOR) --cc --exe --build -j $(JOBS) -O3 --no-timing $(VFLAGS:ppc603e=ppc603e_dcache) "-GCOHERENT_WT=1'b1" \
		--Mdir $(BUILD)/dcache $(filter %.sv,$^) $(abspath tb_dcache.cpp) > $(BUILD)/dcache.log || { tail -40 $(BUILD)/dcache.log; exit 1; }

dcache: $(DC_SIM)
	$(DC_SIM)

$(TB_SPR_SIM): $(SRCS) tb_tb_spr.cpp
	@mkdir -p $(BUILD)
	$(VERILATOR) --cc --exe --build -j $(JOBS) -O3 --x-assign fast --x-initial fast \
		--no-timing $(VFLAGS) -CFLAGS "-O2 -std=c++17" \
		--Mdir $(BUILD)/tb_spr $(SRCS) $(abspath tb_tb_spr.cpp) > $(BUILD)/tb_spr.log || { tail -40 $(BUILD)/tb_spr.log; exit 1; }

tb-spr: $(TB_SPR_SIM)
	$(TB_SPR_SIM)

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

fprandom: $(SIM) $(IMAGES)/random.bin
	$(SIM) random $(IMAGES)/fprandom.bin $(IMAGES)/fpout1.bin --seed 1 --max 80000000
	$(PYTHON) compare.py --fp $(IMAGES)/fpout1.bin $(IMAGES)/fprandom.expected $(IMAGES)/fprandom.bin
	$(SIM) random $(IMAGES)/fprandom.bin $(IMAGES)/fpout2.bin --waits --seed 2 --max 120000000
	$(PYTHON) compare.py --fp $(IMAGES)/fpout2.bin $(IMAGES)/fprandom.expected $(IMAGES)/fprandom.bin
	$(SIM) random $(IMAGES)/fprandom.bin $(IMAGES)/fpout3.bin --waits --irq --seed 3 --max 120000000
	$(PYTHON) compare.py --fp $(IMAGES)/fpout3.bin $(IMAGES)/fprandom.expected $(IMAGES)/fprandom.bin
	$(SIM) random $(IMAGES)/fprandom.bin $(IMAGES)/fpout4.bin --waits --irq --tb --seed 4 --max 120000000
	$(PYTHON) compare.py --fp $(IMAGES)/fpout4.bin $(IMAGES)/fprandom.expected $(IMAGES)/fprandom.bin

except: $(SIM) $(IMAGES)/random.bin
	$(SIM) except $(IMAGES)/except.fesb --max 500000

exc2: $(SIM) $(IMAGES)/random.bin
	$(SIM) except $(IMAGES)/exc2.fesb --max 500000

ckstp: $(SIM) $(IMAGES)/random.bin
	$(SIM) except $(IMAGES)/ckstp.fesb --expect-checkstop --max 500000

fp: $(SIM) $(IMAGES)/random.bin
	$(SIM) except $(IMAGES)/fp.fesb --max 500000

mmu: $(SIM) $(IMAGES)/random.bin
	$(SIM) except $(IMAGES)/mmu.fesb --max 500000

cache: $(SIM) $(IMAGES)/random.bin
	$(SIM) except $(IMAGES)/cache.fesb --stats --max 1000000

pipeline: $(SIM)
	$(PYTHON) pipeline.py $(BUILD)/pipeline.fesb
	$(SIM) prog $(BUILD)/pipeline.fesb --expect 0x123468cf --max 5000 --stats
	$(SIM) prog $(BUILD)/pipeline.fesb --expect 0x123468cf --max 5000 --waits --tb --seed 13

prog: $(SIM) $(IMAGES)/random.bin
	$(SIM) prog $(IMAGES)/prog.fesb --expect $$(cat $(IMAGES)/prog.checksum) --max 5000000
	$(SIM) prog $(IMAGES)/prog.fesb --expect $$(cat $(IMAGES)/prog.checksum) --waits --irq --tb --seed 7 --max 10000000

prog-mmu: $(SIM) $(IMAGES)/random.bin
	$(SIM) prog $(IMAGES)/prog_mmu.fesb --expect $$(cat $(IMAGES)/prog.checksum) --max 5000000
	$(SIM) prog $(IMAGES)/prog_mmu.fesb --expect $$(cat $(IMAGES)/prog.checksum) --waits --irq --tb --seed 7 --max 10000000

prog-mmu-cache: $(SIM) $(IMAGES)/random.bin
	$(SIM) prog $(IMAGES)/prog_mmu_cache.fesb --expect $$(cat $(IMAGES)/prog.checksum) --stats --max 5000000
	$(SIM) prog $(IMAGES)/prog_mmu_cache.fesb --expect $$(cat $(IMAGES)/prog.checksum) --waits --irq --tb --seed 7 --stats --max 10000000

fptorture: $(SIM) $(IMAGES)/random.bin
	$(SIM) prog $(IMAGES)/fptorture.fesb --expect $$(cat $(IMAGES)/fptorture.checksum) --max 10000000
	$(SIM) prog $(IMAGES)/fptorture.fesb --expect $$(cat $(IMAGES)/fptorture.checksum) --waits --irq --tb --seed 7 --max 20000000

fptorture-mmu: $(SIM) $(IMAGES)/random.bin
	$(SIM) prog $(IMAGES)/fptorture_mmu.fesb --expect $$(cat $(IMAGES)/fptorture.checksum) --max 10000000
	$(SIM) prog $(IMAGES)/fptorture_mmu.fesb --expect $$(cat $(IMAGES)/fptorture.checksum) --waits --irq --tb --seed 7 --max 20000000

images:
	@mkdir -p $(IMAGES)
	$(UNICORN_PY) gen.py $(IMAGES)/random.bin $(IMAGES)/random.expected --count $(COUNT) --seed $(SEED)
	$(UNICORN_PY) gen.py --fp $(IMAGES)/fprandom.bin $(IMAGES)/fprandom.expected --count $(FP_COUNT) --seed $(FP_SEED)
	docker run --rm -u $$(id -u):$$(id -g) -v $(CURDIR):/work -w /work $(DOCKER_CROSS) \
		powerpc-linux-gnu-gcc -mcpu=603e -msoft-float -O2 -ffreestanding -fno-builtin -nostdlib \
		-Wl,-T,link.ld -Wl,--build-id=none -Wl,-z,noexecstack \
		-o $(BUILD)/images/except.elf program.S
	$(PYTHON) elf2fesb.py $(IMAGES)/except.elf $(IMAGES)/except.fesb
	docker run --rm -u $$(id -u):$$(id -g) -v $(CURDIR):/work -w /work $(DOCKER_CROSS) \
		powerpc-linux-gnu-gcc -mcpu=603e -msoft-float -O2 -ffreestanding -fno-builtin -nostdlib \
		-Wl,-T,link.ld -Wl,--build-id=none -Wl,-z,noexecstack \
		-o $(BUILD)/images/exc2.elf exc2.S
	$(PYTHON) elf2fesb.py $(IMAGES)/exc2.elf $(IMAGES)/exc2.fesb
	docker run --rm -u $$(id -u):$$(id -g) -v $(CURDIR):/work -w /work $(DOCKER_CROSS) \
		powerpc-linux-gnu-gcc -mcpu=603e -msoft-float -O2 -ffreestanding -fno-builtin -nostdlib \
		-Wl,-T,link.ld -Wl,--build-id=none -Wl,-z,noexecstack \
		-o $(BUILD)/images/ckstp.elf ckstp.S
	$(PYTHON) elf2fesb.py $(IMAGES)/ckstp.elf $(IMAGES)/ckstp.fesb
	docker run --rm -u $$(id -u):$$(id -g) -v $(CURDIR):/work -w /work $(DOCKER_CROSS) \
		powerpc-linux-gnu-gcc -mcpu=603e -mhard-float -O2 -ffreestanding -fno-builtin -nostdlib \
		-Wl,-T,link.ld -Wl,--build-id=none -Wl,-z,noexecstack \
		-o $(BUILD)/images/mmu.elf mmu.S
	$(PYTHON) elf2fesb.py $(IMAGES)/mmu.elf $(IMAGES)/mmu.fesb
	docker run --rm -u $$(id -u):$$(id -g) -v $(CURDIR):/work -w /work $(DOCKER_CROSS) \
		powerpc-linux-gnu-gcc -mcpu=603e -mhard-float -O2 -ffreestanding -fno-builtin -nostdlib \
		-Wl,-T,link.ld -Wl,--build-id=none -Wl,-z,noexecstack \
		-o $(BUILD)/images/fp.elf fp.S
	$(PYTHON) elf2fesb.py $(IMAGES)/fp.elf $(IMAGES)/fp.fesb
	$(UNICORN_PY) unicorn_run.py $(IMAGES)/fp.fesb
	docker run --rm -u $$(id -u):$$(id -g) -v $(CURDIR):/work -w /work $(DOCKER_CROSS) \
		powerpc-linux-gnu-gcc -mcpu=603e -msoft-float -O2 -ffreestanding -fno-builtin -nostdlib \
		-Wl,-T,prog_link.ld -Wl,--build-id=none -Wl,-z,noexecstack \
		-o $(BUILD)/images/prog.elf prog_start.S torture.c -lgcc
	$(UNICORN_PY) elf2fesb.py $(IMAGES)/prog.elf $(IMAGES)/prog.fesb --unicorn-checksum > $(IMAGES)/prog.checksum
	docker run --rm -u $$(id -u):$$(id -g) -v $(CURDIR):/work -w /work $(DOCKER_CROSS) \
		powerpc-linux-gnu-gcc -mcpu=603e -mhard-float -O2 -ffreestanding -fno-builtin -nostdlib \
		-Wl,-T,prog_link.ld -Wl,--build-id=none -Wl,-z,noexecstack \
		-o $(BUILD)/images/fptorture.elf fp_start.S fptorture.c -lgcc
	$(UNICORN_PY) elf2fesb.py $(IMAGES)/fptorture.elf $(IMAGES)/fptorture.fesb --unicorn-checksum > $(IMAGES)/fptorture.checksum
	docker run --rm -u $$(id -u):$$(id -g) -v $(CURDIR):/work -w /work $(DOCKER_CROSS) \
		powerpc-linux-gnu-gcc -mcpu=603e -msoft-float -O2 -ffreestanding -fno-builtin -nostdlib \
		-Wl,-T,prog_link.ld -Wl,--build-id=none -Wl,-z,noexecstack \
		-o $(BUILD)/images/prog_mmu.elf prog_start_mmu.S torture.c -lgcc
	$(PYTHON) elf2fesb.py $(IMAGES)/prog_mmu.elf $(IMAGES)/prog_mmu.fesb
	docker run --rm -u $$(id -u):$$(id -g) -v $(CURDIR):/work -w /work $(DOCKER_CROSS) \
		powerpc-linux-gnu-gcc -mcpu=603e -mhard-float -O2 -ffreestanding -fno-builtin -nostdlib \
		-Wl,-T,prog_link.ld -Wl,--build-id=none -Wl,-z,noexecstack \
		-o $(BUILD)/images/fptorture_mmu.elf fp_start_mmu.S fptorture.c -lgcc
	$(PYTHON) elf2fesb.py $(IMAGES)/fptorture_mmu.elf $(IMAGES)/fptorture_mmu.fesb
	docker run --rm -u $$(id -u):$$(id -g) -v $(CURDIR):/work -w /work $(DOCKER_CROSS) \
		powerpc-linux-gnu-gcc -mcpu=603e -msoft-float -O2 -ffreestanding -fno-builtin -nostdlib \
		-Wl,-T,link.ld -Wl,--build-id=none -Wl,-z,noexecstack \
		-o $(BUILD)/images/cache.elf cache.S
	$(PYTHON) elf2fesb.py $(IMAGES)/cache.elf $(IMAGES)/cache.fesb
	docker run --rm -u $$(id -u):$$(id -g) -v $(CURDIR):/work -w /work $(DOCKER_CROSS) \
		powerpc-linux-gnu-gcc -mcpu=603e -msoft-float -O2 -ffreestanding -fno-builtin -nostdlib \
		-Wl,-T,prog_link.ld -Wl,--build-id=none -Wl,-z,noexecstack \
		-o $(BUILD)/images/prog_mmu_cache.elf prog_start_mmu_cache.S torture.c -lgcc
	$(PYTHON) elf2fesb.py $(IMAGES)/prog_mmu_cache.elf $(IMAGES)/prog_mmu_cache.fesb
	tar -C $(IMAGES) -cJf images.tar.xz \
		random.bin random.expected fprandom.bin fprandom.expected \
		except.fesb exc2.fesb ckstp.fesb fp.fesb mmu.fesb cache.fesb \
		prog.fesb prog_mmu.fesb prog_mmu_cache.fesb prog.checksum fptorture.fesb fptorture_mmu.fesb fptorture.checksum
	@ls -lh images.tar.xz

clean:
	rm -rf $(BUILD)
