# SPDX-License-Identifier: GPL-3.0-or-later
VERILATOR ?= verilator
BUILD     ?= build

PPC_DIR    := ../../rtl/ppc603e
R3D_DIR    := ../../rtl/real3d
PERIPH_DIR := ../../rtl/periph
SYS_DIR    := ../../rtl/sys

PPC_SRCS := $(addprefix $(PPC_DIR)/, \
	ppc603e_fp_cvt.sv ppc603e_pkg.sv ppc603e_mmu.sv ppc603e_sdpram.sv ppc603e_regfile.sv ppc603e_fpr.sv \
	ppc603e_fp_mul.sv ppc603e_fp_div.sv ppc603e_fp_rsqrte.sv ppc603e_fpu.sv \
	ppc603e_icache.sv ppc603e_dcache.sv \
	ppc603e_alu.sv ppc603e_rotate.sv ppc603e_muldiv.sv ppc603e_decode.sv \
	ppc603e_spr.sv ppc603e_except.sv ppc603e_lsu.sv ppc603e.sv)

R3D_SRCS := \
	$(R3D_DIR)/r3d_pkg.sv \
	$(R3D_DIR)/r3d_sdpram.sv \
	$(R3D_DIR)/r3d_fp32.sv \
	$(R3D_DIR)/r3d_fp32_mul_pipe.sv \
	$(R3D_DIR)/r3d_fast_rcp.sv \
	$(R3D_DIR)/r3d_tex_upload.sv \
	$(R3D_DIR)/r3d_tex_cache.sv \
	$(R3D_DIR)/r3d_tex_sample.sv \
	$(R3D_DIR)/r3d_geom.sv \
	$(R3D_DIR)/r3d_raster.sv \
	$(R3D_DIR)/r3d_top.sv

PERIPH_SRCS := \
	$(PERIPH_DIR)/m3_sdpram.sv \
	$(PERIPH_DIR)/m3_tilegen.sv \
	$(PERIPH_DIR)/m3_53c810.sv \
	$(PERIPH_DIR)/m3_mpc105.sv \
	$(PERIPH_DIR)/m3_jtag.sv \
	$(PERIPH_DIR)/m3_io_5649.sv \
	$(PERIPH_DIR)/m3_rtc_72421.sv \
	$(PERIPH_DIR)/m3_usart_8251.sv \
	$(PERIPH_DIR)/m3_sys_regs.sv \
	$(PERIPH_DIR)/m3_periph_top.sv

SYS_SRCS := \
	$(SYS_DIR)/m3_r3d_host.sv \
	$(SYS_DIR)/m3_bus.sv \
	$(SYS_DIR)/model3_sys.sv

ALL_SRCS := $(PPC_SRCS) $(R3D_SRCS) $(PERIPH_SRCS) $(SYS_SRCS)
INC_FLAGS := -I$(PPC_DIR) -I$(R3D_DIR) -I$(PERIPH_DIR) -I$(SYS_DIR)
LINT_FLAGS := --no-timing -Wall -Wno-DECLFILENAME -Wno-UNUSEDSIGNAL -Wno-UNUSEDPARAM $(INC_FLAGS)

.PHONY: all lint test test-sys clean

all: test

lint:
	@mkdir -p $(BUILD)
	$(VERILATOR) --lint-only $(LINT_FLAGS) --top-module model3_sys $(ALL_SRCS)
	@echo "PASS: lint (model3_sys, 0 warnings)"

test-sys:
	@mkdir -p $(BUILD)/sys
	$(VERILATOR) --cc --exe --build -j $(shell nproc) -O3 --x-assign fast --x-initial fast \
		$(LINT_FLAGS) --top-module model3_sys \
		-CFLAGS "-O2 -std=c++17" -LDFLAGS "-lz" \
		--Mdir $(BUILD)/sys $(ALL_SRCS) $(CURDIR)/tb_model3_sys.cpp > $(BUILD)/sys.log \
		|| { tail -40 $(BUILD)/sys.log; exit 1; }
	./$(BUILD)/sys/Vmodel3_sys

test: lint test-sys

clean:
	rm -rf $(BUILD)
