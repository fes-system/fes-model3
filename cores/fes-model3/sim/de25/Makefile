# SPDX-License-Identifier: GPL-3.0-or-later
VERILATOR ?= verilator
BUILD     ?= build
FES_ROOT  ?= ../../../../../fes-system-main
FES_REF   ?= e27744c575eaf065b8b8e1f5d522851852b8de20

PPC_DIR    := ../../rtl/ppc603e
R3D_DIR    := ../../rtl/real3d
PERIPH_DIR := ../../rtl/periph
SYS_DIR    := ../../rtl/sys
SOUND_DIR  := ../../rtl/sound
DE25_DIR   := ../../rtl/de25
M68K_DIR   := $(BUILD)/m68000
M68K_PATH  := sources/misteross/cores/fes-common/rtl/m68000
M68K_NAMES := m68000_pkg.sv m68000_ucode.sv m68000_decode.sv m68000_alu.sv \
              m68000_muldiv.sv m68000_bus.sv m68000.sv
M68K_SRCS  := $(addprefix $(M68K_DIR)/,$(M68K_NAMES))
Z80_DIR    := $(BUILD)/z80
Z80_PATH   := sources/misteross/cores/fes-common/rtl/z80
Z80_NAMES  := fes_z80_alu.sv fes_z80_engine.sv fes_z80_fast.sv
Z80_SRCS   := $(addprefix $(Z80_DIR)/,$(Z80_NAMES))
FES_SHR_DIR := $(BUILD)/fes
PCM_CAP_SRC := $(FES_SHR_DIR)/fes_de25_pcm_capture.v
PCM_CAP_PATH := sources/misteross/boards/de25nano/shared-rtl/fes_de25_pcm_capture.v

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
	$(PERIPH_DIR)/m3_r3d_dma.sv \
	$(PERIPH_DIR)/m3_mpc105.sv \
	$(PERIPH_DIR)/m3_jtag.sv \
	$(PERIPH_DIR)/m3_sec_5881.sv \
	$(PERIPH_DIR)/m3_io_5649.sv \
	$(PERIPH_DIR)/m3_rtc_72421.sv \
	$(PERIPH_DIR)/m3_usart_8251.sv \
	$(PERIPH_DIR)/m3_sys_regs.sv \
	$(PERIPH_DIR)/m3_periph_top.sv

SYS_SRCS := \
	$(SYS_DIR)/m3_ppc_bridge.sv \
	$(SYS_DIR)/m3_r3d_host.sv \
	$(SYS_DIR)/m3_bus.sv \
	$(SYS_DIR)/model3_sys.sv

SOUND_SRCS := \
	$(SOUND_DIR)/m3_scsp_pkg.sv \
	$(SOUND_DIR)/m3_scsp_sdpram.sv \
	$(SOUND_DIR)/m3_scsp_timers.sv \
	$(SOUND_DIR)/m3_scsp_dsp.sv \
	$(SOUND_DIR)/m3_scsp_voice.sv \
	$(SOUND_DIR)/m3_sound_board.sv \
	$(SOUND_DIR)/m3_audio_resampler.sv \
	$(SOUND_DIR)/cdi_fmv_mp2.sv \
	$(SOUND_DIR)/m3_dsb2.sv

DE25_SRCS := \
	$(PCM_CAP_SRC) \
	$(DE25_DIR)/m3_bankb_axi.sv \
	$(DE25_DIR)/m3_fvc1_capture.sv \
	$(DE25_DIR)/m3_de25_loader.sv \
	$(DE25_DIR)/m3_hps_loader_bridge.sv \
	$(DE25_DIR)/m3_de25_system.sv

ALL_SRCS := $(PPC_SRCS) $(R3D_SRCS) $(PERIPH_SRCS) $(SYS_SRCS) $(M68K_SRCS) $(Z80_SRCS) $(SOUND_SRCS) $(DE25_SRCS)
INC_FLAGS := -I$(PPC_DIR) -I$(R3D_DIR) -I$(PERIPH_DIR) -I$(SYS_DIR) -I$(M68K_DIR) -I$(Z80_DIR) -I$(SOUND_DIR) -I$(DE25_DIR)
LINT_FLAGS := --no-timing -Wall -Wno-DECLFILENAME -Wno-UNUSEDSIGNAL -Wno-UNUSEDPARAM $(INC_FLAGS) ../sound/verilator.vlt

.PHONY: all fetch-m68k lint test test-hdmi test-fvc1 test-loader test-hps-bridge test-bankb-axi test-de25 clean

all: test

fetch-m68k:
	@mkdir -p $(M68K_DIR) $(Z80_DIR) $(FES_SHR_DIR)
	@for f in $(M68K_NAMES); do \
		if [ -f "../../../../cores/fes-common/rtl/m68000/$$f" ]; then \
			cp "../../../../cores/fes-common/rtl/m68000/$$f" "$(M68K_DIR)/$$f"; \
		else \
			git -C $(FES_ROOT) show $(FES_REF):$(M68K_PATH)/$$f > "$(M68K_DIR)/$$f"; \
		fi; \
	done
	@for f in $(Z80_NAMES); do \
		if [ -f "../../../../cores/fes-common/rtl/z80/$$f" ]; then \
			cp "../../../../cores/fes-common/rtl/z80/$$f" "$(Z80_DIR)/$$f"; \
		else \
			git -C $(FES_ROOT) show $(FES_REF):$(Z80_PATH)/$$f > "$(Z80_DIR)/$$f"; \
		fi; \
	done
	@if [ -f "../../../../boards/de25nano/shared-rtl/fes_de25_pcm_capture.v" ]; then \
		cp "../../../../boards/de25nano/shared-rtl/fes_de25_pcm_capture.v" "$(PCM_CAP_SRC)"; \
	else \
		git -C $(FES_ROOT) show $(FES_REF):$(PCM_CAP_PATH) > "$(PCM_CAP_SRC)"; \
	fi

lint: fetch-m68k
	@mkdir -p $(BUILD)
	$(VERILATOR) --lint-only $(LINT_FLAGS) --top-module m3_de25_system $(ALL_SRCS)
	@echo "PASS: lint (m3_de25_system, 0 warnings)"

test-fvc1:
	@mkdir -p $(BUILD)/fvc1
	$(VERILATOR) --cc --exe --build -j $(shell nproc) -O3 --x-assign fast --x-initial fast \
		$(LINT_FLAGS) --top-module m3_fvc1_capture \
		-CFLAGS "-O2 -std=c++17" \
		--Mdir $(BUILD)/fvc1 $(DE25_DIR)/m3_fvc1_capture.sv $(CURDIR)/tb_m3_fvc1.cpp > $(BUILD)/fvc1.log \
		|| { tail -40 $(BUILD)/fvc1.log; exit 1; }
	./$(BUILD)/fvc1/Vm3_fvc1_capture

test-loader:
	@mkdir -p $(BUILD)/loader
	$(VERILATOR) --cc --exe --build -j $(shell nproc) -O3 --x-assign fast --x-initial fast \
		$(LINT_FLAGS) --top-module m3_de25_loader \
		-GCLEAR_MAIN_BEATS=8 -GCLEAR_GFX_BEATS=8 -GCLEAR_SND_BEATS=8 \
		-CFLAGS "-O2 -std=c++17" \
		--Mdir $(BUILD)/loader $(DE25_DIR)/m3_de25_loader.sv $(CURDIR)/tb_m3_loader.cpp > $(BUILD)/loader.log \
		|| { tail -40 $(BUILD)/loader.log; exit 1; }
	./$(BUILD)/loader/Vm3_de25_loader

test-hps-bridge:
	@mkdir -p $(BUILD)/hps_bridge
	$(VERILATOR) --cc --exe --build -j $(shell nproc) -O3 --x-assign fast --x-initial fast \
		$(LINT_FLAGS) --top-module m3_hps_loader_bridge \
		-CFLAGS "-O2 -std=c++17" \
		--Mdir $(BUILD)/hps_bridge $(DE25_DIR)/m3_hps_loader_bridge.sv $(CURDIR)/tb_m3_hps_bridge.cpp > $(BUILD)/hps_bridge.log \
		|| { tail -40 $(BUILD)/hps_bridge.log; exit 1; }
	./$(BUILD)/hps_bridge/Vm3_hps_loader_bridge

test-bankb-axi:
	@mkdir -p $(BUILD)/bankb_axi
	$(VERILATOR) --cc --exe --build -j $(shell nproc) -O3 --x-assign fast --x-initial fast \
		$(LINT_FLAGS) --top-module m3_bankb_axi \
		-CFLAGS "-O2 -std=c++17" \
		--Mdir $(BUILD)/bankb_axi $(DE25_DIR)/m3_bankb_axi.sv $(CURDIR)/tb_m3_bankb_axi.cpp > $(BUILD)/bankb_axi.log \
		|| { tail -40 $(BUILD)/bankb_axi.log; exit 1; }
	./$(BUILD)/bankb_axi/Vm3_bankb_axi

test-de25: fetch-m68k
	@mkdir -p $(BUILD)/de25
	$(VERILATOR) --cc --exe --build -j $(shell nproc) -O3 --x-assign fast --x-initial fast \
		$(LINT_FLAGS) --top-module m3_de25_system \
		-GCLEAR_MAIN_BEATS=128 -GCLEAR_GFX_BEATS=128 -GCLEAR_SND_BEATS=128 \
		-GCYCLES_PER_LINE=2706 -GCYCLES_PER_SEC=66000000 -GUSART_TX_CYCLES=21120 \
		-GPCM_ACC_INC=16\'d8 -GPCM_ACC_MOD=16\'d11000 \
		-CFLAGS "-O2 -std=c++17" -LDFLAGS "-lz" \
		--Mdir $(BUILD)/de25 $(ALL_SRCS) $(CURDIR)/tb_m3_de25.cpp > $(BUILD)/de25.log \
		|| { tail -40 $(BUILD)/de25.log; exit 1; }
	./$(BUILD)/de25/Vm3_de25_system +dsb2
	./$(BUILD)/de25/Vm3_de25_system
	./$(BUILD)/de25/Vm3_de25_system +cross-window

test: lint test-hdmi test-fvc1 test-loader test-hps-bridge test-bankb-axi test-de25

clean:
	rm -rf $(BUILD)

# Exercise the wrapper's actual command decoder and scanout synchronizers
# without the generated Platform Designer system.
test-hdmi:
	@mkdir -p $(BUILD)/hdmi
	sed -n '/BEGIN CPU-HDMI control/,/END CPU-HDMI control/p' \
		$(DE25_DIR)/fes_de25_model3_standard.sv > $(BUILD)/hdmi/control.svh
	$(VERILATOR) --binary --timing -j 4 -Wall \
		-I$(BUILD)/hdmi --Mdir $(BUILD)/hdmi tb_hdmi.sv > $(BUILD)/hdmi.log
	./$(BUILD)/hdmi/Vtb_hdmi
