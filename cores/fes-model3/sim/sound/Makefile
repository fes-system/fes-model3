# SPDX-License-Identifier: GPL-3.0-or-later
VERILATOR ?= verilator
BUILD     ?= build
FES_ROOT  ?= ../../../../../fes-system-main
FES_REF   ?= e27744c575eaf065b8b8e1f5d522851852b8de20

SOUND_DIR := ../../rtl/sound
M68K_DIR  := $(BUILD)/m68000
M68K_PATH := sources/misteross/cores/fes-common/rtl/m68000
M68K_NAMES := m68000_pkg.sv m68000_ucode.sv m68000_decode.sv m68000_alu.sv \
              m68000_muldiv.sv m68000_bus.sv m68000.sv
M68K_SRCS := $(addprefix $(M68K_DIR)/,$(M68K_NAMES))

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

ALL_SRCS   := $(M68K_SRCS) $(SOUND_SRCS)
INC_FLAGS  := -I$(M68K_DIR) -I$(SOUND_DIR)
LINT_FLAGS := --no-timing -Wall -Wno-DECLFILENAME -Wno-UNUSEDSIGNAL -Wno-UNUSEDPARAM $(INC_FLAGS) verilator.vlt

.PHONY: all fetch-m68k lint test test-sound test-resampler clean

all: test

fetch-m68k:
	@mkdir -p $(M68K_DIR)
	@for f in $(M68K_NAMES); do \
		if [ -f "../../../../cores/fes-common/rtl/m68000/$$f" ]; then \
			cp "../../../../cores/fes-common/rtl/m68000/$$f" "$(M68K_DIR)/$$f"; \
		else \
			git -C $(FES_ROOT) show $(FES_REF):$(M68K_PATH)/$$f > "$(M68K_DIR)/$$f"; \
		fi; \
	done

lint: fetch-m68k
	@mkdir -p $(BUILD)
	$(VERILATOR) --lint-only $(LINT_FLAGS) --top-module m3_sound_board $(ALL_SRCS)
	@echo "PASS: lint (m3_sound_board, 0 warnings)"

test-sound: fetch-m68k
	@mkdir -p $(BUILD)/sound
	$(VERILATOR) --cc --exe --build -j $(shell nproc) -O3 --x-assign fast --x-initial fast \
		$(LINT_FLAGS) --top-module m3_sound_board \
		-GCLK_HZ=100000000 -GM68K_HZ=11289600 -GM68K_ADDR_REG=1 \
		-CFLAGS "-O2 -std=c++17" \
		--Mdir $(BUILD)/sound $(ALL_SRCS) $(CURDIR)/tb_m3_sound.cpp > $(BUILD)/sound.log \
		|| { tail -50 $(BUILD)/sound.log; exit 1; }
	./$(BUILD)/sound/Vm3_sound_board $(VF3_ARGS)

test-resampler:
	@mkdir -p $(BUILD)/resampler
	$(VERILATOR) --cc --exe --build -j $(shell nproc) -O3 --x-assign fast --x-initial fast \
		$(LINT_FLAGS) --top-module m3_audio_resampler \
		-CFLAGS "-O2 -std=c++17" \
		--Mdir $(BUILD)/resampler $(SOUND_DIR)/m3_audio_resampler.sv $(CURDIR)/tb_m3_resampler.cpp > $(BUILD)/resampler.log \
		|| { tail -40 $(BUILD)/resampler.log; exit 1; }
	./$(BUILD)/resampler/Vm3_audio_resampler

test: lint test-sound test-resampler

clean:
	rm -rf $(BUILD)
