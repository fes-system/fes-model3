# SPDX-License-Identifier: GPL-3.0-or-later
# Focused Verilator benches for Sega Model 3 Step 1.0 M3a peripherals.

VERILATOR ?= verilator
BUILD     ?= build
RTL_DIR   := ../../rtl/periph
SIM_DIR   := $(CURDIR)

SV_FILES := \
	$(RTL_DIR)/m3_sdpram.sv \
	$(RTL_DIR)/m3_tilegen.sv \
	$(RTL_DIR)/m3_53c810.sv \
	$(RTL_DIR)/m3_r3d_dma.sv \
	$(RTL_DIR)/m3_mpc105.sv \
	$(RTL_DIR)/m3_jtag.sv \
	$(RTL_DIR)/m3_sec_5881.sv \
	$(RTL_DIR)/m3_io_5649.sv \
	$(RTL_DIR)/m3_rtc_72421.sv \
	$(RTL_DIR)/m3_usart_8251.sv \
	$(RTL_DIR)/m3_sys_regs.sv \
	$(RTL_DIR)/m3_periph_top.sv

VFLAGS := -Wall -Wno-DECLFILENAME -Wno-UNUSEDSIGNAL -Wno-UNUSEDPARAM -I$(RTL_DIR)
LINT_TOPS := m3_sdpram m3_tilegen m3_53c810 m3_r3d_dma m3_mpc105 m3_jtag m3_sec_5881 m3_io_5649 m3_rtc_72421 m3_usart_8251 m3_sys_regs m3_periph_top

.PHONY: all lint test test-tilegen test-53c810 test-periph test-ski clean

all: test

lint:
	@for top in $(LINT_TOPS); do \
		$(VERILATOR) --lint-only $(VFLAGS) --top-module $$top $(SV_FILES) || exit 1; \
	done
	@echo "PASS: lint (all $(words $(LINT_TOPS)) modules, 0 warnings)"

$(BUILD)/tilegen/Vm3_tilegen: $(SV_FILES) tb_tilegen.cpp
	@mkdir -p $(BUILD)
	$(VERILATOR) --cc --exe --build -j 24 -O3 --x-assign fast --x-initial fast \
		--no-timing $(VFLAGS) --top-module m3_tilegen -CFLAGS "-O2 -std=c++17" \
		--Mdir $(BUILD)/tilegen $(SV_FILES) $(SIM_DIR)/tb_tilegen.cpp > $(BUILD)/tilegen.log || { tail -40 $(BUILD)/tilegen.log; exit 1; }

$(BUILD)/tilegen_stream/Vm3_tilegen: $(SV_FILES) tb_tilegen.cpp
	@mkdir -p $(BUILD)
	$(VERILATOR) --cc --exe --build -j 6 -O3 --x-assign fast --x-initial fast \
		--no-timing $(VFLAGS) --top-module m3_tilegen -GSTREAM_PALETTE=1\'b1 \
		-CFLAGS "-O2 -std=c++17 -DSTREAM_PALETTE" --Mdir $(BUILD)/tilegen_stream \
		$(SV_FILES) $(SIM_DIR)/tb_tilegen.cpp > $(BUILD)/tilegen_stream.log || { tail -40 $(BUILD)/tilegen_stream.log; exit 1; }

$(BUILD)/tilegen_latched/Vm3_tilegen: $(SV_FILES) tb_tilegen.cpp
	@mkdir -p $(BUILD)
	$(VERILATOR) --cc --exe --build -j 6 -O3 --x-assign fast --x-initial fast \
		--no-timing $(VFLAGS) --top-module m3_tilegen -GLATCH_DISPLAY=1\'b1 -GSTREAM_PALETTE=1\'b1 \
		-CFLAGS "-O2 -std=c++17 -DSTREAM_PALETTE -DLATCH_DISPLAY" --Mdir $(BUILD)/tilegen_latched \
		$(SV_FILES) $(SIM_DIR)/tb_tilegen.cpp > $(BUILD)/tilegen_latched.log || { tail -40 $(BUILD)/tilegen_latched.log; exit 1; }

test-tilegen: $(BUILD)/tilegen/Vm3_tilegen $(BUILD)/tilegen_stream/Vm3_tilegen \
              $(BUILD)/tilegen_latched/Vm3_tilegen
	./$(BUILD)/tilegen/Vm3_tilegen
	./$(BUILD)/tilegen_stream/Vm3_tilegen
	./$(BUILD)/tilegen_latched/Vm3_tilegen

$(BUILD)/scsi/Vm3_53c810: $(SV_FILES) tb_53c810.cpp
	@mkdir -p $(BUILD)
	$(VERILATOR) --cc --exe --build -j 24 -O3 --x-assign fast --x-initial fast \
		--no-timing $(VFLAGS) --top-module m3_53c810 -CFLAGS "-O2 -std=c++17" \
		--Mdir $(BUILD)/scsi $(SV_FILES) $(SIM_DIR)/tb_53c810.cpp > $(BUILD)/scsi.log || { tail -40 $(BUILD)/scsi.log; exit 1; }

test-53c810: $(BUILD)/scsi/Vm3_53c810
	./$(BUILD)/scsi/Vm3_53c810

$(BUILD)/periph/Vm3_periph_top: $(SV_FILES) tb_periph.cpp
	@mkdir -p $(BUILD)
	$(VERILATOR) --cc --exe --build -j 24 -O3 --x-assign fast --x-initial fast \
		--no-timing $(VFLAGS) --top-module m3_periph_top -CFLAGS "-O2 -std=c++17" \
		--Mdir $(BUILD)/periph $(SV_FILES) $(SIM_DIR)/tb_periph.cpp > $(BUILD)/periph.log || { tail -40 $(BUILD)/periph.log; exit 1; }

test-periph: $(BUILD)/periph/Vm3_periph_top
	./$(BUILD)/periph/Vm3_periph_top

$(BUILD)/ski/Vm3_io_5649: $(RTL_DIR)/m3_sdpram.sv $(RTL_DIR)/m3_io_5649.sv tb_m3_ski.cpp
	@mkdir -p $(BUILD)
	$(VERILATOR) --cc --exe --build -j 6 -O3 --x-assign fast --x-initial fast \
		--no-timing $(VFLAGS) --top-module m3_io_5649 -GSKI_FRAME_CLKS=4 \
		-CFLAGS "-O2 -std=c++17" --Mdir $(BUILD)/ski \
		$(RTL_DIR)/m3_sdpram.sv $(RTL_DIR)/m3_io_5649.sv $(SIM_DIR)/tb_m3_ski.cpp > $(BUILD)/ski.log || { tail -40 $(BUILD)/ski.log; exit 1; }

test-ski: $(BUILD)/ski/Vm3_io_5649
	./$(BUILD)/ski/Vm3_io_5649

test: lint test-tilegen test-53c810 test-periph test-ski

clean:
	rm -rf $(BUILD)
