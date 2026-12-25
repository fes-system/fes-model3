# SPDX-License-Identifier: GPL-3.0-or-later
# Simulations for the FES Model 3 Real3D Step 1.0 renderer.

VERILATOR ?= verilator
CXX       ?= g++
RTL       := ../../rtl/real3d
BUILD     ?= build
JOBS      ?= $(shell nproc)

CXXFLAGS := -O2 -std=c++17 -Wall -Wextra -Werror
VFLAGS   := -Wall -Wno-DECLFILENAME -Wno-UNUSEDSIGNAL -Wno-UNUSEDPARAM -I$(RTL)
SRCS     := $(addprefix $(RTL)/, r3d_pkg.sv r3d_sdpram.sv r3d_fp32.sv)

REF_BIN  := $(BUILD)/r3d_ref
FP32_SIM := $(BUILD)/fp32/Vr3d_fp32

.PHONY: test ref lint test-fp32 clean

test: ref lint test-fp32

$(REF_BIN): r3d_ref.hpp r3d_ref.cpp scenes.hpp scenes.cpp ref_main.cpp
	@mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) -o $@ r3d_ref.cpp scenes.cpp ref_main.cpp -lm

ref: $(REF_BIN)
	./$(REF_BIN)

lint:
	$(VERILATOR) --lint-only $(VFLAGS) --top-module r3d_fp32 $(SRCS)

$(FP32_SIM): $(SRCS) $(RTL)/r3d_fp32_luts.svh tb_fp32.cpp
	@mkdir -p $(BUILD)
	$(VERILATOR) --cc --exe --build -j $(JOBS) -O3 --x-assign fast --x-initial fast \
		--no-timing $(VFLAGS) --top-module r3d_fp32 -CFLAGS "-O2 -std=c++17" \
		--Mdir $(BUILD)/fp32 $(SRCS) $(abspath tb_fp32.cpp) > $(BUILD)/fp32.log || { tail -40 $(BUILD)/fp32.log; exit 1; }

test-fp32: $(FP32_SIM)
	./$(FP32_SIM)

clean:
	rm -rf $(BUILD)
