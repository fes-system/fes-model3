# SPDX-License-Identifier: GPL-3.0-or-later
# Simulations for the FES Model 3 Real3D Step 1.0 renderer.

VERILATOR ?= verilator
CXX       ?= g++
RTL       := ../../rtl/real3d
BUILD     ?= build
JOBS      ?= $(shell nproc)

CXXFLAGS := -O2 -std=c++17 -Wall -Wextra -Werror
VFLAGS   := -Wall -Wno-DECLFILENAME -Wno-UNUSEDSIGNAL -Wno-UNUSEDPARAM -I$(RTL)
SRCS     := $(addprefix $(RTL)/, r3d_pkg.sv r3d_sdpram.sv r3d_fp32.sv r3d_fp32_mul_pipe.sv r3d_fast_rcp.sv r3d_tex_upload.sv r3d_geom.sv r3d_tex_cache.sv r3d_tex_sample.sv r3d_raster.sv r3d_top.sv)

REF_BIN  := $(BUILD)/r3d_ref
FP32_SIM := $(BUILD)/fp32/Vfp32_tb_top
TXUP_SIM := $(BUILD)/tex_upload/Vr3d_tex_upload
QUEUE_SIM := $(BUILD)/queue/Vr3d_tri_queue
GEOM_SIM := $(BUILD)/geom/Vr3d_geom
TXCA_SIM := $(BUILD)/tex_cache/Vr3d_tex_cache
TXSP_SIM := $(BUILD)/tex_sample/Vtex_sample_tb_top
TOP_SIM  := $(BUILD)/top/Vr3d_top
FILL_SIM := $(BUILD)/top_bulk/Vr3d_top
BLK_SIM  := $(BUILD)/blk/Vr3d_blk_to_f32
RESOLVE_SIM := $(BUILD)/resolve/Vr3d_resolve
LOBE_SIM  := $(BUILD)/lobe/Vr3d_specular_lobe
RCP_SIM   := $(BUILD)/fast_rcp/Vr3d_fast_rcp

.PHONY: test ref lint test-fp32 test-blk-to-f32 test-fast-rcp test-specular-lobe test-resolve test-tex-upload test-tri-queue test-geom test-tex-cache test-tex-sample test-top test-top-bulk clean

test: ref lint test-fp32 test-blk-to-f32 test-fast-rcp test-specular-lobe test-resolve test-tex-upload test-tri-queue test-geom test-tex-cache test-tex-sample test-top test-top-bulk

$(REF_BIN): r3d_ref.hpp r3d_ref.cpp scenes.hpp scenes.cpp ref_main.cpp
	@mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) -o $@ r3d_ref.cpp scenes.cpp ref_main.cpp -lm

ref: $(REF_BIN)
	./$(REF_BIN)

lint:
	$(VERILATOR) --lint-only $(VFLAGS) --top-module r3d_fp32 $(SRCS)
	$(VERILATOR) --lint-only $(VFLAGS) --top-module r3d_fp32_mul_pipe $(SRCS)
	$(VERILATOR) --lint-only $(VFLAGS) --top-module r3d_fast_rcp $(SRCS)
	$(VERILATOR) --lint-only $(VFLAGS) --top-module r3d_tex_upload $(SRCS)
	$(VERILATOR) --lint-only $(VFLAGS) --top-module r3d_geom $(SRCS)
	$(VERILATOR) --lint-only $(VFLAGS) --top-module r3d_tex_cache $(SRCS)
	$(VERILATOR) --lint-only $(VFLAGS) --top-module r3d_tex_sample $(SRCS)
	$(VERILATOR) --lint-only $(VFLAGS) --top-module r3d_raster $(SRCS)
	$(VERILATOR) --lint-only $(VFLAGS) --top-module r3d_top $(SRCS)

$(BLK_SIM): $(SRCS) $(RTL)/r3d_fp32_luts.svh tb_blk_to_f32.cpp
	@mkdir -p $(BUILD)
	$(VERILATOR) --cc --exe --build -j $(JOBS) -O3 --x-assign fast --x-initial fast \
		--no-timing $(VFLAGS) --top-module r3d_blk_to_f32 -CFLAGS "-O2 -std=c++17" \
		--Mdir $(BUILD)/blk $(SRCS) $(abspath tb_blk_to_f32.cpp) > $(BUILD)/blk.log || { tail -40 $(BUILD)/blk.log; exit 1; }

test-blk-to-f32: $(BLK_SIM)
	./$(BLK_SIM)

$(FP32_SIM): $(SRCS) $(RTL)/r3d_fp32_luts.svh fp32_tb_top.sv tb_fp32.cpp
	@mkdir -p $(BUILD)
	$(VERILATOR) --cc --exe --build -j $(JOBS) -O3 --x-assign fast --x-initial fast \
		--no-timing $(VFLAGS) --top-module fp32_tb_top -CFLAGS "-O2 -std=c++17" \
		--Mdir $(BUILD)/fp32 $(SRCS) fp32_tb_top.sv $(abspath tb_fp32.cpp) > $(BUILD)/fp32.log || { tail -40 $(BUILD)/fp32.log; exit 1; }

test-fp32: $(FP32_SIM)
	./$(FP32_SIM)

$(RCP_SIM): $(RTL)/r3d_fast_rcp.sv $(RTL)/r3d_fast_rcp_lut.svh tb_fast_rcp.cpp
	@mkdir -p $(BUILD)
	$(VERILATOR) --cc --exe --build -j $(JOBS) -O3 --x-assign fast --x-initial fast \
		--no-timing $(VFLAGS) --top-module r3d_fast_rcp -CFLAGS "-O2 -std=c++17" \
		--Mdir $(BUILD)/fast_rcp $(RTL)/r3d_fast_rcp.sv $(abspath tb_fast_rcp.cpp) > $(BUILD)/fast_rcp.log || { tail -40 $(BUILD)/fast_rcp.log; exit 1; }

test-fast-rcp: $(RCP_SIM)
	./$(RCP_SIM)

$(LOBE_SIM): $(RTL)/r3d_raster.sv $(RTL)/r3d_pkg.sv tb_specular_lobe.cpp
	@mkdir -p $(BUILD)
	$(VERILATOR) --cc --exe --build -j $(JOBS) -O3 --no-timing $(VFLAGS) \
		--top-module r3d_specular_lobe -CFLAGS "-O2 -std=c++17" \
		--Mdir $(BUILD)/lobe $(RTL)/r3d_pkg.sv $(RTL)/r3d_raster.sv $(abspath tb_specular_lobe.cpp) > $(BUILD)/lobe.log || { tail -40 $(BUILD)/lobe.log; exit 1; }

test-specular-lobe: $(LOBE_SIM)
	./$(LOBE_SIM)

$(RESOLVE_SIM): $(RTL)/r3d_raster.sv $(RTL)/r3d_pkg.sv $(RTL)/r3d_sdpram.sv tb_resolve.cpp
	@mkdir -p $(BUILD)
	$(VERILATOR) --cc --exe --build -j $(JOBS) -O3 --no-timing $(VFLAGS) \
		--top-module r3d_resolve -CFLAGS "-O2 -std=c++17" \
		--Mdir $(BUILD)/resolve $(RTL)/r3d_pkg.sv $(RTL)/r3d_sdpram.sv $(RTL)/r3d_raster.sv \
		$(abspath tb_resolve.cpp) > $(BUILD)/resolve.log || { tail -40 $(BUILD)/resolve.log; exit 1; }

test-resolve: $(RESOLVE_SIM)
	./$(RESOLVE_SIM)

$(TXUP_SIM): $(RTL)/r3d_tex_upload.sv tb_tex_upload.cpp r3d_ref.hpp r3d_ref.cpp
	@mkdir -p $(BUILD)
	$(VERILATOR) --cc --exe --build -j $(JOBS) -O3 --x-assign fast --x-initial fast \
		--no-timing $(VFLAGS) --top-module r3d_tex_upload -CFLAGS "-O2 -std=c++17 -I$(CURDIR)" \
		--Mdir $(BUILD)/tex_upload $(RTL)/r3d_tex_upload.sv $(abspath tb_tex_upload.cpp) $(abspath r3d_ref.cpp) > $(BUILD)/txup.log || { tail -40 $(BUILD)/txup.log; exit 1; }

test-tex-upload: $(TXUP_SIM)
	./$(TXUP_SIM)

$(QUEUE_SIM): $(SRCS) $(RTL)/r3d_fp32_luts.svh tb_tri_queue.cpp
	@mkdir -p $(BUILD)
	$(VERILATOR) --cc --exe --build -j $(JOBS) -O3 --x-assign fast --x-initial fast \
		--no-timing $(VFLAGS) --top-module r3d_tri_queue -CFLAGS "-O2 -std=c++17 -I$(CURDIR)" \
		--Mdir $(BUILD)/queue $(SRCS) $(abspath tb_tri_queue.cpp) > $(BUILD)/queue.log || { tail -40 $(BUILD)/queue.log; exit 1; }

test-tri-queue: $(QUEUE_SIM)
	./$(QUEUE_SIM)

$(GEOM_SIM): $(SRCS) $(RTL)/r3d_fp32_luts.svh tb_geom.cpp r3d_ref.hpp r3d_ref.cpp scenes.hpp scenes.cpp
	@mkdir -p $(BUILD)
	$(VERILATOR) --cc --exe --build -j $(JOBS) -O3 --x-assign fast --x-initial fast \
		--no-timing $(VFLAGS) --top-module r3d_geom -CFLAGS "-O2 -std=c++17 -I$(CURDIR)" \
		--Mdir $(BUILD)/geom $(SRCS) $(abspath tb_geom.cpp) $(abspath r3d_ref.cpp) $(abspath scenes.cpp) > $(BUILD)/geom.log || { tail -40 $(BUILD)/geom.log; exit 1; }

test-geom: $(GEOM_SIM)
	./$(GEOM_SIM)

$(TXCA_SIM): $(RTL)/r3d_sdpram.sv $(RTL)/r3d_tex_cache.sv tb_tex_cache.cpp
	@mkdir -p $(BUILD)
	$(VERILATOR) --cc --exe --build -j $(JOBS) -O3 --no-timing $(VFLAGS) \
		--top-module r3d_tex_cache -CFLAGS "-O2 -std=c++17" \
		--Mdir $(BUILD)/tex_cache $(RTL)/r3d_sdpram.sv $(RTL)/r3d_tex_cache.sv $(abspath tb_tex_cache.cpp) > $(BUILD)/txca.log || { tail -40 $(BUILD)/txca.log; exit 1; }

test-tex-cache: $(TXCA_SIM)
	./$(TXCA_SIM)

$(TXSP_SIM): $(RTL)/r3d_sdpram.sv $(RTL)/r3d_tex_cache.sv $(RTL)/r3d_tex_sample.sv $(RTL)/r3d_fp32_luts.svh tex_sample_tb_top.sv tb_tex_sample.cpp
	@mkdir -p $(BUILD)
	$(VERILATOR) --cc --exe --build -j $(JOBS) -O3 --x-assign fast --x-initial fast \
		--no-timing $(VFLAGS) --top-module tex_sample_tb_top -CFLAGS "-O2 -std=c++17" \
		--Mdir $(BUILD)/tex_sample $(RTL)/r3d_sdpram.sv $(RTL)/r3d_tex_cache.sv $(RTL)/r3d_tex_sample.sv tex_sample_tb_top.sv $(abspath tb_tex_sample.cpp) > $(BUILD)/txsp.log || { tail -40 $(BUILD)/txsp.log; exit 1; }

test-tex-sample: $(TXSP_SIM)
	./$(TXSP_SIM)

$(TOP_SIM): TOP_DIR=top
$(FILL_SIM): TOP_DIR=top_bulk
$(FILL_SIM): TOP_ARGS="-GFAST_CLEAR=1'b1"
$(TOP_SIM) $(FILL_SIM): $(SRCS) $(RTL)/r3d_fp32_luts.svh tb_r3d_top.cpp r3d_ref.hpp r3d_ref.cpp scenes.hpp scenes.cpp
	@mkdir -p $(BUILD)
	$(VERILATOR) --cc --exe --build -j $(JOBS) -O3 --x-assign fast --x-initial fast \
		--no-timing $(VFLAGS) --top-module r3d_top $(TOP_ARGS) -CFLAGS "-O2 -std=c++17 -I$(CURDIR)" \
		--Mdir $(BUILD)/$(TOP_DIR) $(SRCS) $(abspath tb_r3d_top.cpp) $(abspath r3d_ref.cpp) $(abspath scenes.cpp) > $(BUILD)/$(TOP_DIR).log || { tail -40 $(BUILD)/$(TOP_DIR).log; exit 1; }

test-top: $(TOP_SIM)
	./$(TOP_SIM)

test-top-bulk: $(FILL_SIM)
	./$(FILL_SIM) --bulk

clean:
	rm -rf $(BUILD)
