// SPDX-License-Identifier: GPL-3.0-or-later
// End-to-end Verilator verification of r3d_top across all 10 synthetic Step 1.0
// scenes against r3d_ref (resolved RGBA8 framebuffer + LOS[0..3]).
#include "Vr3d_top.h"
#include "verilated.h"
#include "scenes.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

static constexpr int W = r3d_ref::SCREEN_W;
static constexpr int H = r3d_ref::SCREEN_H;

struct FbMem {
    std::vector<uint32_t> rgba, res_rgba, depth;
    std::vector<uint8_t>  mark, stencil;
    void reset() {
        rgba.assign(W * H, 0u);
        res_rgba.assign(W * H, 0u);
        depth.assign(W * H, 0u);
        mark.assign(W * H, 0u);
        stencil.assign(W * H, 0u);
    }
};

static inline float bits2f(uint32_t b) { float f; std::memcpy(&f, &b, 4); return f; }

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    auto* top = new Vr3d_top;
    top->rst = 1;
    top->txup_start = 0; top->frame_start = 0; top->sun_clamp = 0;
    top->geom_mem_ack = 0; top->txup_vrom_ack = 0; top->tc_mem_ack = 0;
    top->fb_rd_ack = 0; top->fb_wr_ack = 0;
    for (int i = 0; i < 4; i++) { top->clk = 0; top->eval(); top->clk = 1; top->eval(); }
    top->rst = 0;

    r3d_ref::RefRenderer ref;
    FbMem fb;
    auto scenes = r3d_ref::get_all_scenes();
    int fails = 0;

    std::printf("r3d_top end-to-end verification across %zu synthetic Step 1.0 scenes\n", scenes.size());
    for (const auto& sc : scenes) {
        ref.reset_memory();
        sc.build(ref);
        ref.render_frame(sc.sun_clamp, sc.block_culling);
        fb.reset();

        top->sun_clamp = sc.sun_clamp ? 1 : 0;
        top->frame_start = 1;
        top->clk = 0; top->eval();
        top->clk = 1; top->eval();
        top->frame_start = 0;

        uint64_t cycles = 0;
        bool done = false;
        const uint64_t max_cyc = (sc.name == "perf_bench") ? 80000000ull : 40000000ull;
        while (cycles < max_cyc) {
            // Serve geometry read port
            top->geom_mem_ack = 0;
            if (top->geom_mem_req) {
                uint32_t a = top->geom_mem_addr;
                uint32_t reg = top->geom_mem_region;
                uint32_t w = 0;
                if (reg == 0 && a < ref.cull_lo.size()) w = ref.cull_lo[a];
                else if (reg == 1 && a < ref.cull_hi.size()) w = ref.cull_hi[a];
                else if (reg == 2 && a < ref.poly_ram.size()) w = ref.poly_ram[a];
                else if (reg == 3 && a < ref.vrom.size()) w = ref.vrom[a];
                top->geom_mem_rdata = w;
                top->geom_mem_ack = 1;
            }
            // Serve texture cache refill port (128-bit = 8 texels from ref.tex_ram)
            top->tc_mem_ack = 0;
            if (top->tc_mem_req) {
                uint32_t base = top->tc_mem_addr * 8u;
                for (int i = 0; i < 4; i++) {
                    uint32_t lo = (base + i * 2 < ref.tex_ram.size()) ? ref.tex_ram[base + i * 2] : 0u;
                    uint32_t hi = (base + i * 2 + 1 < ref.tex_ram.size()) ? ref.tex_ram[base + i * 2 + 1] : 0u;
                    top->tc_mem_rdata[i] = lo | (hi << 16);
                }
                top->tc_mem_ack = 1;
            }
            // Serve framebuffer read port
            top->fb_rd_ack = 0;
            if (top->fb_rd_req) {
                uint32_t a = top->fb_rd_addr;
                if (a < uint32_t(W * H)) {
                    top->fb_rd_rgba = fb.rgba[a];
                    top->fb_rd_mark = fb.mark[a];
                    top->fb_rd_depth = fb.depth[a];
                    top->fb_rd_stencil = fb.stencil[a];
                }
                top->fb_rd_ack = 1;
            }
            // Serve framebuffer write port
            top->fb_wr_ack = 0;
            if (top->fb_wr_req) {
                uint32_t a = top->fb_wr_addr;
                if (a < uint32_t(W * H)) {
                    if (top->fb_wr_rgba_we) {
                        fb.rgba[a] = top->fb_wr_rgba;
                        fb.mark[a] = top->fb_wr_mark ? 1u : 0u;
                    }
                    if (top->fb_wr_ds_we) {
                        fb.depth[a] = top->fb_wr_depth;
                        fb.stencil[a] = uint8_t(top->fb_wr_stencil);
                    }
                    if (top->fb_wr_res_we) {
                        fb.res_rgba[a] = top->fb_wr_res_rgba;
                    }
                }
                top->fb_wr_ack = 1;
            }

            top->clk = 0; top->eval();
            top->clk = 1; top->eval();
            cycles++;
            if (top->frame_done) { done = true; break; }
        }
        if (!done) {
            std::fprintf(stderr, "  %-14s TIMEOUT after %llu cycles\n", sc.name.c_str(), (unsigned long long)cycles);
            fails++;
            continue;
        }

        // Compare resolved framebuffer against ref.resolved_rgba
        int max_diff = 0;
        int bad_px = 0;
        for (int i = 0; i < W * H; i++) {
            uint32_t gp = fb.res_rgba[i];
            uint32_t ep = ref.resolved_rgba[i];
            int dr = std::abs(int((gp >> 24) & 0xFF) - int((ep >> 24) & 0xFF));
            int dg = std::abs(int((gp >> 16) & 0xFF) - int((ep >> 16) & 0xFF));
            int db = std::abs(int((gp >> 8)  & 0xFF) - int((ep >> 8)  & 0xFF));
            int da = std::abs(int((gp)       & 0xFF) - int((ep)       & 0xFF));
            int dm = std::max({dr, dg, db, da});
            if (dm > max_diff) max_diff = dm;
            if (dm > 3) {
                if (bad_px < 10 && std::getenv("TRACE_DIFF")) {
                    std::printf("    diff (%d,%d) got=%08x exp=%08x d=%d\n", i % W, i / W, gp, ep, dm);
                }
                bad_px++;
            }
        }
        double bad_pct = 100.0 * double(bad_px) / double(W * H);
        bool los_ok = true;
        if (sc.name == "priority_los") {
            uint32_t l0 = top->los_val[0], l1 = top->los_val[1];
            float f0 = bits2f(l0);
            if ((l0 & 1u) != 0 || std::fabs(f0 - 0.2f) > 0.01f || (l1 & 1u) != 1) los_ok = false;
        }
        bool ok = (bad_pct <= 0.5) && los_ok;
        if (!ok) fails++;
        std::printf("  %-14s %s  bad_px=%d (%.3f%%)  max_d=%d  los=%s  px=%u/%u  tc=%u/%u  cyc=%llu\n",
                    sc.name.c_str(), ok ? "PASS" : "FAIL",
                    bad_px, bad_pct, max_diff, los_ok ? "OK" : "BAD",
                    top->dbg_px_passed_z, top->dbg_px_shaded,
                    top->dbg_tc_hits, top->dbg_tc_misses,
                    (unsigned long long)cycles);
    }

    delete top;
    if (fails) { std::printf("FAIL: %d scenes failed\n", fails); return 1; }
    std::printf("PASS: r3d_top (all %zu/%zu scenes passed)\n", scenes.size(), scenes.size());
    return 0;
}
