// SPDX-License-Identifier: GPL-3.0-or-later
// End-to-end Verilator verification of r3d_top across all synthetic Step 1.0
// scenes against r3d_ref (resolved RGBA8 framebuffer + LOS[0..3]).
#include "Vr3d_top.h"
#include "verilated.h"
#include "scenes.hpp"

#include <algorithm>
#include <array>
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

// Feed the same top-down scan as the board, inserting stalls before
// some reads and exercising the right and bottom drain pixels.
static bool scan_frame(Vr3d_top* top, FbMem& fb) {
    unsigned seen = 0;
    auto tick = [&](bool valid) {
        top->scan_valid = valid;
        top->clk = 0; top->eval();
        top->clk = 1; top->eval();
        if (top->scan_out_valid) {
            if (seen < W * H) fb.res_rgba[(H - 1 - seen / W) * W + seen % W] = top->scan_rgba;
            ++seen;
        }
    };
    for (int y = 0; y <= H; ++y) {
        for (int x = 0; x <= W; ++x) {
            if ((y * 17 + x) % 13 == 0) tick(false);
            top->scan_x = x;
            top->scan_y = y;
            top->scan_pixel = 0;
            if (x != W && y != H) {
                unsigned i = (H - 1 - y) * W + x;
                top->scan_pixel = (uint64_t(fb.mark[i]) << 32) | fb.rgba[i];
            }
            tick(true);
        }
    }
    for (int i = 0; i < 16; ++i) tick(false);
    return seen == W * H;
}

// Derived tests must keep their input when the scene list changes.
static const r3d_ref::SceneDesc& base_scene(const char* name) {
    static const auto inputs = r3d_ref::get_all_scenes();
    for (const auto& scene : inputs) {
        if (scene.name == name) return scene;
    }
    std::fprintf(stderr, "Missing input scene %s\n", name);
    std::exit(EXIT_FAILURE);
}

// Smooth shininess 3 on the left, flat specular on the right.
// A spotlight at a pixel centre reuses the fog converter. The
// right quad also tests the effect of specular on polygon alpha.
static void gloss_fog(r3d_ref::RefRenderer& r) {
    base_scene("lighting_spec").build(r);
    r.poly_ram[0x106] |= 3u << 5;
    r.poly_ram[0x200] |= 0x80u;
    r.poly_ram[0x201] &= ~8u;
    r.poly_ram[0x206] &= ~0x00800000u;
    r.poly_ram[0x206] |= 16u << 18;
    r.cull_hi[0x22] = 0x104060;
    r.cull_hi[0x23] = 0x3dc00000;  // 0.09375
    r.cull_hi[0x1d] = (2048u << 16) | (192u * 8 + 4);
    r.cull_hi[0x1e] = (2048u << 16) | (215u * 8 + 4);
    r.cull_hi[0x1f] = 0x41800000;  // 16
    r.cull_hi[0x20] |= 4u << 11;
    r.cull_hi[0x21] = 0x3f800000;  // 1
}

static void fog_window(r3d_ref::RefRenderer& r, unsigned x, unsigned y, unsigned w, unsigned h) {
    base_scene("flat_tri").build(r);
    r.cull_hi[1] = 0x01000000u;
    r.cull_hi[2] = 0;
    r.cull_hi[0x14] = (h << 18) | (w << 2);
    r.cull_hi[0x1a] = (y << 20) | (x << 4);
    r.cull_hi[0x20] = 119;
    r.cull_hi[0x22] = 0x2050d0;
    r.cull_hi[0x23] = 0x3d000000;
    r.cull_hi[0x25] = 0xb50000;
}

// Ambient fog first, then scroll fog over part of its viewport.
static void fog_pair(r3d_ref::RefRenderer& r, unsigned x, unsigned y) {
    fog_window(r, x, y, 65, 33);
    for (int i = 0; i < 0x26; ++i) r.cull_lo[0x400 + i] = r.cull_hi[i];
    r.cull_hi[1] = 0x400;
    r.cull_hi[0x14] = (128u << 18) | (144u << 2);
    r.cull_hi[0x1a] = (52u << 20) | (8u << 4);
    r.cull_hi[0x20] = 0;
    r.cull_hi[0x22] = 0;
    r.cull_hi[0x25] = 0x800000;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    auto* top = new Vr3d_top;
    top->tri_wr_grant = top->tri_rd_valid = top->tri_rd_last = 0;
    top->tri_wr_pending = 0;
    std::vector<std::array<uint32_t, 8>> spill(32768);
    top->rst = 1;
    top->step15 = 0;
    top->txup_direct_en = 0;
    top->txup_direct_hdr = 0;
    top->scan_valid = 0;
    top->txup_start = 0; top->frame_start = 0; top->sun_clamp = 0;
    top->block_culling = 0;
    top->geom_mem_ack = 0; top->txup_vrom_ack = 0; top->tc_mem_ack = 0;
    top->fb_rd_ack = 0; top->fb_wr_ack = 0; top->fb_clr_ack = 0;
    for (int i = 0; i < 4; i++) { top->clk = 0; top->eval(); top->clk = 1; top->eval(); }
    top->rst = 0;

    r3d_ref::RefRenderer ref;
    unsigned tex_row = 0;
    auto serve_tile = [&] {
        top->tc_mem_ack = top->tc_mem_req;
        if (!top->tc_mem_req) return;
        const unsigned tile = top->tc_mem_addr;
        const unsigned base = ((tile / 128) * 16 + tex_row) * 2048 + (tile % 128) * 16;
        top->tc_mem_row = tex_row;
        for (int i = 0; i < 8; ++i)
            top->tc_mem_rdata[i] = uint32_t(ref.tex_ram.at(base + 2*i)) |
                                  (uint32_t(ref.tex_ram.at(base + 2*i+1)) << 16);
        tex_row = (tex_row + 1) % 16;
    };
    FbMem fb;
    const bool bulk = argc > 1 && std::strcmp(argv[1], "--bulk") == 0;
    unsigned fill_count = 0, fog_fills = 0;
    auto serve_clear = [&] {
        top->fb_clr_ack = top->fb_clr_req;
        if (!top->fb_clr_req) return;
        if (!top->fb_clr_is_fb) {
            std::fill(fb.depth.begin(), fb.depth.end(), 0);
            std::fill(fb.stencil.begin(), fb.stencil.end(), 0);
        } else {
            const int x0 = top->fb_clr_left, x1 = top->fb_clr_right;
            const int y0 = top->fb_clr_top, y1 = top->fb_clr_bottom;
            if (x0 >= x1 || x1 > W || y0 >= y1 || y1 > H) std::abort();
            if (x0 == 0 && x1 == W - 1 && y0 == 0 && y1 == H && top->fb_clr_rgba != 0)
                ++fill_count;
            if (x0 || x1 != W || y0 || y1 != H) ++fog_fills;
            for (int y = y0; y < y1; ++y) {
                std::fill_n(fb.rgba.begin() + y * W + x0, x1 - x0, top->fb_clr_rgba);
                std::fill_n(fb.mark.begin() + y * W + x0, x1 - x0, 0);
            }
        }
    };
    auto scenes = r3d_ref::get_all_scenes();
    scenes.push_back({"gloss_fog", false, false, gloss_fog, nullptr});
    scenes.push_back({"gloss_window", false, false, [](r3d_ref::RefRenderer& r) {
        gloss_fog(r);
        r.cull_hi[0x14] = (288u << 18) | (488u << 2);
        r.cull_hi[0x1a] = (52u << 20) | (5u << 4);
        r.cull_hi[0x20] |= 154;
        r.cull_hi[0x25] = 0xb50000;
    }, nullptr});
    const auto& flat = base_scene("flat_tri");
    scenes.push_back({"block_culling", false, true, flat.build});
    // A non-aligned right edge leaves the last column transparent.
    // It must not be rounded to an entire 256-bit write beat.
    scenes.push_back({"fog_prefix", false, false, [](r3d_ref::RefRenderer& r) {
        base_scene("flat_tri").build(r);
        r.cull_hi[1] = 0x01000000u;
        r.cull_hi[2] = 0;
        r.cull_hi[0x14] = (unsigned(H) << 18) | ((W - 1) << 2);
        r.cull_hi[0x1a] = 0;
        r.cull_hi[0x20] = 119;
        r.cull_hi[0x22] = 0x2050d0;
        r.cull_hi[0x23] = 0x3d000000;
        r.cull_hi[0x25] = 0xb50000;
    }, nullptr});
    // Letterboxed with both edges between write lanes. The top
    // and bottom each fall inside a 16-beat AXI burst.
    scenes.push_back({"fog_window", false, false, [](r3d_ref::RefRenderer& r) {
        fog_window(r, 3, 52, 481, 289);
    }, nullptr});
    scenes.push_back({"fog_clipped", false, false, [](r3d_ref::RefRenderer& r) {
        fog_window(r, 456, 363, 64, 128); // crosses the top and right edges
    }, nullptr});
    scenes.push_back({"fog_empty", false, false, [](r3d_ref::RefRenderer& r) {
        fog_window(r, 0, 384, 496, 8);
    }, nullptr});
    scenes.push_back({"fog_nested", false, false, [](r3d_ref::RefRenderer& r) {
        fog_pair(r, 8, 52); // shares two boundaries with the first fill
    }, nullptr});
    scenes.push_back({"fog_overlap", false, false, [](r3d_ref::RefRenderer& r) {
        fog_pair(r, 7, 51); // crosses the left and bottom boundaries
    }, nullptr});
    // Rasterize the same triangle into two disjoint fog rectangles.
    // The sample at each centre must see the triangle after the other
    // priority's depth was cleared. A stale coordinate reads sky.
    scenes.push_back({"fog_los", false, false, [](r3d_ref::RefRenderer& r) {
        fog_pair(r, 223, 101);
        r.cull_hi[0] = 1u << 3;
        r.cull_hi[2] = 0x100;
        r.cull_hi[0x1c] = (116u << 20) | (80u << 4);
        r.cull_lo[0x400] = 3u << 3;
        r.cull_lo[0x402] = 0x100;
        r.cull_lo[0x41c] = (117u << 20) | (255u << 4);
    }, nullptr});
    // Tilt the near red quad so adjacent pixels require different fog
    // products, including when write backpressure holds a previous colour.
    // The far quad exercises both signs of delta with a factor above 1.
    scenes.push_back({"fog_blend", false, false, [](r3d_ref::RefRenderer& r) {
        base_scene("fog_layers").build(r);
        r.poly_ram[0x106] |= 31u << 11;
        r.poly_ram[0x206] |= 31u << 11;
        for (int v : {1, 2}) {
            auto& z = r.poly_ram[0x100 + 7 + 4*v + 2];
            z = (uint32_t(-5 * 128) << 8) | (z & 255u);
        }
    }, nullptr});
    // Alternate visible and occluded specular triangles ahead of 400
    // finite-LOD nodes. Preparing the next gain must neither disturb
    // geometry's shared FPU operations nor overwrite active planes.
    scenes.push_back({"specular_fpu_race", false, false, [](r3d_ref::RefRenderer& r) {
        auto f2b = [](float f) { uint32_t b; std::memcpy(&b, &f, 4); return b; };
        auto pv = [](float v) { return uint32_t(int32_t(std::lround(v * 128.0f))) << 8; };
        auto write_node = [&](uint32_t addr, uint32_t child, uint32_t sib, uint32_t lod_idx, float tz = 0.0f) {
            r.cull_lo[addr + 0] = 2u | (tz != 0.0f ? 0x10u : 0u);
            r.cull_lo[addr + 1] = (lod_idx & 0x7Fu) << 12;
            r.cull_lo[addr + 2] = 0u;
            r.cull_lo[addr + 3] = 0u;
            r.cull_lo[addr + 4] = f2b(tz);
            r.cull_lo[addr + 5] = child & 0x07FFFFFFu;
            r.cull_lo[addr + 6] = sib & 0x01FFFFFFu;
            r.cull_lo[addr + 7] = 0x19901990u;
        };
        auto write_tri = [&](uint32_t addr, float x0, float y0, float x1, float y1, float x2, float y2,
                             float z, uint8_t cr, uint8_t cg, uint8_t cb, bool lit_spec, bool last) {
            r.poly_ram[addr + 0] = lit_spec ? ((16u << 26) | 0x80u) : 0u;
            r.poly_ram[addr + 1] = (last ? 0x04u : 0u) | 0x08u | 0x02u; // smooth, rgb
            r.poly_ram[addr + 2] = 0u;
            r.poly_ram[addr + 3] = uint32_t(4194304) << 8; // fnz = +1.0
            r.poly_ram[addr + 4] = (uint32_t(cr) << 24) | (uint32_t(cg) << 16) | (uint32_t(cb) << 8);
            r.poly_ram[addr + 5] = 0x1000u << 8;
            // w6 bit 16 is no_light (inverted!).
            r.poly_ram[addr + 6] = 0x00800000u | (lit_spec ? ((2u << 5) | (16u << 11)) : (0x00010000u | (16u << 11)));
            const float xs[3] = {x0, x1, x2};
            const float ys[3] = {y0, y1, y2};
            for (int k = 0; k < 3; ++k) {
                uint32_t vd = addr + 7 + uint32_t(k * 4);
                r.poly_ram[vd + 0] = pv(xs[k]);
                r.poly_ram[vd + 1] = pv(ys[k]);
                r.poly_ram[vd + 2] = pv(z) | 127u; // nz = +1.0
                r.poly_ram[vd + 3] = 0u;
            }
            return addr + 19u;
        };
        // Base viewport (mat_base=0x1000, lod_base=0x2000, sun_z=1.0, sun_int=0.8, amb=0.2)
        base_scene("flat_tri").build(r);
        r.cull_hi[0x02] = 0x100u;
        r.cull_hi[0x04] = f2b(-1.0f);
        r.cull_hi[0x05] = f2b(0.0f);
        r.cull_hi[0x06] = f2b(0.0f);
        r.cull_hi[0x07] = f2b(0.8f);
        r.cull_hi[0x24] = 51u << 8;
        // Keep mat_base (0x1000..0x100B) and lod_base (0x2000..0x2007) intact.
        std::fill_n(r.cull_lo.begin() + 0x100, 0x20, 0u);
        std::fill_n(r.cull_lo.begin() + 0x2100, 0xD00, 0u);
        for (int i = 0; i < 4; ++i) {
            r.cull_lo[0x2000 + i * 2 + 0] = f2b(0.0f);
            r.cull_lo[0x2000 + i * 2 + 1] = f2b(1.0f);
        }
        // Sibling chain executes before parent body:
        //   0x2D80 (specular model) -> 400 empty finite-LOD nodes at 0x2100..0x2D78
        //   (tz=-5 forces FP32_RSQRT(25.0)) -> 0x100 (white backdrop at z=-4.06).
        write_node(0x100, 0x01001800u, 0x2100u, 0u);
        for (uint32_t i = 0; i < 400; ++i) {
            uint32_t sib = (i + 1u < 400u) ? (0x2100u + (i + 1u) * 8u) : 0x2D80u;
            write_node(0x2100u + i * 8u, 0x00000000u, sib, 0u, -5.0f);
        }
        write_node(0x2D80u, 0x01000100u, 0x01000000u, 0u);
        uint32_t p = 0x100u;
        // Pre-occluder square at z=-4.50 (depth 0.2222: between Blue z=-6.00 and Red z=-4.00)
        // covering (-2.00, 0.60)..(-0.90, 1.50). If Red's z=-4.00 plane overwrites Blue's
        // z=-6.00 plane during ST_TRI_SETUP, Blue punches straight through this square.
        p = write_tri(p, -2.00f, 0.60f, -0.90f, 0.60f, -0.90f, 1.50f, -4.50f, 200, 30, 30, false, false);
        p = write_tri(p, -2.00f, 0.60f, -0.90f, 1.50f, -2.00f, 1.50f, -4.50f, 200, 30, 30, false, false);
        for (int k = 0; k < 16; ++k) {
            // Tiny occluded specular triangle at z=-6.00 (0 pixels pass Z -> exits ST_TRI_PX immediately)
            p = write_tri(p, -1.60f, 0.95f, -1.52f, 0.95f, -1.52f, 1.03f, -6.00f, 20, 40, 220, true, false);
            // Visible specular smooth triangle at z=-4.00 (depth 0.2500 > 0.2463 backdrop)
            float cx = -1.35f + float(k % 4) * 0.68f;
            float cy = -1.10f + float(k / 4) * 0.48f;
            p = write_tri(p, cx, cy, cx + 0.32f, cy, cx + 0.32f, cy + 0.28f, -4.00f, 220, 20, 20, true, false);
        }
        // A final occluded triangle prepares while the last visible one draws.
        write_tri(p, -1.60f, 0.95f, -1.52f, 0.95f, -1.52f, 1.03f, -6.00f, 20, 40, 220, true, true);
        // Dark-green backdrop at z=-4.60 (depth 0.2174 < pre-occluder 0.2222 < Red 0.2500)
        uint32_t bp = 0x1800u;
        bp = write_tri(bp, -2.0f, -1.5f, 2.0f, -1.5f, 2.0f, 1.5f, -4.60f, 20, 140, 40, false, false);
        write_tri(bp, -2.0f, -1.5f, 2.0f, 1.5f, -2.0f, 1.5f, -4.60f, 20, 140, 40, false, true);
    }, nullptr});
    int fails = 0;

    std::printf("r3d_top end-to-end verification across %zu synthetic scenes\n", scenes.size());
    for (const auto& sc : scenes) {
        // The reference replaces tex_ram directly. Complete an empty
        // upload to invalidate cached tiles, without resetting geometry
        // or LOS between priority_los and perf_bench.
        auto clock = [&] { top->clk = 0; top->eval(); top->clk = 1; top->eval(); };
        top->txup_start = 1;
        top->txup_vrom_addr = 0;
        clock();
        top->txup_start = 0;
        top->txup_vrom_ack = top->txup_vrom_req;
        top->txup_vrom_rdata = 0;
        clock();
        top->txup_vrom_ack = 0;
        if (!top->txup_done || tex_row != 0) {
            std::fprintf(stderr, "Incomplete tile or upload before %s\n", sc.name.c_str());
            return 1;
        }
        clock();
        if (top->dbg_tc_hits || top->dbg_tc_misses) return 1;
        ref.reset_memory();
        ref.step15 = sc.step15;
        top->step15 = sc.step15;
        sc.build(ref);
        ref.render_frame(sc.sun_clamp, sc.block_culling);
        fb.reset();

        if (sc.block_culling) {
            std::fill(fb.rgba.begin(), fb.rgba.end(), 0x12345678u);
            std::fill(fb.mark.begin(), fb.mark.end(), 1);
        }
        top->block_culling = sc.block_culling;
        top->sun_clamp = sc.sun_clamp ? 1 : 0;
        top->frame_start = 1;
        top->clk = 0; top->eval();
        top->clk = 1; top->eval();
        top->frame_start = 0;
        top->block_culling = !sc.block_culling;  // already sampled at start

        // Exercise both early acknowledgements and reads that outlast the
        // depth multiply and reciprocal. Leave normal cycle measurements intact.
        const bool stall_depth = std::getenv("R3D_STALL_DEPTH") != nullptr;
        std::vector<uint8_t> visits;
        if (sc.name == "depth_pairs") visits.resize(W * H);
        fog_fills = 0;
        unsigned depth_wait = 0, write_wait = 0;
        const uint32_t shaded_start = top->dbg_px_shaded;
        unsigned depth_reads = 0;
        uint32_t held_read = 0;
        uint32_t held_addr = 0, held_colour = 0, held_depth = 0;
        unsigned held_mark = 0, held_stencil = 0;
        unsigned sent = 0, received = 0, burst = 0;
        uint64_t cycles = 0;
        bool done = false;
        const uint64_t max_cyc = (sc.name == "perf_bench" || sc.name == "frustum_clip") ? 100000000ull : 40000000ull;
        while (cycles < max_cyc) {
            if (sc.block_culling && (top->geom_mem_req || top->tc_mem_req)) {
                std::fprintf(stderr, "Blocked draw read geometry or texture memory\n");
                return 1;
            }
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
            serve_tile();
            // Serve framebuffer read port
            serve_clear();
            top->fb_rd_ack = 0;
            if (depth_wait && (!top->fb_rd_req || top->fb_rd_need_rgba ||
                               top->fb_rd_addr != held_read)) {
                std::fprintf(stderr, "depth read changed during a stall in %s\n", sc.name.c_str());
                return 1;
            }
            // Occasionally withhold a reply for longer than the entire
            // fragment queue. Include single-cycle, adjacent and wrapping
            // requests in the same scene.
            unsigned delay = (top->fb_rd_addr & 1023u) == 0 ? 153u : top->fb_rd_addr & 15u;
            if (top->fb_rd_req && stall_depth && !top->fb_rd_need_rgba && depth_wait < delay) {
                held_read = top->fb_rd_addr;
                ++depth_wait;
            } else if (top->fb_rd_req) {
                depth_wait = 0;
                uint32_t a = top->fb_rd_addr;
                if (a < uint32_t(W * H)) {
                    top->fb_rd_rgba = fb.rgba[a];
                    top->fb_rd_depth = fb.depth[a];
                    top->fb_rd_stencil = fb.stencil[a];
                    if (!top->fb_rd_need_rgba) ++depth_reads;
                    if (!visits.empty() && !top->fb_rd_need_rgba) {
                        // Only the first layer should see clear depth.
                        if (visits[a] >= 2 || (visits[a] == 0) != (fb.depth[a] == 0)) {
                            std::fprintf(stderr, "depth ordering error at %u, visit %d\n", a, visits[a]);
                            return 1;
                        }
                        ++visits[a];
                    }
                }
                top->fb_rd_ack = 1;
            }
            // Serve framebuffer write port
            top->fb_wr_ack = 0;
            if (write_wait && (!top->fb_wr_req || top->fb_wr_addr != held_addr ||
                !top->fb_wr_ds_we || !top->fb_wr_rgba_we || top->fb_wr_rgba != held_colour ||
                top->fb_wr_depth != held_depth || top->fb_wr_mark != held_mark ||
                top->fb_wr_stencil != held_stencil)) {
                std::fprintf(stderr, "framebuffer write changed during a stall in %s\n", sc.name.c_str());
                return 1;
            }
            if (stall_depth && top->fb_wr_req && top->fb_wr_ds_we && top->fb_wr_rgba_we &&
                write_wait < ((top->fb_wr_addr * 17u) & 31u)) {
                held_addr = top->fb_wr_addr;
                held_colour = top->fb_wr_rgba;
                held_depth = top->fb_wr_depth;
                held_mark = top->fb_wr_mark;
                held_stencil = top->fb_wr_stencil;
                ++write_wait;
            } else if (top->fb_wr_req) {
                write_wait = 0;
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
                }
                top->fb_wr_ack = 1;
            }

            // The queue unit test covers delayed B responses. Here
            // every granted write is immediately visible. Stall on
            // both sides and insert twelve clocks before each burst.
            top->tri_wr_grant = cycles % 3 != 0;
            top->tri_rd_valid = top->tri_rd_last = 0;
            if (top->tri_rd_req && cycles % 7 != 0) {
                if (burst++ >= 12) {
                    const unsigned beat = burst - 13;
                    const auto &data = spill.at(top->tri_rd_addr * 4 + beat);
                    for (int j = 0; j < 8; ++j) top->tri_rd_data[j] = data[j];
                    top->tri_rd_valid = 1;
                    ++received;
                    if (beat == (top->tri_rd_four ? 15u : 3u)) {
                        top->tri_rd_last = 1;
                        burst = 0;
                    }
                }
            }
            top->clk = 0; top->eval();
            if (top->tri_wr_req && top->tri_wr_grant) {
                auto &data = spill.at(top->tri_wr_addr);
                for (int j = 0; j < 8; ++j) data[j] = top->tri_wr_data[j];
                ++sent;
            }
            top->clk = 1; top->eval();
            cycles++;
            if (top->frame_done) { done = true; break; }
        }
        top->tri_wr_grant = top->tri_rd_valid = top->tri_rd_last = 0;
        if (sent != received || burst || (sc.name == "viewport_spill" && sent < 2048)) {
            std::fprintf(stderr, "%s overflow sent %u beats, returned %u\n",
                         sc.name.c_str(), sent, received);
            return 1;
        }
        if (done && !scan_frame(top, fb)) { std::fprintf(stderr, "incorrect scan length\n"); return 1; }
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
        } else if (sc.name == "fog_los") {
            for (int k = 0; k < 4; ++k) {
                const float expected = (k == 1 || k == 3) ? 0.25f : 0.f;
                if (ref.los_val[k] != expected || bits2f(top->los_val[k]) != expected) los_ok = false;
            }
        } else if (sc.name == "perf_bench") {
            // Runs immediately after priority_los without reset: LOS must be cleared.
            for (int k = 0; k < 4; k++) {
                if (top->los_val[k] != 0u) los_ok = false;
            }
        }
        if (sc.block_culling) {
            for (int k = 0; k < 4; ++k) los_ok &= top->los_val[k] == 0;
            for (int i = 0; i < W * H; ++i) {
                if (fb.mark[i] || fb.rgba[i] != 0xffffffffu || fb.res_rgba[i] != 0xffffffffu) {
                    std::fprintf(stderr, "Stale pixel %d on blocked draw\n", i);
                    return 1;
                }
            }
        }
        bool ok = (bad_pct <= 0.5) && los_ok;
        if (!visits.empty()) {
            auto pairs = std::count(visits.begin(), visits.end(), 2);
            if (max_diff != 0 || uint64_t(pairs) != ref.stats.pixels_shaded ||
                std::count(visits.begin(), visits.end(), 1) != 0) ok = false;
        }
        if ((sc.name == "viewport_edges" || sc.name == "depth_tie" ||
             sc.name == "sample_grid" || sc.name == "specular_fpu_race" ||
             sc.name == "viewport_order" || sc.name == "viewport_state") && bad_px != 0) ok = false;
        if ((sc.name == "spot_grid" || sc.name == "span_grid" || sc.name == "edge_units") &&
            max_diff != 0) ok = false;
        if ((sc.name == "signed_fog" || sc.name == "signed_fog15" ||
             sc.name == "clamped_fog") && max_diff > 1) ok = false;
        if (sc.name == "depth_windows") {
            constexpr unsigned area = 128 * 128;
            constexpr unsigned holes = 8 * 128 + 2;
            constexpr unsigned written = 2 * (area - holes) + 1 + holes + 16 * 128;
            constexpr unsigned all_reads = written + area - holes + 2;  // two LOS reads
            const unsigned actual = top->dbg_px_shaded - shaded_start;
            if (max_diff != 0 || actual != written ||
                depth_reads < written + 2 || depth_reads > all_reads - area / 2 ||
                bits2f(top->los_val[0]) != 1.f / 8 || bits2f(top->los_val[1]) != 1.f / 64) {
                std::fprintf(stderr, "depth_windows diff=%d reads=%u writes=%u LOS=%.8g/%.8g\n",
                             int(max_diff), depth_reads, actual, bits2f(top->los_val[0]), bits2f(top->los_val[1]));
                ok = false;
            }
        }
        if (sc.name == "alpha_layers") {
            // Half of the first two strips and all of the last two.
            constexpr unsigned expected = 3 * 40 * 128;
            const uint32_t written = top->dbg_px_shaded - shaded_start;
            if (max_diff > 1 || written != expected || depth_reads != expected ||
                fb.mark != ref.raw_mark) {
                std::fprintf(stderr, "alpha_layers expected %u reads and writes, saw %u and %u\n",
                             expected, depth_reads, written);
                ok = false;
            }
        }
        if (sc.name == "alpha_boundary" || sc.name == "perf_bench" ||
            sc.name == "viewport_edges") {
            if (max_diff > 2 || fb.mark != ref.raw_mark) ok = false;
            for (int i = 0; i < W * H; ++i) {
                if (bool(fb.depth[i]) != bool(ref.depth_buf[i])) {
                    std::fprintf(stderr, "%s changed depth coverage at %d,%d\n",
                                 sc.name.c_str(), i % W, i / W);
                    ok = false;
                    break;
                }
            }
        }
        if (sc.name == "specular_gain") {
            if (max_diff > 1 || ref.stats.pixels_shaded != 31744u) ok = false;
            if (bulk && !stall_depth && cycles > 80000u) {
                std::fprintf(stderr, "specular_gain exceeded its cycle budget\n");
                ok = false;
            }
        }
        if (sc.name == "gloss_fog") {
            if (max_diff > 1) ok = false;
            // Allow 100k clocks including triangle setup and drain.
            // Per-pixel clearing adds 761,521 clocks in the slow mode.
            if (!stall_depth && cycles > (bulk ? 100000u : 865000u)) {
                std::fprintf(stderr, "gloss_fog exceeded its cycle budget\n");
                ok = false;
            }
        }
        if (sc.name == "gloss_window") {
            if (max_diff > 1 || fog_fills != (bulk ? 1u : 0u)) ok = false;
        }
        if (sc.name == "fog_los" && max_diff > 1) ok = false;
        if (sc.name == "fog_window" || sc.name == "fog_nested" ||
            sc.name == "fog_overlap" || sc.name == "fog_clipped" || sc.name == "fog_empty") {
            const unsigned fills = sc.name == "fog_empty" ? 0 : sc.name == "fog_nested" ? 2 : 1;
            if (max_diff > 1 || fog_fills != (bulk ? fills : 0)) ok = false;
            if (bulk && sc.name != "fog_overlap" && cycles >= 1000) ok = false;
        }
        if (sc.name == "perf_bench" && ref.stats.pixels_tested != 146079u) ok = false;
        if (!stall_depth && sc.name == "perf_bench" && cycles > 1738400) {
            std::fprintf(stderr, "synthetic scene exceeded one 4100 x 424 clock frame\n");
            ok = false;
        }
        if (!ok) fails++;
        std::printf("  %-14s %s  bad_px=%d (%.3f%%)  max_d=%d  los=%s  px=%u/%u  tc=%u/%u  cyc=%llu\n",
                    sc.name.c_str(), ok ? "PASS" : "FAIL",
                    bad_px, bad_pct, max_diff, los_ok ? "OK" : "BAD",
                    top->dbg_px_passed_z, top->dbg_px_shaded,
                    top->dbg_tc_hits, top->dbg_tc_misses,
                    (unsigned long long)cycles);
    }

    top->block_culling = 0;

    // P2 regression: VP0 (cull_hi, pri 1, disabled, no fog/LOS) links to VP1 in
    // low culling RAM (0x000400, pri 0, ambient fog=0x80, fog_density=0.05, LOS=(248,192)).
    {
        auto f2b = [](float f) { uint32_t b; std::memcpy(&b, &f, 4); return b; };
        ref.reset_memory();
        flat.build(ref);
        for (int i = 0; i < 0x26; i++) ref.cull_lo[0x400 + i] = ref.cull_hi[i];
        ref.cull_lo[0x400 + 0x00] = 0u; // pri 0, enabled
        ref.cull_lo[0x400 + 0x01] = 0x01000000u;
        ref.cull_lo[0x400 + 0x1C] = (248u * 16u) | ((192u * 16u) << 16);
        ref.cull_lo[0x400 + 0x20] = 0u; // scroll_fog = 0
        ref.cull_lo[0x400 + 0x23] = f2b(0.05f); // fog_density > 0
        ref.cull_lo[0x400 + 0x25] = 0x00800000u; // fog_ambient = 128/255

        ref.cull_hi[0x00] = (1u << 3) | 0x20u; // pri 1, disabled
        ref.cull_hi[0x01] = 0x000400u; // next -> low culling RAM
        ref.cull_hi[0x02] = 0u;
        ref.cull_hi[0x1C] = 0u;
        ref.cull_hi[0x20] = 0u;
        ref.cull_hi[0x23] = 0u;
        ref.cull_hi[0x25] = 0x00FF0000u;

        ref.render_frame(flat.sun_clamp, false);
        fb.reset();
        top->sun_clamp = flat.sun_clamp ? 1 : 0;
        top->frame_start = 1;
        top->clk = 0; top->eval();
        top->clk = 1; top->eval();
        top->frame_start = 0;

        uint64_t cycles = 0;
        bool done = false;
        while (cycles < 40000000ull) {
            top->geom_mem_ack = 0;
            if (top->geom_mem_req) {
                uint32_t a = top->geom_mem_addr, reg = top->geom_mem_region, w = 0;
                if (reg == 0 && a < ref.cull_lo.size()) w = ref.cull_lo[a];
                else if (reg == 1 && a < ref.cull_hi.size()) w = ref.cull_hi[a];
                else if (reg == 2 && a < ref.poly_ram.size()) w = ref.poly_ram[a];
                else if (reg == 3 && a < ref.vrom.size()) w = ref.vrom[a];
                top->geom_mem_rdata = w;
                top->geom_mem_ack = 1;
            }
            serve_tile();
            serve_clear();
            top->fb_rd_ack = 0;
            if (top->fb_rd_req) {
                uint32_t a = top->fb_rd_addr;
                if (a < uint32_t(W * H)) {
                    top->fb_rd_rgba = fb.rgba[a];
                    top->fb_rd_depth = fb.depth[a]; top->fb_rd_stencil = fb.stencil[a];
                }
                top->fb_rd_ack = 1;
            }
            top->fb_wr_ack = 0;
            if (top->fb_wr_req) {
                uint32_t a = top->fb_wr_addr;
                if (a < uint32_t(W * H)) {
                    if (top->fb_wr_rgba_we) { fb.rgba[a] = top->fb_wr_rgba; fb.mark[a] = top->fb_wr_mark ? 1u : 0u; }
                    if (top->fb_wr_ds_we) { fb.depth[a] = top->fb_wr_depth; fb.stencil[a] = uint8_t(top->fb_wr_stencil); }
                }
                top->fb_wr_ack = 1;
            }
            top->clk = 0; top->eval();
            top->clk = 1; top->eval();
            cycles++;
            if (top->frame_done) { done = true; break; }
        }
        if (done && !scan_frame(top, fb)) { std::fprintf(stderr, "incorrect scan length\n"); return 1; }
        if (!done) {
            std::fprintf(stderr, "  low_cull_amb   TIMEOUT after %llu cycles\n", (unsigned long long)cycles);
            fails++;
        } else {
            int max_diff = 0, bad_px = 0;
            for (int i = 0; i < W * H; i++) {
                uint32_t gp = fb.res_rgba[i], ep = ref.resolved_rgba[i];
                int dm = std::max({
                    std::abs(int((gp >> 24) & 0xFF) - int((ep >> 24) & 0xFF)),
                    std::abs(int((gp >> 16) & 0xFF) - int((ep >> 16) & 0xFF)),
                    std::abs(int((gp >> 8)  & 0xFF) - int((ep >> 8)  & 0xFF)),
                    std::abs(int((gp)       & 0xFF) - int((ep)       & 0xFF))
                });
                if (dm > max_diff) max_diff = dm;
                if (dm > 3) bad_px++;
            }
            uint32_t l0 = top->los_val[0], e0 = 0;
            std::memcpy(&e0, &ref.los_val[0], 4);
            bool los_ok = ((l0 & 1u) == (e0 & 1u)) && (std::fabs(bits2f(l0) - ref.los_val[0]) <= 0.01f) &&
                          (top->los_val[1] == 0u) && (top->los_val[2] == 0u) && (top->los_val[3] == 0u);
            bool bg_ok = ((fb.res_rgba[0] & 0xFFu) == 127u) && ((fb.res_rgba[0] >> 8) == 0u);
            bool ok = (bad_px == 0) && los_ok && bg_ok;
            if (!ok) fails++;
            std::printf("  %-14s %s  bad_px=%d  max_d=%d  bg=%08x  los=%08x/%08x(%s)  cyc=%llu\n",
                        "low_cull_amb", ok ? "PASS" : "FAIL", bad_px, max_diff, fb.res_rgba[0],
                        l0, e0, los_ok ? "OK" : "BAD", (unsigned long long)cycles);
        }
    }

    // P2 regression (PR #11 Codex): positive fog_start + saturating fog_density * (-view_z)
    // must clamp to full fog (1.0), not wrap signed 20-bit Q7.12 to negative (0.0).
    {
        auto f2b = [](float f) { uint32_t b; std::memcpy(&b, &f, 4); return b; };
        ref.reset_memory();
        const auto& fog = base_scene("fog_layers");
        fog.build(ref); // red quads at z=-3/-10, fog rgb=(0,0.5,1.0)
        ref.cull_hi[0x23] = f2b(20.0f); // (-view_z)*20 = 200.0 -> saturates q12_conv_res to +524287
        ref.cull_hi[0x25] = (ref.cull_hi[0x25] & 0xFFFF0000u) | 255u; // fog_start = +1.0 (+4096)

        ref.render_frame(fog.sun_clamp, false);
        fb.reset();
        top->sun_clamp = fog.sun_clamp ? 1 : 0;
        top->frame_start = 1;
        top->clk = 0; top->eval();
        top->clk = 1; top->eval();
        top->frame_start = 0;

        uint64_t cycles = 0;
        bool done = false;
        while (cycles < 40000000ull) {
            top->geom_mem_ack = 0;
            if (top->geom_mem_req) {
                uint32_t a = top->geom_mem_addr, reg = top->geom_mem_region, w = 0;
                if (reg == 0 && a < ref.cull_lo.size()) w = ref.cull_lo[a];
                else if (reg == 1 && a < ref.cull_hi.size()) w = ref.cull_hi[a];
                else if (reg == 2 && a < ref.poly_ram.size()) w = ref.poly_ram[a];
                else if (reg == 3 && a < ref.vrom.size()) w = ref.vrom[a];
                top->geom_mem_rdata = w;
                top->geom_mem_ack = 1;
            }
            serve_tile();
            serve_clear();
            top->fb_rd_ack = 0;
            if (top->fb_rd_req) {
                uint32_t a = top->fb_rd_addr;
                if (a < uint32_t(W * H)) {
                    top->fb_rd_rgba = fb.rgba[a];
                    top->fb_rd_depth = fb.depth[a]; top->fb_rd_stencil = fb.stencil[a];
                }
                top->fb_rd_ack = 1;
            }
            top->fb_wr_ack = 0;
            if (top->fb_wr_req) {
                uint32_t a = top->fb_wr_addr;
                if (a < uint32_t(W * H)) {
                    if (top->fb_wr_rgba_we) { fb.rgba[a] = top->fb_wr_rgba; fb.mark[a] = top->fb_wr_mark ? 1u : 0u; }
                    if (top->fb_wr_ds_we) { fb.depth[a] = top->fb_wr_depth; fb.stencil[a] = uint8_t(top->fb_wr_stencil); }
                }
                top->fb_wr_ack = 1;
            }
            top->clk = 0; top->eval();
            top->clk = 1; top->eval();
            cycles++;
            if (top->frame_done) { done = true; break; }
        }
        if (done && !scan_frame(top, fb)) { std::fprintf(stderr, "incorrect scan length\n"); return 1; }
        if (!done) {
            std::fprintf(stderr, "  fog_sat        TIMEOUT after %llu cycles\n", (unsigned long long)cycles);
            fails++;
        } else {
            int max_diff = 0, bad_px = 0;
            for (int i = 0; i < W * H; i++) {
                uint32_t gp = fb.res_rgba[i], ep = ref.resolved_rgba[i];
                int dm = std::max({
                    std::abs(int((gp >> 24) & 0xFF) - int((ep >> 24) & 0xFF)),
                    std::abs(int((gp >> 16) & 0xFF) - int((ep >> 16) & 0xFF)),
                    std::abs(int((gp >> 8)  & 0xFF) - int((ep >> 8)  & 0xFF)),
                    std::abs(int((gp)       & 0xFF) - int((ep)       & 0xFF))
                });
                if (dm > max_diff) max_diff = dm;
                if (dm > 3) bad_px++;
            }
            uint32_t fp = fb.res_rgba[192 * W + 350]; // R=fp[31:24], G=fp[23:16], B=fp[15:8]
            bool full_fog = (((fp >> 24) & 0xFFu) <= 5u) && (((fp >> 8) & 0xFFu) > 240u);
            bool ok = (bad_px == 0) && full_fog;
            if (!ok) fails++;
            std::printf("  %-14s %s  bad_px=%d  max_d=%d  far=%08x(%s)  cyc=%llu\n",
                        "fog_sat", ok ? "PASS" : "FAIL", bad_px, max_diff, fp,
                        full_fog ? "FOG" : "BAD", (unsigned long long)cycles);
        }
    }

    // Exercise every edge, both layer parities, and a frame with no
    // marks immediately after a dense frame (no reset between scans).
    for (int pass = 0; pass < 3; ++pass) {
        for (int y = 0; y < H; ++y) {
            for (int x = 0; x < W; ++x) {
                unsigned i = y * W + x;
                bool odd = ((x + y) & 1) != 0;
                fb.mark[i] = pass == 0 || (pass == 1 && odd);
                fb.rgba[i] = pass == 2 ? (i * 256u + 255u) :
                             odd ? 0x1199CC80u : 0xFF22335Fu;
            }
        }
        ref.raw_rgba = fb.rgba;
        ref.raw_mark = fb.mark;
        ref.resolve_frame();
        bool complete = scan_frame(top, fb);
        int delta = 0;
        for (int i = 0; i < W * H; ++i) {
            for (int b = 0; b < 32; b += 8) {
                int got = (fb.res_rgba[i] >> b) & 255;
                int want = (ref.resolved_rgba[i] >> b) & 255;
                delta = std::max(delta, std::abs(got - want));
            }
        }
        bool ok = complete && delta <= (pass == 2 ? 0 : 1);
        if (!ok) ++fails;
        std::printf("  scan_edges_%d   %s  max_d=%d\n", pass, ok ? "PASS" : "FAIL", delta);
    }

    if (bulk && fill_count != 1) {
        std::fprintf(stderr, "Missing or repeated masked fog fill\n");
        ++fails;
    }

    // Deep sibling chain (> 130 siblings) verifies u_trav_stk DEPTH=512 does not
    // truncate nodes past the old 120/126 guard.
    {
        auto f2b = [](float f) { uint32_t b; std::memcpy(&b, &f, 4); return b; };
        ref.reset_memory();
        flat.build(ref); // sets up valid viewport, light, base scene at cull_lo[0]
        // Clear cull_lo/cull_hi so only our 150-node sibling chain runs.
        std::fill(ref.cull_lo.begin(), ref.cull_lo.end(), 0u);
        std::fill(ref.cull_hi.begin(), ref.cull_hi.end(), 0u);
        // Copy viewport setup from flat_tri by rebuilding and overwriting root pointer.
        flat.build(ref);
        // Copy culling node template from flat_tri's root node at cull_lo[0x100].
        uint32_t root_base  = 0x100u;
        uint32_t orig_child = ref.cull_lo[root_base + 5];
        uint32_t orig_w0    = ref.cull_lo[root_base + 0];
        uint32_t orig_w1    = ref.cull_lo[root_base + 1];
        uint32_t orig_w2    = ref.cull_lo[root_base + 2];
        uint32_t orig_w3    = ref.cull_lo[root_base + 3];
        uint32_t orig_w4    = ref.cull_lo[root_base + 4];
        uint32_t orig_w7    = ref.cull_lo[root_base + 7];
        const int N = 150;
        for (int i = 0; i < N; ++i) {
            uint32_t addr = 0x2000u + uint32_t(i) * 8u;
            uint32_t next_sib = (i + 1 < N) ? (0x2000u + uint32_t(i + 1) * 8u) : 0u;
            ref.cull_lo[addr + 0] = orig_w0 & ~0x04u;
            ref.cull_lo[addr + 1] = orig_w1;
            ref.cull_lo[addr + 2] = orig_w2;
            ref.cull_lo[addr + 3] = orig_w3;
            ref.cull_lo[addr + 4] = orig_w4;
            ref.cull_lo[addr + 5] = (i == N - 1) ? orig_child : 0u;
            ref.cull_lo[addr + 6] = next_sib | ((i + 1 < N) ? 0u : (1u << 24));
            ref.cull_lo[addr + 7] = orig_w7;
        }
        // Redirect root culling node's sibling pointer to our 150-node chain
        ref.cull_lo[root_base + 5] = 0u;
        ref.cull_lo[root_base + 6] = 0x2000u;

        // Run RTL directly (check that dbg_nodes_visited >= 150 and dbg_tris_out > 0)
        fb.reset();
        top->sun_clamp = 0;
        top->frame_start = 1;
        top->clk = 0; top->eval();
        top->clk = 1; top->eval();
        top->frame_start = 0;
        uint64_t cycles = 0;
        bool done = false;
        while (cycles < 40000000ull) {
            top->geom_mem_ack = 0;
            if (top->geom_mem_req) {
                uint32_t a = top->geom_mem_addr, reg = top->geom_mem_region, w = 0;
                if (reg == 0 && a < ref.cull_lo.size()) w = ref.cull_lo[a];
                else if (reg == 1 && a < ref.cull_hi.size()) w = ref.cull_hi[a];
                else if (reg == 2 && a < ref.poly_ram.size()) w = ref.poly_ram[a];
                else if (reg == 3 && a < ref.vrom.size()) w = ref.vrom[a];
                top->geom_mem_rdata = w;
                top->geom_mem_ack = 1;
            }
            serve_tile();
            serve_clear();
            top->fb_rd_ack = 0;
            if (top->fb_rd_req) {
                uint32_t a = top->fb_rd_addr;
                if (a < uint32_t(W * H)) {
                    top->fb_rd_rgba = fb.rgba[a];
                    top->fb_rd_depth = fb.depth[a]; top->fb_rd_stencil = fb.stencil[a];
                }
                top->fb_rd_ack = 1;
            }
            top->fb_wr_ack = 0;
            if (top->fb_wr_req) {
                uint32_t a = top->fb_wr_addr;
                if (a < uint32_t(W * H)) {
                    if (top->fb_wr_rgba_we) { fb.rgba[a] = top->fb_wr_rgba; fb.mark[a] = top->fb_wr_mark ? 1u : 0u; }
                    if (top->fb_wr_ds_we) { fb.depth[a] = top->fb_wr_depth; fb.stencil[a] = uint8_t(top->fb_wr_stencil); }
                }
                top->fb_wr_ack = 1;
            }
            top->clk = 0; top->eval();
            top->clk = 1; top->eval();
            cycles++;
            if (top->frame_done) { done = true; break; }
        }
        bool ok = done && (top->dbg_nodes_visited >= uint32_t(N)) && (top->dbg_tris_out > 0u);
        (void)f2b;
        if (!ok) ++fails;
        std::printf("  %-14s %s  nodes=%u  tris=%u  cyc=%llu\n",
                    "deep_sib_150", ok ? "PASS" : "FAIL",
                    top->dbg_nodes_visited, top->dbg_tris_out, (unsigned long long)cycles);
    }

    // Step 1.5 end-to-end verification:
    //   - 10-word culling node (modelScale=2.0, disableCulling=1, texOffsetX=32, texOffsetY=32, page XOR=1)
    //   - Child push/pop restoring NodeAttributes (second sibling uses default scale/tex offset)
    //   - 13.11 fixed-point vertices (1<<11 = 1.0) & 10.14 textureNP
    //   - Lit polygon with lightIntensity > 1.0 (intensityClamp disabled) + sunFactor clamp [-1,1]
    //   - Unlit luminous polygon (*1.5) & unlit fixedShading polygon (*(1.0 + fsFixedShade + ambient))
    {
        auto f2b = [](float f) { uint32_t b; std::memcpy(&b, &f, 4); return b; };
        auto f32_to_pf16 = [&](float f) -> uint16_t {
            if (f <= 0.0f) return 0x8000u;
            uint32_t b = f2b(f);
            int e = int((b >> 23) & 0xFFu) - 127;
            if (e < -32) e = -32;
            if (e > 31)  e = 31;
            uint32_t pe = (e >= 0) ? uint32_t(e) : uint32_t(e + 64);
            return uint16_t((pe << 10) | ((b >> 13) & 0x3FFu));
        };
        auto pack_v11 = [](float v, uint8_t low) -> uint32_t {
            int32_t iv = int32_t(std::lround(v * 2048.0f));
            return (uint32_t(iv) << 8) | low;
        };
        auto pack_fnorm = [](float f) -> uint32_t {
            int32_t iv = int32_t(std::lround(std::clamp(f, -1.0f, 1.0f) * 4194304.0f));
            return uint32_t(iv) << 8;
        };
        auto write_10w_node = [&](std::vector<uint32_t>& mem, uint32_t addr, uint32_t w0, uint32_t ext1,
                                  uint32_t ext2, uint32_t w3, float tx, float ty, float tz,
                                  uint32_t child, uint32_t sib, float cull_r, float blend_r) {
            mem[addr + 0] = w0;
            mem[addr + 1] = ext1;
            mem[addr + 2] = ext2;
            mem[addr + 3] = w3;
            mem[addr + 4] = f2b(tx);
            mem[addr + 5] = f2b(ty);
            mem[addr + 6] = f2b(tz);
            mem[addr + 7] = child;
            mem[addr + 8] = sib;
            mem[addr + 9] = uint32_t(f32_to_pf16(cull_r)) | (uint32_t(f32_to_pf16(blend_r)) << 16);
        };
        auto write_poly15 = [&](uint32_t addr, bool last, bool lit, bool fixed_sh, bool textured,
                                uint8_t r, uint8_t g, uint8_t b, float x0, float y0, float x1, float y1,
                                float x2, float y2, float z, float fnx, float fny, float fnz,
                                uint8_t fx_u8, uint16_t u0, uint16_t v0, uint16_t u1, uint16_t v1,
                                uint16_t u2, uint16_t v2) -> uint32_t {
            uint32_t h0 = 0; // triangle, 0 shared
            uint32_t h1 = pack_fnorm(fnx) | (fixed_sh ? 0x20u : 0u) | 0x10u /*double-sided*/ |
                          (last ? 0x04u : 0u) | 0x02u /*RGB*/;
            uint32_t h2 = pack_fnorm(fny);
            uint32_t h3 = pack_fnorm(fnz) | 0x80u /*smooth_u*/ | 0x40u /*smooth_v*/;
            uint32_t h4 = (uint32_t(r) << 24) | (uint32_t(g) << 16) | (uint32_t(b) << 8);
            uint32_t h5 = (0x4000u << 8); // texNP = 1.0 in 10.14
            uint32_t h6 = 0x00800000u |             // bit 23 = 1: opaque
                          (lit ? 0u : 0x00010000u) | // bit 16 = 1: unlit
                          (16u << 11) |              // fog_mod = 1.0
                          (textured ? 0x400u : 0u);  // bit 10 = 1: textured (fmt=0: T1RGB5)
            ref.poly_ram[addr + 0] = h0;
            ref.poly_ram[addr + 1] = h1;
            ref.poly_ram[addr + 2] = h2;
            ref.poly_ram[addr + 3] = h3;
            ref.poly_ram[addr + 4] = h4;
            ref.poly_ram[addr + 5] = h5;
            ref.poly_ram[addr + 6] = h6;
            // 3 vertices (13.11 coords; fixed_shade byte is packed in x[7:0])
            ref.poly_ram[addr + 7]  = pack_v11(x0, fixed_sh ? fx_u8 : 0);
            ref.poly_ram[addr + 8]  = pack_v11(y0, 0);
            ref.poly_ram[addr + 9]  = pack_v11(z,  127);
            ref.poly_ram[addr + 10] = (uint32_t(u0) << 16) | v0;
            ref.poly_ram[addr + 11] = pack_v11(x1, fixed_sh ? fx_u8 : 0);
            ref.poly_ram[addr + 12] = pack_v11(y1, 0);
            ref.poly_ram[addr + 13] = pack_v11(z,  127);
            ref.poly_ram[addr + 14] = (uint32_t(u1) << 16) | v1;
            ref.poly_ram[addr + 15] = pack_v11(x2, fixed_sh ? fx_u8 : 0);
            ref.poly_ram[addr + 16] = pack_v11(y2, 0);
            ref.poly_ram[addr + 17] = pack_v11(z,  127);
            ref.poly_ram[addr + 18] = (uint32_t(u2) << 16) | v2;
            return addr + 19;
        };

        // Invalidate tile cache before replacing tex_ram
        auto clock = [&] { top->clk = 0; top->eval(); top->clk = 1; top->eval(); };
        top->step15 = 1;
        top->txup_start = 1;
        top->txup_vrom_addr = 0;
        clock();
        top->txup_start = 0;
        top->txup_vrom_ack = top->txup_vrom_req;
        top->txup_vrom_rdata = 0;
        clock();
        top->txup_vrom_ack = 0;
        clock();

        ref.step15 = true;
        ref.reset_memory();
        // Reuse flat_tri's viewport node in cull_hi[0..0x25]
        flat.build(ref);
        // Set ambient=0.5 (128/255), sun_int=1.0, sun_dir=(0, 0, +1) -> lit intensity = 1.5 > 1.0!
        ref.cull_hi[0x04] = f2b(-1.0f);
        ref.cull_hi[0x05] = f2b(0.0f);
        ref.cull_hi[0x06] = f2b(0.0f);
        ref.cull_hi[0x07] = f2b(1.0f);
        ref.cull_hi[0x24] = (128u << 8); // amb = 0.502
        // Clear cull_lo and poly_ram and write fresh Step 1.5 10-word hierarchy
        std::fill(ref.cull_lo.begin(), ref.cull_lo.end(), 0u);
        std::fill(ref.poly_ram.begin(), ref.poly_ram.end(), 0u);
        // Restore slot-0 base matrix M0 at cull_hi[0x16] so fix * M0 = Identity
        {
            uint32_t mb = ref.cull_hi[0x16] & 0xFFFFFu;
            ref.cull_lo[mb + 5]  = f2b(-1.0f);
            ref.cull_lo[mb + 6]  = f2b(1.0f);
            ref.cull_lo[mb + 10] = f2b(-1.0f);
        }
        // Fill texture at page 1, (32, 32) with solid green (T1RGB5: A=1(bit15=0), R=0, G=31, B=0 -> 0x03E0)
        // and page 0, (0, 0) with solid blue (0x001F).
        for (int yy = 0; yy < 32; ++yy) {
            for (int xx = 0; xx < 32; ++xx) {
                ref.tex_ram[(32 + yy) * 2048 + 1024 + (32 + xx)] = 0x03E0u; // page 1, (32,32): green
                ref.tex_ram[yy * 2048 + xx] = 0x001Fu;                      // page 0, (0,0): blue
            }
        }
        // Root node (10-word) at cull_lo[0x100]: sets modelScale=2.0, disableCulling=1, texOffset=(32,32), page XOR=1
        // Note: modelScale=2.0 scales cull_r=0.01 up so without disableCulling or scale it behaves per Step 1.5;
        // set cull_r=0.001 + disableCulling=1 at z=-4 so node MUST survive!
        // ext2 bit 15 = 1 (enable tex offset), bit 14 = 1 (page XOR 1), bits[12:7]=1 (x=32), bits[4:0]=1 (y=32)
        uint32_t ext1_s2_dc = (f2b(2.0f) & ~3u) | 3u;
        uint32_t ext2_t32_p1 = 0x8000u | 0x4000u | (1u << 7) | 1u;
        // Point viewport cull_hi[2] to 0x100
        ref.cull_hi[1] = 0x01000000u;
        ref.cull_hi[2] = 0x00000100u;
        // Child1 (0x100 -> direct model in poly_ram[0x100])
        write_10w_node(ref.cull_lo, 0x100, 0x02u, ext1_s2_dc, ext2_t32_p1,
                       0x0007F000u /*no LOD, mat_off=0*/, 0.0f, 0.0f, 0.0f,
                       0x01000100u, 0x300u /*sibling*/, 0.001f, 10.0f);
        // Sibling node at 0x300: proves NodeAttributes pop restored tex_off=(0,0), page=0 (uses page 0 blue tex)
        write_10w_node(ref.cull_lo, 0x300, 0x02u, 0u, 0u,
                       0x0007F000u, 0.0f, 0.0f, 0.0f,
                       0x01000200u, 0x01000000u /*end*/, 100.0f, 100.0f);

        // Model 1 (at 0x100, inside ext1/ext2 node):
        //   Poly A: textured (picks up page1 @ 32,32 green via ext2!), lit (sun_int+amb > 1.0)
        //   Poly B: untextured, unlit luminous (*1.5), base color (128, 64, 32) -> (192, 96, 48)
        //   Poly C: untextured, unlit fixed_shading (+0.25 -> 1.0+0.25+0.5=1.75)
        uint32_t p = 0x100u;
        p = write_poly15(p, false, true,  false, true,  255, 255, 255,
                         -1.6f, 0.6f, -0.6f, 0.6f, -1.1f, -0.4f, -4.0f, 0, 0, 1, 0,
                         0, 0, 32, 0, 16, 32);
        p = write_poly15(p, false, false, false, false, 128, 64, 32,
                         -0.3f, 0.6f, 0.7f, 0.6f, 0.2f, -0.4f, -4.0f, 0, 0, 1, 0,
                         0, 0, 0, 0, 0, 0);
        write_poly15(p, true,  false, true,  false, 120, 120, 120,
                     0.9f, 0.6f, 1.9f, 0.6f, 1.4f, -0.4f, -4.0f, 0, 0, 1, 0x20,
                     0, 0, 0, 0, 0, 0);
        // Model 2 (at 0x200, sibling after pop): textured -> must sample page0 @ (0,0) blue!
        // Also use normalScale / lit > 1.0: RGB=(150,150,150) * (1.0 + 0.5) = 225!
        write_poly15(0x200u, true, true, false, true, 150, 150, 150,
                     -0.5f, -0.6f, 0.5f, -0.6f, 0.0f, -1.4f, -4.0f, 0, 0, 1, 0,
                     0, 0, 32, 0, 16, 32);

        ref.render_frame(false, false);
        fb.reset();
        top->sun_clamp = 0;
        top->frame_start = 1;
        top->clk = 0; top->eval();
        top->clk = 1; top->eval();
        top->frame_start = 0;
        uint64_t cycles = 0;
        bool done = false;
        while (cycles < 40000000ull) {
            top->geom_mem_ack = 0;
            if (top->geom_mem_req) {
                uint32_t a = top->geom_mem_addr, reg = top->geom_mem_region, w = 0;
                if (reg == 0 && a < ref.cull_lo.size()) w = ref.cull_lo[a];
                else if (reg == 1 && a < ref.cull_hi.size()) w = ref.cull_hi[a];
                else if (reg == 2 && a < ref.poly_ram.size()) w = ref.poly_ram[a];
                else if (reg == 3 && a < ref.vrom.size()) w = ref.vrom[a];
                top->geom_mem_rdata = w;
                top->geom_mem_ack = 1;
            }
            serve_tile();
            serve_clear();
            top->fb_rd_ack = 0;
            if (top->fb_rd_req) {
                uint32_t a = top->fb_rd_addr;
                if (a < uint32_t(W * H)) {
                    top->fb_rd_rgba = fb.rgba[a];
                    top->fb_rd_depth = fb.depth[a]; top->fb_rd_stencil = fb.stencil[a];
                }
                top->fb_rd_ack = 1;
            }
            top->fb_wr_ack = 0;
            if (top->fb_wr_req) {
                uint32_t a = top->fb_wr_addr;
                if (a < uint32_t(W * H)) {
                    if (top->fb_wr_rgba_we) { fb.rgba[a] = top->fb_wr_rgba; fb.mark[a] = top->fb_wr_mark ? 1u : 0u; }
                    if (top->fb_wr_ds_we) { fb.depth[a] = top->fb_wr_depth; fb.stencil[a] = uint8_t(top->fb_wr_stencil); }
                }
                top->fb_wr_ack = 1;
            }
            top->clk = 0; top->eval();
            top->clk = 1; top->eval();
            cycles++;
            if (top->frame_done) { done = true; break; }
        }
        bool scan_ok = done && scan_frame(top, fb);
        int max_diff = 0, bad_px = 0, lit_px = 0;
        for (int i = 0; i < W * H; i++) {
            uint32_t gp = fb.res_rgba[i], ep = ref.resolved_rgba[i];
            if ((ep & 0xFFFFFF00u) != 0u) lit_px++;
            int dm = std::max({
                std::abs(int((gp >> 24) & 0xFF) - int((ep >> 24) & 0xFF)),
                std::abs(int((gp >> 16) & 0xFF) - int((ep >> 16) & 0xFF)),
                std::abs(int((gp >> 8)  & 0xFF) - int((ep >> 8)  & 0xFF)),
                std::abs(int((gp)       & 0xFF) - int((ep)       & 0xFF))
            });
            if (dm > max_diff) max_diff = dm;
            if (dm > 3) bad_px++;
        }
        bool ok = scan_ok && (bad_px == 0) && (lit_px > 500) && (top->dbg_tris_out == 4u);
        if (!ok) ++fails;
        std::printf("  %-14s %s  bad_px=%d  max_d=%d  lit_px=%d  tris=%u  cyc=%llu\n",
                    "step15_real3d", ok ? "PASS" : "FAIL", bad_px, max_diff, lit_px,
                    top->dbg_tris_out, (unsigned long long)cycles);
        top->step15 = 0;
        ref.step15 = false;
    }

    delete top;
    if (fails) { std::printf("FAIL: %d scenes failed\n", fails); return 1; }
    std::printf("PASS: r3d_top (all %zu/%zu scenes passed)\n", scenes.size(), scenes.size());
    return 0;
}
