// SPDX-License-Identifier: GPL-3.0-or-later
// Verilator testbench for r3d_geom: runs all synthetic scenes with
// random memory waits and checks triangle counts, culling counts, and cycle budget.
#include "Vr3d_geom.h"
#include "verilated.h"
#include "scenes.hpp"

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <random>
#include <vector>

static uint32_t get_bits(const uint32_t* w, int lsb, int width) {
    int wi = lsb / 32, bi = lsb % 32;
    uint64_t v = w[wi] >> bi;
    if (bi + width > 32) v |= uint64_t(w[wi + 1]) << (32 - bi);
    return uint32_t(v & ((width == 32) ? 0xFFFFFFFFull : ((1ull << width) - 1ull)));
}
static float get_f32(const uint32_t* w, int lsb) {
    uint32_t u = get_bits(w, lsb, 32);
    float f; std::memcpy(&f, &u, 4); return f;
}
struct UnpackedTri {
    struct V { float sx, sy, inv_w, u, v, shade, view_z, face_dot, lod_base; } v[3];
    uint8_t r, g, b, orig_a;
    float col_a;
    bool high_pri, layered, textured, translator_map;
    uint32_t tex_fmt;
    int tex_x, tex_y, tex_page;
};
static UnpackedTri unpack_tri(const uint32_t* w) {
    // Geometry sends a header (material and LODs) before the three vertices.
    UnpackedTri t{};
    // 1,020 bits. The near plane is constant and each texture
    // origin is in 32-texel units. Restore texels before comparison.
    t.orig_a = uint8_t(get_bits(w, 32, 8));
    t.col_a  = get_f32(w, 40);
    t.b      = uint8_t(get_bits(w, 72, 8));
    t.g      = uint8_t(get_bits(w, 80, 8));
    t.r      = uint8_t(get_bits(w, 88, 8));
    t.tex_fmt  = get_bits(w, 131, 4);
    t.tex_x    = get_bits(w, 125, 6) << 5;
    t.tex_y    = get_bits(w, 120, 5) << 5;
    t.tex_page = get_bits(w, 113, 1);
    t.translator_map = get_bits(w, 144, 1) != 0;
    t.layered  = get_bits(w, 146, 1) != 0;
    t.high_pri = get_bits(w, 147, 1) != 0;
    t.textured = get_bits(w, 155, 1) != 0;
    for (int i = 0; i < 3; i++) {
        int base = 256 * (i + 1) - 32;
        t.v[i].lod_base = get_f32(w, 224 - 32 * i);
        t.v[i].face_dot = get_f32(w, base + 32);
        t.v[i].view_z   = get_f32(w, base + 64);
        t.v[i].shade    = get_f32(w, base + 96);
        t.v[i].v        = get_f32(w, base + 128);
        t.v[i].u        = get_f32(w, base + 160);
        t.v[i].inv_w    = get_f32(w, base + 192);
        t.v[i].sy       = get_f32(w, base + 224);
        t.v[i].sx       = get_f32(w, base + 256);
    }
    return t;
}

static uint64_t run_geom_pass(Vr3d_geom* top, const r3d_ref::RefRenderer& ref,
                              int pri, bool overlay,
                              std::vector<UnpackedTri>& out_tris,
                              uint32_t& nodes_vis, uint32_t& nodes_cull,
                              bool& found_ov, std::mt19937& rng) {
    top->pass_pri = pri;
    top->step15 = ref.step15;
    top->pass_overlay = overlay ? 1 : 0;
    top->sun_clamp = 0;
    top->tri_ready = 1;
    top->tri_word = 0;
    uint32_t record[32]{};
    top->vp_hold = 0;
    top->mem_ack = 0;
    top->start = 1;
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    top->start = 0;

    int wait = 0;
    unsigned held = 0;
    auto saved = top->tri_out;
    auto saved_vp = top->vp_cfg;
    bool first = false;
    unsigned hold_vp = 0;
    uint64_t cycles = 0;
    while (cycles < 2000000) {
        top->mem_ack = 0;
        if (top->mem_req) {
            if (wait == 0) {
                top->mem_ack = 1;
                uint32_t a = top->mem_addr;
                uint32_t reg = top->mem_region;
                uint32_t w = 0;
                if (reg == 0 && a < ref.cull_lo.size()) w = ref.cull_lo[a];
                else if (reg == 1 && a < ref.cull_hi.size()) w = ref.cull_hi[a];
                else if (reg == 2 && a < ref.poly_ram.size()) w = ref.poly_ram[a];
                else if (reg == 3 && a < ref.vrom.size()) w = ref.vrom[a];
                top->mem_rdata = w;
                wait = int(rng() % 2);
                // In lod_ranges15 make the second detail-table beat
                // arrive after the reciprocal square root. The matching
                // Step 1.0 read finishes while arithmetic is still busy.
                if (ref.step15 && reg == 0 && a == 0x2008) wait = 80;
            } else {
                wait--;
            }
        }
        // Emulate queued work before the first triangle of a viewport.
        // The second triangle can still issue, but viewport_queue must
        // not load its other half until the old configuration is free.
        if (hold_vp && (top->vp_valid ||
                        std::memcmp(top->vp_cfg.data(), saved_vp.data(), sizeof(saved_vp)) != 0)) {
            std::fprintf(stderr, "Viewport changed while queued\n");
            std::exit(2);
        }
        if (top->vp_valid) first = true;
        top->vp_hold = hold_vp != 0;
        if (hold_vp) --hold_vp;
        // A quad can project its fourth vertex before the rasterizer
        // accepts the first triangle. Hold each side in turn, including
        // across the next header reads, and check every payload bit.
        if (held && (!top->tri_valid ||
                     std::memcmp(top->tri_out.data(), saved.data(), sizeof(saved)) != 0)) {
            std::fprintf(stderr, "Geometry output changed under backpressure\n");
            std::exit(2);
        }
        // Keep the 10/4-cycle acceptance schedule, including one
        // triangle at full rate. Rotate the stalled word on each pair.
        const unsigned stalled_word = (out_tris.size() / 2) % 4;
        top->tri_ready = !top->tri_valid || out_tris.size() % 2 ||
                         top->tri_word != stalled_word || held == 6;
        if (top->tri_valid && !top->tri_ready) {
            saved = top->tri_out;
            ++held;
        }
        const bool take = top->tri_valid && top->tri_ready;
        if (take) {
            std::memcpy(record + 8 * top->tri_word, top->tri_out.data(), 32);
            held = 0;
        }
        if (take && top->tri_word == 3) {
            if (first) {
                saved_vp = top->vp_cfg;
                hold_vp = 512;
                first = false;
            }
            UnpackedTri t = unpack_tri(record);
            out_tris.push_back(t);
            if (std::getenv("TRACE_GEOM")) {
                std::printf("    [tri pri=%d ov=%d lay=%d] v0=(%.2f,%.2f,iw=%.3f,u=%.2f,v=%.2f,sh=%.2f) rgb=(%u,%u,%u)\n",
                            pri, int(overlay), int(t.layered),
                            t.v[0].sx, t.v[0].sy, t.v[0].inv_w, t.v[0].u, t.v[0].v, t.v[0].shade,
                            t.r, t.g, t.b);
            }
        }
        top->clk = 0; top->eval();
        top->clk = 1; top->eval();
        if (take) {
            top->tri_word = (top->tri_word + 1) & 3;
            top->eval();
            if (top->tri_word && !top->tri_valid) std::exit(2);
        }
        cycles++;
        if (top->done) {
            if (top->tri_word) std::exit(2);
            nodes_vis = top->dbg_nodes_visited;
            nodes_cull = top->dbg_nodes_culled;
            found_ov = top->found_overlay;
            return cycles;
        }
    }
    std::fprintf(stderr, "TIMEOUT in r3d_geom pass pri=%d ov=%d\n", pri, overlay);
    std::exit(2);
}

// Check each address, including stalled cycles, on the two culling
// memories and across the full 24-bit pointer wrap. The matrix starts
// six words before the boundary after applying its 12-word stride.
static bool test_matrix_stream(Vr3d_geom* top, uint32_t boundary, uint32_t index) {
    auto tick = [&]() {
        top->clk = 0; top->eval();
        top->clk = 1; top->eval();
    };
    top->rst = 1; top->start = 0; top->mem_ack = 0; top->tri_ready = 1;
    top->vp_hold = 0; top->pass_pri = 0; top->pass_overlay = 0;
    top->step15 = index != 0; top->sun_clamp = 0;
    tick();
    top->rst = 0; top->start = 1;
    tick();
    top->start = 0;

    constexpr unsigned vp_words = 0x26;
    unsigned count = 0;
    for (unsigned cycles = 0; cycles < 4096; ++cycles) {
        top->mem_ack = 0;
        if (top->mem_req) {
            uint32_t ptr = count < vp_words ? 0x800000 + count :
                (boundary - 6 + count - vp_words) & 0xffffff;
            uint32_t region = ptr >> 23;
            uint32_t addr = ptr & (region ? 0x3ffff : 0xfffff);
            if (top->mem_region != region || top->mem_addr != addr) {
                std::fprintf(stderr, "matrix stream %06x[%u] expected %u/%x got %u/%x\n",
                             boundary, count, region, addr, top->mem_region, top->mem_addr);
                return false;
            }
            top->mem_rdata = count == 0x15 ? index :
                             count == 0x16 ? boundary - 6 - index * 12 : 0;
            top->mem_ack = cycles % 3 == 2;
            if (top->mem_ack) ++count;
        }
        tick();
        if (count == vp_words + 12) return true;
    }
    std::fprintf(stderr, "matrix stream %06x timed out at word %u\n", boundary, count);
    return false;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    auto* top = new Vr3d_geom;
    for (uint32_t boundary : {0x100000u, 0x800000u, 0x840000u, 0x1000000u})
        for (uint32_t index : {0u, 4095u})
            if (!test_matrix_stream(top, boundary, index)) return 1;
    top->rst = 1; top->start = 0; top->mem_ack = 0; top->tri_ready = 1;
    for (int i = 0; i < 3; i++) { top->clk = 0; top->eval(); top->clk = 1; top->eval(); }
    top->rst = 0;

    r3d_ref::RefRenderer ref;
    ref.capture_clipped_tris = true;
    auto scenes = r3d_ref::get_all_scenes();
    std::mt19937 rng(0xFEEDFACEu);
    int fails = 0;

    std::printf("r3d_geom verification across %zu synthetic scenes\n", scenes.size());
    for (const auto& sc : scenes) {
        ref.reset_memory();
        ref.step15 = sc.step15;
        sc.build(ref);
        ref.render_frame(sc.sun_clamp, sc.block_culling);

        uint64_t total_cyc = 0;
        std::vector<UnpackedTri> got_tris;
        uint32_t total_nv = 0, total_nc = 0;
        for (int pri = 0; pri <= 3; pri++) {
            uint32_t nv = 0, nc = 0;
            bool fov = false;
            total_cyc += run_geom_pass(top, ref, pri, false, got_tris, nv, nc, fov, rng);
            total_nv += nv; total_nc += nc;
            if (fov) {
                total_cyc += run_geom_pass(top, ref, pri, true, got_tris, nv, nc, fov, rng);
            }
        }
        bool ok = true;
        std::string reason;
        if (got_tris.size() != ref.captured_tris.size()) {
            ok = false;
            reason = "tri count mismatch";
        } else {
            double max_pos = 0.0, max_attr = 0.0;
            for (size_t i = 0; i < got_tris.size(); i++) {
                const auto& g = got_tris[i];
                const auto& e = ref.captured_tris[i];
                if (g.r != e.r || g.g != e.g || g.b != e.b ||
                    g.tex_x != e.tex_x || g.tex_y != e.tex_y || g.tex_page != e.tex_page ||
                    g.high_pri != e.high_pri || g.layered != e.layered || g.textured != e.textured ||
                    g.translator_map != e.translator_map) {
                    ok = false;
                    reason = "tri[" + std::to_string(i) + "] attr/rgb mismatch";
                    break;
                }
                for (int k = 0; k < 3; k++) {
                    double dx = std::fabs(double(g.v[k].sx) - double(e.v[k].sx));
                    double dy = std::fabs(double(g.v[k].sy) - double(e.v[k].sy));
                    double diw = std::fabs(double(g.v[k].inv_w) - double(e.v[k].inv_w));
                    double du = std::fabs(double(g.v[k].u) - double(e.v[k].u));
                    double dv = std::fabs(double(g.v[k].v) - double(e.v[k].v));
                    double ds = std::fabs(double(g.v[k].shade) - double(e.v[k].shade));
                    if (dx > max_pos) max_pos = dx;
                    if (dy > max_pos) max_pos = dy;
                    double ma = std::max({diw, du, dv, ds});
                    if (ma > max_attr) max_attr = ma;
                    if (dx > 1e-2 || dy > 1e-2 || ma > 1e-3) {
                        ok = false;
                        char buf[256];
                        std::snprintf(buf, sizeof(buf),
                                      "tri[%zu] v%d diff sx=%.4f/%.4f sy=%.4f/%.4f iw=%.5f/%.5f u=%.5f/%.5f v=%.5f/%.5f sh=%.5f/%.5f",
                                      i, k, g.v[k].sx, e.v[k].sx, g.v[k].sy, e.v[k].sy,
                                      g.v[k].inv_w, e.v[k].inv_w, g.v[k].u, e.v[k].u,
                                      g.v[k].v, e.v[k].v, g.v[k].shade, e.v[k].shade);
                        reason = buf;
                        break;
                    }
                }
                if (!ok) break;
            }
            if (ok && (total_nv != ref.stats.nodes_visited || total_nc != ref.stats.nodes_culled)) {
                ok = false;
                reason = "node visited/culled count mismatch";
            }
            // The seeded stalls leave a few hundred clocks of margin.
            // Rebuilding a full translation at every node misses both.
            if (ok && ((sc.name == "matrix_paths" && total_cyc >= 12800) ||
                       (sc.name == "matrix_paths15" && total_cyc >= 14500))) {
                ok = false;
                reason = "matrix traversal exceeded its cycle budget";
            }
            if (ok && sc.name == "lod_ranges" && total_cyc >= 1070) {
                ok = false;
                reason = "LOD calculation did not overlap the table read";
            }
            if (ok && sc.name == "perf_bench" && total_cyc >= 105000) {
                ok = false;
                reason = "perf_bench exceeded 105k cycles";
            }
            if (ok) {
                std::printf("  %-14s PASS  tris=%zu  nod=%u/%u  max_pos=%.2e  max_attr=%.2e  cyc=%llu\n",
                            sc.name.c_str(), got_tris.size(), total_nv, total_nc, max_pos, max_attr,
                            (unsigned long long)total_cyc);
            }
        }
        if (!ok) {
            fails++;
            std::printf("  %-14s FAIL  tris=%zu (ref=%zu)  nod=%u/%u (ref=%llu/%llu)  cyc=%llu  [%s]\n",
                        sc.name.c_str(), got_tris.size(), ref.captured_tris.size(),
                        total_nv, total_nc,
                        (unsigned long long)ref.stats.nodes_visited,
                        (unsigned long long)ref.stats.nodes_culled,
                        (unsigned long long)total_cyc, reason.c_str());
        }
    }

    delete top;
    if (fails) {
        std::printf("FAIL: %d scenes failed\n", fails);
        return 1;
    }
    std::printf("PASS: r3d_geom (all %zu/%zu scenes passed)\n", scenes.size(), scenes.size());
    return 0;
}
