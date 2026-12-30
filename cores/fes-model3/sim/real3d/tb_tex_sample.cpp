// SPDX-License-Identifier: GPL-3.0-or-later
// Verilator testbench for r3d_tex_cache + r3d_tex_sample:
// tests all 12 Step 1.0 texel formats, wrap modes, bilinear/trilinear mipmaps,
// microtextures, alpha-test pixel dilate, inverted, contour discard, and transEdge
// against exact reference math with random memory refill latency.
#include "Vtex_sample_tb_top.h"
#include "verilated.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <utility>
#include <vector>

static constexpr int SHEET_W = 2048;
static constexpr int SHEET_H = 1024;
static constexpr int MIP_X_BASE[12] = { 0, 1024, 1536, 1792, 1920, 1984, 2016, 2032, 2040, 2044, 2046, 2047 };
static constexpr int MIP_Y_BASE[11] = { 0, 512, 768, 896, 960, 992, 1008, 1016, 1020, 1022, 1023 };

struct C4 { float r, g, b, a; };
static inline uint32_t f2b(float f) { uint32_t b; std::memcpy(&b, &f, 4); return b; }
static inline float fracf(float x) { return x - std::floor(x); }
static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static inline C4 mixc(C4 a, C4 b, float t) {
    float it = 1.0f - t;
    return { a.r * it + b.r * t, a.g * it + b.g * t, a.b * it + b.b * t, a.a * it + b.a * t };
}

static C4 ref_decode(int type, uint16_t value) {
    C4 c{};
    switch (type) {
    case 0:
        c.r = float((value >> 10) & 0x1Fu) / 31.0f;
        c.g = float((value >> 5)  & 0x1Fu) / 31.0f;
        c.b = float((value)       & 0x1Fu) / 31.0f;
        c.a = 1.0f - float((value >> 15) & 1u);
        break;
    case 1: c.r = c.g = c.b = float(value & 0xFu) / 15.0f; c.a = float((value >> 4) & 0xFu) / 15.0f; break;
    case 2: c.r = c.g = c.b = float((value >> 4) & 0xFu) / 15.0f; c.a = float(value & 0xFu) / 15.0f; break;
    case 3: c.r = c.g = c.b = float((value >> 8) & 0xFu) / 15.0f; c.a = float((value >> 12) & 0xFu) / 15.0f; break;
    case 4: c.r = c.g = c.b = float((value >> 12) & 0xFu) / 15.0f; c.a = float((value >> 8) & 0xFu) / 15.0f; break;
    case 5: { float v = float(value & 0xFFu) / 255.0f; c.r = c.g = c.b = v; c.a = (v == 1.0f) ? 0.0f : 1.0f; break; }
    case 6: { float v = float((value >> 8) & 0xFFu) / 255.0f; c.r = c.g = c.b = v; c.a = (v == 1.0f) ? 0.0f : 1.0f; break; }
    case 7:
        c.r = float((value >> 12) & 0xFu) / 15.0f;
        c.g = float((value >> 8)  & 0xFu) / 15.0f;
        c.b = float((value >> 4)  & 0xFu) / 15.0f;
        c.a = float((value)       & 0xFu) / 15.0f;
        break;
    case 8:  { float v = float(value & 0xFu) / 15.0f; c.r = c.g = c.b = v; c.a = (v == 1.0f) ? 0.0f : 1.0f; break; }
    case 9:  { float v = float((value >> 4) & 0xFu) / 15.0f; c.r = c.g = c.b = v; c.a = (v == 1.0f) ? 0.0f : 1.0f; break; }
    case 10: { float v = float((value >> 8) & 0xFu) / 15.0f; c.r = c.g = c.b = v; c.a = (v == 1.0f) ? 0.0f : 1.0f; break; }
    case 11: { float v = float((value >> 12) & 0xFu) / 15.0f; c.r = c.g = c.b = v; c.a = (v == 1.0f) ? 0.0f : 1.0f; break; }
    }
    return c;
}

static float ref_lin_loc(int wm, float size, float u, int& i0, int& i1) {
    float s = u;
    if (wm == 0) {
        float tc = s * size - 0.5f, fl = std::floor(tc);
        int sz = int(size);
        i0 = ((int(fl) % sz) + sz) % sz;
        i1 = (i0 + 1) % sz;
        return tc - fl;
    } else if (wm == 1) {
        s = fracf(s);
        float tc = s * size - 0.5f, fl = std::floor(tc);
        int sz = int(size);
        i0 = std::clamp(int(fl), 0, sz - 1);
        i1 = std::clamp(int(fl) + 1, 0, sz - 1);
        return tc - fl;
    } else {
        float odd = std::floor(s - 2.0f * std::floor(s * 0.5f));
        s = (odd > 0.0f) ? (1.0f - fracf(s)) : fracf(s);
        float tc = s * size - 0.5f, fl = std::floor(tc);
        int sz = int(size);
        i0 = std::clamp(int(fl), 0, sz - 1);
        i1 = std::clamp(int(fl) + 1, 0, sz - 1);
        return tc - fl;
    }
}

struct SampleReq {
    const char* name;
    int page, tx, ty, twc, thc, fmt, wu, wv;
    bool alpha_test, trans_edge, tex_alpha, inverted, micro;
    int mid, mml;
    float u, v, inv_w, lod_base;
};

static void present(Vtex_sample_tb_top* top, const SampleReq& q) {
    top->tex_page = q.page;
    top->tex_x = q.tx; top->tex_y = q.ty;
    top->tex_w_code = q.twc; top->tex_h_code = q.thc;
    top->tex_fmt = q.fmt;
    top->wrap_u = q.wu; top->wrap_v = q.wv;
    top->alpha_test = q.alpha_test ? 1 : 0;
    top->trans_edge = q.trans_edge ? 1 : 0;
    top->texture_alpha = q.tex_alpha ? 1 : 0;
    top->inverted = q.inverted ? 1 : 0;
    top->micro_tex = q.micro ? 1 : 0;
    top->micro_id = q.mid; top->micro_min_lod = q.mml;
    top->u_f32 = f2b(q.u); top->v_f32 = f2b(q.v);
    top->inv_w_f32 = f2b(q.inv_w); top->lod_base_f32 = f2b(q.lod_base);
}

static void memory(Vtex_sample_tb_top* top, const std::vector<uint16_t>& tex_ram,
                   int& wait, unsigned& row, std::mt19937& rng) {
    top->mem_ack = 0;
    if (top->mem_req) {
        if (wait == 0) {
            const unsigned tile = top->mem_addr;
            const unsigned base = ((tile / 128) * 16 + row) * SHEET_W + (tile % 128) * 16;
            top->mem_row = row;
            for (int i = 0; i < 8; ++i)
                top->mem_rdata[i] = uint32_t(tex_ram[base + 2*i]) |
                                    (uint32_t(tex_ram[base + 2*i+1]) << 16);
            row = (row + 1) % 16;
            top->mem_ack = 1;
            wait = int(rng() % 3);
        } else wait--;
    }
}

static bool run_sample(Vtex_sample_tb_top* top, const std::vector<uint16_t>& tex_ram,
                       const SampleReq& q, std::mt19937& rng) {
    // Reference sample
    int tw = 32 << q.twc, th = 32 << q.thc;
    auto bilinear = [&](int pg, int tx, int ty, int w, int h, int lvl, float su, float sv, int wu, int wv) -> C4 {
        int lw = std::max(1, w >> lvl), lh = std::max(1, h >> lvl);
        int lx = MIP_X_BASE[lvl] + (tx >> lvl), ly = MIP_Y_BASE[lvl] + (ty >> lvl);
        int i0, i1, j0, j1;
        float fx = ref_lin_loc(wu, float(lw), su, i0, i1);
        float fy = ref_lin_loc(wv, float(lh), sv, j0, j1);
        auto ft = [&](int x, int y) {
            int wx = (lx + x) & (SHEET_W - 1), wy = (ly + y) & (SHEET_H - 1);
            return ref_decode(q.fmt, tex_ram[(pg * SHEET_H + wy) * SHEET_W + wx]);
        };
        C4 p00 = ft(i0, j0), p10 = ft(i1, j0), p01 = ft(i0, j1), p11 = ft(i1, j1);
        if (q.alpha_test) {
            auto d = [](C4& dst, const C4& src) { if (src.a > dst.a) { dst.r = src.r; dst.g = src.g; dst.b = src.b; } };
            d(p10, p00); d(p01, p00);
            d(p00, p10); d(p11, p10);
            d(p00, p01); d(p11, p01);
            d(p01, p11); d(p10, p11);
        }
        return mixc(mixc(p00, p10, fx), mixc(p01, p11, fx), fy);
    };
    float lod_arg = q.inv_w * q.inv_w * q.lod_base;
    float lod = (lod_arg > 0.0f) ? -std::log2(lod_arg) : 0.0f;
    float num_lvls = std::max(0.0f, std::floor(std::log2(float(std::min(tw, th)))) - 1.0f);
    float f_lvl = clampf(lod, 0.0f, num_lvls);
    int i_lvl = int(f_lvl);
    float frac_l = f_lvl - float(i_lvl);
    C4 ec = bilinear(q.page, q.tx, q.ty, tw, th, i_lvl, q.u, q.v, q.wu, q.wv);
    if (frac_l > 0.0f) {
        C4 t2 = bilinear(q.page, q.tx, q.ty, tw, th, i_lvl + 1, q.u, q.v, q.wu, q.wv);
        ec = mixc(ec, t2, frac_l);
    } else if (q.micro && lod < 0.0f) {
        static constexpr float SC[4] = { 2.0f, 4.0f, 16.0f, 256.0f };
        static constexpr int XS[8] = { 0, 0, 128, 128, 0, 0, 128, 128 };
        static constexpr int YS[8] = { 0, 128, 0, 128, 256, 384, 256, 384 };
        float scu = (float(tw) / 128.0f) * SC[q.mml & 3];
        float scv = (float(th) / 128.0f) * SC[q.mml & 3];
        C4 t2 = bilinear((q.page + 1) & 1, XS[q.mid & 7], YS[q.mid & 7], 128, 128, 0, q.u * scu, q.v * scv, 0, 0);
        float bf = std::min(0.5f, -lod * std::exp2(-float(q.mml)) * 0.5f);
        ec = mixc(ec, t2, bf);
    }
    if (q.inverted) { ec.r = 1.0f - ec.r; ec.g = 1.0f - ec.g; ec.b = 1.0f - ec.b; }
    bool edisc = false;
    if (q.alpha_test && !q.trans_edge) {
        if (ec.a < 32.0f / 255.0f) edisc = true;
        else ec.a = 1.0f;
    }
    if (!q.tex_alpha && !q.alpha_test) ec.a = 1.0f;

    present(top, q);
    top->req_valid = 1;
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    top->req_valid = 0;

    int wait = 0;
    unsigned row = 0;
    // The first request can overlap the 64-set reset walk.
    const int limit = (top->dbg_hits || top->dbg_misses) ? 500 : 64 + 500;
    for (int cyc = 0; cyc < limit; cyc++) {
        memory(top, tex_ram, wait, row, rng);
        top->clk = 0; top->eval();
        top->clk = 1; top->eval();
        if (top->resp_valid) {
            int er = int(std::lround(ec.r * 255.0f));
            int eg = int(std::lround(ec.g * 255.0f));
            int eb = int(std::lround(ec.b * 255.0f));
            int ea = int(std::lround(ec.a * 255.0f));
            bool gd = (top->out_discard != 0);
            int tol = (q.micro || frac_l > 0.0f) ? 4 : 2;
            bool ok = (gd == edisc);
            if (ok && !edisc) {
                ok = (std::abs(int(top->out_r) - er) <= tol) &&
                     (std::abs(int(top->out_g) - eg) <= tol) &&
                     (std::abs(int(top->out_b) - eb) <= tol) &&
                     (std::abs(int((top->out_a * 255 + 2048) >> 12) - ea) <= tol);
            }
            std::printf("  %-24s %s  got=(%u,%u,%u,%u,d=%d) exp=(%d,%d,%d,%d,d=%d) cyc=%d\n",
                        q.name, ok ? "PASS" : "FAIL",
                        top->out_r, top->out_g, top->out_b, (top->out_a * 255 + 2048) >> 12, int(gd),
                        er, eg, eb, ea, int(edisc), cyc + 1);
            return ok;
        }
    }
    std::fprintf(stderr, "TIMEOUT: %s\n", q.name);
    return false;
}

// Each serial sample is independently checked against the software
// reference. Replay them in a continuous stream, alternating formats,
// mip counts and alpha rules while the cache stalls between refill rows.
static uint64_t sample_result(Vtex_sample_tb_top* top) {
    return (uint64_t(top->out_discard) << 37) | (uint64_t(top->out_r) << 29) |
           (uint64_t(top->out_g) << 21) | (uint64_t(top->out_b) << 13) | top->out_a;
}

static bool check_stream(Vtex_sample_tb_top* top, const std::vector<uint16_t>& tex_ram,
                         const std::vector<SampleReq>& tests,
                         const std::vector<uint64_t>& expected, std::mt19937& rng,
                         bool stall_first = false) {
    // Delay the first refill long enough to wrap the old tap FIFO.
    int wait = stall_first ? 120 : 0;
    unsigned row = 0;
    size_t tx = 0, rx = 0, pending = 0;
    int anticipated = -1, filling = -1;
    unsigned confirmed = 0;
    const size_t count = tests.size() * 8;
    for (size_t cycle = 0; cycle < 500 * count; ++cycle) {
        top->req_valid = tx != count;
        if (tx < count) present(top, tests[tx % tests.size()]);
        // A hint for the following tile can appear as soon as the
        // new request starts, even before its first data beat.
        if (top->mem_req && filling < 0 && anticipated >= 0)
            wait = std::max(wait, 3);
        memory(top, tex_ram, wait, row, rng);
        top->clk = 0; top->eval();
        if (top->mem_req && filling < 0) {
            filling = top->mem_addr;
            if (anticipated >= 0) {
                if (filling != anticipated) {
                    std::fprintf(stderr, "expected tile %d, requested %d\n", anticipated, filling);
                    return false;
                }
                anticipated = -1;
                ++confirmed;
            }
        }
        if (filling >= 0 && (!top->mem_req || top->mem_addr != filling)) return false;
        if (top->mem_next & 0x4000) {
            int tile = top->mem_next & 0x3fff;
            if (!top->mem_req || tile == filling ||
                (anticipated >= 0 && anticipated != tile)) return false;
            anticipated = tile;
        } else if (anticipated >= 0 && top->mem_req) return false;
        if (top->mem_ack && top->mem_row == 15) filling = -1;
        if (top->req_valid && !top->busy) ++tx;
        top->clk = 1; top->eval();
        pending = std::max(pending, tx - rx);
        if (!top->resp_valid) continue;
        if (rx == tx || sample_result(top) != expected[rx % tests.size()]) {
            std::fprintf(stderr, "stream mismatch at response %zu of %zu inputs\n", rx, tx);
            return false;
        }
        if (++rx == count) {
            std::printf("  stream: %zu ordered results, %zu outstanding, %u hints confirmed\n",
                        count, pending, confirmed);
            return pending >= (stall_first ? 32u : 3u) && confirmed > 0 && anticipated == -1 && filling == -1;
        }
    }
    std::fprintf(stderr, "stream timeout after %zu inputs and %zu responses\n", tx, rx);
    return false;
}

// Check both ends of all constant intervals. A single log has less
// than 2.1/4096 error. Even with inv_w used twice and the final Q8
// rounding, the total level error stays below one filter step.
static bool check_log(Vtex_sample_tb_top* top) {
    double worst = 0.0;
    int prev = -1;
    for (unsigned bin = 0; bin < 4096; ++bin) {
        for (unsigned end : {0u, 2047u}) {
            unsigned m = (bin << 11) + end;
            top->inv_w_f32 = 0x3f800000u + m;
            top->eval();
            int got = int32_t(top->dbg_log_q12);
            double expected = 4096 * std::log2(1.0 + std::ldexp(double(m), -23));
            worst = std::max(worst, std::abs(got - expected));
            if (got < prev || got > 4096 || worst >= 2.1) {
                std::fprintf(stderr, "log mantissa %06x got %d after %d, expected %.6f\n",
                             m, got, prev, expected);
                return false;
            }
            prev = got;
        }
    }
    for (int exp = 1; exp < 255; ++exp) {
        top->inv_w_f32 = unsigned(exp) << 23;
        top->eval();
        if (int32_t(top->dbg_log_q12) != 4096 * (exp - 127)) {
            std::fprintf(stderr, "log exponent %d failed\n", exp);
            return false;
        }
    }
    std::printf("  log: 4096 bins, 254 powers, maximum error %.4f Q12 units\n", worst);
    return true;
}

// Wrap r3d_tex_sample + r3d_tex_cache in a single simulation via top-level wrapper
int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    auto* top = new Vtex_sample_tb_top;
    top->rst = 1; top->flush = 0; top->req_valid = 0; top->mem_ack = 0;
    for (int i = 0; i < 3; i++) { top->clk = 0; top->eval(); top->clk = 1; top->eval(); }
    top->rst = 0;

    std::vector<uint16_t> tex_ram(2 * SHEET_H * SHEET_W, 0);
    std::mt19937 rng(0xC0DEC0DEu);
    for (size_t i = 0; i < tex_ram.size(); i++) tex_ram[i] = uint16_t(rng() & 0xFFFFu);
    // Make page 0 (0,0) clean gradient + alpha-test hole for clear tests
    for (int y = 0; y < 32; y++)
        for (int x = 0; x < 32; x++)
            tex_ram[y * SHEET_W + x] = uint16_t((((x < 16) && (y < 16)) ? 0x8000 : 0x0000) | ((x & 31) << 10) | ((y & 31) << 5) | ((x ^ y) & 31));
    // Clean mip levels at (0,0) 32x32: lvl 1 red (0x7C00), lvl 2 green (0x03E0)
    for (int y = 0; y < 16; y++)
        for (int x = 0; x < 16; x++)
            tex_ram[(MIP_Y_BASE[1] + y) * SHEET_W + (MIP_X_BASE[1] + x)] = 0x7C00;
    for (int y = 0; y < 8; y++)
        for (int x = 0; x < 8; x++)
            tex_ram[(MIP_Y_BASE[2] + y) * SHEET_W + (MIP_X_BASE[2] + x)] = 0x03E0;
    // Page 1 microtexture 2 at (128, 0): 128x128 white/black checker
    for (int y = 0; y < 128; y++)
        for (int x = 0; x < 128; x++)
            tex_ram[(SHEET_H + y) * SHEET_W + (128 + x)] = (((x >> 2) ^ (y >> 2)) & 1) ? 0x7FFF : 0x0000;
    // Page 0 (128, 64): sequential alpha-test dilation regression (RGBA4)
    // p00=opaque blue (0x00FF), p10=half-alpha green (0x0F08), p01/p11=transparent black
    tex_ram[64 * SHEET_W + 128] = 0x00FF;
    tex_ram[64 * SHEET_W + 129] = 0x0F08;
    tex_ram[65 * SHEET_W + 128] = 0x0000;
    tex_ram[65 * SHEET_W + 129] = 0x0000;

    std::vector<SampleReq> tests;
    static const char* FMT_NAMES[12] = {
        "fmt0_t1rgb5", "fmt1_a4l4_lo", "fmt2_l4a4_lo", "fmt3_a4l4_hi",
        "fmt4_l4a4_hi", "fmt5_l8_lo", "fmt6_l8_hi", "fmt7_rgba4",
        "fmt8_c4_n0", "fmt9_c4_n1", "fmt10_c4_n2", "fmt11_c4_n3"
    };
    for (int f = 0; f < 12; f++) {
        tests.push_back({ FMT_NAMES[f], 0, 64, 64, 0, 0, f, 0, 0, false, false, true, false, false, 0, 0, 0.37f, 0.62f, 1.0f, 1.0f });
    }
    tests.push_back({ "wrap_repeat_neg",   0, 0, 0, 0, 0, 0, 0, 0, false, false, true, false, false, 0, 0, -0.25f, 1.75f, 1.0f, 1.0f });
    tests.push_back({ "wrap_clamp_edge",   0, 0, 0, 0, 0, 0, 1, 1, false, false, true, false, false, 0, 0, 0.99f, 0.01f, 1.0f, 1.0f });
    tests.push_back({ "wrap_mirror_odd",   0, 0, 0, 0, 0, 0, 2, 2, false, false, true, false, false, 0, 0, 1.25f, 0.75f, 1.0f, 1.0f });
    tests.push_back({ "mip_lvl1_red",      0, 0, 0, 0, 0, 0, 0, 0, false, false, true, false, false, 0, 0, 0.5f, 0.5f, 1.0f, 0.5f });
    tests.push_back({ "mip_trilin_1_2",    0, 0, 0, 0, 0, 0, 0, 0, false, false, true, false, false, 0, 0, 0.5f, 0.5f, 1.0f, 0.3535534f });
    tests.push_back({ "micro_tex_id2",     0, 0, 0, 0, 0, 0, 0, 0, false, false, true, false, true,  2, 0, 0.51f, 0.51f, 1.0f, 2.0f });
    tests.push_back({ "inverted_rgb",      0, 0, 0, 0, 0, 0, 0, 0, false, false, true, true,  false, 0, 0, 0.75f, 0.75f, 1.0f, 1.0f });
    tests.push_back({ "alpha_test_disc",   0, 0, 0, 0, 0, 0, 0, 0, true,  false, true, false, false, 0, 0, 0.25f, 0.25f, 1.0f, 1.0f });
    tests.push_back({ "alpha_test_dilate", 0, 0, 0, 0, 0, 0, 0, 0, true,  true,  true, false, false, 0, 0, 0.50f, 0.50f, 1.0f, 1.0f });
    tests.push_back({ "alpha_test_dilate_seq", 0, 128, 64, 0, 0, 7, 1, 1, true, false, true, false, false, 0, 0, 1.0f / 32.0f, 1.0f / 32.0f, 1.0f, 1.0f });
    tests.push_back({ "no_tex_alpha",      0, 0, 0, 0, 0, 0, 0, 0, false, false, false, false, false, 0, 0, 0.25f, 0.25f, 1.0f, 1.0f });

    // Cross both X and Y boundaries, hit a warm tile, replace the
    // same index with a high tag and read the original tile again.
    for (int x : {64, 64, 608, 64, 2016}) {
        tests.push_back({ "tile_corner", 1, x, 992, 0, 0, 7, 0, 0, false, false, true, false,
                          false, 0, 0, 0.5f, 0.5f, 1.0f, 1.0f });
    }
    tests.push_back({ "tile_page_wrap", 1, 2016, 992, 0, 0, 7, 0, 0, false, false, true, false,
                      false, 0, 0, 0.0f, 0.0f, 1.0f, 1.0f });

    // 1024-wide base levels need 18 fractional bits to locate
    // a sample within 1/256 of a texel. The maximum micro scale
    // advances by four detail texels per 1/65536 of a base UV.
    for (int y : {383, 384, 385})
        for (int x : {383, 384, 385})
            tex_ram[y * SHEET_W + x] = (x == 384 && y == 384) ? 0x7fff : 0;
    const float edge = (384.5f - 1.0f / 256) / 1024;
    for (int wrap : {0, 1, 2}) {
        for (float uv : {edge, edge - 2.0f, 2.0f - edge})
            tests.push_back({"fine_base", 0, 0, 0, 5, 5, 0, wrap, wrap,
                             false, false, false, false, false, 0, 0, uv, uv, 1.0f, 1.0f});
    }
    for (int lod : {0, 1, 2, 3}) {
        const float span = 1024.0f * float(1 << (1 << lod));
        for (float texel : {1.5f, 3.75f, 4.5f, -2.25f})
            tests.push_back({"fine_micro", 0, 0, 0, 5, 5, 0, 0, 0,
                             false, false, false, false, true, 2, lod,
                             0.125f + texel / span, 0.25f + 1.5f / span, 1.0f, 256.0f});
    }

    // The red and green levels differ by a full channel. Values
    // just below log table entries exercise the neglected low bits.
    const auto below = [](int n) {
        return std::nextafter(float(n) / 512.0f, 0.0f);
    };
    for (auto [w, base] : {std::pair{259, 510}, {361, 388}, {510, 258}})
        tests.push_back({"fine_level", 0, 0, 0, 0, 0, 0, 0, 0, false, false, true, false,
                         false, 0, 0, 0.25f, 0.25f, below(w), below(base)});
    // The signed logarithm can be outside an eight-bit exponent even
    // when both inputs are normal. Clamp to the right end of the chain.
    for (int exponent : {-65, 65})
        tests.push_back({"large_level", 0, 0, 0, 0, 0, 0, 0, 0, false, false, true, false,
                         false, 0, 0, 0.25f, 0.25f, std::ldexp(1.0f, exponent), 1.0f});

    // An interpolated value within one float of a power of two
    // selects a single group at level 0, 1 or 2. A zero-weight
    // second level must not occupy the cache or evict another tile.
    const auto exact_start = tests.size();
    for (float base : {64.0f, 32.0f, 16.0f})
        for (float b : {std::nextafter(base, 0.0f), base, std::nextafter(base, 2.0f * base)})
            tests.push_back({"power_level", 0, 0, 0, 0, 0, 0, 0, 0, false, false, true, false,
                             true, 2, 0, 0.25f, 0.25f, 0.125f, b});

    tests.push_back({"no_detail_weight", 0, 0, 0, 0, 0, 0, 0, 0, false, false, true, false,
                     true, 2, 3, 0.25f, 0.25f, 1.0f, 1.015625f});

    // Off-centre interpolation distinguishes even/odd row order,
    // a duplicated neighbour, and the two edges of the cache tile.
    for (int y = 0; y < 32; ++y)
        for (int x = 0; x < 32; ++x)
            tex_ram[(y + 96) * SHEET_W + 512 + x] = uint16_t((x * 1117 + y * 235) ^ 0x45ff);
    const auto quad_start = tests.size();
    for (int y : {0, 1, 13, 14, 15, 16, 29, 30, 31})
        for (int x : {0, 1, 14, 15, 16, 30, 31})
            tests.push_back({ "tile_group", 0, 512, 96, 0, 0, 7, 0, 0, false, false, true, false,
                              false, 0, 0, (x + 0.75f) / 32, (y + 1.25f) / 32, 1.0f, 1.0f });

    int fails = check_log(top) ? 0 : 1;
    std::printf("r3d_tex_cache + r3d_tex_sample verification (%zu cases)\n", tests.size());
    std::vector<uint64_t> expected;
    for (const auto& q : tests) {
        auto before = top->dbg_hits + top->dbg_misses;
        if (!run_sample(top, tex_ram, q, rng)) fails++;
        if (expected.size() >= exact_start && expected.size() < quad_start &&
            top->dbg_hits + top->dbg_misses - before != 1) {
            std::fprintf(stderr, "expected one tap group near level boundary %.9g\n", q.lod_base);
            ++fails;
        }
        if (expected.size() >= quad_start) {
            unsigned x = unsigned(q.u * 32 - 0.5f), y = unsigned(q.v * 32 - 0.5f);
            unsigned groups = (1u + (x % 16 == 15)) * (1u + (y % 16 == 15));
            unsigned actual = top->dbg_hits + top->dbg_misses - before;
            if (actual != groups) {
                std::fprintf(stderr, "footprint (%u,%u) used %u groups, expected %u\n", x, y, actual, groups);
                ++fails;
            }
        }
        expected.push_back(sample_result(top));
    }
    if (!check_stream(top, tex_ram, tests, expected, rng)) ++fails;
    // Fill the queue with hits on the same address during a miss,
    // alternate the ways and evict a line still needed by older taps.
    // Every colour is compared with an independently checked request.
    std::vector<SampleReq> queued;
    std::vector<uint64_t> colours;
    for (int y : {0, 128, 256, 384, 128, 0, 384, 256}) {
        for (unsigned i = 0; i < (y == 0 ? 45u : 5u); ++i) {
            SampleReq q{"queued", 0, 640, y, 0, 0, 7, 0, 0, false, false, true, false,
                        false, 0, 0, float((3*i) % 14 + 1) / 32, float(i % 14 + 1) / 32,
                        1.0f, 1.0f};
            if (!run_sample(top, tex_ram, q, rng)) ++fails;
            queued.push_back(q);
            colours.push_back(sample_result(top));
        }
    }
    top->flush = 1;
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    top->flush = 0;
    if (!check_stream(top, tex_ram, queued, colours, rng, true)) ++fails;
    // Three different tags in one set. Alternate ways, evict the
    // older tile, then require a fresh fill for it. Repeat after flush.
    for (int pass = 0; pass < 2; ++pass) {
        top->flush = 1;
        top->clk = 0; top->eval();
        top->clk = 1; top->eval();
        top->flush = 0;
        for (auto [y, miss] : {std::pair{0, 1}, {128, 1}, {0, 0}, {128, 0},
                               {256, 1}, {128, 0}, {0, 1}, {128, 0}}) {
            SampleReq q{"same_set", 0, 640, y, 0, 0, 7, 0, 0, false, false, true, false,
                        false, 0, 0, 0.125f, 0.25f, 1.0f, 1.0f};
            unsigned h = top->dbg_hits, m = top->dbg_misses;
            if (!run_sample(top, tex_ram, q, rng)) ++fails;
            if (top->dbg_misses != m + miss || top->dbg_hits != h + 1 - miss) {
                std::fprintf(stderr, "same_set y=%d expected hit=%d miss=%d\n", y, 1 - miss, miss);
                ++fails;
            }
        }
    }
    std::printf("Cache telemetry: hits=%u misses=%u\n", top->dbg_hits, top->dbg_misses);
    delete top;
    if (fails) { std::printf("FAIL: %d cases failed\n", fails); return 1; }
    std::printf("PASS: r3d_tex_sample (all %zu/%zu cases passed)\n", tests.size(), tests.size());
    return 0;
}
