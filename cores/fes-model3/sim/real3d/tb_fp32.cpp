// SPDX-License-Identifier: GPL-3.0-or-later
// Verilator testbench for r3d_fp32: 100,000 random + edge-case vectors per op.
#include "Vfp32_tb_top.h"
#include "verilated.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <random>
#include <vector>

static uint32_t f2u(float f) { uint32_t u; std::memcpy(&u, &f, 4); return u; }
static float u2f(uint32_t u) { float f; std::memcpy(&f, &u, 4); return f; }
static uint32_t ftz(uint32_t u) { return ((u >> 23) & 0xFF) == 0 ? (u & 0x80000000u) : u; }

static float pf16_ref(uint16_t pf) {
    uint32_t a1 = uint32_t(pf) << 15;
    uint32_t exp = (a1 & 0x7E000000u) >> 25;
    if (exp <= 31) exp += 127;
    else           exp += 127 - 64;
    uint32_t mant = (a1 & 0x01FFFFFFu) >> 2;
    return u2f((a1 & 0x80000000u) | (exp << 23) | mant);
}

static uint32_t run_op(Vfp32_tb_top* top, int op, uint32_t a, uint32_t b, uint32_t& cmp_out) {
    top->op = op;
    top->a = a;
    top->b = b;
    top->start = 1;
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
    top->start = 0;
    for (int i = 0; i < 64; i++) {
        if (top->done) {
            cmp_out = top->cmp_flags;
            return top->res;
        }
        top->clk = 0; top->eval();
        top->clk = 1; top->eval();
    }
    std::fprintf(stderr, "TIMEOUT op=%d a=0x%08x b=0x%08x\n", op, a, b);
    std::exit(2);
}

static int32_t ulp_diff(uint32_t a, uint32_t b) {
    int32_t ia = (a & 0x80000000u) ? int32_t(0x80000000u - a) : int32_t(a);
    int32_t ib = (b & 0x80000000u) ? int32_t(0x80000000u - b) : int32_t(b);
    int64_t d = int64_t(ia) - int64_t(ib);
    return (d < 0) ? int32_t(-d) : int32_t(d);
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    auto* top = new Vfp32_tb_top;
    top->rst = 1; top->start = 0; top->op = 0; top->a = 0; top->b = 0;
    for (int i = 0; i < 3; i++) { top->clk = 0; top->eval(); top->clk = 1; top->eval(); }
    top->rst = 0;

    std::mt19937 rng(0x20261225u);
    auto rand_normal = [&]() -> uint32_t {
        uint32_t s = rng() & 1u;
        uint32_t e = 1u + (rng() % 253u);
        uint32_t m = rng() & 0x7FFFFFu;
        return (s << 31) | (e << 23) | m;
    };
    auto rand_reasonable = [&]() -> uint32_t {
        uint32_t s = rng() & 1u;
        uint32_t e = 100u + (rng() % 56u);
        uint32_t m = rng() & 0x7FFFFFu;
        return (s << 31) | (e << 23) | m;
    };

    const int N = 100000;
    int fails = 0;
    uint32_t cmp = 0;

    // Exhaust both signed and unsigned 16-bit fields, including the
    // enclosing 17-bit range, on the integrated renderer's add lane.
    for (int i = -65536; i < 65536; ++i) {
        uint32_t full = run_op(top, 6, uint32_t(i), 0, cmp);
        top->clk = 0; top->eval(); top->clk = 1; top->eval();
        if (!top->view_done || top->view_res != full || full != f2u(float(i))) {
            if (++fails <= 10) std::fprintf(stderr, "viewport conversion failed at %d\n", i);
        }
    }
    std::printf("  renderer ITOF: 131072 vectors, failures=%d\n", fails);

    // 0: ADD, 1: SUB, 2: MUL
    for (int op = 0; op <= 2; op++) {
        int max_ulp = 0;
        for (int i = 0; i < N; i++) {
            uint32_t a = (i < 1000) ? rand_normal() : rand_reasonable();
            uint32_t b = (i < 1000) ? rand_normal() : rand_reasonable();
            if (i == 0) { a = 0x3f800000; b = 0x3f800000; }
            if (i == 1) { a = 0x00000000; b = 0x80000000; }
            if (i == 2) { a = 0x7f800000; b = 0xff800000; }
            if (i == 3) { a = 0x7fc00001; b = 0x3f800000; }
            float fa = u2f(ftz(a)), fb = u2f(ftz(b));
            float fe = (op == 0) ? (fa + fb) : (op == 1) ? (fa - fb) : (fa * fb);
            uint32_t exp = ftz(f2u(fe));
            uint32_t got = run_op(top, op, a, b, cmp);
            if (std::isnan(u2f(exp))) {
                if (!std::isnan(u2f(got))) { fails++; if (fails < 10) std::fprintf(stderr, "NAN FAIL op=%d a=%08x b=%08x got=%08x\n", op, a, b, got); }
            } else if (u2f(exp) == 0.0f && u2f(got) == 0.0f) {
                // ok (ignore +/-0 sign edge in cancel)
            } else {
                int u = ulp_diff(got, exp);
                if (u > max_ulp) max_ulp = u;
                if (u > 1) {
                    fails++;
                    if (fails < 10) std::fprintf(stderr, "FAIL op=%d i=%d a=%08x b=%08x got=%08x exp=%08x ulp=%d\n", op, i, a, b, got, exp, u);
                }
            }
        }
        std::printf("  op=%d (%s): %d vectors, max_ulp=%d\n", op, op==0?"ADD":op==1?"SUB":"MUL", N, max_ulp);
    }

    // Send a new operand on every edge, including the FTZ boundaries,
    // NaNs and signed zeros. Check latency as well as exact rounding.
    {
        std::vector<uint32_t> input = {
            0, 0x80000000u, 1, 0x807fffffu, 0x007fffffu, 0x00800000u,
            0x80800000u, 0x7f7fffffu, 0xff7fffffu, 0x7f800000u,
            0xff800000u, 0x7fc00000u, 0x7f800001u, 0xffffffffu
        };
        std::mt19937 vectors(0x51a1u);
        for (int i = 0; i < 8192; ++i) input.push_back(vectors());
        std::vector<uint32_t> expected, doubled;
        uint32_t flags;
        for (auto v : input) expected.push_back(run_op(top, 3, v, 0, flags));
        for (auto v : input) doubled.push_back(run_op(top, 2, v, 0x40000000u, flags));
        constexpr size_t latency = 7;
        for (size_t i = 0; i < input.size() + latency - 1; ++i) {
            top->a = i < input.size() ? input[i] : 0;
            top->clk = 0; top->eval();
            top->clk = 1; top->eval();
            if (i < input.size() && top->twice != doubled[i]) {
                if (++fails <= 10)
                    std::fprintf(stderr, "twice a=%08x got=%08x scalar=%08x\n",
                                 input[i], top->twice, doubled[i]);
            }
            if (i + 1 < latency) continue;
            const size_t j = i + 1 - latency;
            if (top->reciprocal != expected[j]) {
                if (++fails <= 10)
                    std::fprintf(stderr, "RCP pipe a=%08x got=%08x scalar=%08x\n",
                                 input[j], top->reciprocal, expected[j]);
            }
        }
        std::printf("  Double and RCP pipes: %zu back-to-back operands\n", input.size());
    }

    // 3: RCP (<= 2e-6 rel err)
    {
        double max_rel = 0;
        for (int i = 0; i < N; i++) {
            uint32_t a = (i < 5000) ? rand_normal() : rand_reasonable();
            // Keep result comfortably inside normal FP32 range for relative check
            uint32_t ea = (a >> 23) & 0xFF;
            if (ea <= 2 || ea >= 253) a = rand_reasonable();
            float fa = u2f(a);
            float fe = 1.0f / fa;
            uint32_t got = run_op(top, 3, a, 0, cmp);
            float fg = u2f(got);
            double rel = std::fabs(double(fg) - double(fe)) / std::max(1e-37, std::fabs(double(fe)));
            if (rel > max_rel) max_rel = rel;
            if (rel > 2e-6) {
                fails++;
                if (fails < 10) std::fprintf(stderr, "RCP FAIL i=%d a=%08x got=%08x exp=%08x rel=%g\n", i, a, got, f2u(fe), rel);
            }
        }
        std::printf("  op=3 (RCP): %d vectors, max_rel=%g\n", N, max_rel);
    }

    // 4: RSQRT (<= 2e-6 rel err)
    {
        double max_rel = 0;
        for (int i = 0; i < N; i++) {
            uint32_t a = ((i < 5000) ? rand_normal() : rand_reasonable()) & 0x7FFFFFFFu;
            float fa = u2f(a);
            float fe = 1.0f / std::sqrt(fa);
            uint32_t got = run_op(top, 4, a, 0, cmp);
            float fg = u2f(got);
            double rel = std::fabs(double(fg) - double(fe)) / std::max(1e-37, std::fabs(double(fe)));
            if (rel > max_rel) max_rel = rel;
            if (rel > 2e-6) {
                fails++;
                if (fails < 10) std::fprintf(stderr, "RSQRT FAIL i=%d a=%08x got=%08x exp=%08x rel=%g\n", i, a, got, f2u(fe), rel);
            }
        }
        std::printf("  op=4 (RSQRT): %d vectors, max_rel=%g\n", N, max_rel);
    }

    // 5: LOG2 (<= 1e-3 abs err)
    {
        double max_abs = 0;
        for (int i = 0; i < N; i++) {
            uint32_t a = ((i < 5000) ? rand_normal() : rand_reasonable()) & 0x7FFFFFFFu;
            float fa = u2f(a);
            double fe = std::log2(double(fa));
            uint32_t got = run_op(top, 5, a, 0, cmp);
            double fg = double(u2f(got));
            double ae = std::fabs(fg - fe);
            if (ae > max_abs) max_abs = ae;
            if (ae > 1e-3) {
                fails++;
                if (fails < 10) std::fprintf(stderr, "LOG2 FAIL i=%d a=%08x got=%08x (%g) exp=%g ae=%g\n", i, a, got, fg, fe, ae);
            }
        }
        std::printf("  op=5 (LOG2): %d vectors, max_abs=%g\n", N, max_abs);
    }

    // 6: ITOF (exact/1-ULP)
    {
        int max_ulp = 0;
        for (int i = 0; i < N; i++) {
            int32_t iv = int32_t(rng());
            if (i == 0) iv = 0;
            if (i == 1) iv = INT32_MIN;
            if (i == 2) iv = INT32_MAX;
            uint32_t exp = f2u(float(iv));
            uint32_t got = run_op(top, 6, uint32_t(iv), 0, cmp);
            int u = ulp_diff(got, exp);
            if (u > max_ulp) max_ulp = u;
            if (u > 1) {
                fails++;
                if (fails < 10) std::fprintf(stderr, "ITOF FAIL i=%d iv=%d got=%08x exp=%08x\n", i, iv, got, exp);
            }
        }
        std::printf("  op=6 (ITOF): %d vectors, max_ulp=%d\n", N, max_ulp);
    }

    // 7: FTOI (exact with saturation)
    {
        for (int i = 0; i < N; i++) {
            uint32_t a = (i < 5000) ? rand_normal() : rand_reasonable();
            if (i == 0) a = 0x7f800000;
            if (i == 1) a = 0xff800000;
            if (i == 2) a = 0x7fc00000;
            if (i == 3) a = 0x4f000000; // 2^31
            float fa = u2f(a);
            int32_t exp = 0;
            if (std::isnan(fa)) exp = 0;
            else if (fa >= 2147483648.0f) exp = INT32_MAX;
            else if (fa <= -2147483648.0f) exp = INT32_MIN;
            else exp = int32_t(fa);
            uint32_t got = run_op(top, 7, a, 0, cmp);
            if (int32_t(got) != exp) {
                fails++;
                if (fails < 10) std::fprintf(stderr, "FTOI FAIL i=%d a=%08x (%g) got=%d exp=%d\n", i, a, fa, int32_t(got), exp);
            }
        }
        std::printf("  op=7 (FTOI): %d vectors\n", N);
    }

    // 8: PF16 (all 65,536 values exact!)
    {
        for (uint32_t p = 0; p < 65536; p++) {
            uint32_t exp = f2u(pf16_ref(uint16_t(p)));
            uint32_t got = run_op(top, 8, p, 0, cmp);
            if (got != exp) {
                fails++;
                if (fails < 10) std::fprintf(stderr, "PF16 FAIL p=%04x got=%08x exp=%08x\n", p, got, exp);
            }
        }
        std::printf("  op=8 (PF16): 65536 vectors (exhaustive)\n");
    }

    // 9: CMP (exact)
    {
        for (int i = 0; i < N; i++) {
            uint32_t a = rand_normal(), b = rand_normal();
            if (i == 0) { a = 0x00000000; b = 0x80000000; }
            if (i == 1) { a = 0x7fc00001; b = 0x3f800000; }
            if (i == 2) { a = 0x3f800000; b = 0x3f800000; }
            float fa = u2f(a), fb = u2f(b);
            uint32_t exp = 0;
            if (std::isnan(fa) || std::isnan(fb)) exp = 8;
            else if (fa < fb) exp = 1;
            else if (fa == fb) exp = 2;
            else exp = 4;
            run_op(top, 9, a, b, cmp);
            if (cmp != exp) {
                fails++;
                if (fails < 10) std::fprintf(stderr, "CMP FAIL i=%d a=%08x b=%08x got=%x exp=%x\n", i, a, b, cmp, exp);
            }
        }
        std::printf("  op=9 (CMP): %d vectors\n", N);
    }

    delete top;
    if (fails) {
        std::printf("FAIL: %d errors\n", fails);
        return 1;
    }
    std::printf("PASS: r3d_fp32 (all 10 ops verified)\n");
    return 0;
}
