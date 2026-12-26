// SPDX-License-Identifier: GPL-3.0-or-later
// Unit verification for 3-cycle 24-bit FP32 reciprocal (r3d_fast_rcp)
#include "Vr3d_fast_rcp.h"
#include "verilated.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

static inline uint32_t f2b(float f) { uint32_t b; std::memcpy(&b, &f, 4); return b; }
static inline float b2f(uint32_t b) { float f; std::memcpy(&f, &b, 4); return f; }

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    auto* top = new Vr3d_fast_rcp;
    top->rst = 1; top->start = 0; top->a = 0;
    for (int i = 0; i < 4; i++) { top->clk = 0; top->eval(); top->clk = 1; top->eval(); }
    top->rst = 0;

    std::vector<uint32_t> vals = {
        f2b(1.0f), f2b(2.0f), f2b(0.5f), f2b(3.0f), f2b(10.0f),
        f2b(0.001f), f2b(1000.0f), f2b(1.000001f), f2b(1.999999f),
        f2b(-1.0f), f2b(-3.5f), f2b(1.5f), f2b(7.25f)
    };
    uint32_t rng = 0x12345678u;
    for (int i = 0; i < 20000; i++) {
        rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
        uint32_t e = 80u + (rng % 100u); // avoid overflow/underflow
        uint32_t m = (rng >> 8) & 0x7FFFFFu;
        uint32_t s = (rng & 1u) << 31;
        vals.push_back(s | (e << 23) | m);
    }

    int max_ulp = 0;
    int fails = 0;
    for (uint32_t in_b : vals) {
        top->a = in_b;
        top->start = 1;
        top->clk = 0; top->eval(); top->clk = 1; top->eval();
        top->start = 0;
        bool got = false;
        uint32_t res_b = 0;
        for (int c = 0; c < 6; c++) {
            top->clk = 0; top->eval(); top->clk = 1; top->eval();
            if (top->done) { got = true; res_b = top->res; break; }
        }
        if (!got) { fails++; continue; }
        uint32_t exp_b = f2b(1.0f / b2f(in_b));
        int ulp = (exp_b > res_b) ? int(exp_b - res_b) : int(res_b - exp_b);
        if (ulp > max_ulp) max_ulp = ulp;
        if (ulp > 2) {
            if (fails < 10)
                std::printf("  FAIL in=%08x (%g) got=%08x (%g) exp=%08x (%g) ulp=%d\n",
                            in_b, b2f(in_b), res_b, b2f(res_b), exp_b, b2f(exp_b), ulp);
            fails++;
        }
    }

    std::printf("%s: r3d_fast_rcp (%zu samples, max_ulp=%d, %d failures)\n",
                fails ? "FAIL" : "PASS", vals.size(), max_ulp, fails);
    delete top;
    return fails ? 1 : 0;
}
