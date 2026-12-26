// SPDX-License-Identifier: GPL-3.0-or-later
// Check block-floating plane interpolation against a single correctly
// rounded integer conversion. Also check the pipeline on consecutive inputs.
#include "Vr3d_blk_to_f32.h"
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>

static uint32_t expected(int64_t b, int e_max) {
    if (!b) return 0;
    const float f = static_cast<float>(b);
    uint32_t bits;
    std::memcpy(&bits, &f, sizeof(bits));
    const int exp = int((bits >> 23) & 255) + e_max - 163;
    if (exp <= 0) return bits & 0x80000000u;  // flush to signed zero
    if (exp >= 255) return (bits & 0x80000000u) | 0x7f800000u;
    return (bits & 0x807fffffu) | (uint32_t(exp) << 23);
}

int main() {
    Vr3d_blk_to_f32 dut;
    int64_t last_b = 0;
    int last_e = 0, cycles = 0;
    auto step = [&](int64_t b, int e) {
        dut.b = uint64_t(b) & 0xffffffffffull;
        dut.e_max = e;
        dut.clk = 0;
        dut.eval();
        dut.clk = 1;
        dut.eval();
        const uint32_t ref = expected(last_b, last_e);
        if (cycles && dut.q != ref) {
            std::fprintf(stderr, "FAIL b=%lld e=%d got %08x expected %08x\n",
                         static_cast<long long>(last_b), last_e, dut.q, ref);
            std::exit(1);
        }
        ++cycles;
        last_b = b;
        last_e = e;
    };

    for (int bit = 0; bit < 40; ++bit) {
        for (int delta = -3; delta <= 3; ++delta) {
            for (int sign : {-1, 1}) {
                const int64_t b = ((1ll << bit) + delta) * sign;
                if (b < -(1ll << 39) || b >= (1ll << 39)) continue;
                for (int e = 0; e < 280; ++e) step(b, e);
            }
        }
    }
    std::mt19937_64 rnd(3);
    for (int i = 0; i < 1000000; ++i) {
        const int64_t b = int64_t(rnd() >> 24) - (1ll << 39);
        step(b, rnd() % 280);
    }
    step(0, 0);  // drain final conversion
    std::printf("PASS: blk_to_f32 (%d cases)\n", cycles - 1);
}
