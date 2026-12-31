// SPDX-License-Identifier: GPL-3.0-or-later
// Check every quotient bit against widened integer division, independent
// of FP packing. For short quotients the exact remainder decides sticky.
#include "Vppc603e_fp_div.h"
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <random>

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    Vppc603e_fp_div d;
    auto edge = [&] {
        d.clk = 0;
        d.eval();
        d.clk = 1;
        d.eval();
    };
    d.rst = 1;
    edge();
    d.rst = 0;
    std::mt19937_64 random(9779);
    constexpr uint64_t one = uint64_t{1} << 52;
    constexpr uint64_t edge_cases[]{one, one + 1, one + 2, one * 3 / 2 - 1,
                                    one * 3 / 2, one * 3 / 2 + 1, 2 * one - 2, 2 * one - 1};
    // Interrupt a dividend with bit 0 set, then accept the next one.
    d.start = 1;
    d.a = one + 1;
    d.b = one;
    edge();
    if (!d.busy || !d.rem_nz) return 1;
    d.rst = 1;
    edge();
    if (d.busy || d.done || d.rem_nz || d.quot) return 1;
    d.rst = 0;
    for (unsigned i = 0; i < 200000; ++i) {
        uint64_t a = i < 128 ? edge_cases[i / 16] : one | (random() & (one - 1));
        uint64_t b = i < 128 ? edge_cases[(i / 2) % 8] : one | (random() & (one - 1));
        if (i >= 128 && (i % 7) == 0) b = a;
        if (i >= 128 && (i % 11) == 0) b = one;
        const unsigned bits = (i & 1) ? 28 : 56;
        const __uint128_t numerator = __uint128_t{a} << (bits - 1);
        const uint64_t q = uint64_t(numerator / b) << (56 - bits);
        const bool sticky = numerator % b != 0;
        d.a = a;
        d.b = b;
        d.single_prec = i & 1;
        d.start = 1;
        edge();
        d.start = 0;
        d.a = d.b = 0;
        d.single_prec ^= 1;
        for (unsigned step = 0; step < bits / 2; ++step) {
            // A second request while busy must not corrupt the remainder.
            d.start = step == 1;
            d.a = one + 1;
            if (!d.busy || d.done) return 1;
            edge();
        }
        if (!d.done || d.busy || d.quot != q || d.rem_nz != sticky) {
            std::fprintf(stderr, "divide failed at pair %u (%u bits)\n", i, bits);
            return 1;
        }
    }
    d.final();
    std::puts("PASS: 200000 normalized significand divisions and remainder checks");
}
