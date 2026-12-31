// SPDX-License-Identifier: GPL-3.0-or-later
// Feed the same exact-arithmetic cases through both issue schedules.
#include "Vppc603e_fpu.h"
#include <cstdint>
#include <cstdio>
#include <iostream>

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    Vppc603e_fpu d;
    auto edge = [&] {
        d.clk = 0;
        d.eval();
        d.clk = 1;
        d.eval();
    };
    d.start = d.hold_result = 0;
    d.rst = 1;
    edge();
    d.rst = 0;
    // Abort a divide, a folded multiply, subnormal repacking or a
    // pending FPSCR write on every possible cycle, including a held
    // result. Start a fresh operation immediately on release.
    for (unsigned kind = 0; kind < 4; ++kind) {
        for (unsigned age = 0; age < 96; ++age) {
            const unsigned ops[] = {7, 10, 20, 33};  // fdiv, fmadds, frsp, mtfsb1
            d.op = ops[kind];
            d.fra = 0x3ff0000000000000ULL;
            d.frb = kind == 2 ? 0x36a0000000000000ULL : 0x4008000000000000ULL;
            d.frc = 0x4000000000000000ULL;
            d.fpscr_in = 0xf8;
            d.crb_d = 6;
            d.fe_mode = 3;
            d.start = 1;
            edge();
            d.start = 0;
            d.hold_result = 1;
            for (unsigned i = 0; i < age; ++i) edge();
            d.rst = d.start = 1;
            d.hold_result = age & 1;
            edge();
            d.rst = d.hold_result = 0;
            d.eval();
            if (d.busy || d.done || d.wr_fpr || d.wr_crf || d.wr_fpscr || d.fp_trap)
                return 1;
            d.op = (age & 1) ? 7 : 10;
            d.frb = 0x4008000000000000ULL;
            d.fpscr_in = d.fe_mode = 0;
            edge();
            d.start = 0;
            for (unsigned i = 0; !d.done && i < 96; ++i) edge();
            const uint64_t want = (age & 1) ? 0x3fd5555555555555ULL : 0x4014000000000000ULL;
            const uint32_t status = (age & 1) ? 0x82024000u : 0x4000u;
            if (!d.done || d.busy || !d.wr_fpr || !d.wr_fpscr || d.wr_crf ||
                d.fp_trap || d.fpr_res != want || d.fpscr_out != status) {
                std::fprintf(stderr, "reset after op %u age %u\n", ops[kind], age);
                return 1;
            }
        }
    }
    std::puts("PASS: 384 FPU abort and restart cases");
    // Sweep all field masks, bit indices, immediate values and source
    // fields. Back-to-back control instructions must also survive a stall.
    for (unsigned i = 0; i < 2048; ++i) {
        for (unsigned op = 30; op <= 34; ++op) {
            const uint32_t old = 0x9e3779b9u * i;
            const uint32_t src = 0xdeadbeefu ^ (i * 0x85ebca6bu);
            d.op = op;
            d.fpscr_in = old;
            d.frb = src;
            d.fm = i & 255;
            d.crb_d = i & 31;
            d.imm4 = (i >> 5) & 15;
            d.crf_s = i & 7;
            d.fe_mode = (i >> 9) & 3;
            const unsigned shift = 28 - 4 * d.crf_s;
            const unsigned bit = 31 - d.crb_d;
            const uint32_t nib = (old >> shift) & 15;
            uint32_t f = old;
            switch (op) {
                case 30: // mtfsf
                    for (int k = 0; k < 8; ++k)
                        if (d.fm & (1u << k)) f ^= (old ^ src) & (15u << (4 * k));
                    break;
                case 31: // mtfsfi
                    f = (old & ~(15u << (bit & ~3u))) | (uint32_t(d.imm4) << (bit & ~3u));
                    break;
                case 32: f &= ~(1u << bit); break;
                case 33:
                    f |= 1u << bit;
                    if ((f ^ old) & 0x1ff80700u) f |= 0x80000000u;
                    break;
                case 34: { // mcrfs
                    constexpr unsigned keep[] = {6, 0, 0, 7, 15, 0, 15, 15};
                    f &= ~((nib & ~keep[d.crf_s]) << shift);
                    break;
                }
            }
            f &= ~0x60000800u;
            if (f & 0x01f80700u) f |= 1u << 29;
            const bool enabled = ((f >> 22) & f & 0xf8u) != 0;
            if (enabled) f |= 1u << 30;
            const bool trap = enabled && d.fe_mode && op != 34;
            d.start = 1;
            edge();
            d.start = d.op = d.fe_mode = d.fpscr_in = 0;
            d.fm = d.crb_d = d.imm4 = d.crf_s = d.frb = 0;
            if (!d.busy || d.done) return 1;
            edge();
            d.hold_result = 1;
            edge();
            if (!d.busy || d.done || d.wr_fpscr || d.fp_trap) return 1;
            d.hold_result = 0;
            d.eval();
            if (d.busy || !d.done || !d.wr_fpscr || d.wr_fpr || d.wr_crf != (op == 34) ||
                (op == 34 && d.crf_out != nib) || d.fpscr_out != f || d.fp_trap != trap) {
                std::fprintf(stderr, "control %u op %u got %08x/%u want %08x/%u\n",
                             i, op, d.fpscr_out, d.fp_trap, f, unsigned(trap));
                return 1;
            }
        }
    }
    std::puts("PASS: 10240 held FPSCR operations");
    unsigned op, status, folded, staged, count = 0, traps = 0;
    uint64_t expected;
    while (std::cin >> std::hex >> op) {
        if (!(std::cin >> d.fra >> d.frb >> d.frc >> d.fpscr_in >> expected >> status
                      >> folded >> staged))
            return 1;
        const unsigned limit = FOLDED ? folded : staged;
        d.op = op;
        d.start = 1;
        d.fe_mode = count % 4;
        const bool trap = d.fe_mode && ((status >> 30) & 1);
        // Accept on the same edge as the previous result. The next cycle
        // must not use the operand wires, even for the short multiply.
        edge();
        d.start = 0;
        d.op = d.fe_mode = d.fpscr_in = 0;
        d.fra = d.frb = d.frc = 0;
        unsigned age = 1;
        while (!d.done) {
            if (!d.busy || d.wr_fpr || d.wr_crf || d.wr_fpscr || d.fp_trap || age >= 256) {
                std::fprintf(stderr, "FPU handshake case %u age %u\n", count, age);
                return 1;
            }
            edge();
            ++age;
        }
        // Hold the result for a variable number of cycles before commit.
        for (unsigned i = 0; i < count % 3; ++i) {
            d.hold_result = 1;
            d.eval();
            if (d.done || !d.busy || d.wr_fpr || d.wr_crf || d.wr_fpscr || d.fp_trap)
                return 1;
            edge();
        }
        d.hold_result = 0;
        d.eval();
        if (!d.done || d.busy || !d.wr_fpr || !d.wr_fpscr || d.wr_crf ||
            d.fp_trap != trap || d.fpr_res != expected || d.fpscr_out != status ||
            (limit && age > limit)) {
            std::fprintf(stderr, "case %u op %u age %u got %016llx/%08x/%u want %016llx/%08x/%u\n",
                         count, op, age, (unsigned long long)d.fpr_res, d.fpscr_out, d.fp_trap,
                         (unsigned long long)expected, status, unsigned(trap));
            return 1;
        }
        ++count;
        traps += trap;
    }
    edge();
    if (!std::cin.eof() || !count || !traps || d.busy || d.done || d.wr_fpr || d.wr_fpscr)
        return 1;
    std::printf("PASS: FPU folded=%d, %u results and %u traps\n", FOLDED, count, traps);
}
