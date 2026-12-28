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
