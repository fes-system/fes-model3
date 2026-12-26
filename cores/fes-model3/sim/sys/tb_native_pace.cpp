// SPDX-License-Identifier: GPL-3.0-or-later
// Independent cumulative deadlines at the DE25 settings. Check the
// instruction and timebase budgets on every line, including recovery.
#include "Vm3_retire_pacer.h"
#include "verilated.h"
#include <algorithm>
#include <cstdio>

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    Vm3_retire_pacer dut;
    auto edge = [&]() {
        dut.clk = 0; dut.eval();
        dut.clk = 1; dut.eval();
    };
    constexpr unsigned clocks = 4100, budget = 1600, lines = 424;
    dut.rst = 1;
    dut.retire = dut.halted = dut.next_vbl = 0;
    edge();
    dut.rst = 0;
    unsigned short_lines = 0;
    for (unsigned frame = 0; frame < 5; frame++) {
        unsigned elapsed = 0, pp_steps = 0;
        for (unsigned y = 0; y < lines; y++) {
            // Line zero here begins with the interrupt on active line 383.
            dut.next_vbl = y == lines - 1;
            unsigned stall = 0;
            if (frame == 1 && (y == 0 || y == 280)) stall = 18000;
            if (frame == 2 && dut.next_vbl) stall = 20000;
            if (frame == 4 && y % 17 == 0) stall = 4200;
            unsigned steps = 0, ticks = 0;
            const unsigned start = elapsed;
            do {
                dut.halted = frame == 4 && y % 7 == 0;
                dut.retire = !dut.halted && elapsed - start >= stall && (elapsed & 1);
                steps += dut.retire || dut.halted;
                edge();
                elapsed++;
                ticks += dut.tb_tick;
                bool due = elapsed >= (y + 1) * clocks && steps >= budget;
                if (bool(dut.line_tick) != due || ticks != std::min(budget, steps) / 4) {
                    std::fprintf(stderr, "FAIL frame=%u y=%u elapsed=%u steps=%u TB=%u tick=%u\n",
                                 frame, y, elapsed, steps, ticks, dut.line_tick);
                    return 1;
                }
            } while (!dut.line_tick);
            if (elapsed - start < clocks) short_lines++;
            if (y >= lines - 144) pp_steps += steps;
        }
        if (pp_steps < 230400 || (frame != 2 && elapsed != lines * clocks) ||
            (frame == 2 && elapsed <= lines * clocks)) {
            std::fprintf(stderr, "FAIL frame=%u clocks=%u pp_steps=%u\n", frame, elapsed, pp_steps);
            return 1;
        }
        std::printf("  frame %u clocks=%u pp_steps=%u\n", frame, elapsed, pp_steps);
    }
    if (!short_lines) return 1;
    std::printf("PASS: native deadlines (%u recovery lines)\n", short_lines);
    return 0;
}
