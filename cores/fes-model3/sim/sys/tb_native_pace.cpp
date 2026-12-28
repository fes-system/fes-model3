// SPDX-License-Identifier: GPL-3.0-or-later
// Independent cumulative deadlines at the DE25 settings. Check the
// instruction and timebase budgets on every line, including recovery.
#include "Vm3_retire_pacer.h"
#include "verilated.h"
#include <cstdio>

static int run(unsigned mode) {
    Vm3_retire_pacer dut;
    auto edge = [&]() {
        dut.clk = 0; dut.eval();
        dut.clk = 1; dut.eval();
    };
    constexpr unsigned clocks = 6150, lines = 424;
    unsigned short_lines = 0;
    const unsigned budget = mode ? 2400 : 1600;
    dut.step15 = mode;
    unsigned total = 0, ticks = 0;
    dut.rst = 1;
    dut.retire = dut.halted = dut.next_vbl = 0;
    edge();
    if (dut.tb_tick || dut.line_tick) return 1;
    dut.rst = 0;
    for (unsigned frame = 0; frame < 5; frame++) {
        unsigned elapsed = 0, pp_steps = 0;
        for (unsigned y = 0; y < lines; y++) {
            // Line zero here begins with the interrupt on active line 383.
            dut.next_vbl = y == lines - 1;
            unsigned stall = 0;
            if (frame == 1 && (y == 0 || y == 280)) stall = 18000;
            if (frame == 2 && dut.next_vbl) stall = 20000;
            if (frame == 4 && y % 17 == 0) stall = 4200;
            unsigned steps = 0;
            const unsigned start = elapsed;
            do {
                dut.halted = frame == 4 && y % 7 == 0;
                dut.retire = !dut.halted && elapsed - start >= stall && (elapsed & 1);
                steps += dut.retire || dut.halted;
                edge();
                elapsed++;
                total++;
                ticks += dut.tb_tick;
                bool due = elapsed >= (y + 1) * clocks && steps >= budget;
                if (bool(dut.line_tick) != due || ticks != total * 11 / 100) {
                    std::fprintf(stderr, "FAIL frame=%u y=%u elapsed=%u steps=%u TB=%u tick=%u\n",
                                 frame, y, elapsed, steps, ticks, dut.line_tick);
                    return 1;
                }
            } while (!dut.line_tick);
            if (elapsed - start < clocks) short_lines++;
            if (y >= lines - 144) pp_steps += steps;
        }
        if (pp_steps < 144 * budget || (frame != 2 && elapsed != lines * clocks) ||
            (frame == 2 && elapsed <= lines * clocks)) {
            std::fprintf(stderr, "FAIL frame=%u clocks=%u pp_steps=%u\n", frame, elapsed, pp_steps);
            return 1;
        }
        if (frame == 0 && ticks != 286836) return 1;
        std::printf("  step1.%u frame %u clocks=%u pp_steps=%u cumulative_tb=%u\n",
                    mode * 5, frame, elapsed, pp_steps, ticks);
    }
    if (!short_lines) return 1;
    std::printf("  step1.%u recovery lines=%u\n", mode * 5, short_lines);
    return 0;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    if (run(0) || run(1)) return 1;
    std::printf("PASS: native deadlines\n");
    return 0;
}
