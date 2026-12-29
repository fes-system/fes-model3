// SPDX-License-Identifier: GPL-3.0-or-later
// Check every machine and PowerPC edge with the DE25 PLL ratio.
#include "Vm3_timing.h"
#include "verilated.h"
#include <cstdio>

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    Vm3_timing dut;
    constexpr unsigned clocks = 4100, lines = 424;
    unsigned machine = 0, cpu = 0, ticks = 0, rows = 0;
    auto edge = [&](bool m, bool p) {
        dut.clk = 0; dut.ppc_clk = 0; dut.eval();
        dut.clk = m; dut.ppc_clk = p; dut.eval();
        if (m) {
            machine = dut.rst ? 0 : machine + 1;
            const bool due = machine && machine % clocks == 0;
            if (bool(dut.line_tick) != due) return false;
            if (dut.rst) rows = 0;
            else rows += dut.line_tick;
        }
        if (p) {
            cpu = dut.ppc_rst ? 0 : cpu + 1;
            ticks = dut.ppc_rst ? 0 : ticks + dut.tb_tick;
            if (ticks != cpu * 11 / 100) return false;
        }
        return true;
    };
    auto period = [&]() {
        return edge(true, true) && edge(false, true) &&
               edge(true, false) && edge(false, true);
    };
    dut.rst = dut.ppc_rst = 1;
    if (!period()) return 1;
    // The bridge releases PPC reset separately. Neither reset can
    // change the phase of a running timer in the opposite domain.
    dut.rst = 0;
    for (unsigned i = 0; i < 17; ++i) if (!period()) return 1;
    dut.ppc_rst = 0;
    for (unsigned i = 0; i < 2101; ++i) if (!period()) return 1;
    dut.rst = 1;
    for (unsigned i = 0; i < 8; ++i) if (!period()) return 1;
    dut.ppc_rst = 1;
    if (!period()) return 1;
    dut.rst = dut.ppc_rst = 0;
    for (unsigned frame = 1; frame <= 4; ++frame) {
        for (unsigned i = 0; i < lines * clocks / 2; ++i) {
            if (!period()) {
                std::fprintf(stderr, "timing mismatch at machine %u, CPU %u, ticks %u\n",
                             machine, cpu, ticks);
                return 1;
            }
        }
        if (rows != frame * lines || ticks != frame * 286836) return 1;
    }
    std::printf("PASS: DE25 raster (%u lines, %u machine clocks, %u timebase ticks)\n",
                rows, machine, ticks);
    return 0;
}
