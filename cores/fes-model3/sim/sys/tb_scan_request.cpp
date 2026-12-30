// SPDX-License-Identifier: GPL-3.0-or-later
#include "Vm3_scan_request.h"
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <random>

// The external display can request a second scan before an upload
// releases the first. Backlog is bounded, even with no service.
int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    Vm3_scan_request d;
    unsigned outstanding = 0, cycles = 0;
    unsigned overflow = 0, grants = 0, simultaneous = 0;
    auto step = [&](bool reset, bool issue, bool ready) {
        d.clk = 0;
        d.rst = reset;
        d.frame_trig = issue;
        d.scan_start = ready && (issue || outstanding);
        d.eval();
        if (reset) {
            outstanding = 0;
        } else if (d.independent) {
            overflow += outstanding == 2 && issue && !d.scan_start;
            grants += d.scan_start;
            simultaneous += d.scan_start && issue;
            outstanding = std::min(2u, outstanding + unsigned(issue) - unsigned(d.scan_start));
        } else {
            outstanding = (outstanding || issue) && !d.scan_start;
        }
        d.clk = 1;
        d.eval();
        ++cycles;
        if (!!d.pending != (outstanding > 0)) {
            std::fprintf(stderr, "FAIL: cycle %u remaining %u pending %u\n",
                         cycles, outstanding, unsigned(d.pending));
            std::exit(1);
        }
    };
    std::mt19937 rng(60733);
    for (int ext = 0; ext < 2; ++ext) {
        d.independent = ext;
        step(true, false, false);
        step(false, true, false);
        step(false, true, false);
        step(false, false, true);
        step(false, false, true);
        for (int i = 0; i < 250000; ++i) {
            unsigned w = rng();
            step((w & 1023) == 0, (w & 0x3000) == 0, (w & 0xc000) == 0);
        }
        for (int i = 0; i < 3; ++i) step(false, false, true);
        if (outstanding) return 1;
    }
    if (overflow < 5000 || grants < 25000 || simultaneous < 5000) return 1;
    std::printf("PASS: %u clocks, %u starts, %u simultaneous, %u coalesced\n",
                cycles, grants, simultaneous, overflow);
    d.final();
}

