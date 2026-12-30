// SPDX-License-Identifier: GPL-3.0-or-later
// One guest field can replace a live image across the next blank.
#include "Vm3_tile_update.h"
#include <cstdio>
#include <cstdlib>

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    Vm3_tile_update d;
    unsigned cycles = 0;
    bool armed = false, previous = false;
    auto tick = [&](bool active, bool vb, bool draw, bool write, unsigned addr, bool wait) {
        d.active = active;
        d.blank_start = vb;
        d.draw = draw;
        d.write_req = write;
        d.addr = addr;
        d.clk = 0;
        d.eval();
        bool uploading = armed && write && active && addr < 0x3d800;
        if (!!d.wait_for_draw != (previous || uploading)) {
            std::fprintf(stderr, "FAIL: start accepted during upload or held at cycle %u\n", cycles);
            std::exit(1);
        }
        armed = !d.rst && (draw || (!vb && armed));
        previous = wait;
        d.clk = 1;
        d.eval();
        ++cycles;
        if (!!d.wait_for_draw != wait) {
            std::fprintf(stderr, "FAIL: cycle %u addr=%x expected wait=%d\n", cycles, addr, wait);
            std::exit(1);
        }
    };
    d.scan_start = d.scan_done = 0;
    d.rst = 1;
    tick(0, 0, 0, 0, 0, 0);
    d.rst = 0;
    // Visit every word, including the first scroll word and last pattern.
    for (unsigned a = 0; a < (1u << 18); ++a) {
        tick(0, 0, 1, 0, 0, 0);
        tick(1, 0, 0, 1, a, a < 0x3d800);
        tick(0, 1, 0, 0, a, a < 0x3d800);
        tick(0, 0, 1, 0, 0, 0);
        tick(1, 0, 0, 0, a, 0);
        tick(0, 1, 0, 0, a, 0);
    }
    for (int release = 0; release < 3; ++release) {
        tick(0, 0, 1, 0, 0, 0);
        for (int i = 0; i < 8192; ++i) tick(1, 0, 0, 1, i, 1);
        tick(0, 1, 0, 0, 0, 1);
        tick(0, 0, 0, 1, 0x3efff, 1);
        for (int i = 0; i < 8192; ++i) tick(1, 0, 0, 1, i + 8192, 1);
        d.rst = release == 2;
        tick(release == 0, release == 1, release == 0, 0, 0, 0);
        d.rst = 0;
        tick(0, 1, 0, 0, 0, 0);
        // No draw source, no held field, even when streaming patterns.
        for (int i = 0; i < 4; ++i) {
            tick(0, 0, 0, 1, i, 0);
            tick(1, 0, 0, 1, i, 0);
            tick(0, 1, 0, 0, 0, 0);
        }
    }
    tick(0, 0, 1, 0, 0, 0);
    tick(1, 0, 0, 1, 0, 1);
    tick(0, 1, 1, 0, 0, 0);
    tick(0, 0, 0, 1, 0, 0);
    tick(0, 1, 0, 0, 0, 0);
    // A repeat may start between the first and last pattern stores.
    // Close the window on the first request, including a stalled write.
    tick(0, 0, 1, 0, 0, 0);
    tick(0, 0, 0, 1, 0, 0);
    tick(1, 0, 0, 1, 0x3d800, 0);
    tick(1, 0, 0, 0, 0, 0);
    for (int i = 0; i < 21; ++i) tick(1, 0, 0, 1, 0x3d7ff, 1);
    tick(1, 0, 0, 0, 0, 1);
    tick(1, 1, 0, 0, 0, 1);
    tick(1, 0, 0, 1, 0, 1);
    tick(1, 1, 0, 1, 0, 0);
    tick(0, 0, 1, 0, 0, 0);
    tick(1, 1, 0, 1, 0, 1);
    tick(1, 0, 1, 0, 0, 0);
    // Let the same store straddle blank and the end of a previous scan.
    // The scan stays readable and a stalled store keeps its address.
    for (unsigned a = 0; a < (1u << 18); ++a) {
        bool pattern = a < 0x3d800;
        tick(0, 0, 1, 0, 0, 0);
        d.scan_start = 1;
        tick(1, 0, 0, 0, 0, 0);
        d.scan_start = 0;
        tick(1, 0, 0, 0, a, 0);
        if (d.wait_for_scan) return 1;
        tick(1, 0, 0, 1, a, pattern);
        if (!!d.wait_for_scan != pattern) return 1;
        tick(1, 1, 0, 1, a, pattern);
        if (!!d.wait_for_scan != pattern) return 1;
        tick(0, 0, 0, 1, a, pattern);
        if (!!d.wait_for_scan != pattern) return 1;
        d.scan_done = 1;
        tick(0, 0, 0, 1, a, pattern);
        if (d.wait_for_scan) return 1;
        d.scan_done = 0;
        tick(0, 1, 0, 0, 0, 0);
    }
    d.scan_start = 1;
    tick(1, 0, 0, 0, 0, 0);
    d.scan_start = 0;
    tick(1, 0, 0, 1, 0, 0);
    if (d.wait_for_scan) return 1;
    d.rst = 1;
    tick(0, 0, 0, 0, 0, 0);
    d.rst = 0;
    tick(0, 0, 1, 0, 0, 0);
    tick(1, 0, 0, 1, 0, 1);
    if (d.wait_for_scan) return 1;
    std::printf("PASS: Tilegen upload across blank (%u clocks)\n", cycles);
    d.final();
}
