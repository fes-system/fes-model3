// SPDX-License-Identifier: GPL-3.0-or-later
// Compare with the serial renderer, including per-square Q12 rounding.
#include "Vr3d_specular_lobe.h"
#include "verilated.h"
#include <algorithm>
#include <cstdio>

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    Vr3d_specular_lobe dut;
    unsigned expected = 0, checks = 0;
    for (int shade = -8192; shade < 8192; ++shade) {
        for (unsigned power = 0; power != 4; ++power) {
            for (unsigned hold = 0; hold != 2; ++hold) {
                dut.clk = 0;
                dut.enable = !hold;
                dut.shade = (hold ? ~shade : shade) & 0x3fff;
                dut.shininess = hold ? power ^ 3 : power;
                dut.eval();
                dut.clk = 1;
                dut.eval();
                if (!hold) {
                    expected = std::clamp(shade, 0, 4096);
                    for (unsigned j = 0; j < power + 3; ++j)
                        expected = (expected * expected + 2048) / 4096;
                }
                if (dut.lobe != expected) {
                    std::fprintf(stderr, "shade=%d shininess=%u hold=%u got=%u expected=%u\n",
                                 shade, power, hold, unsigned(dut.lobe), expected);
                    return 1;
                }
                ++checks;
            }
        }
    }
    std::printf("PASS: specular Q12 powers and held samples (%u checks)\n", checks);
    return 0;
}
