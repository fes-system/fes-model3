// SPDX-License-Identifier: GPL-3.0-or-later
// Focused Verilator testbench for m3_audio_resampler (44.1 kHz -> 48 kHz linear).
#include "Vm3_audio_resampler.h"
#include "verilated.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>

static void check(bool cond, const char* msg) {
    if (!cond) {
        std::fprintf(stderr, "FAIL: %s\n", msg);
        std::exit(1);
    }
}

static void tick(Vm3_audio_resampler& dut) {
    dut.clk = 0;
    dut.eval();
    dut.clk = 1;
    dut.eval();
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Vm3_audio_resampler dut;

    // Reset
    dut.rst = 1;
    dut.mute = 0;
    dut.in_valid = 0;
    dut.in_left = 0;
    dut.in_right = 0;
    for (int i = 0; i < 4; i++) tick(dut);
    check(dut.out_left == 0 && dut.out_right == 0, "reset zeros output");
    dut.rst = 0;

    // Feed linear stereo ramp (L ascending, R descending) at default PERIOD_CYCLES=2268
    // Verify monotonic interpolation & midpoint accuracy & continuity across updates
    int16_t prev_l = 0, prev_r = 0;
    int16_t mid_l = 0, mid_r = 0;
    const int kPeriod = 2268;
    for (int s = 0; s < 5; s++) {
        int16_t in_l = int16_t(s * 8000);
        int16_t in_r = int16_t(-s * 6000);
        dut.in_left = in_l;
        dut.in_right = in_r;
        dut.in_valid = 1;
        tick(dut);
        dut.in_valid = 0;
        for (int c = 1; c < kPeriod; c++) {
            tick(dut);
            if (s >= 2) {
                int16_t ol = int16_t(dut.out_left);
                int16_t or_ = int16_t(dut.out_right);
                check(ol >= prev_l, "L ramp must be non-decreasing");
                check(or_ <= prev_r, "R ramp must be non-increasing");
                prev_l = ol;
                prev_r = or_;
                if (s == 2 && c == kPeriod / 2) {
                    mid_l = ol;
                    mid_r = or_;
                }
            } else {
                prev_l = int16_t(dut.out_left);
                prev_r = int16_t(dut.out_right);
            }
        }
        if (s == 2) {
            // Between 8000 and 16000 -> midpoint near 12000; R between -6000 and -12000 -> -9000
            check(std::abs(int(mid_l) - 12000) <= 128, "L midpoint linear interpolation within tolerance");
            check(std::abs(int(mid_r) - (-9000)) <= 128, "R midpoint linear interpolation within tolerance");
        }
    }

    // Full-scale swing clamping check (-32768 -> +32767)
    dut.in_left = -32768;
    dut.in_right = 32767;
    dut.in_valid = 1;
    tick(dut);
    dut.in_valid = 0;
    for (int c = 0; c < kPeriod; c++) tick(dut);
    dut.in_left = 32767;
    dut.in_right = -32768;
    dut.in_valid = 1;
    tick(dut);
    dut.in_valid = 0;
    for (int c = 0; c < kPeriod; c++) {
        tick(dut);
        int16_t ol = int16_t(dut.out_left);
        int16_t or_ = int16_t(dut.out_right);
        check(ol >= -32768 && ol <= 32767, "L within int16");
        check(or_ >= -32768 && or_ <= 32767, "R within int16");
    }
    check(int16_t(dut.out_left) > 32000 && int16_t(dut.out_right) < -32000, "full-scale tracking without wrap");

    // Mute check
    dut.mute = 1;
    tick(dut);
    check(dut.out_left == 0 && dut.out_right == 0, "mute immediately zeros output");

    std::printf("PASS: m3_audio_resampler (mid=%d/%d end=%d/%d)\n", mid_l, mid_r, int16_t(dut.out_left), int16_t(dut.out_right));
    return 0;
}
