// SPDX-License-Identifier: GPL-3.0-or-later
// Check every channel and the timing of the checkerboard resolve stream.
#include "Vr3d_resolve.h"
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <vector>

constexpr int W = 496, H = 384;
struct Pixel {
    uint32_t rgba;
    bool marked;
};
using Image = std::vector<Pixel>;

static unsigned channel(uint32_t p, int c) { return (p >> (8 * c)) & 255; }

// The integer resolver rounds the three-way average using 171/512.
// The other counts are exact shifts with truncation.
static uint32_t resolve(const Image& image, int x, int y) {
    const Pixel center = image[y * W + x];
    std::array<Pixel, 4> nb{};
    unsigned n = 0, marked = 0;
    auto add = [&](int i) {
        nb[n++] = image[i];
        marked += image[i].marked;
    };
    if (x > 0) add(y * W + x - 1);
    if (x + 1 < W) add(y * W + x + 1);
    if (y > 0) add((y - 1) * W + x);
    if (y + 1 < H) add((y + 1) * W + x);
    if (!center.marked && marked < 2) return center.rgba;

    const unsigned count = marked ? marked : n;
    uint32_t avg = 0;
    for (int c = 0; c < 4; ++c) {
        unsigned sum = 0;
        for (unsigned j = 0; j < n; ++j)
            if (!marked || nb[j].marked) sum += channel(nb[j].rgba, c);
        unsigned value = count == 3 ? (171 * sum + 256) / 512 : sum / count;
        avg |= value << (8 * c);
    }
    const bool mix = center.marked && marked;
    const bool first = center.marked && (!marked || ((x ^ y) & 1));
    const uint32_t a = first ? center.rgba : avg;
    const uint32_t b = first ? avg : center.rgba;
    unsigned wa = channel(a, 0), wb = channel(b, 0);
    if (mix) {
        wb = (wb + 255 - wa) / 2;
        wa = 255 - wb;
    } else {
        wb = (wb * (255 - wa) + 127) / 255;
    }
    const unsigned alpha = wa + wb;
    uint32_t result = alpha;
    const unsigned reciprocal = alpha ? (65536 + alpha / 2) / alpha : 0;
    for (int c = 1; c < 4; ++c) {
        unsigned sum = channel(a, c) * wa + channel(b, c) * wb;
        unsigned value = mix ? (sum + 127) / 255 : (sum * reciprocal + 32768) / 65536;
        result |= value << (8 * c);
    }
    return result;
}

int main() {
    Vr3d_resolve dut;
    std::mt19937 rng(7616);
    Image image(W * H);
    struct Expected { bool valid; uint32_t value; };
    std::array<Expected, 5> pipe{};
    unsigned ticks = 0, checked = 0;

    auto tick = [&](bool rst, bool valid, int x, int y) {
        Pixel p = x < W && y < H ? image[y * W + x] : Pixel{0xdeadbeef, true};
        dut.rst = rst;
        dut.valid = valid;
        dut.x_in = x;
        dut.y_in = y;
        dut.pixel = (uint64_t(p.marked) << 32) | p.rgba;
        dut.clk = 0;
        dut.eval();
        dut.clk = 1;
        dut.eval();
        if (rst) pipe.fill({});
        auto& delayed = pipe[ticks++ % pipe.size()];
        if (delayed.valid != bool(dut.out_valid) ||
            (delayed.valid && delayed.value != dut.rgba)) {
            std::fprintf(stderr, "resolve cycle %u expected %d/%08x got %d/%08x\n",
                         ticks, delayed.valid, delayed.value, dut.out_valid, dut.rgba);
            std::exit(1);
        }
        checked += delayed.valid;
        delayed.valid = !rst && valid && x && y;
        if (delayed.valid) delayed.value = resolve(image, x - 1, y - 1);
    };

    tick(true, false, 0, 0);
    // Reset with valid samples in several pipeline stages.
    for (int y = 0; y < 2; ++y)
        for (int x = 0; x <= W; ++x) tick(false, true, x, y);
    tick(true, true, 0, 2);
    checked = 0;
    for (int pass = 0; pass < 6; ++pass) {
        for (int i = 0; i < W * H; ++i) {
            uint32_t rgba = rng();
            if (pass == 0 || pass == 3) rgba &= 0xffffff00u;
            if (pass == 4) rgba |= 0xffffff00u;
            const bool mark = pass == 0 ? false : pass == 1 ? true :
                              pass == 2 ? ((i % W + i / W) & 1) : bool(rng() & 1);
            image[i] = {rgba, mark};
        }
        for (int y = 0; y <= H; ++y) {
            for (int x = 0; x <= W; ++x) {
                if (pass >= 3 && !(rng() & 3)) tick(false, false, W, H);
                tick(false, true, x, y);
            }
        }
    }
    for (unsigned i = 0; i <= pipe.size(); ++i) tick(false, false, 0, 0);
    if (checked != 6 * W * H) return 1;
    std::printf("PASS: %u resolved pixels across copy, mix, over, gaps and reset\n", checked);
    dut.final();
}

