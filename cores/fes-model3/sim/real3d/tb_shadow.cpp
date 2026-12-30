// SPDX-License-Identifier: GPL-3.0-or-later
// Compare all tag-only probes with complete tile numbers and a software LRU.
#include "Vr3d_shadow_tags.h"

#include <algorithm>
#include <array>
#include <cstdio>
#include <deque>
#include <initializer_list>
#include <random>

int main() {
    Vr3d_shadow_tags q;
    std::array<std::array<std::deque<unsigned>,64>,7> tags;
    unsigned tick = 0, expected = 0, accepted = 0, errors = 0;
    auto step = [&](unsigned t, bool valid, bool reset = false) {
        q.clk = 0;
        q.reset = reset;
        q.accept = valid;
        q.tile = t;
        unsigned row = ((tick*1039) ^ (t>>3)) & 15;
        bool pair = row!=15 && (tick%3 != 1);
        q.row = row;
        q.pair_rows = pair;
        q.eval();
        q.clk = 1;
        q.eval();
        if (q.miss != (reset ? 0u : expected) && errors++ < 10)
            std::fprintf(stderr,"tick %u expected %02x got %02x\n",tick,expected,q.miss);
        ++tick;
        expected = 0;
        if (reset) {
            for (auto &probe : tags) for (auto &set : probe) set.clear();
        } else if (valid) {
            unsigned x = t&127, y = (t>>7)&63, page = t>>13;
            unsigned idx = (((y&7)<<3) + (x&7)) ^ ((x&8)<<2) ^ (page<<4) ^ ((y>>5)<<3) ^ (x>>4);
            ++accepted;
            for (unsigned n = 0; n < tags.size(); ++n) {
                unsigned base = n == 0 ? 0 : n < 3 ? 1 : 3;
                unsigned span = n == 0 ? 16 : n < 3 ? 8 : 4;
                if (base+row/span!=n && base+(row+pair)/span!=n) continue;
                unsigned ways = 2;
                auto &set = tags[n].at(idx);
                auto it = std::find(set.begin(),set.end(),t);
                if (it == set.end()) expected |= 1u << n;
                else set.erase(it);
                set.push_front(t);
                if (set.size() > ways) set.pop_back();
            }
        }
    };
    auto flush = [&]() {
        step(0,false,true);
        for (int n = 0; n < 64; ++n) step(0,false);
    };
    flush();
    for (unsigned t = 0; t < 16384; ++t) {
        step(t,true);
        step(t,true);
        step(t ^ 8,true);
        step(t,true);
        step(t ^ 128,true);
    }
    std::mt19937 rng(0x54321);
    for (int i = 0; i < 200000; ++i) {
        if (i % 8191 == 0) flush();
        unsigned t = (rng() & 16383u) >> ((i / 1001) % 12);
        if (i & 1024) t = ((t & 63) << 7) | (t >> 6);
        if (i & 2048) t ^= 0x2100u;
        step(t,(rng() & 7) != 0);
    }
    step(0,false);
    q.final();
    std::printf("%s: seven sector LRU probes, %u ticks, %u accepted, %u errors\n",
                errors ? "FAIL" : "PASS",tick,accepted,errors);
    return errors ? 1 : 0;
}
