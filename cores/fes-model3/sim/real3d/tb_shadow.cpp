// SPDX-License-Identifier: GPL-3.0-or-later
// Compare all tag-only probes with complete tile numbers and a software LRU.
#include "Vr3d_shadow_tags.h"

#include <algorithm>
#include <array>
#include <cstdio>
#include <deque>
#include <initializer_list>
#include <random>

static unsigned pack(std::initializer_list<unsigned> bits) {
    unsigned v = 0;
    for (auto bit : bits) v = (v << 1) | bit;
    return v;
}

static std::array<unsigned, 8> indices(unsigned t) {
    unsigned x = t & 127, y = (t >> 7) & 63, p = t >> 13;
    unsigned a = ((y & 7) << 3) | (x & 7);
    auto X = [x](int i) { return (x >> i) & 1u; };
    auto Y = [y](int i) { return (y >> i) & 1u; };
    unsigned f = a ^ pack({X(3),X(4),X(5),Y(3),Y(4),Y(5)}) ^
                 pack({X(6),p,0,0,p,X(6)});
    unsigned u = pack({X(4)^Y(4),X(6)^Y(5)^X(3),Y(3)^X(4),
                       X(3)^Y(5)^p,X(5)^Y(4),X(6)^Y(3)});
    return {
        a ^ (X(3)<<5) ^ (p<<4) ^ (Y(5)<<3) ^ (x>>4),
        f,
        a ^ pack({X(3),X(4),X(5),X(6),p,Y(5)}),
        f ^ pack({X(4),X(5),X(6),Y(4),Y(5),0}),
        a ^ u,
        ((y & 7) << 4) ^ (x & 15) ^ pack({X(4),X(5),X(6),p,Y(3),Y(4),Y(5)}),
        (a & 31) ^ pack({X(3)^Y(5),X(4)^p,Y(2)^X(5),Y(3)^X(6),Y(4)^X(5)}),
        (a & 31) ^ ((Y(2)^X(3)) << 4) ^ (u & 15)
    };
}

int main() {
    Vr3d_shadow_tags q;
    std::array<std::array<std::deque<unsigned>,128>,8> tags;
    unsigned tick = 0, expected = 0, accepted = 0, errors = 0;
    auto step = [&](unsigned t, bool valid, bool reset = false) {
        q.clk = 0;
        q.reset = reset;
        q.accept = valid;
        q.tile = t;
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
            auto idx = indices(t);
            ++accepted;
            for (unsigned n = 0; n < tags.size(); ++n) {
                unsigned ways = n < 5 ? 2 : n == 5 ? 1 : 4;
                auto &set = tags[n].at(idx.at(n));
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
    std::printf("%s: eight LRU probes, %u ticks, %u accepted, %u errors\n",
                errors ? "FAIL" : "PASS",tick,accepted,errors);
    return errors ? 1 : 0;
}
