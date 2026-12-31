// SPDX-License-Identifier: GPL-3.0-or-later
// Ordered 2x2 cache taps, including holes in a refill and wraps on both axes.
#include "Vr3d_tex_cache.h"
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <random>

struct Tap {
    unsigned tile, x, y;
};

static uint16_t texel(unsigned tile, unsigned x, unsigned y) {
    // Vary bit 15 independently from the low bits and between neighbours.
    const auto value = tile * 859u + (x & 15u) * 239u + (y & 15u) * 521u + 17u;
    return uint16_t(value ^ (((x ^ y) & 1u) << 15));
}

struct Cache {
    Vr3d_tex_cache dut;
    std::deque<Tap> pending;
    unsigned cycles = 0, responses = 0, overlap = 0;

    void check(bool ok, const char* message) {
        if (ok) return;
        std::fprintf(stderr, "FAIL: %s after %u responses at cycle %u\n", message, responses, cycles);
        std::exit(1);
    }

    bool tick(const Tap* tap = nullptr, int row = -1) {
        check(++cycles < 1000000, "cache timeout");
        dut.req_valid = tap != nullptr;
        if (tap) {
            dut.req_page = tap->tile >> 13;
            dut.req_x = ((tap->tile & 127) << 4) + tap->x;
            dut.req_y = (((tap->tile >> 7) & 63) << 4) + tap->y;
        }
        dut.mem_ack = row >= 0;
        if (row >= 0) {
            check(dut.mem_req, "refill ended early");
            dut.mem_row = row;
            for (unsigned n = 0; n < 8; ++n)
                dut.mem_rdata[n] = uint32_t(texel(dut.mem_addr, n*2, row)) |
                                  (uint32_t(texel(dut.mem_addr, n*2+1, row)) << 16);
        }
        dut.clk = 0;
        dut.eval();
        const bool sent = tap && !dut.busy;
        if (sent) pending.push_back(*tap);
        dut.clk = 1;
        dut.eval();
        if (dut.resp_valid) {
            check(!pending.empty(), "unrequested response");
            const auto t = pending.front();
            check(dut.resp_texel  == texel(t.tile, t.x,   t.y) &&
                  dut.resp_texel1 == texel(t.tile, t.x+1, t.y) &&
                  dut.resp_texel2 == texel(t.tile, t.x,   t.y+1) &&
                  dut.resp_texel3 == texel(t.tile, t.x+1, t.y+1), "tap order or data");
            pending.pop_front();
            ++responses;
            if (dut.mem_req) ++overlap;
        }
        check(!pending.empty() || !dut.mem_req, "finished before fill commit");
        return sent;
    }

    void reset(bool flush) {
        dut.flush = flush;
        dut.rst = !flush;
        pending.clear();
        tick();
        dut.flush = dut.rst = 0;
        while (dut.busy) tick();
        check(!dut.mem_req && !dut.dbg_hits && !dut.dbg_misses, "reset state");
    }

    void send(Tap t) { while (!tick(&t)) {} }
    void gap() { for (int i = 0; i < 6; ++i) tick(); }
};

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Cache c;
    c.reset(false);
    c.send({0x3fff, 15, 2});
    c.send({0x3fff, 3,  1});
    c.send({0x3fff, 2,  2});
    c.tick(nullptr, 2);
    c.gap();
    c.check(c.responses == 0, "second row missing");
    c.tick(nullptr, 3);
    c.gap();
    c.check(c.responses == 1, "available pair must pass during refill");
    c.tick(nullptr, 1);
    c.gap();
    c.check(c.responses == 2, "hold only the last tap");
    c.tick(nullptr, 0);
    for (int i = 4; i < 16; ++i) c.tick(nullptr, i);
    c.gap();
    c.check(c.responses == 3 && c.dut.dbg_misses == 1 && c.dut.dbg_hits == 2, "refill counts");

    // Cancel with an early read in the pipeline. No late word may escape.
    for (bool flush : {true, false}) {
        c.send({0x1234, 7, 0});
        c.send({0x1234, 8, 0});
        c.tick(nullptr, 0);
        c.tick(nullptr, 1);
        c.tick();
        c.reset(flush);
        c.gap();
        c.check(c.responses == 3, "response after cancellation");
    }

    // A held miss can start at commit, including the other way
    // of the same set (0x11). A different set in the same reader
    // group (0x80) still has to wait for the pending read.
    for (unsigned next : {1u, 0x82u, 0x2001u, 0x11u, 0x80u}) {
        Cache d;
        d.reset(false);
        d.send({0, 15, 15});
        d.send({next, 7, 0});
        for (int r = 0; r < 16; ++r) {
            d.check(d.dut.mem_req && d.dut.mem_addr == 0 &&
                    d.dut.mem_next == (0x4000 | next), "held miss or hint");
            d.tick(nullptr, r);
        }
        if (next == 0x80u) {
            d.check(!d.dut.mem_req && d.dut.dbg_misses == 1, "overwrote a reader group");
            d.tick();
            d.tick();
        }
        d.check(d.dut.mem_req && d.dut.mem_addr == next && d.dut.dbg_misses == 2,
                "late second fill");
        for (int r = 0; r < 16; ++r) d.tick(nullptr, r);
        d.gap();
        d.check(d.responses == 2 && !d.dut.mem_req, "overlap responses");
        d.send({0, 4, 14});
        d.send({next, 13, 15});
        d.gap();
        d.check(d.responses == 4 && d.dut.dbg_hits == 2, "committed tags");
        d.dut.final();
    }

    // Exercise every column pair on both row parities, including wrap
    // at 15. Once resident the cache must sustain one request per clock.
    {
        Cache d;
        d.reset(false);
        d.send({0x1357, 0, 0});
        while (!d.dut.mem_req) d.tick();
        for (int r = 0; r < 16; ++r) d.tick(nullptr, r);
        d.gap();
        for (unsigned y = 0; y < 16; ++y) {
            for (unsigned x = 0; x < 16; ++x) {
                Tap tap{0x1357, x, y};
                d.check(d.tick(&tap), "stall on resident pair");
            }
        }
        d.gap();
        d.check(d.responses == 257 && d.dut.dbg_hits == 256 && d.dut.dbg_misses == 1,
                "resident tile sweep");
        d.dut.final();
    }

    // Repeated rows, adjacent tiles, distant pages and rapid replacement.
    std::mt19937 gen(76543);
    unsigned sent = 0, row = 0;
    Tap next{0, 0, 0};
    while (sent < 32768 || !c.pending.empty()) {
        int beat = -1;
        if (c.dut.mem_req && (gen() % 3)) {
            beat = int(row);
            row = (row+1) % 16;
        }
        if (c.tick(sent < 32768 ? &next : nullptr, beat)) {
            ++sent;
            if ((sent & 7) == 0) next.tile = unsigned(gen() & 16383);
            else if ((sent & 7) == 5) next.tile ^= 8193;
            next.x = unsigned(gen() & 15);
            next.y = unsigned(gen() & 15);
        }
    }
    c.check(row == 0 && c.responses == 32771 && c.dut.dbg_hits + c.dut.dbg_misses == sent,
            "undrained stream");
    std::printf("PASS: %u ordered texture taps, %u during fills, %u cycles\n",
                c.responses, c.overlap, c.cycles);
    c.dut.final();
}
