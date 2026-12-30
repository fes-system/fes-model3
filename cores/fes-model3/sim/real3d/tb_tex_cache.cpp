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
    return uint16_t(tile * 859u + (x & 15u) * 239u + (y & 15u) * 521u + 17u);
}

struct Cache {
    Vr3d_tex_cache dut;
    std::deque<Tap> pending;
    unsigned cycles = 0, responses = 0, overlap = 0;

    // Independent two-way LRU in acceptance order. Entries hold
    // complete tile addresses plus one, with zero denoting empty.
    struct Set { unsigned hot = 0, cold = 0; };
    Set sets[64];
    std::deque<unsigned> misses;
    unsigned expected = 0;

    void record(unsigned tile) {
        const unsigned x = tile & 127, y = tile >> 7;
        unsigned set = (x & 7) ^ (x >> 4) ^ ((y & 7) << 3) ^
                       ((y >> 5) << 3) ^ ((x & 8) << 2);
        auto& line = sets[set];
        if (line.hot == tile + 1) return;
        if (line.cold != tile + 1) {
            ++expected;
            misses.push_back(tile);
        }
        line.cold = line.hot;
        line.hot = tile + 1;
    }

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
        if (dut.mem_req) {
            check(!misses.empty() && misses.front() == dut.mem_addr, "fill order");
            if (dut.mem_next & 0x4000)
                check(misses.size() > 1 && misses[1] == (dut.mem_next & 0x3fff), "hint order");
        }
        if (row == 15) misses.pop_front();
        if (sent) {
            record(tap->tile);
            pending.push_back(*tap);
        }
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
        if (!dut.rst && !dut.flush && pending.empty())
            check(misses.empty() && dut.dbg_misses == expected, "drained miss count");
        return sent;
    }

    void reset(bool flush) {
        dut.flush = flush;
        dut.rst = !flush;
        pending.clear();
        tick();
        for (auto& set : sets) set = {};
        misses.clear();
        expected = 0;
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

    // The second miss reserves a way while tile zero fills. A hit
    // to the reserved way and a third miss can both enter behind it.
    // The hint must identify the second miss until the first commits.
    for (unsigned cancel : {0u, 1u, 2u}) {
        Cache d;
        d.reset(false);
        d.send({0, 0, 0});
        d.send({1, 7, 0});
        const Tap repeat{1, 8, 0}, third{2, 15, 15};
        d.check(d.tick(&repeat), "second miss stalled lookup");
        d.check(d.tick(&third), "pending hit stalled lookup");
        for (int row = 0; row < 15; ++row) {
            d.check(d.dut.mem_addr == 0 && d.dut.mem_next == 0x4001, "pending hint");
            d.tick(nullptr, row);
        }
        d.check(d.responses == 1, "read pending data");
        if (cancel) {
            d.reset(cancel == 1);
            d.send(repeat);
            d.tick();
            d.check(d.dut.mem_req && d.dut.mem_addr == 1, "stale reservation");
            for (int row = 0; row < 16; ++row) d.tick(nullptr, row);
            d.gap();
            d.check(d.responses == 2, "response after pending cancellation");
        } else {
            d.tick(nullptr, 15);
            d.check(d.dut.mem_addr == 1 && d.dut.mem_next == 0x4002, "lost third miss");
            for (int row = 0; row < 16; ++row) d.tick(nullptr, row);
            d.check(d.responses == 3 && d.dut.mem_addr == 2, "pending replies");
            for (int row = 0; row < 16; ++row) d.tick(nullptr, row);
            d.gap();
            d.check(d.responses == 4 && d.dut.dbg_hits == 1, "third miss drain");
        }
        d.dut.final();
    }

    // All three tiles map to set zero. Touch the other way after
    // consuming the first pair, then reserve the active way again.
    // Neither the old row mask nor its data belongs to the new tile.
    {
        Cache d;
        d.reset(false);
        d.send({0x11, 0, 0});
        d.tick();
        for (int row = 0; row < 16; ++row) d.tick(nullptr, row);
        d.gap();
        d.send({0, 2, 0});
        d.tick();
        d.tick(nullptr, 0);
        d.tick(nullptr, 1);
        d.send({0x11, 8, 8});
        d.send({0x22, 3, 0});
        d.gap();
        d.check(d.responses == 3 && d.dut.dbg_misses == 3, "same-way reservation");
        for (int row = 2; row < 16; ++row) d.tick(nullptr, row);
        d.gap();
        d.check(d.responses == 3 && d.dut.mem_addr == 0x22, "stale ready rows");
        for (int row = 0; row < 16; ++row) d.tick(nullptr, row);
        d.gap();
        d.check(d.responses == 4, "replacement response");
        d.dut.final();
    }

    // Tile 0x80 can reuse the reader group of tile zero even
    // while tile one remains in the queue, waiting for its rows.
    {
        Cache d;
        d.reset(false);
        d.send({0, 0, 15});
        d.send({1, 3, 6});
        d.send({0x80, 4, 0});
        for (int row = 0; row < 16; ++row) d.tick(nullptr, row);
        d.gap();
        d.check(d.responses == 1 && d.dut.dbg_misses == 3, "held an idle reader group");
        for (int i = 0; i < 2; ++i)
            for (int row = 0; row < 16; ++row) d.tick(nullptr, row);
        d.gap();
        d.check(d.responses == 3, "reader group reuse");
        d.dut.final();
    }

    // Two resident tiles, both row banks, every column boundary,
    // including wrap on both axes. Hits must remain back-to-back.
    {
        Cache d;
        d.reset(false);
        for (unsigned tile : {0u, 57u}) {
            d.send({tile, 0, 0});
            d.tick();
            for (int row = 0; row < 16; ++row) d.tick(nullptr, row);
            d.gap();
        }
        for (unsigned x = 0; x < 16; ++x)
            for (unsigned y = 0; y < 16; ++y)
                for (unsigned tile : {0u, 57u}) {
                    const Tap sample{tile, x, y};
                    d.check(d.tick(&sample), "resident pair stalled");
                }
        d.gap();
        d.check(d.responses == 514 && d.dut.dbg_hits == 512, "resident pair count");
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
