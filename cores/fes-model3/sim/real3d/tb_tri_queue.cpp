// SPDX-License-Identifier: GPL-3.0-or-later
// Compare every bit at the rasterizer with the original geometry stream.
// A posted write is deliberately invisible until its B response.
#include "Vr3d_tri_queue.h"
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <random>

using Beat = std::array<uint32_t, 8>;
using Record = std::array<uint32_t, 32>;
struct Write {
    uint32_t address;
    Beat words;
    bool current;
};

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    Vr3d_tri_queue q;
    std::mt19937 rng(706);
    std::deque<Record> expected;
    std::deque<Write> posted;
    static std::array<Beat, 32768> memory;
    static std::array<bool, 32768> valid;
    unsigned pushed = 0, popped = 0, step = 0, singles = 0, groups = 0, wraps = 0;
    unsigned rx = 0, remaining = 0, word = 0, spills = 0, full = 0;
    Record next{};
    bool offering = false;
    auto check = [&](bool ok, const char *why) {
        if (!ok) {
            std::fprintf(stderr, "FAIL: %s at cycle %u, pushed %u fetched %u\n",
                         why, step, pushed, popped);
            std::exit(1);
        }
    };
    auto tick = [&](bool reset, bool offer, bool consume, bool grant, bool ack, bool reply) {
        check(++step < 3000000, "queue did not drain");
        q.clk = 0;
        q.rst = reset;
        if (offer && !offering) {
            for (auto &v : next) v = rng();
            next[0] = pushed;
            next[4] &= 0x0fffffff; // four unused bits in the header
            offering = true;
        }
        for (int i = 0; i < 8; ++i) q.data_in[i] = next[word * 8 + i];
        q.push_valid = !reset && offering;
        q.tri_wr_pending = posted.size();
        q.tri_wr_grant = !reset && grant && posted.size() < 48;
        q.fetch = !reset && consume && q.available;
        if (reset) {
            expected.clear();
            remaining = pushed = popped = word = 0;
            offering = false;
            valid.fill(false);
            for (auto &w : posted) w.current = false;
        } else {
            check(q.tail == (pushed & 16383) && q.head == (popped & 16383), "pointer");
            if (q.tri_rd_req && !remaining) {
                rx = q.tri_rd_addr * 4;
                remaining = q.tri_rd_four ? 16 : 4;
                check(rx % remaining == 0, "unaligned burst");
                if (q.tri_rd_four) ++groups;
                else ++singles;
                for (unsigned j = rx; j < rx + remaining; ++j)
                    check(valid.at(j), "read issued before all writes committed");
            }
            if (remaining) {
                check(q.tri_rd_req, "withdrawn read");
                check(q.tri_rd_addr * 4u <= rx && rx + remaining == q.tri_rd_addr * 4u +
                      (q.tri_rd_four ? 16u : 4u), "read address changed");
            }
        }
        q.tri_rd_valid = reply && remaining;
        q.tri_rd_last = remaining == 1;
        for (int i = 0; i < 8; ++i) q.tri_rd_data[i] = memory[rx & 32767][i];
        q.eval();
        if (ack && !posted.empty()) {
            auto w = posted.front();
            posted.pop_front();
            memory.at(w.address) = w.words;
            valid.at(w.address) = w.current;
        }
        if (q.push_valid) check(q.push_word == word, "input beat");
        if (q.tri_wr_req && q.tri_wr_grant) {
            unsigned address = (pushed & 8191) * 4 + word;
            check(!valid.at(address) && q.tri_wr_addr == address, "live entry overwritten");
            Write w{address, {}, true};
            for (int i = 0; i < 8; ++i) {
                w.words[i] = q.tri_wr_data[i];
                check(w.words[i] == next[8 * word + i], "write lane");
            }
            posted.push_back(w);
            if (word == 3) ++spills;
            check(q.push_ready, "grant without acceptance");
        }
        if (q.tri_rd_valid) {
            valid.at(rx++) = false;
            --remaining;
        }
        const bool fetch = q.fetch;
        if (fetch) check(!expected.empty(), "empty read");
        if (q.push_valid && q.push_ready) {
            word = (word + 1) & 3;
            if (!word) {
                // Assemble the rasterizer's packed triangle independently,
                // copying every bit including the three split LOD fields.
                Record packed{};
                for (unsigned bit = 0; bit < 1020; ++bit) {
                    unsigned src = bit;
                    if (bit >= 156) {
                        unsigned vertex = 2 - (bit - 156) / 288;
                        unsigned pos = (bit - 156) % 288;
                        src = pos < 32 ? 224 - 32 * vertex + pos :
                                         256 * (1 + vertex) + pos - 32;
                    }
                    packed[bit / 32] |= ((next[src / 32] >> (src % 32)) & 1u) << (bit % 32);
                }
                expected.push_back(packed);
                offering = false;
                if (!(++pushed & 16383)) ++wraps;
            }
        }
        q.clk = 1;
        q.eval();
        if (fetch) {
            for (int i = 0; i < 32; ++i)
                check(q.data_out[i] == expected.front()[i], "triangle order or data");
            expected.pop_front();
            ++popped;
        }
        check(expected.size() <= 8704, "capacity");
        if (expected.size() == 8704) ++full;
    };
    auto drain = [&]() {
        while (offering || !expected.empty() || !posted.empty() || remaining)
            tick(false, false, (rng() & 3) != 0, true, true, (rng() & 3) != 0);
        check(!q.available && !q.tri_rd_req && q.head == q.tail, "idle after drain");
    };
    tick(true, false, false, false, false, false);
    // A local write must not become visible before its final word.
    for (unsigned j = 0; j < 3; ++j) {
        tick(false, true, true, true, true, true);
        check(!q.available && !pushed && offering, "partial local write");
    }
    tick(true, false, false, false, false, false);
    // A long spill behind a slowly consumed front should refill in
    // aligned bursts, even when only one local slot opens at a time.
    while (pushed < 1536) tick(false, true, false, true, true, true);
    for (unsigned i = 0; i < 1536; ++i)
        for (unsigned j = 0; j < 32; ++j)
            tick(false, false, j == 0, true, true, true);
    check(popped == 1536 && groups == 256 && !singles, "refill burst count");
    drain();
    tick(true, false, false, false, false, false);
    for (unsigned n : {1u, 511u, 512u, 513u, 517u, 8704u}) {
        for (unsigned i = 0; i < n; ++i)
            do tick(false, true, false, rng() & 1, rng() % 3 == 0, true); while (offering);
        if (n == 8704) {
            for (int j = 0; j < 80; ++j) tick(false, true, false, true, true, true);
            check(offering && expected.size() == 8704, "producer did not stall at capacity");
        }
        drain();
    }
    // A guest reset can interrupt a spill, even with old writes still
    // pending. No part of it may reach the next guest.
    while (expected.size() < 512) tick(false, true, false, true, false, true);
    for (unsigned i = 0; i < 3; ++i) tick(false, true, false, true, false, true);
    check(word == 3, "missing partial write");
    tick(true, false, false, false, false, false);
    // Abandon an incomplete refill after each possible partial word
    // count. A stale high part must never reach the next guest.
    for (unsigned cut = 1; cut <= 3; ++cut) {
        while (pushed < 516) tick(false, true, false, true, true, false);
        while (!remaining) tick(false, false, true, true, true, false);
        for (unsigned j = 0; j < cut; ++j)
            tick(false, false, true, true, true, true);
        check((rx & 3) == cut, "missing partial refill");
        tick(true, false, false, false, false, false);
        while (pushed < 517) tick(false, true, false, true, true, true);
        drain();
        tick(true, false, false, false, false, false);
    }
    for (unsigned j = 0; j < 8; ++j) {
        for (int i = 0; i < 55000; ++i)
            tick(false, (rng() & 7) != 0, rng() % 17 == 0, rng() & 1, rng() % 3 == 0, rng() & 1);
        drain();
    }
    check(wraps >= 2 && spills > 20000 && full && singles && groups, "coverage");
    std::printf("PASS: triangle queue (%u cycles, %u spills, %u wraps, %u singles, %u groups)\n",
                step, spills, wraps, singles, groups);
    return 0;
}
