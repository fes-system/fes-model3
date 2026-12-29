// SPDX-License-Identifier: GPL-3.0-or-later
// Concurrent lookups and coherent, posted, write-through stores.
#include "Vppc603e_dcache.h"
#include <cstdint>
#include <initializer_list>
#include <cstdio>
#include <cstdlib>

static void check(bool ok, const char* message) {
    if (!ok) {
        std::fprintf(stderr, "FAIL dcache: %s\n", message);
        std::exit(1);
    }
}

int main() {
    Vppc603e_dcache d;
    d.rst = d.dce = 1;
    d.dlock = d.flash_inv = d.ci_en = d.snoop_inv_en = 0;
    d.cpu_req = d.cpu_we = d.probe = d.post_ok = 0;
    d.cpu_cmo = d.cpu_wimg = d.mem_ack = 0;
    d.cpu_be = 0xff;
    auto tick = [&]() {
        d.clk = 1;
        d.eval();
        d.clk = 0;
        d.eval();
    };
    tick();
    d.rst = 0;
    for (int c = 0; c < 128; ++c) tick();

    constexpr uint32_t a = 0x12c0, b = 0x1320;
    constexpr uint64_t data = 0x0123456789abcdefULL;
    constexpr uint64_t word = 0xa455aa5566118800ULL;
    auto request = [&](uint32_t addr, bool write = false) {
        d.cpu_paddr = d.cpu_vaddr = addr >> 3;
        d.cpu_we = d.post_ok = write;
        d.cpu_req = 1;
        d.cpu_wdata = word;
        d.cpu_be = write ? 0x81 : 0xff;
        d.eval();
    };
    auto probe = [&](uint32_t addr) {
        d.cpu_req = d.cpu_we = d.post_ok = 0;
        d.probe = 1;
        d.probe_index = (addr >> 3) & 511;
        tick();
        d.probe = 0;
    };
    auto fill = [&](uint32_t addr, uint64_t value, bool follow = false, bool snoop = false) {
        const unsigned beat = (addr >> 3) & 3;
        const unsigned base = (addr >> 3) & ~3u;
        request(addr);
        for (int i = 0; i < 16 && !d.mem_req; ++i) {
            check(!d.cpu_ack, "early ack without fill data");
            tick();
        }
        for (unsigned step = 0; step < 4; ++step) {
            const unsigned n = (step + beat) & 3;
            d.mem_ack = 0;
            d.eval();
            for (int gap = 0; gap < 3; ++gap) {
                check(d.port_class == 1 && d.mem_req && !d.mem_we && d.mem_fill && d.mem_addr == base + n,
                      "bad fill address");
                check(!d.cpu_ack, "early ack during fill stall");
                tick();
            }
            d.snoop_inv_set = (addr >> 5) & 127;
            d.snoop_inv_en = snoop && step == 2;
            d.mem_ack = 1;
            d.mem_rdata = value + n;
            d.eval();
            bool match = n == beat || (follow && n == (beat ^ 1));
            check(bool(d.cpu_ack) == match, "wrong streaming beat ack");
            if (match) check(d.cpu_rdata == value + n, "bad streaming word");
            tick();
            d.mem_ack = d.snoop_inv_en = 0;
            if (match) d.cpu_req = 0;
            if (n == beat && follow) request(addr ^ 8);
        }
        d.eval();
        check(!d.mem_req && !d.cpu_ack, "repeated critical word");
        if (follow) {
            request(addr ^ 8);  // revisit the now-installed line
            tick();
            check(d.cpu_ack && d.cpu_rdata == value + (beat ^ 1), "lost following load");
            tick();
            d.cpu_req = 0;
        }
    };
    auto held = [&](uint32_t addr) {
        d.eval();
        check(d.port_class == 8 && d.store_pending && d.mem_req && d.mem_we && d.mem_addr == (addr >> 3) &&
              d.mem_be == 0x81 && d.mem_wdata == word, "posted payload changed");
    };
    auto store = [&](uint32_t addr) {
        request(addr, true);
        check(d.cpu_ack, "store not posted");
        tick();
        d.cpu_req = 0;
        held(addr);
    };
    for (unsigned beat = 0; beat < 4; ++beat)
        fill(0x1400 + 40 * beat, data + 4 * beat, true);
    probe(0x16b8);
    request(0x16b8);
    check(!d.cpu_ack && !d.mem_req, "speculative load started without a grant");
    tick();
    check(d.mem_req && d.mem_fill && d.mem_addr == (0x16b8 >> 3), "probed miss reread tags");
    fill(0x16b8, data, true);
    // A snoop received after the early response must defeat insertion.
    fill(0x1560, word, false, true);
    fill(0x1560, data, true);

    // A conflicting snoop during the response to a second load
    // must block the stream and cause a new demand fill.
    request(0x1C00);
    for (int i = 0; i < 10 && !d.mem_req; ++i) tick();
    for (unsigned w = 0; w < 4; ++w) {
        d.mem_ack = 1;
        d.mem_rdata = word + w;
        d.snoop_inv_en = w == 1;
        d.snoop_inv_set = (0x1C00 >> 5) & 127;
        d.eval();
        check(d.mem_req && d.mem_addr == (0x1C00 >> 3) + w && bool(d.cpu_ack) == !w,
              "early load ignored DMA snoop");
        tick();
        if (!w) request(0x1C08);
    }
    d.mem_ack = d.snoop_inv_en = 0;
    fill(0x1C08, data, true);

    // An immediately following load has no free probe cycle. Retry the
    // lookup alongside the post, checking both the updated word and an
    // alias in another way with the same set and beat.
    constexpr uint32_t storeLine = 0x1340, aliasLine = storeLine + 4096;
    fill(storeLine, data);
    fill(aliasLine, data + 7);
    for (unsigned i = 0; i < 3; ++i) {
        store(storeLine);
        request(i == 0 ? storeLine : i == 1 ? aliasLine : storeLine + 8);
        held(storeLine);
        check(!d.cpu_ack, "new load used premature post ack");
        tick();
        held(storeLine);
        const uint64_t expected = i == 0 ? 0xa423456789abcd00ULL : i == 1 ? data + 7 : data + 1;
        check(d.cpu_ack && d.cpu_rdata == expected, "load after post stalled or stale");
        tick();
        d.cpu_req = 0;
        d.mem_ack = 1;
        held(storeLine);
        tick();
        d.mem_ack = 0;
    }

    fill(a, data);
    fill(b, data + 4);

    // Read one word a clock. The second probe shares the set
    // whose PLRU is changing and the third uses another set.
    auto stream = [&](uint32_t addr, uint64_t value, uint32_t next) {
        d.probe = 1;
        d.probe_index = (next >> 3) & 511;
        request(addr);
        check(d.cpu_ack && d.cpu_rdata == value && !d.mem_req, "chained read stalled or stale");
        tick();
        d.probe = 0;
    };
    request(a); // normal lookup, then three consecutive probed hits
    check(!d.cpu_ack, "unexpected unprobed hit");
    tick();
    stream(a, data, a + 8);
    stream(a + 8, data + 1, b);
    stream(b, data + 4, a + 24);
    stream(a + 24, data + 3, a);
    d.cpu_req = 0;
    tick();

    store(a);
    probe(b);  // different set during a's tag update
    request(b);
    held(a);
    check(d.cpu_ack && d.cpu_rdata == data + 4, "unrelated hit held behind store");
    tick();
    probe(a);
    request(a);
    held(a);
    check(d.cpu_ack && d.cpu_rdata == 0xa423456789abcd00ULL, "lost partial store");
    tick();

    // A second partial store updates b while a still owns the port.
    request(b, true);
    held(a);
    check(d.cpu_ack, "second store blocked");
    tick();
    probe(b);
    request(b);
    held(a);
    check(!d.cpu_ack, "read-during-write incorrectly used");
    tick();
    probe(b);
    request(b);
    held(a);
    check(d.cpu_ack && d.cpu_rdata == 0xa423456789abcd00ULL, "lost second store");
    tick();

    // Fill both slots. A third, different payload can replace the
    // oldest only on its ack. Check every byte until all three drain.
    constexpr uint32_t c = 0x1678;
    constexpr uint64_t other = 0x452010238992c810ULL;
    request(c, true);
    d.cpu_wdata = other;
    d.cpu_be = 0x72;
    for (int i = 0; i < 8; ++i) {
        held(a);
        check(!d.cpu_ack, "third store accepted too early");
        tick();
    }
    d.mem_ack = 1;
    held(a);
    check(d.cpu_ack, "did not replace oldest on ack");
    tick();
    d.cpu_req = d.mem_ack = 0;
    held(b);
    tick();
    held(b);
    // A cache-inhibited read cannot take either write's ack.
    d.cpu_wimg = 4;
    request(c);
    d.mem_ack = 1;
    held(b);
    check(!d.cpu_ack, "second ack completed bypass load");
    tick();
    d.mem_ack = 0;
    for (int i = 0; i < 3; ++i) {
        d.eval();
        check(d.port_class == 8 && d.store_pending && d.mem_req && d.mem_we && !d.cpu_ack &&
              d.mem_addr == (c >> 3) && d.mem_wdata == other && d.mem_be == 0x72,
              "last payload changed");
        tick();
    }
    d.mem_ack = 1;
    d.eval();
    check(!d.cpu_ack, "last ack completed bypass load");
    tick();
    d.mem_ack = 0;
    d.eval();
    check(!d.store_pending && d.mem_req && !d.mem_we && !d.cpu_ack, "lost read");
    d.mem_ack = 1;
    tick();
    d.mem_ack = d.cpu_req = d.cpu_wimg = 0;
    tick();

    // Replace the only pending store on its final ack.
    store(a);
    probe(b);
    request(b, true);
    d.mem_ack = 1;
    held(a);
    check(d.cpu_ack, "did not replace only store on ack");
    tick();
    d.mem_ack = 0;
    probe(a);
    held(b);
    d.mem_ack = 1;
    tick();
    d.mem_ack = 0;
    d.eval();
    check(!d.store_pending && !d.mem_req, "repeated replacement");

    // A shared set can probe a neighbour while a post updates
    // the tag. Reading the written beat must wait for the new data.
    store(a);
    probe(a + 8);
    request(a + 8);
    held(a);
    check(d.cpu_ack && d.cpu_rdata == data + 1, "same-set hit held behind post");
    d.mem_ack = 1;
    tick();
    d.mem_ack = d.cpu_req = 0;
    store(a);
    probe(a);
    request(a);
    held(a);
    check(!d.cpu_ack, "probe collided with data write");
    d.mem_ack = 1;
    tick();
    d.mem_ack = 0;
    d.eval();
    check(d.cpu_ack && d.cpu_rdata == 0xa423456789abcd00ULL, "lost same-beat update");
    tick();
    d.cpu_req = 0;

    // A conflicting invalidation wins, even with a valid probe.
    store(a);
    probe(b);
    d.snoop_inv_set = (b >> 5) & 127;
    d.snoop_inv_en = 1;
    request(b);
    held(a);
    check(!d.cpu_ack, "DMA collision used stale probe");
    tick();
    d.snoop_inv_en = 0;
    d.mem_ack = 1;
    held(a);
    check(!d.cpu_ack, "store ack completed snooped load");
    tick();
    d.mem_ack = 0;
    fill(b, word);

    // Non-cacheable accesses must wait even on the final edge.
    store(a);
    probe(b);
    d.cpu_wimg = 4;
    request(b);
    d.mem_ack = 1;
    held(a);
    check(!d.cpu_ack, "store ack escaped to bypass");
    tick();
    d.mem_ack = 0;
    d.eval();
    check(d.mem_req && !d.mem_we && d.mem_addr == (b >> 3) && !d.cpu_ack && d.port_class == 2, "lost bypass");
    d.mem_rdata = data;
    d.mem_ack = 1;
    d.eval();
    check(d.cpu_ack && d.cpu_rdata == data, "bad bypass reply");
    tick();
    d.mem_ack = d.cpu_req = d.cpu_wimg = 0;
    tick();
    check(!d.store_pending && !d.mem_req, "repeated store");
    // Alternate aliases of the same word in different ways as well
    // as back-to-back writes to one way. Check the first burst before
    // the longer, stalled sequence can overwrite any incorrect bytes.
    constexpr uint32_t first = 0x1840, second = 0x1a80, alias = first + 0x4000;
    fill(first, data);
    fill(second, data + 4);
    fill(alias, data + 8);
    auto address = [](unsigned i) {
        return (i >= 8 ? alias : i >= 4 ? second : first) + 8 * (i & 3);
    };
    uint64_t expected[12];
    for (unsigned j = 0; j < 12; ++j) expected[j] = data + j;
    auto payload = [](unsigned i) { return uint64_t(i + 1) * 0x2908802409ab3117ULL; };
    auto mask = [](unsigned i) { return 1 + (i * 181) % 255; };
    auto slot = [](unsigned i) {
        constexpr unsigned pattern[] = {0, 0, 8, 0, 8, 8, 0, 8, 1, 2, 3, 4, 5, 6, 7, 0};
        return i < 16 ? pattern[i] : ((i * 0x7355aaffu) >> 20) % 12;
    };
    for (unsigned count : {16u, 1024u}) {
        unsigned push = 0, pop = 0;
        for (unsigned clock = 0; clock < 4096 && pop != count; ++clock) {
            d.mem_ack = push > pop && (clock < 16 || (clock % 7) >= 3);
            if (push < count) {
                request(address(slot(push)), true);
                d.cpu_wdata = payload(push);
                d.cpu_be = mask(push);
            } else {
                d.cpu_req = d.post_ok = d.cpu_we = 0;
            }
            d.eval();
            check(bool(d.store_pending) == (pop < push), "post count mismatch");
            if (pop < push) {
                check(d.mem_req && d.mem_we && d.mem_addr == address(slot(pop)) >> 3 &&
                      d.mem_be == mask(pop) && d.mem_wdata == payload(pop), "post order");
            }
            if (clock < 16) check(d.cpu_ack, "gap between adjacent stores");
            if (d.mem_ack) ++pop;
            if (d.cpu_ack) {
                check(push < count && push < pop + 2, "accepted past capacity");
                for (unsigned j = 0; j < 8; ++j) {
                    if ((mask(push) >> j) & 1) {
                        const uint64_t byte = 0xffULL << (8 * j);
                        auto &v = expected[slot(push)];
                        v = (v & ~byte) | (payload(push) & byte);
                    }
                }
                ++push;
            }
            tick();
        }
        check(push == count && pop == count, "posted stores did not drain");
        d.mem_ack = 0;
        for (unsigned i = 0; i < 12; ++i) {
            probe(address(i));
            request(address(i));
            check(d.cpu_ack && d.cpu_rdata == expected[i], "stale byte after posted stores");
            tick();
        }
        d.cpu_req = 0;
        tick();
    }

    // Invalidate the previous set on the edge that accepts an unrelated
    // post. The old snoop cannot suppress the new hit's byte update.
    request(first, true);
    check(d.cpu_ack, "first post before snoop");
    tick();
    d.mem_ack = d.snoop_inv_en = 1;
    d.snoop_inv_set = (first >> 5) & 127;
    request(second, true);
    check(d.cpu_ack && d.mem_req && d.mem_addr == first >> 3, "handoff under snoop");
    tick();
    d.cpu_req = d.post_ok = d.cpu_we = d.snoop_inv_en = 0;
    d.eval();
    check(d.mem_req && d.mem_addr == second >> 3, "missing post after snoop");
    tick();
    d.mem_ack = 0;
    probe(second);
    request(second);
    constexpr uint64_t ends = 0xff000000000000ffULL;
    check(d.cpu_ack && d.cpu_rdata == ((expected[4] & ~ends) | (word & ends)),
          "snoop cancelled another set's post");
    tick();
    d.cpu_req = 0;
    tick();

    // A coherent dcbz still writes all four zero beats. A flush
    // invalidates the clean line without writing the data again.
    request(b);
    d.cpu_cmo = 4;
    unsigned zeros = 0;
    for (int i = 0; i < 16 && !d.cpu_ack; ++i) {
        if (d.mem_req) {
            check(d.mem_we && !d.mem_fill && d.mem_addr == (b >> 3) + zeros &&
                  d.mem_wdata == 0 && d.mem_be == 0xff, "bad dcbz beat");
            ++zeros;
        }
        d.mem_ack = d.mem_req;
        tick();
    }
    check(zeros == 4 && d.cpu_ack, "dcbz did not drain");
    d.mem_ack = 0;
    tick();
    d.cpu_cmo = 1;
    for (int i = 0; i < 8 && !d.cpu_ack; ++i) {
        check(!d.mem_req, "writeback after write-through dcbz");
        tick();
    }
    check(d.cpu_ack, "flush stalled");
    tick();
    d.cpu_cmo = 0;
    fill(b, word);
    d.cpu_wimg = 4;
    request(a, true);
    check(d.port_class == 4 && d.mem_req && d.mem_we, "bypass write class");
    std::puts("PASS: posted stores, concurrent loads, snoop and bypass");
}
