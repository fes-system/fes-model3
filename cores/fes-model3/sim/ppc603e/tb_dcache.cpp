// SPDX-License-Identifier: GPL-3.0-or-later
// Concurrent lookups and coherent, posted, write-through stores.
#include "Vppc603e_dcache.h"
#include <cstdint>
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
    auto fill = [&](uint32_t addr, uint64_t value) {
        int n = 0;
        request(addr);
        for (int i = 0; i < 16 && !d.cpu_ack; ++i) {
            d.mem_ack = d.mem_req;
            if (d.mem_req) {
                check(!d.mem_we && d.mem_fill && d.mem_addr == (addr >> 3) + n, "bad fill");
                d.mem_rdata = value + n++;
            }
            tick();
        }
        check(n == 4 && d.cpu_ack && d.cpu_rdata == value, "bad load");
        d.mem_ack = 0;
        tick();
        d.cpu_req = 0;
    };
    auto held = [&](uint32_t addr) {
        d.eval();
        check(d.store_pending && d.mem_req && d.mem_we && d.mem_addr == (addr >> 3) &&
              d.mem_be == 0x81 && d.mem_wdata == word, "posted payload changed");
    };
    auto store = [&](uint32_t addr) {
        request(addr, true);
        check(d.cpu_ack, "store not posted");
        tick();
        d.cpu_req = 0;
        held(addr);
    };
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
        check(d.store_pending && d.mem_req && d.mem_we && !d.cpu_ack &&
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
    check(d.mem_req && !d.mem_we && d.mem_addr == (b >> 3) && !d.cpu_ack, "lost bypass");
    d.mem_rdata = data;
    d.mem_ack = 1;
    d.eval();
    check(d.cpu_ack && d.cpu_rdata == data, "bad bypass reply");
    tick();
    d.mem_ack = d.cpu_req = d.cpu_wimg = 0;
    tick();
    check(!d.store_pending && !d.mem_req, "repeated store");
    std::puts("PASS: posted stores, concurrent loads, snoop and bypass");
}
