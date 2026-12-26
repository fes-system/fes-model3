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

    // Replace a on the same edge as its acknowledgement. Check b
    // remains external until its own ack, including a same-set probe.
    request(b, true);
    for (int i = 0; i < 8; ++i) {
        held(a);
        check(!d.cpu_ack, "second store accepted too early");
        tick();
    }
    d.mem_ack = 1;
    held(a);
    check(d.cpu_ack, "did not replace store on ack");
    tick();
    d.mem_ack = 0;
    probe(b);
    request(b);
    held(b);
    check(!d.cpu_ack, "read-during-write incorrectly used");
    d.mem_ack = 1;
    tick();
    d.mem_ack = 0;
    d.eval();
    check(d.cpu_ack && !d.mem_req && d.cpu_rdata == 0xa423456789abcd00ULL, "lost second store");
    tick();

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
    // Model cache-inhibited VRAM, then a different RAM address and
    // a register write. Replace on the old ack, never before it.
    constexpr uint32_t vram = 0xf1002410, poly = 0x98120028, cmd = 0x88000000;
    d.cpu_wimg = 5;
    store(vram);
    for (int i = 0; i < 7; ++i) {
        request(poly, true);
        held(vram);
        check(!d.cpu_ack, "bypass replaced stalled write");
        tick();
    }
    d.mem_ack = 1;
    held(vram);
    check(d.cpu_ack, "lost bypass replacement");
    tick();
    d.mem_ack = 0;
    request(cmd, true);
    d.post_ok = 0;
    held(poly);
    check(!d.cpu_ack, "command overtook polygon write");
    d.mem_ack = 1;
    held(poly);
    check(!d.cpu_ack, "command stole polygon ack");
    tick();
    d.mem_ack = 0;
    d.eval();
    check(!d.store_pending && !d.cpu_ack && d.mem_req && d.mem_we &&
          d.mem_addr == cmd >> 3, "missing synchronous command");
    d.mem_ack = 1;
    d.eval();
    check(d.cpu_ack, "command did not finish");
    tick();
    // An immediate RAM response completes both sides exactly once.
    request(vram, true);
    check(!d.store_pending && d.cpu_ack && d.mem_req && d.mem_we, "zero-wait store");
    tick();
    d.cpu_req = d.mem_ack = 0;
    d.eval();
    check(!d.store_pending && !d.mem_req, "repeated zero-wait write");
    std::puts("PASS: posted stores, concurrent loads, snoop, bypass and command ordering");
}
