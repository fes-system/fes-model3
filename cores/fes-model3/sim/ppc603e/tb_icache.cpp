// SPDX-License-Identifier: GPL-3.0-or-later
// Directed checks for VIPT lookups and sequential instruction reads.
#include "Vppc603e_icache.h"
#include <cstdint>
#include <cstdio>
#include <initializer_list>
#include <cstdlib>

static void check(bool ok, const char* message, uint32_t addr) {
    if (!ok) {
        std::fprintf(stderr, "FAIL icache at %08x: %s\n", addr, message);
        std::exit(1);
    }
}

int main() {
    Vppc603e_icache dut;
    dut.rst = dut.ice = 1;
    dut.ilock = dut.flash_inv = dut.ci_en = dut.cpu_req = dut.mem_ack = dut.icbi_req = 0;
    dut.train = dut.train_pc = dut.train_value = 0;
    dut.discard = 0;
    dut.next_index = 0;
    dut.cpu_wimg = 0;
    auto tick = [&]() {
        dut.clk = 1;
        dut.eval();
        dut.clk = 0;
        dut.eval();
    };
    tick();
    dut.rst = 0;
    auto idle = [&](int clocks) {
        for (int i = 0; i < clocks; ++i) {
            tick();
            check(!dut.cpu_ack && !dut.mem_req, "activity during idle", 0);
        }
    };
    dut.link_hint = 0;
    idle(128);

    constexpr uint32_t addr = 0x10002500, alias = addr + 0x1000;
    uint32_t revision = 0;
    auto fetch = [&](uint32_t pa, int reads, int clocks = 0, uint32_t next = 0, int hint = -1) {
        dut.next_index = ((next ? next : pa + 4) >> 2) & 1023;
        dut.cpu_req = 1;
        dut.cpu_paddr = pa >> 2;
        dut.cpu_vaddr = (0x80800000 | (pa & 4095)) >> 2;
        int n = 0, hits = 0;
        for (int c = 1; c <= 180; ++c) {
            dut.mem_ack = 0;
            dut.eval();
            if (dut.mem_req) {
                const uint32_t ma = dut.mem_addr << 2;
                check(n < reads && ma == (reads == 8 ? (pa & ~31u) + 4 * n : pa),
                      "unexpected external access", pa);
                dut.mem_ack = c % 3 != 1;  // occasionally stall the refill
                dut.mem_rdata = ma ^ revision;
                n += dut.mem_ack;
                dut.eval();
            }
            const bool ack = dut.cpu_ack;
            check(bool(dut.demand_return) == (ack && reads == 8), "wrong demand marker", pa);
            if (ack && hint >= 0)
                check((dut.branch_hint & 0x8000 ? dut.branch_hint : 0) == hint,
                      "wrong local branch prediction", pa);
            if (ack) check(dut.cpu_rdata == (pa ^ revision), "stale or wrong word", pa);
            tick();
            hits += dut.stat_hit;
            if (ack) {
                check(!clocks || c == clocks, "wrong hit latency", pa);
                dut.cpu_req = dut.mem_ack = 0;
                if (reads == 8) {
                    check(n == int(1 + ((pa >> 2) & 7)), "late or early critical word", pa);
                    while (n < 8) {
                        dut.eval();
                        uint32_t m = (pa & ~31u) + 4 * n;
                        check(dut.mem_req && dut.mem_addr == (m >> 2), "missing tail", pa);
                        dut.mem_ack = 1;
                        dut.mem_rdata = m ^ revision;
                        dut.eval();
                        check(!dut.cpu_ack && !dut.demand_return, "unsolicited tail response", pa);
                        tick();
                        dut.mem_ack = 0;
                        ++n;
                    }
                }
                check(n == reads && hits == (reads == 0), "wrong access count", pa);
                return;
            }
        }
        check(false, "fetch timed out", pa);
    };

    // Fill one set, then evict its first way. Vary the distance in
    // valid replacements and invalidate the displaced physical line.
    for (int age : {1, 2, 3, 8, 9, 0, -1}) {
        dut.flash_inv = 1;
        tick();
        dut.flash_inv = 0;
        idle(128);
        for (int n = 0; n < 4 + (age > 0 ? age : 1); ++n) {
            fetch(addr + n * 4096, 8);
            check(!dut.victim2 && !dut.victim8, "false victim hit", addr);
        }
        if (age == 0) {
            dut.icbi_vidx = (addr >> 5) & 127;
            dut.icbi_ptag = addr >> 12;
            dut.icbi_req = 1;
            for (int i = 0; i < 10 && !dut.icbi_ack; ++i) tick();
            check(dut.icbi_ack, "victim icbi timed out", addr);
            dut.icbi_req = 0;
            tick();
        } else if (age < 0) {
            dut.flash_inv = 1;
            tick();
            dut.flash_inv = 0;
            idle(128);
        }
        fetch(addr, 8);
        check(bool(dut.victim2) == (age > 0 && age <= 2), "two-entry FIFO", addr);
        check(bool(dut.victim8) == (age > 0 && age <= 8), "eight-entry FIFO", addr);
        idle(1);
        check(!dut.victim2 && !dut.victim8, "repeated victim pulse", addr);
    }
    dut.flash_inv = 1;
    tick();
    dut.flash_inv = 0;
    idle(128);
    fetch(addr + 12, 8);
    fetch(addr, 0, 2);
    for (int w = 1; w <= 7; ++w) fetch(addr + 4 * w, 0, 1);
    fetch(addr + 32, 8);  // never wrap at the end of the line
    fetch(addr, 0, 2);
    idle(5);
    fetch(addr + 4, 0, 1);
    fetch(addr + 20, 0, 2);  // branch
    fetch(alias + 24, 8);    // same virtual word, different physical tag
    fetch(addr, 0, 2);
    fetch(addr + 4, 0, 1, addr + 32);
    fetch(addr + 32, 0, 1, alias);
    fetch(alias, 0, 1, addr);
    fetch(addr, 0, 1);
    // Drop an unissued wrong-path miss. No external request. The
    // cached target was read while discarding it.
    dut.cpu_req = dut.discard = 1;
    dut.cpu_paddr = dut.cpu_vaddr = (addr + 512) >> 2;
    dut.next_index = (addr >> 2) & 1023;
    dut.eval();
    check(dut.cpu_ack && !dut.mem_req, "discarded fetch went to memory", addr);
    tick();
    dut.discard = 0;
    fetch(addr, 0, 1);
    // Also discard in the tag lookup before the refill starts.
    dut.cpu_req = 1;
    dut.cpu_paddr = dut.cpu_vaddr = (addr + 512) >> 2;
    dut.next_index = (addr >> 2) & 1023;
    tick();
    dut.discard = 1;
    dut.eval();
    check(dut.cpu_ack && !dut.mem_req, "discarded tag lookup refilled", addr);
    tick();
    dut.discard = 0;
    fetch(addr, 0, 1);
    dut.icbi_vidx = (addr >> 5) & 127;
    dut.icbi_ptag = addr >> 12;
    dut.icbi_req = 1;
    for (int i = 0; i < 10 && !dut.icbi_ack; ++i) tick();
    check(dut.icbi_ack, "icbi timed out", addr);
    tick();
    dut.icbi_req = 0;
    fetch(alias + 4, 0, 2);
    revision = 0x40000000;
    fetch(addr + 4, 8);
    fetch(addr, 0, 2);
    dut.flash_inv = 1;
    tick();
    dut.flash_inv = 0;
    revision = 0x20000000;
    fetch(addr + 4, 8);  // wait for full clear
    fetch(addr, 0, 2);

    dut.cpu_wimg = 4;
    fetch(addr + 4, 1);
    dut.cpu_wimg = 0;
    fetch(addr + 4, 0, 2);
    dut.ci_en = 1;
    dut.ci_base = addr;
    dut.ci_mask = 0xfffff000;
    fetch(addr + 8, 1);
    dut.ci_en = 0;
    fetch(addr + 8, 0, 2);
    dut.ice = 0;
    fetch(addr + 12, 1);
    dut.ice = 1;
    fetch(addr + 12, 0, 2);
    dut.ilock = 1;
    fetch(addr + 16, 0, 1);
    fetch(alias, 1);
    dut.ilock = 0;
    fetch(alias, 8);
    // A translated successor can retire on each matching beat.
    // Divert to a physical alias, an inhibited fetch or an invalidated
    // line, and ensure the rest of the old line cannot leak through.
    for (unsigned mode = 0; mode < 4; ++mode) {
        uint32_t base = addr + 0x100 + mode * 32;
        dut.cpu_req = 1;
        dut.cpu_paddr = dut.cpu_vaddr = (base + 4) >> 2;
        dut.mem_ack = 0;
        dut.eval();
        for (int i = 0; i < 10 && !dut.mem_req; ++i) tick();
        for (unsigned w = 0; w < 8; ++w) {
            uint32_t ma = (base >> 2) + w;
            if (w >= 2 && (w < 4 || mode == 0))
                dut.cpu_paddr = dut.cpu_vaddr = ma;
            if (w == 4 && mode) {
                if (mode == 1) { dut.cpu_vaddr = ma; dut.cpu_paddr = ma + 1024; }
                else {
                    dut.cpu_paddr = dut.cpu_vaddr = ma;
                    dut.cpu_wimg = mode == 2 ? 4 : 0;
                    dut.flash_inv = mode == 3;
                }
            }
            dut.mem_ack = 0;
            dut.eval();
            check(!dut.cpu_ack && dut.mem_req && dut.mem_addr == ma, "tail while stalled", base);
            tick();
            dut.flash_inv = 0;
            dut.mem_ack = 1;
            dut.mem_rdata = (ma << 2) ^ revision;
            dut.eval();
            check(bool(dut.demand_return) == (w == 1), "stream counted as demand", base);
            bool match = w && (w < 4 || !mode);
            check(bool(dut.cpu_ack) == match && (!match || dut.cpu_rdata == dut.mem_rdata),
                  "wrong instruction from streaming refill", base);
            tick();
        }
        dut.mem_ack = 0;
        dut.cpu_wimg = 0;
        if (mode == 1) fetch(base + 16 + 4096, 8);
        if (mode == 2) {
            dut.cpu_wimg = 4;
            fetch(base + 16, 1);
            dut.cpu_wimg = 0;
        }
        if (mode == 3) fetch(base + 16, 8);
        dut.cpu_req = 0;
        idle(1);
    }
    // Fill each line with a chosen instruction at pa, then revisit
    // it and inspect the hint. Only a hit may redirect the next probe.
    auto branch = [&](uint32_t pa, uint32_t inst, int hint) {
        revision = inst ^ pa;
        fetch(pa, 8, 0, 0, 0);
        fetch(pa, 0, 2, 0, hint);
    };
    branch(0x41010, 0x4082fff4, 0x8001);  // bne -12
    fetch(0x41004, 0, 1);
    branch(0x41024, 0x48000009, 0x800b);  // bl +8
    branch(0x41044, 0x4800000a, 0);     // absolute
    branch(0x41064, 0x40820008, 0);     // forward conditional
    branch(0x41084, 0x4bfffffc, 0x8020);  // b -4
    branch(0x410a4, 0x48000200, 0x80a9); // second half of block
    branch(0x411fc, 0x48000004, 0x8080); // cross a 512 B boundary
    branch(0x41200, 0x4082fffc, 0x807f);
    branch(0x413fc, 0x48000004, 0x8100); // across a 1 KiB boundary
    branch(0x41400, 0x4082fffc, 0);     // target ends in 0xff
    branch(0x417c0, 0x4800003c, 0);     // target is the final word
    branch(0x41820, 0x40820400, 0);     // forward, static fall-through
    idle(4096);
    branch(0x42020, 0x40820008, 0);
    dut.train = 1;
    dut.train_pc = 0x20 >> 2;
    dut.train_value = 2;
    fetch(0x42020, 0, 2, 0, 0x800a);  // train and read together
    dut.train = 0;
    fetch(0x42028, 0, 1);
    fetch(0x42020, 0, 2, 0, 0x800a);  // retained
    branch(0x42420, 0x4082fffc, 0x8107);
    dut.train = 1;
    dut.train_pc = 0x420 >> 2;
    dut.train_value = 3;
    fetch(0x42420, 0, 2, 0, 0);
    dut.train = 0;
    fetch(0x42424, 0, 1);            // predicted fall-through
    branch(0x10004010, 0x4082fff4, 0); // outside RAM and CROM
    branch(0x43f20, 0x4bfff0f1, 0x8004); // bl back to 0x43010
    branch(0x44020, 0x48000f54, 0x83dd); // b forward to 0x44f74
    branch(0x45fc0, 0x4082f48d, 0x8113); // bcl back to 0x4544c
    branch(0x46040, 0x4bffffbc, 0);     // before this page
    branch(0x47ffc, 0x48000004, 0xbc00);     // after this page
    branch(0x48f00, 0x480000fc, 0);     // target is the last page word
    branch(0x49ef0, 0x4082c180, 0);     // long BC, preserve bits 14 and 13
    branch(0x4abe0, 0x48004410, 0x93fc);     // long B, preserve bits 14 and 13
    branch(0x51d24, 0x4bfee391, 0xc42d); // return across 17 pages
    branch(0x5fa80, 0x48000800, 0);      // beyond 128 KiB
    branch(0x60100, 0x4bfffe00, 0);      // before 128 KiB
    branch(0x63040, 0x4e800020, 0); // unresolved LR
    dut.link_hint = 0x9821;
    branch(0x63080, 0x4e800020, 0x9821);
    branch(0x630c0, 0x4e800021, 0); // bclrl
    branch(0x63100, 0x4d820020, 0); // conditional
    branch(0x63140, 0x4e800420, 0); // bctr
    branch(0x10063140, 0x4e800020, 0);
    std::puts("PASS: icache latency, refill, branch, aliases, invalidation, inhibition and lock");
}
