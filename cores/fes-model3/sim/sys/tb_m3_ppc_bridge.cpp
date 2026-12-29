// SPDX-License-Identifier: GPL-3.0-or-later
// Check both response phases of the synchronous 3:2 PPC bridge.
#include "Vm3_ppc_bridge.h"
#include <cstdint>
#include <cstdio>
#include <cstdlib>

static unsigned now;
static void check(bool valid, const char* message) {
    if (!valid) {
        std::fprintf(stderr, "time %u: %s\n", now, message);
        std::exit(1);
    }
}

int main() {
    Vm3_ppc_bridge dut;
    // One unit is 10/3 ns. Evaluate coincident edges together.
    auto tick = [&]() {
        dut.ppc_clk = now % 2 == 0;
        dut.clk = now % 3 == 0;
        dut.eval();
        dut.ppc_clk = dut.clk = 0;
        dut.eval();
        ++now;
    };
    auto reset = [&]() {
        dut.rst = 1;
        dut.cpu_i_req = dut.cpu_d_req = dut.cpu_d_fill = dut.cpu_d_we = 0;
        dut.bus_i_ack = dut.bus_i_pair_ack = dut.bus_d_ack = 0;
        for (int k = 0; k < 36; ++k) tick();
        dut.rst = 0;
        for (int k = 0; k < 18; ++k) tick();
        check(!dut.bus_i_req && !dut.cpu_i_ack && !dut.ppc_rst_o, "stale reply on reset");
    };
    reset();
    unsigned phases = 0;
    for (unsigned n = 0; n < 512; ++n) {
        const bool line = n % 3 != 2;
        const unsigned addr = 0x10000 + n * 8 + (line ? 0 : n % 8);
        const uint32_t first = 0xcafe0000u + addr;
        dut.cpu_i_req = 1;
        dut.cpu_i_fill = line;
        dut.cpu_i_addr = addr;
        const unsigned start = now;
        unsigned delay = n % 17, sent = 0, words = 0, replies = 0;
        while (words < (line ? 8u : 1u)) {
            check(now - start < 110, "instruction timeout");
            dut.bus_i_pair_ack = dut.bus_i_ack = 0;
            // Poison unacknowledged cycles.
            dut.bus_i_pair_data = 0xdeadbeefdeadbeefULL;
            if (dut.bus_i_req && now % 3 == 0) {
                check(replies < (line ? 4u : 1u) && dut.bus_i_addr == addr && dut.bus_i_fill == line,
                      "repeated or changed request");
                if (!delay) {
                    if (!replies) sent = now;
                    if (line) {
                        if (!replies) phases |= 1u << (now % 6);
                        dut.bus_i_pair_ack = 1;
                        uint32_t high = first + replies * 2;
                        dut.bus_i_pair_data = (uint64_t(high) << 32) | (high + 1);
                    } else {
                        dut.bus_i_ack = 1;
                        dut.bus_i_rdata = first;
                    }
                    ++replies;
                } else --delay;
            }
            dut.eval();
            bool consumed = now % 2 == 0 && dut.cpu_i_ack;
            if (consumed) {
                check(sent && now == sent + (sent % 6 ? 3 : 4) + 2 * words,
                      "wrong first word latency or gap within line");
                check(dut.cpu_i_rdata == first + words, "corrupt instruction");
                ++words;
            }
            tick();
            if (consumed) dut.cpu_i_addr = addr + words;
            if (line && n % 41 == 0 && words == 2) {
                reset();
                break;
            }
        }
        check(!dut.bus_i_req && !dut.cpu_i_ack, "extra reply at end of transaction");
        dut.cpu_i_req = 0;
    }
    check(phases == 9, "missing response phase");
    std::puts("PASS: 512 scalar and line requests, both phases, gapless tails and mid-line reset");
}
