// SPDX-License-Identifier: GPL-3.0-or-later
// Check the rotating arbiter at the main RAM boundary. All three ports stay
// active with changing byte enables and independent request gaps.
#include "Vm3_bus.h"
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <random>

static unsigned step;
static void check(bool valid, const char* message) {
    if (!valid) {
        std::fprintf(stderr, "cycle %u: %s\n", step, message);
        std::exit(1);
    }
}
struct Transfer {
    unsigned addr = 0, be = 0;
    uint64_t data = 0;
    bool write = false, active = false;
};
int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Vm3_bus dut;
    std::mt19937 gen(3493);
    auto tick = [&]() {
        dut.clk = 0; dut.eval();
        dut.clk = 1; dut.eval();
    };
    dut.rst = 1;
    dut.d_req = dut.i_req = dut.scsi_dma_req = 0;
    dut.d_fill = dut.i_fill = 0;
    dut.sys_mem_ack = 0;
    tick(); tick();
    dut.rst = 0;
    Transfer p[3], bus;
    unsigned rr = 0, owner = 0, delay = 0;
    unsigned accepts[3] = {}, ends[3] = {}, overlap[3] = {};
    for (step = 0; step < 400000; ++step) {
        if (step < 399000) {
            for (unsigned j = 0; j < 3; ++j) {
                if (p[j].active || (step < 1000 ? j != 0 : gen() % 5 < (j == 1 ? 4u : 2u))) continue;
                auto& w = p[j];
                w.active = true;
                w.write = j != 1 && (step < 1000 || gen() % 4);
                w.addr = gen() & (j ? 0x1fffff : 0xfffff);
                w.be = j == 0 ? 1 + gen() % 255 : (j == 1 ? 15 : 1 + gen() % 15);
                w.data = gen();
                if (j == 0) w.data |= uint64_t(gen()) << 32;
            }
        }
        dut.d_req = p[0].active; dut.d_we = p[0].write;
        dut.d_addr = p[0].addr; dut.d_be = p[0].be; dut.d_wdata = p[0].data;
        dut.i_req = p[1].active; dut.i_addr = p[1].addr;
        dut.scsi_dma_req = p[2].active; dut.scsi_dma_we = p[2].write;
        dut.scsi_dma_addr = p[2].addr; dut.scsi_dma_be = p[2].be;
        dut.scsi_dma_wdata = p[2].data;
        bool ack[] = {bool(dut.d_ack), bool(dut.i_ack), bool(dut.scsi_dma_ack)};
        for (unsigned j = 0; j < 3; ++j) {
            if (ack[j]) {
                check(p[j].active, "duplicate acknowledgement");
                p[j].active = false;
                ++ends[j];
            }
        }
        check(bool(dut.sys_mem_req) == bus.active, "request dropped or repeated");
        if (bus.active) {
            check(dut.sys_mem_region == 0 && dut.sys_mem_addr == bus.addr, "address changed");
            check(dut.sys_mem_be == bus.be && dut.sys_mem_we == bus.write, "mask or write changed");
            check(!bus.write || dut.sys_mem_wdata == bus.data, "store data changed");
        }
        bool done = bus.active && delay == 0;
        if (delay) --delay;
        dut.sys_mem_ack = done;
        uint64_t response = (uint64_t(gen()) << 32) | gen();
        dut.sys_mem_rdata = response;
        bool prior_store = owner == 0 && bus.write;
        bool retire = done && prior_store;
        bool grant = !bus.active || retire;
        int expected = done && !prior_store ? int(owner) : -1;
        if (done) bus.active = false;
        if (grant) {
            for (unsigned i = 0; i < 3; ++i) {
                unsigned j = (rr + i) % 3;
                if (!p[j].active) continue;
                ++accepts[j];
                if (retire) ++overlap[j];
                rr = (j + 1) % 3;
                bus = p[j];
                owner = j;
                if (j != 0) {
                    if (!(bus.addr & 1)) bus.be <<= 4;
                    bus.addr >>= 1;
                    bus.data |= bus.data << 32;
                } else if (bus.write) expected = 0;
                delay = step < 1000 ? 1 : gen() % 11;
                break;
            }
        }
        tick();
        check(bool(dut.d_ack) == (expected == 0), "wrong data-port acknowledgement");
        check(bool(dut.i_ack) == (expected == 1), "wrong instruction acknowledgement");
        check(bool(dut.scsi_dma_ack) == (expected == 2), "wrong DMA acknowledgement");
        if (done && !prior_store) {
            if (expected == 0) check(dut.d_rdata == response, "data read");
            else {
                auto word = uint32_t(response >> ((p[expected].addr & 1) ? 0 : 32));
                if (expected == 1) check(dut.i_rdata == word, "instruction read");
                if (expected == 2) check(dut.scsi_dma_rdata == word, "DMA read");
            }
        }
        if (step == 999) check(accepts[0] == 500, "expected one store every two clocks");
    }
    for (unsigned i = 0; i < 3; ++i) {
        check(accepts[i] > 10000 && accepts[i] == ends[i] && overlap[i] > 300, "incomplete handoffs");
        std::printf("port %u: %u completed, %u on prior store ack\n", i, ends[i], overlap[i]);
    }
    std::puts("PASS: delayed main RAM arbitration");
}
