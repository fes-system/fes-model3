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
    // A data read can use the bus after four instruction pairs.
    // The first pair must arrive on the Bank B acknowledgement edge.
    dut.i_req = dut.i_fill = 1;
    dut.i_addr = 0x80;
    tick();
    dut.d_req = 1;
    dut.d_we = 0;
    dut.d_be = 0xff;
    dut.d_addr = 0x60;
    for (int k = 0; k < 4; ++k) {
        check(dut.sys_mem_req && dut.sys_mem_addr == 0x40 &&
              !dut.i_pair_ack && !dut.i_ack && !dut.d_ack, "unstable line request");
        tick();
    }
    for (unsigned i = 0; i < 8; ++i) dut.sys_mem_line[7-i] = 0x80000000u + i;
    for (unsigned k = 0; k < 4; ++k) {
        dut.sys_mem_ack = k == 0;
        dut.eval();
        check(dut.i_pair_ack && !dut.i_ack && !dut.d_ack, "missing or late pair");
        check(dut.i_pair_data == 0x8000000080000001ULL + k * 0x200000002ULL,
              "wrong instruction pair");
        check(dut.sys_mem_req == (k == 0), "repeated memory read");
        tick();
    }
    dut.i_req = dut.i_fill = 0;
    check(!dut.i_ack && !dut.i_pair_ack && !dut.sys_mem_req, "repeated line reply");
    tick();
    check(dut.sys_mem_req && dut.sys_mem_addr == 0x60, "data blocked by instruction tail");
    dut.sys_mem_ack = 1;
    tick();
    check(dut.d_ack && !dut.i_pair_ack && !dut.i_ack, "wrong data owner after line");
    dut.d_req = dut.sys_mem_ack = 0;
    tick();
    // A coherent D miss can start anywhere in the line. Vary the
    // return delay, then keep every subsequent beat at one per cycle.
    for (unsigned first = 0; first < 4; ++first) {
        dut.d_req = dut.d_fill = 1;
        dut.d_addr = 0x10 + first;
        dut.d_we = 0;
        dut.d_be = 0xff;
        auto beat = [](unsigned n) { return 0x01000000fe000000ULL + 0x100000001ULL * n; };
        for (unsigned n = 0; n < 4; ++n) {
            dut.sys_mem_line[7 - n * 2] = beat(n) >> 32;
            dut.sys_mem_line[6 - n * 2] = uint32_t(beat(n));
        }
        for (unsigned delay = 0; delay < 3 + first; ++delay) {
            tick();
            check(dut.sys_mem_req && dut.sys_mem_addr == 0x10 &&
                  !dut.sys_mem_we && !dut.d_ack, "critical word not held");
        }
        dut.sys_mem_ack = 1;
        for (unsigned k = 0; k < 4; ++k) {
            tick();
            check(dut.d_ack && !dut.sys_mem_req && dut.d_rdata == beat((first + k) & 3),
                  "wrong wrapped refill beat");
            dut.sys_mem_ack = 0;
            dut.d_addr = 0x10 + ((first + k + 1) & 3);
        }
        dut.d_req = dut.d_fill = 0;
        tick();
        check(!dut.d_ack && !dut.sys_mem_req, "repeated critical word");
    }
    dut.rst = 1; tick(); dut.rst = 0;
    // With ICE disabled, fixed CROM fetches may reuse the last
    // immutable line. Reads from another client displace that line.
    constexpr uint32_t rom = 0xffe20040u;
    auto read_rom = [&](uint32_t addr, unsigned region, unsigned offset) {
        dut.i_req = 1;
        dut.i_addr = addr >> 2;
        dut.eval();
        check(!dut.i_ack, "false ROM hit");
        tick();
        check(dut.sys_mem_req && !dut.sys_mem_we && dut.sys_mem_region == region &&
              dut.sys_mem_addr == offset, "CROM mapping");
        for (unsigned n = 0; n < 8; ++n)
            dut.sys_mem_line[7-n] = (addr & ~31u) + n * 4;
        dut.sys_mem_ack = 1;
        tick();
        check(dut.i_ack && dut.i_rdata == addr, "initial ROM fetch");
        dut.sys_mem_ack = dut.i_req = 0;
        tick();
    };
    read_rom(rom + 4, 1, (rom & 0x7fffff) >> 3);
    for (unsigned n = 0; n < 24; ++n) {
        unsigned addr = rom + 4 * (n * 5 % 8);
        dut.i_req = 1; dut.i_addr = addr >> 2;
        dut.eval();
        check(dut.i_ack && dut.i_rdata == addr && !dut.sys_mem_req, "cold fetch reuse");
        tick();
    }
    dut.i_fill = 1;
    dut.eval();
    check(!dut.i_ack, "ROM bypass took a line fill");
    dut.i_fill = 0;
    dut.d_req = 1; dut.d_addr = 0x200; dut.d_be = 0xff;
    dut.eval();
    check(dut.i_ack, "ROM reuse blocked by data request");
    tick();
    dut.i_req = 0;
    check(dut.sys_mem_req && dut.sys_mem_region == 0 && dut.sys_mem_addr == 0x200,
          "ROM reuse stole data grant");
    dut.sys_mem_ack = 1;
    tick();
    dut.sys_mem_ack = dut.d_req = 0;
    tick();
    read_rom(rom, 1, (rom & 0x7fffff) >> 3);
    read_rom(rom + 32, 1, ((rom + 32) & 0x7fffff) >> 3);
    dut.crom_bank = 4;
    read_rom(rom - 0x800000 + 32, 2, (4u<<20) | (((rom + 32) & 0x7fffff) >> 3));
    dut.crom_bank = 5;
    read_rom(rom - 0x800000 + 32, 2, (5u<<20) | (((rom + 32) & 0x7fffff) >> 3));
    dut.rst = 1; tick(); dut.rst = 0;
    Transfer p[3], bus;
    unsigned rr = 0, owner = 0, delay = 0;
    unsigned accepts[3] = {}, ends[3] = {}, overlap[3] = {};
    bool read_ack = false;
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
        bool ack[] = {read_ack, bool(dut.i_ack), bool(dut.scsi_dma_ack)};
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
        if (done) {
            unsigned lane = 2 * (bus.addr & 3);
            dut.sys_mem_line[7-lane] = response >> 32;
            dut.sys_mem_line[6-lane] = uint32_t(response);
        }
        bool prior_store = owner == 0 && bus.write;
        bool retire = done && prior_store;
        bool grant = !bus.active || retire;
        int expected = done && !prior_store ? int(owner) : -1;
        bool store_grant = false;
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
                } else if (bus.write) {
                    store_grant = true;
                    p[0].active = false;
                    ++ends[0];
                }
                delay = step < 1000 ? 0 : gen() % 11;
                break;
            }
        }
        dut.eval();
        check(bool(dut.d_ack) == (read_ack || store_grant), "wrong data-port acknowledgement");
        tick();
        read_ack = expected == 0;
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
        if (step == 999) check(accepts[0] == 1000, "expected one store per clock");
    }
    for (unsigned i = 0; i < 3; ++i) {
        check(accepts[i] > 10000 && accepts[i] == ends[i] && overlap[i] > 300, "incomplete handoffs");
        std::printf("port %u: %u completed, %u on prior store ack\n", i, ends[i], overlap[i]);
    }
    std::puts("PASS: delayed main RAM arbitration");

    // Every MMIO destination sees the selected half of the same
    // transaction. Hold the handshaken destinations for several clocks
    // and check the little-endian payload on every active cycle.
    dut.rst = 1;
    dut.d_req = dut.i_req = dut.scsi_dma_req = dut.sys_mem_ack = 0;
    tick();
    dut.rst = 0;
    const unsigned targets[] = {0x8c341230, 0x8e0a1630, 0x98341238, 0x94000008,
                                0x90000000, 0x9c000008, 0xf10ebca8, 0xf1111238,
                                0xf1180058, 0xf0800cf8, 0xf0c00cf8};
    for (unsigned target = 0; target < sizeof(targets) / sizeof(*targets); ++target) {
        dut.d_req = dut.d_we = 1;
        dut.d_addr = targets[target] >> 3;
        dut.d_be = 0xd4;
        dut.d_wdata = 0x1234567887654321ULL;
        unsigned beats = 0, held = 0;
        for (unsigned n = 0; n < 40; ++n, ++step) {
            dut.r3d_tex_port_full = n < 5;
            const bool ready = held == 3;
            dut.r3d_bus_ack = dut.r3d_bus_req && ready;
            dut.r3d_tex_fifo_ack = dut.r3d_tex_fifo_req && ready;
            dut.tg_vram_bus_ack = dut.tg_vram_bus_req && ready;
            dut.tg_pal_bus_ack = dut.tg_pal_bus_req && ready;
            dut.pci_data_ack = dut.pci_data_req && ready;
            auto verify = [&](bool active, unsigned port, unsigned data, bool ack,
                              unsigned addr = 0, unsigned mask = 0, unsigned be = 0) {
                if (!active) return;
                unsigned expected = beats ? 0x21436587 : 0x78563412;
                check(port == target && beats < 2 && data == expected, "wrong MMIO data");
                check(addr == (((targets[target] >> 2) + beats) & mask), "wrong MMIO address");
                if (port < 3 || port == 6 || port == 7 || port == 10)
                    check(be == (beats ? 2 : 11), "wrong MMIO byte order");
                if (ack) { ++beats; held = 0; } else ++held;
            };
            verify(dut.r3d_bus_req, dut.r3d_bus_region, dut.r3d_bus_wdata, ready,
                   dut.r3d_bus_addr, 0xfffff, dut.r3d_bus_be);
            verify(dut.r3d_tex_fifo_req, 3, dut.r3d_tex_fifo_wdata, ready);
            verify(dut.r3d_tex_port_we, 4, dut.r3d_tex_port_wdata, true);
            verify(dut.r3d_cfg_we, 5, dut.r3d_cfg_wdata, true, dut.r3d_cfg_addr, 3);
            verify(dut.tg_vram_bus_req, 6, dut.tg_vram_bus_wdata, ready,
                   dut.tg_vram_bus_addr, 0x3ffff, dut.tg_vram_bus_be);
            verify(dut.tg_pal_bus_req, 7, dut.tg_pal_bus_wdata, ready,
                   dut.tg_pal_bus_addr, 0x7fff, dut.tg_pal_bus_be);
            verify(dut.tg_reg_req, 8, dut.tg_reg_wdata, true, dut.tg_reg_addr, 31);
            verify(dut.pci_addr_we, 9, dut.pci_addr_wdata, true);
            verify(dut.pci_data_req, 10, dut.pci_data_wdata, ready, 0, 0, dut.pci_data_be);
            if (dut.d_ack) break;
            tick();
        }
        check(dut.d_ack && beats == (target == 9 ? 1u : 2u), "missing MMIO transfer");
        dut.d_req = 0;
        tick();
    }
    std::puts("PASS: peripheral beat routing and backpressure");

    // Change owner and width between consecutive reads. Narrow reads
    // must not see the other word left by an earlier transfer.
    dut.d_we = dut.scsi_dma_we = 0;
    dut.r3d_bus_ack = 0;
    auto read = [&](unsigned owner, uint32_t addr, uint8_t enables, uint64_t expected) {
        dut.d_req = owner == 0;
        dut.i_req = owner == 1;
        dut.scsi_dma_req = owner == 2;
        dut.d_addr = addr >> 3;
        dut.i_addr = dut.scsi_dma_addr = addr >> 2;
        dut.d_be = enables;
        dut.scsi_dma_be = enables & 15;
        for (unsigned n = 0; n < 48; ++n, ++step) {
            dut.r3d_stat_rdata = 0x12345670 | dut.r3d_stat_addr;
            dut.scsi_reg_rdata = 0x80 | dut.scsi_reg_addr;
            dut.r3d_bus_rdata = 0x01234560 | (dut.r3d_bus_addr & 15);
            dut.r3d_bus_ack = dut.r3d_bus_req && n % 5 == 4;
            tick();
            if (!(dut.i_ack || dut.d_ack || dut.scsi_dma_ack)) continue;
            check(dut.d_ack == dut.d_req && dut.i_ack == dut.i_req &&
                  dut.scsi_dma_ack == dut.scsi_dma_req, "MMIO reply to wrong port");
            auto data = owner == 0 ? dut.d_rdata : owner == 1 ? dut.i_rdata : dut.scsi_dma_rdata;
            check(data == expected, "wrong MMIO readback");
            dut.d_req = dut.i_req = dut.scsi_dma_req = dut.r3d_bus_ack = 0;
            tick();
            return;
        }
        check(false, "MMIO read timed out");
    };
    read(0, 0x84000020, 0xff, 0x7856341279563412ULL);
    read(2, 0x84000024, 0x0f, 0x79563412);
    read(1, 0x84000020, 0x0f, 0x78563412);
    read(0, 0x84000020, 0x0f, 0x0000000079563412ULL);
    read(0, 0x84000020, 0xf0, 0x7856341200000000ULL);
    read(0, 0x84000020, 0x00, 0);
    read(0, 0x8c000008, 0xff, 0x6245230163452301ULL);
    read(1, 0x8c00000c, 0x0f, 0x63452301);
    read(2, 0x8c000008, 0x0f, 0x62452301);
    read(0, 0xc0000010, 0x9a, 0x9000009394009600ULL);
    read(0, 0xc0000010, 0x03, 0x9697);
    read(2, 0xc0000010, 0x0f, 0x90919293);
    read(1, 0xc0000014, 0x0f, 0x94959697);
    std::puts("PASS: mixed-width MMIO replies to all masters");

    // Step 2.x PCI Dev 16 CROM expansion window (0xC300_0000..0xC37F_FFFF)
    // and bank select mirror (0xC380_0000 -> sys_regs 4'h2).
    dut.rst = 1;
    dut.d_req = dut.i_req = dut.scsi_dma_req = dut.sys_mem_ack = 0;
    dut.d_fill = dut.i_fill = 0;
    dut.step20 = 1;
    dut.crom_bank = 3;
    tick();
    dut.rst = 0;

    // 1. step20 == 1: read from 0xC37F_E000 routes to sys_mem region 2, bank 3.
    const uint64_t exp_c3 = 0x1122334455667788ULL;
    dut.d_req = 1;
    dut.d_we = 0;
    dut.d_addr = 0xC37FE000u >> 3;
    dut.d_be = 0xFF;
    tick();
    check(dut.sys_mem_req && !dut.sys_mem_we && dut.sys_mem_region == 2 &&
          dut.sys_mem_addr == ((3u << 20) | (0x7FE000u >> 3)),
          "step20 0xC37FE000 read did not route to banked CROM bank 3");
    for (unsigned i = 0; i < 8; ++i) dut.sys_mem_line[i] = 0;
    dut.sys_mem_line[7] = uint32_t(exp_c3 >> 32);
    dut.sys_mem_line[6] = uint32_t(exp_c3);
    dut.sys_mem_ack = 1;
    tick();
    check(dut.d_ack && dut.d_rdata == exp_c3, "step20 0xC37FE000 read data mismatch");
    dut.d_req = dut.sys_mem_ack = 0;
    tick();

    // Write to 0xC300_0000 is read-only and silently ignored.
    dut.d_req = 1;
    dut.d_we = 1;
    dut.d_addr = 0xC3000000u >> 3;
    dut.d_be = 0xFF;
    dut.d_wdata = 0xDEADBEEFCAFEBABEULL;
    tick();
    check(dut.d_ack && !dut.sys_mem_req, "step20 0xC3000000 write was not ignored as RO");
    dut.d_req = dut.d_we = 0;
    tick();

    // 2. step20 == 1: byte write to 0xC380_0000 mirrors sys_regs addr 4'h2 (crom_bank_reg).
    dut.d_req = 1;
    dut.d_we = 1;
    dut.d_addr = 0xC3800000u >> 3;
    dut.d_be = 0x80;
    dut.d_wdata = 0xFC00000000000000ULL;
    bool saw_sys_reg = false;
    for (unsigned n = 0; n < 8; ++n) {
        tick();
        if (dut.sys_reg_req) {
            check(dut.sys_reg_we && dut.sys_reg_addr == 2 && dut.sys_reg_wdata == 0xFC,
                  "step20 0xC3800000 write did not mirror sys_regs[2]");
            saw_sys_reg = true;
        }
        if (dut.d_ack) break;
    }
    check(saw_sys_reg && dut.d_ack, "step20 0xC3800000 write missing sys_reg_req or d_ack");
    dut.d_req = dut.d_we = 0;
    tick();

    // 3. step20 == 0: read from 0xC300_0000 must NOT route to sys_mem region 2.
    dut.step20 = 0;
    dut.d_req = 1;
    dut.d_we = 0;
    dut.d_addr = 0xC3000000u >> 3;
    dut.d_be = 0xF0;
    bool got_ack = false;
    for (unsigned n = 0; n < 8; ++n) {
        tick();
        check(!dut.sys_mem_req, "step20==0 0xC3000000 read wrongly routed to sys_mem");
        if (dut.d_ack) {
            check(dut.d_rdata == 0xFFFFFFFF00000000ULL,
                  "step20==0 0xC3000000 read did not return unmapped 0xFFFFFFFF");
            got_ack = true;
            break;
        }
    }
    check(got_ack, "step20==0 0xC3000000 read timed out");
    dut.d_req = 0;
    tick();
    std::puts("PASS: Step 2.x 0xC300_0000 CROM expansion window and 0xC380_0000 bank mirror");
}
