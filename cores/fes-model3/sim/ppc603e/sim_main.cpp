// SPDX-License-Identifier: GPL-3.0-or-later
// Verilator harness for the FES PowerPC 603e integer core.
// Supports three modes:
//   random  : runs a gen.py P603 image and dumps OUT_BASE for compare.py
//   except  : runs a flat ELF/bin loaded at 0xFFF0_0000/0x0001_0000 and checks MAILBOX
//   prog    : runs a flat C torture binary and checks MAILBOX checksum against expected

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <random>
#include <string>
#include <unordered_map>
#include <vector>

#include "Vppc603e.h"
#include "verilated.h"

static constexpr uint32_t CODE_BASE   = 0x00010000u;
static constexpr uint32_t DESC_BASE   = 0x00100000u;
static constexpr uint32_t ARENA_BASE  = 0x00800000u;
static constexpr uint32_t OUT_BASE    = 0x00A00000u;
static constexpr uint32_t MAILBOX     = 0x00F00000u;
static constexpr uint32_t VEC_LO_BASE = 0x00000000u;
static constexpr uint32_t VEC_HI_BASE = 0xFFF00000u;

static inline uint32_t be32(const uint8_t *p) {
    return (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) | uint32_t(p[3]);
}

// Sparse paged memory (64 KiB pages) so high reset vectors and low RAM both work.
struct SparseMem {
    std::unordered_map<uint32_t, std::vector<uint8_t>> pages;
    static constexpr uint32_t PAGE_SIZE = 0x10000u;

    void ensure(uint32_t addr, uint32_t len) {
        if (len == 0) return;
        uint32_t p0 = addr & ~(PAGE_SIZE - 1);
        uint32_t p1 = (addr + len - 1) & ~(PAGE_SIZE - 1);
        for (uint32_t p = p0; ; p += PAGE_SIZE) {
            if (!pages.count(p)) pages[p].assign(PAGE_SIZE, 0);
            if (p == p1) break;
        }
    }

    uint8_t read8(uint32_t addr) const {
        auto it = pages.find(addr & ~(PAGE_SIZE - 1));
        if (it == pages.end()) return 0;
        return it->second[addr & (PAGE_SIZE - 1)];
    }

    void write8(uint32_t addr, uint8_t v) {
        uint32_t p = addr & ~(PAGE_SIZE - 1);
        auto &pg = pages[p];
        if (pg.empty()) pg.assign(PAGE_SIZE, 0);
        pg[addr & (PAGE_SIZE - 1)] = v;
    }

    void write_blob(uint32_t addr, const uint8_t *data, size_t len) {
        for (size_t i = 0; i < len; i++) write8(addr + uint32_t(i), data[i]);
    }

    uint32_t read32_be(uint32_t addr) const {
        return (uint32_t(read8(addr)) << 24) | (uint32_t(read8(addr + 1)) << 16) |
               (uint32_t(read8(addr + 2)) << 8) | uint32_t(read8(addr + 3));
    }

    uint64_t read64_be(uint32_t addr) const {
        return (uint64_t(read32_be(addr)) << 32) | uint64_t(read32_be(addr + 4));
    }

    void write64_be(uint32_t addr, uint64_t val, uint8_t be) {
        for (int i = 0; i < 8; i++) {
            if (be & (1u << (7 - i))) {
                write8(addr + i, uint8_t((val >> (56 - 8 * i)) & 0xFF));
            }
        }
    }
};

static std::vector<uint8_t> read_file(const std::string &path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) {
        std::cerr << "Cannot open " << path << "\n";
        std::exit(2);
    }
    return std::vector<uint8_t>(std::istreambuf_iterator<char>(f), {});
}

static void tick(Vppc603e *dut) {
    dut->clk = 0;
    dut->eval();
    dut->clk = 1;
    dut->eval();
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    if (argc < 3) {
        std::cerr << "usage: " << argv[0] << " random|except|prog <image> [out.bin] [options]\n";
        return 2;
    }

    std::string mode = argv[1];
    std::string img_path = argv[2];
    std::string out_path;
    bool opt_waits = false;
    bool opt_irq = false;
    bool opt_tb = false;
    bool opt_stats = false;
    uint32_t opt_trace = 0;
    uint32_t seed = 1;
    uint64_t max_cycles = 20000000ULL;
    uint32_t expect_val = 0x600DCAFEu;
    bool has_expect = false;
    bool expect_checkstop = false;

    for (int i = 3; i < argc; i++) {
        std::string a = argv[i];
        if (a == "--waits") opt_waits = true;
        else if (a == "--irq") opt_irq = true;
        else if (a == "--tb") opt_tb = true;
        else if (a == "--stats") opt_stats = true;
        else if (a == "--trace" && i + 1 < argc) opt_trace = uint32_t(std::stoul(argv[++i]));
        else if (a == "--seed" && i + 1 < argc) seed = uint32_t(std::stoul(argv[++i]));
        else if (a == "--max" && i + 1 < argc) max_cycles = std::stoull(argv[++i]);
        else if (a == "--expect" && i + 1 < argc) {
            expect_val = uint32_t(std::stoul(argv[++i], nullptr, 0));
            has_expect = true;
        } else if (a == "--expect-checkstop") {
            expect_checkstop = true;
        } else if (out_path.empty()) out_path = a;
    }

    SparseMem mem;
    uint32_t ntests = 0, out_stride = 0;

    auto img = read_file(img_path);
    if (mode == "random") {
        if (img.size() < 36 || std::memcmp(img.data(), "P603", 4) != 0) {
            std::cerr << "Invalid P603 image\n";
            return 2;
        }
        ntests     = be32(&img[4]);
        out_stride = be32(&img[8]);
        uint32_t cl = be32(&img[12]);
        uint32_t rl = be32(&img[16]);
        uint32_t il = be32(&img[20]);
        uint32_t dl = be32(&img[24]);
        uint32_t al = be32(&img[28]);
        uint32_t tl = be32(&img[32]);
        size_t p = 36;
        mem.write_blob(CODE_BASE, &img[p], cl); p += cl;
        mem.write_blob(VEC_HI_BASE + 0x100, &img[p], rl); p += rl;
        mem.write_blob(VEC_HI_BASE + 0x500, &img[p], il); p += il;
        mem.write_blob(DESC_BASE, &img[p], dl); p += dl;
        mem.write_blob(ARENA_BASE, &img[p], al); p += al;
        mem.write_blob(0x082Cu, &img[p], tl); p += tl;
        mem.ensure(0x00000000, 0x10000);
        uint32_t out_base = (out_stride == 264u) ? 0x01000000u : OUT_BASE;
        mem.ensure(out_base, ntests * out_stride);
        mem.ensure(MAILBOX, 0x1000);
    } else {
        // Simple segment bundle: magic 'FESB', nsegs, then (addr, len, bytes...)
        if (img.size() >= 8 && std::memcmp(img.data(), "FESB", 4) == 0) {
            uint32_t nsegs = be32(&img[4]);
            size_t p = 8;
            for (uint32_t s = 0; s < nsegs; s++) {
                uint32_t addr = be32(&img[p]); p += 4;
                uint32_t len  = be32(&img[p]); p += 4;
                mem.write_blob(addr, &img[p], len);
                p += len;
            }
        } else {
            mem.write_blob(VEC_HI_BASE + 0x100, img.data(), img.size());
        }
        mem.ensure(0x00000000, 0x10000);
        mem.ensure(MAILBOX, 0x1000);
    }

    Vppc603e dut;
    dut.rst = 1;
    dut.int_n = 1;
    dut.smi_n = 1;
    dut.mcp_n = 1;
    dut.sreset_n = 1;
    dut.tb_tick = 0;
    dut.step15 = 0;
    dut.i_ack = 0;
    dut.i_rdata = 0;
    dut.d_ack = 0;
    dut.d_rdata = 0;
    dut.snoop_inv_en = 0;
    dut.snoop_inv_set = 0;

    for (int i = 0; i < 6; i++) tick(&dut);
    dut.rst = 0;

    std::mt19937 rng(seed);
    uint32_t i_wait = 0, d_wait = 0;
    bool i_armed = false, d_armed = false;
    bool done = false;
    bool ext_irq_line = false;
    bool smi_irq_line = false;
    int  mcp_pulse = 0;
    int  sreset_pulse = 0;
    bool hit_checkstop = false;
    uint32_t tb_div = 0;
    uint64_t retired = 0;
    uint64_t ic_hits = 0, ic_misses = 0, dc_hits = 0, dc_misses = 0;
    uint64_t fetch_wait = 0, fetch_overlap = 0, fetch_kill = 0;
    uint32_t mb_val = 0, mb_detail = 0;

    uint64_t cyc = 0;
    for (; cyc < max_cycles; cyc++) {
        // Timebase tick
        if (opt_tb) {
            tb_div++;
            dut.tb_tick = ((tb_div & 3u) == 0);
        } else {
            dut.tb_tick = ((cyc & 3u) == 0);
        }

        // Random external interrupts for random/prog modes
        if (opt_irq && !ext_irq_line && (rng() & 0x3FFu) == 0) {
            ext_irq_line = true;
        }
        dut.int_n = ext_irq_line ? 0 : 1;
        dut.smi_n = smi_irq_line ? 0 : 1;
        if (mcp_pulse > 0) { dut.mcp_n = 0; mcp_pulse--; }
        else { dut.mcp_n = 1; }
        if (sreset_pulse > 0) { dut.sreset_n = 0; sreset_pulse--; }
        else { dut.sreset_n = 1; }

        // Instruction bus handshake (hold request until ack)
        dut.i_ack = 0;
        if (dut.i_req) {
            if (!i_armed) {
                i_armed = true;
                i_wait = opt_waits ? (rng() % 4u) : 0u;
            }
            if (i_wait == 0) {
                uint32_t addr = uint32_t(dut.i_addr) << 2;
                dut.i_rdata = mem.read32_be(addr);
                dut.i_ack = 1;
                i_armed = false;
            } else {
                i_wait--;
            }
        } else {
            i_armed = false;
        }

        // Data bus handshake
        dut.d_ack = 0;
        if (dut.d_req) {
            if (!d_armed) {
                d_armed = true;
                d_wait = opt_waits ? (rng() % 4u) : 0u;
            }
            if (d_wait == 0) {
                uint32_t addr = uint32_t(dut.d_addr) << 3;
                if (dut.d_we) {
                    uint8_t be = uint8_t(dut.d_be);
                    uint64_t wdata = uint64_t(dut.d_wdata);
                    mem.write64_be(addr, wdata, be);
                    // Mailbox side effects
                    if (addr == MAILBOX) {
                        if (be & 0xF0) {
                            mb_val = uint32_t(wdata >> 32);
                            if (mb_val != 0) done = true;
                        }
                        if (be & 0x0F) {
                            uint32_t cmd = uint32_t(wdata & 0xFFFFFFFFu);
                            if (cmd == 0) ext_irq_line = false;
                            else if (cmd == 1) ext_irq_line = true;
                            else if (cmd == 2) smi_irq_line = false;
                            else if (cmd == 3) smi_irq_line = true;
                            else if (cmd == 4) mcp_pulse = 2;
                            else if (cmd == 5) sreset_pulse = 2;
                            mb_detail = cmd;
                        }
                    } else if (addr == MAILBOX + 8) {
                        if (be & 0xF0) mb_detail = uint32_t(wdata >> 32);
                    }
                } else {
                    dut.d_rdata = mem.read64_be(addr);
                }
                dut.d_ack = 1;
                d_armed = false;
            } else {
                d_wait--;
            }
        } else {
            d_armed = false;
        }

        dut.clk = 0;
        dut.eval();
        const bool lsu_stalled = dut.dbg_lsu_stall;
        const bool fill_ack = dut.i_ack && dut.i_fill;
        dut.clk = 1;
        dut.eval();
        if ((dut.dbg_if_wait && lsu_stalled) || (dut.dbg_if_lsu && !lsu_stalled) ||
            (dut.dbg_if_kill && !fill_ack)) {
            std::cerr << "invalid fetch event at " << cyc << "\n";
            return 1;
        }
        fetch_wait += dut.dbg_if_wait;
        fetch_overlap += dut.dbg_if_lsu;
        fetch_kill += dut.dbg_if_kill;
        if (dut.dbg_ic_hit)  ic_hits++;
        if (dut.dbg_ic_miss) ic_misses++;
        if (dut.dbg_dc_hit)  dc_hits++;
        if (dut.dbg_dc_miss) dc_misses++;
        if (dut.checkstop) {
            hit_checkstop = true;
            done = true;
        }
        if (dut.dbg_retire) {
            if (retired < opt_trace) {
                std::printf("  [%4llu] pc=0x%08x inst=0x%08x\n",
                            (unsigned long long)retired, dut.dbg_pc, dut.dbg_inst);
            }
            retired++;
        }
        if (done) break;
    }

    if (!done) {
        std::cerr << "FAIL (" << mode << "): timeout after " << cyc
                  << " cycles, retired=" << retired
                  << " last_pc=0x" << std::hex << dut.dbg_pc << std::dec << "\n";
        return 1;
    }

    if (mode == "random") {
        if (mb_val != 0x600DCAFEu) {
            std::cerr << "FAIL (random): mailbox=0x" << std::hex << mb_val << std::dec << "\n";
            return 1;
        }
        if (!out_path.empty()) {
            std::ofstream f(out_path, std::ios::binary);
            std::vector<uint8_t> buf(ntests * out_stride);
            uint32_t out_base = (out_stride == 264u) ? 0x01000000u : OUT_BASE;
            for (size_t i = 0; i < buf.size(); i++) buf[i] = mem.read8(out_base + uint32_t(i));
            f.write(reinterpret_cast<const char *>(buf.data()), buf.size());
        }
        std::cout << "ran " << ntests << " tests in " << cyc << " cycles (" << retired << " retired)\n";
        return 0;
    }

    if (expect_checkstop) {
        if (!hit_checkstop) {
            std::cerr << "FAIL (" << mode << "): checkstop did not assert (mb=0x"
                      << std::hex << mb_val << " detail=0x" << mb_detail << std::dec << ")\n";
            return 1;
        }
        std::cout << "PASS (" << mode << "): checkstop in " << cyc << " cycles (" << retired << " retired)\n";
        return 0;
    }

    if (hit_checkstop) {
        std::cerr << "FAIL (" << mode << "): unexpected checkstop at cycle " << cyc << "\n";
        return 1;
    }

    if (fetch_kill > ic_misses) {
        std::cerr << "discarded more demand responses than I-cache misses\n";
        return 1;
    }
    if (opt_stats)
        std::cout << "fetch wait=" << fetch_wait << " overlap=" << fetch_overlap
                  << " killed=" << fetch_kill << "\n";
    if (has_expect) {
        if (mb_val != expect_val) {
            std::cerr << "FAIL (" << mode << "): got=0x" << std::hex << mb_val
                      << " expect=0x" << expect_val << " detail=0x" << mb_detail << std::dec << "\n";
            return 1;
        }
        std::cout << "PASS (" << mode << "): 0x" << std::hex << mb_val << std::dec
                  << " in " << cyc << " cycles (" << retired << " retired)\n";
        if (opt_stats) {
            uint64_t itot = ic_hits + ic_misses;
            uint64_t dtot = dc_hits + dc_misses;
            std::printf("  cache stats: I hit=%llu miss=%llu (%.1f%%)  D hit=%llu miss=%llu (%.1f%%)\n",
                        (unsigned long long)ic_hits, (unsigned long long)ic_misses,
                        itot ? 100.0 * ic_hits / itot : 0.0,
                        (unsigned long long)dc_hits, (unsigned long long)dc_misses,
                        dtot ? 100.0 * dc_hits / dtot : 0.0);
        }
        return 0;
    }

    if (mb_val != 0x600DCAFEu) {
        std::cerr << "FAIL (" << mode << "): mailbox=0x" << std::hex << mb_val
                  << " detail=0x" << mb_detail << std::dec << "\n";
        return 1;
    }
    std::cout << "PASS (" << mode << "): " << cyc << " cycles (" << retired << " retired)\n";
    if (opt_stats) {
        uint64_t itot = ic_hits + ic_misses;
        uint64_t dtot = dc_hits + dc_misses;
        std::printf("  cache stats: I hit=%llu miss=%llu (%.1f%%)  D hit=%llu miss=%llu (%.1f%%)\n",
                    (unsigned long long)ic_hits, (unsigned long long)ic_misses,
                    itot ? 100.0 * ic_hits / itot : 0.0,
                    (unsigned long long)dc_hits, (unsigned long long)dc_misses,
                    dtot ? 100.0 * dc_hits / dtot : 0.0);
    }
    return 0;
}
