// SPDX-License-Identifier: GPL-3.0-or-later
// Bit-exact Verilator testbench for r3d_tex_upload against RefRenderer::write_tex_port.
#include "Vr3d_tex_upload.h"
#include "verilated.h"
#include "r3d_ref.hpp"

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <vector>

static uint32_t encode_hdr(int x_px, int y_px, int page, int wc, int hc,
                           int type, bool b16, bool wmsb, bool wlsb) {
    return (uint32_t(x_px / 32) & 0x3Fu) |
           ((uint32_t(y_px / 32) & 0x1Fu) << 7) |
           ((uint32_t(wc) & 7u) << 14) |
           ((uint32_t(hc) & 7u) << 17) |
           ((uint32_t(page) & 1u) << 20) |
           (wlsb ? (1u << 21) : 0u) |
           (wmsb ? (1u << 22) : 0u) |
           (b16  ? (1u << 23) : 0u) |
           ((uint32_t(type) & 0xFFu) << 24);
}

static void require(bool ok, const char* message) {
    if (!ok) {
        std::fprintf(stderr, "FAIL: %s\n", message);
        std::exit(1);
    }
}

static void tick(Vr3d_tex_upload* top) {
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
}

static uint64_t run_upload(Vr3d_tex_upload* top, const std::vector<uint32_t>& vrom,
                           std::vector<uint16_t>& tex_ram, uint32_t addr, std::mt19937& rng,
                           uint32_t hdr, size_t expected_writes, bool direct_en = false) {
    top->vrom_ack = 0;
    top->tex_ack = 0;
    top->vrom_word_addr = addr;
    top->direct_en = direct_en ? 1 : 0;
    top->direct_hdr = hdr;
    top->start = 1;
    tick(top);
    top->start = 0;

    // Change the command inputs immediately. All subsequent requests
    // must use the latched header and address.
    top->direct_hdr = ~hdr;
    top->vrom_word_addr = 0;
    top->direct_en = !direct_en;
    size_t reads = 0, writes = 0;
    unsigned final_stalls = 0;
    bool overlap = false, replaced = false;
    int vwait = 0, twait = 0;
    uint64_t cycles = 0;
    while (cycles < 2000000) {
        require(top->busy, "idle before completion");
        const uint32_t va = top->vrom_addr, ta = top->tex_addr;
        const uint16_t data = top->tex_wdata;
        const uint8_t be = top->tex_be;
        overlap |= top->vrom_req && top->tex_req;
        top->vrom_ack = 0;
        top->tex_ack = 0;
        if (top->vrom_req) {
            if (vwait == 0) {
                top->vrom_ack = 1;
                top->vrom_rdata = (top->vrom_addr < vrom.size()) ? vrom[top->vrom_addr] : 0;
                ++reads;
                vwait = (reads % 97 == 0) ? 13 : int(rng() % 3);
            } else {
                vwait--;
            }
        }
        if (top->tex_req) {
            require(writes < expected_writes, "unexpected write");
            require(be == ((hdr & (1u << 23)) ? 3 : ((hdr >> 21) & 3)), "byte enables");
            if (writes + 1 == expected_writes && final_stalls < 17) {
                ++final_stalls;
            } else if (twait == 0) {
                top->tex_ack = 1;
                if (ta < tex_ram.size()) {
                    uint16_t old = tex_ram[ta];
                    if (top->tex_be & 1) old = uint16_t((old & 0xFF00u) | (top->tex_wdata & 0x00FFu));
                    if (top->tex_be & 2) old = uint16_t((old & 0x00FFu) | (top->tex_wdata & 0xFF00u));
                    tex_ram[ta] = old;
                }
                ++writes;
                twait = (writes % 61 == 0) ? 19 : int(rng() % 3);
            } else {
                twait--;
            }
        }
        const bool waiting_read = top->vrom_req && !top->vrom_ack;
        const bool waiting_write = top->tex_req && !top->tex_ack;
        tick(top);
        cycles++;
        if (waiting_read)
            require(top->vrom_req && top->vrom_addr == va, "read changed while stalled");
        if (waiting_write)
            require(top->tex_req && top->tex_addr == ta && top->tex_be == be &&
                    top->tex_wdata == data, "write changed while stalled");
        replaced |= top->tex_ack && top->tex_req;
        if (top->done) {
            require(!top->busy && !top->vrom_req && !top->tex_req, "unfinished transfer");
            require(writes == expected_writes, "wrong write count");
            // In these cases each pair uses one read, including the row
            // revisits in byte mode. Headerless transfers skip two words.
            require(reads == expected_writes / 2 + (direct_en ? 0 : 2), "wrong read count");
            if (writes) {
                require(final_stalls == 17, "final write was not stalled");
                require(overlap && replaced, "missing source or write overlap");
            }
            return cycles;
        }
    }
    std::fprintf(stderr, "TIMEOUT uploading VROM addr 0x%x\n", addr);
    std::exit(2);
}

static void write_pkt(std::vector<uint32_t>& vrom, uint32_t base, uint32_t hdr,
                      const std::vector<uint16_t>& payload) {
    size_t u32_cnt = (payload.size() + 1) / 2;
    uint32_t nwords = uint32_t(2 + u32_cnt);
    vrom[base] = nwords * 8u;
    vrom[base + 1] = hdr;
    for (size_t i = 0; i < u32_cnt; i++) {
        uint16_t lo = payload[i * 2];
        uint16_t hi = (i * 2 + 1 < payload.size()) ? payload[i * 2 + 1] : 0;
        vrom[base + 2 + i] = uint32_t(lo) | (uint32_t(hi) << 16);
    }
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    auto* top = new Vr3d_tex_upload;
    top->rst = 1; top->start = 0; top->direct_en = 0; top->direct_hdr = 0; top->vrom_ack = 0; top->tex_ack = 0;
    for (int i = 0; i < 3; i++) { top->clk = 0; top->eval(); top->clk = 1; top->eval(); }
    top->rst = 0;

    r3d_ref::RefRenderer ref;
    std::vector<uint16_t> dut_tex(r3d_ref::TEX_RAM_TEXELS, 0);
    std::mt19937 rng(0x1337C0DEu);

    auto make_payload = [&](size_t n_u16) {
        std::vector<uint16_t> p(n_u16);
        for (auto& x : p) x = uint16_t(rng());
        return p;
    };

    struct Case { const char* name; uint32_t addr; uint32_t hdr; size_t n_u16; };
    std::vector<Case> cases = {
        { "16b_type01_32x32_p0",   0x0100, encode_hdr(0,   0,   0, 0, 0, 0x01, true,  false, false), 32*32 },
        { "16b_type00_32x32_mips", 0x1000, encode_hdr(64,  32,  0, 0, 0, 0x00, true,  false, false), 32*32 + 16*16 + 8*8 + 4*4 },
        { "16b_type00_64x32_p1",   0x2000, encode_hdr(128, 64,  1, 1, 0, 0x00, true,  false, false), 64*32 + 32*16 + 16*8 + 8*4 + 4*2 },
        { "16b_type02_miponly",    0x4000, encode_hdr(32,  0,   0, 0, 0, 0x02, true,  false, false), 16*16 + 8*8 + 4*4 },
        { "8b_lsb_type01_32x32",   0x5000, encode_hdr(192, 0,   0, 0, 0, 0x01, false, false, true),  (32*32)/2 },
        { "8b_msb_type00_32x32",   0x6000, encode_hdr(192, 0,   0, 0, 0, 0x00, false, true,  false), ((32*32) + (16*16) + (8*8) + (4*4))/2 },
        { "8b_both_type01_32x32",  0x7000, encode_hdr(256, 32,  1, 0, 0, 0x01, false, true,  true),  (32*32)/2 },
        { "8b_none_noop",          0x8000, encode_hdr(256, 64,  0, 0, 0, 0x01, false, false, false), (32*32)/2 },
        { "16b_type00_128x128",    0x10001, encode_hdr(512, 0, 0, 2, 2, 0x00, true, true, true), 21844 },
        { "16b_short_packet",      0xA000, encode_hdr(64, 128, 1, 0, 0, 0x01, true, false, false), 64 },
        { "type80_gamma_noop",     0x9000, encode_hdr(0,   0,   0, 0, 0, 0x80, true,  false, false), 256 },
    };

    for (const auto& c : cases) {
        auto payload = make_payload(c.n_u16);
        write_pkt(ref.vrom, c.addr, c.hdr, payload);
        ref.write_tex_port(c.addr);
        const bool enabled = (c.hdr >> 24) <= 2 && ((c.hdr >> 21) & 7);
        const size_t writes = !enabled ? 0 : c.n_u16 * ((c.hdr & (1u << 23)) ? 1 : 2);
        uint64_t cyc = run_upload(top, ref.vrom, dut_tex, c.addr, rng, c.hdr, writes);

        int mismatches = 0;
        for (size_t i = 0; i < r3d_ref::TEX_RAM_TEXELS; i++) {
            if (dut_tex[i] != ref.tex_ram[i]) {
                if (mismatches < 5) {
                    std::fprintf(stderr, "MISMATCH %s idx=%zu (p=%zu y=%zu x=%zu) got=%04x exp=%04x\n",
                                 c.name, i, i / (2048*1024), (i / 2048) % 1024, i % 2048,
                                 dut_tex[i], ref.tex_ram[i]);
                }
                mismatches++;
            }
        }
        std::printf("  %-24s %s  (%llu cycles)\n", c.name, mismatches == 0 ? "PASS" : "FAIL",
                    (unsigned long long)cyc);
        if (mismatches) return 1;
    }

    // Step 1.5 direct headerless upload test (no 2-word [len, hdr] prefix).
    {
        uint32_t base = 0xB000;
        uint32_t hdr = encode_hdr(320, 64, 1, 0, 0, 0x01, true, false, false);
        auto payload = make_payload(32 * 32);
        for (size_t i = 0; i < payload.size() / 2; i++) {
            ref.vrom[base + i] = uint32_t(payload[i * 2]) | (uint32_t(payload[i * 2 + 1]) << 16);
        }
        ref.upload_texture(hdr, payload.data(), payload.size());
        // Abort with a blocked write and a simultaneous outstanding read.
        // Leave the first word buffered, then stall the second texel.
        top->vrom_word_addr = base;
        top->direct_en = 1;
        top->direct_hdr = hdr;
        top->tex_ack = top->vrom_ack = 0;
        top->start = 1;
        tick(top);
        top->start = 0;
        bool first = true;
        for (int i = 0; i < 32 && !(top->tex_req && top->vrom_req); ++i) {
            top->vrom_ack = top->vrom_req;
            top->vrom_rdata = ~ref.vrom[top->vrom_addr];
            top->tex_ack = top->tex_req && first;
            if (top->tex_ack) first = false;
            tick(top);
        }
        require(top->tex_req && top->vrom_req, "reset did not exercise both ports");
        top->tex_ack = top->vrom_ack = 0;
        top->rst = 1;
        tick(top);
        top->rst = 0;
        require(!top->tex_req && !top->vrom_req && !top->busy && !top->done, "reset");
        uint64_t cyc = run_upload(top, ref.vrom, dut_tex, base, rng, hdr, payload.size(), true);
        int mismatches = 0;
        for (size_t i = 0; i < r3d_ref::TEX_RAM_TEXELS; i++) {
            if (dut_tex[i] != ref.tex_ram[i]) mismatches++;
        }
        std::printf("  %-24s %s  (%llu cycles)\n", "step15_direct_16b_p1", mismatches == 0 ? "PASS" : "FAIL",
                    (unsigned long long)cyc);
        if (mismatches) return 1;
    }

    delete top;
    std::printf("PASS: r3d_tex_upload (bit-exact across all %zu cases / 8 MiB tex_ram)\n", cases.size() + 1);
    return 0;
}
