// SPDX-License-Identifier: GPL-3.0-or-later
// Focused unit test for m3_bankb_axi regressions (PR #10 Codex review):
//   1. Duplicate bulk-clear guard: holding fb_clr_req high across the
//      fb_clr_ack edge (matching r3d_raster.ST_CLEAR_BULK) executes exactly
//      1,488 color FB bursts, and a back-to-back depth clear executes exactly
//      1,488 depth/stencil bursts with zero duplicate bursts.
//   2. On-chip Tilegen Palette snoop coherence:
//      - Single-word loader write to 0x0150_0000..0x0151_FFFF pulses exactly
//        one tg_pal_snoop_we with exact addr/be/wdata.
//      - Loader write outside palette window emits zero snoops.
//      - 32-byte loader clear beat to palette window under 1-cycle AXI B
//        latency emits all 8 tg_pal_snoop_we pulses (words 0..7, be=3, data=0)
//        and defers ldr_ack until the 8th pulse completes.

#include "Vm3_bankb_axi.h"
#include "verilated.h"

#include <cstdint>
#include <cstdio>
#include <deque>
#include <vector>

struct SnoopEv {
    uint16_t addr;
    uint8_t  be;
    uint16_t wdata;
};

struct AwRec {
    uint32_t addr;
    uint32_t len;
};

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    auto* top = new Vm3_bankb_axi;

    int fails = 0;
    auto chk = [&](const char* name, bool ok, uint32_t got) {
        std::printf("  %-36s %s (got=0x%X)\n", name, ok ? "PASS" : "FAIL", got);
        if (!ok) fails++;
    };

    // Zero all inputs
    top->clk = 0;
    top->rst = 1;
    top->guest_rst = 1;
    top->memory_ready = 1;
    top->tri_wr_req = top->tri_rd_req = 0;
    top->tri_wr_addr = top->tri_rd_addr = top->tri_rd_four = 0;
    for (int i = 0; i < 8; ++i) top->tri_wr_data[i] = 0;
    top->sys_mem_req = 0; top->sys_mem_we = 0; top->sys_mem_region = 0; top->sys_mem_addr = 0;
    top->sys_mem_be = 0; top->sys_mem_wdata = 0;
    top->r3d_mem_req = 0; top->r3d_mem_we = 0; top->r3d_mem_region = 0; top->r3d_mem_addr = 0;
    top->r3d_mem_be = 0; top->r3d_mem_wdata = 0;
    top->tex_req = 0; top->tex_addr = 0; top->tex_wdata = 0; top->tex_be = 0;
    top->tc_mem_req = 0; top->tc_mem_addr = 0; top->tc_mem_next = 0;
    top->fb_rd_req = 0; top->fb_rd_need_rgba = 0; top->fb_rd_addr = 0;
    top->fb_wr_req = 0; top->fb_wr_addr = 0; top->fb_wr_rgba_we = 0; top->fb_wr_rgba = 0;
    top->fb_wr_mark = 0; top->fb_wr_ds_we = 0; top->fb_wr_depth = 0; top->fb_wr_stencil = 0;
    top->fb_clr_req = 0; top->fb_clr_is_fb = 0;
    top->fb_clr_left = 0; top->fb_clr_right = 496;
    top->fb_clr_top = 0; top->fb_clr_bottom = 384; top->fb_clr_rgba = 0;
    top->fb_frame_start = 0; top->fb_frame_done = 0; top->fb_scan_sof = 0;
    top->fb_scan_req = 0; top->fb_scan_addr = 0;
    top->fb_flush = 0; top->fb_vblank = 0;
    top->tg_live_order = 0; top->fb_frame_order = 0; top->fb_pending = 0;
    top->tg_vram_scan = 0; top->tg_snapshot_req = 0;
    top->tg_vram_req = 0; top->tg_vram_we = 0; top->tg_vram_addr = 0; top->tg_vram_be = 0; top->tg_vram_wdata = 0;
    top->tg_pal_req = 0; top->tg_pal_we = 0; top->tg_pal_addr = 0; top->tg_pal_be = 0; top->tg_pal_wdata = 0;
    top->snd_mem_req = 0; top->snd_mem_we = 0; top->snd_mem_region = 0; top->snd_mem_addr = 0;
    top->snd_mem_be = 0; top->snd_mem_wdata = 0;
    top->ldr_req = 0; top->ldr_we = 0; top->ldr_clear_beat = 0; top->ldr_addr = 0;
    top->ldr_be = 0; top->ldr_wdata = 0;
    top->axi_awready = 1; top->axi_wready = 1; top->axi_bvalid = 0; top->axi_bresp = 0;
    top->axi_arready = 1; top->axi_rvalid = 0; top->axi_rresp = 0; top->axi_rlast = 0;
    for (int i = 0; i < 8; i++) top->axi_rdata[i] = 0;

    std::deque<AwRec> aw_q;
    std::deque<int>   b_q;
    std::deque<bool>  w_q;
    int b_delay = 2;
    uint32_t w_beats_in_burst = 0;
    uint32_t fb_clr_bursts = 0, ds_clr_bursts = 0;
    std::vector<SnoopEv> snoops;
    bool b_fast = false; // true: 1-cycle B latency

    bool scan_fresh = false, sys_write = false;
    uint32_t draw_base = 0, scan_base = 0;
    auto tick = [&]() {
        // A writable system word completes on FIFO admission.
        top->eval();
        sys_write = top->sys_mem_req && top->sys_mem_we && top->sys_mem_ack;
        scan_fresh = top->fb_scan_fresh;
        bool aw_hs = top->axi_awvalid && top->axi_awready;
        uint32_t aw_a = top->axi_awaddr;
        uint32_t aw_l = top->axi_awlen;
        bool w_hs  = top->axi_wvalid && top->axi_wready;
        bool w_last = top->axi_wlast != 0;
        bool b_hs  = top->axi_bvalid && top->axi_bready;

        top->clk = 1;
        top->eval();

        if (b_hs && !b_q.empty()) b_q.pop_front();
        if (aw_hs) {
            if (aw_l == 15 && aw_a >= 0x01C00000 && aw_a < 0x02000000 && !(aw_a & 0xFFFFF))
                draw_base = aw_a;
            aw_q.push_back({aw_a, aw_l});
            if (aw_l == 15u) {
                if (aw_a >= 0x01C00000u && aw_a < 0x02000000u) fb_clr_bursts++;
                if (aw_a >= 0x01800000u && aw_a < 0x01A00000u) ds_clr_bursts++;
            }
        }
        // AXI permits data before address as well as address before data.
        if (w_hs) w_q.push_back(w_last);
        if (!w_q.empty() && !aw_q.empty()) {
            w_last = w_q.front();
            w_q.pop_front();
            w_beats_in_burst++;
            if (w_last || w_beats_in_burst == aw_q.front().len + 1u) {
                aw_q.pop_front();
                w_beats_in_burst = 0;
                b_q.push_back(b_fast ? 0 : b_delay);
            }
        }
        for (auto& d : b_q) {
            if (d > 0) d--;
        }
        if (top->tg_pal_snoop_we) {
            snoops.push_back({uint16_t(top->tg_pal_snoop_addr), uint8_t(top->tg_pal_snoop_be),
                              uint16_t(top->tg_pal_snoop_wdata)});
        }

        top->clk = 0;
        top->axi_bvalid = (!b_q.empty() && b_q.front() == 0) ? 1 : 0;
        top->eval();
    };

    for (int i = 0; i < 4; i++) tick();
    top->rst = 0;
    for (int i = 0; i < 2; i++) tick();

    std::printf("m3_bankb_axi focused regression checks\n");

    // Drain 2048 log entries into live polygon RAM as the host does.
    // Also cover a partial last store and a full overwrite after a
    // partial store. Track AXI addresses and data independently.
    top->guest_rst = 0;
    tick();
    // Finish a short group with a read, with or without guest reset.
    // Also overlap log replay with colour writes to matching lanes.
    for (unsigned mode = 0; mode < 6; ++mode) {
        const unsigned count = mode == 5 ? 256 : mode < 3 ? 2048 : 5;
        const unsigned colours = mode == 5 ? count : 0;
        unsigned pixel = 0, transitions = 0;
        std::vector<uint32_t> rgba(colours), painted(colours);
        constexpr unsigned base = 0x02800000, log = 0x02e20000;
        struct Payload { uint32_t mask, word[8]; };
        std::vector<uint32_t> address, expected(2048), observed(2048);
        std::vector<Payload> payload;
        unsigned pos = 0, cycles = 0, row = 16, reading = 0, first = 0;
        size_t committed = 0;
        bool ok = true, dest = false, reading_poly = false;
        bool check_read = mode == 3 || mode == 4, reset = mode == 4;
        b_delay = 13;
        auto update_word = [](uint32_t& word, unsigned be, uint32_t data) {
            for (int j = 0; j < 4; ++j) {
                if (!(be & (1u << j))) continue;
                uint32_t mask = 255u << (j*8);
                word = (word & ~mask) | (data & mask);
            }
        };
        auto data = [](unsigned n) { return 0x34128765u + 0x09070503u*n; };
        for (; cycles < 30000; ++cycles) {
            const unsigned lane = mode == 2 ? pos/2 : mode == 1 ? pos/4 + (pos%4 == 2) : pos;
            const unsigned be = (mode == 2 ? pos%2 : (mode == 1 && pos%4 == 1)) ? 5 : 15;
            bool readback = pos == count && check_read;
            top->guest_rst = readback && reset;
            top->r3d_mem_req = !top->guest_rst && (pos < count || readback);
            if (top->guest_rst) reset = false;
            top->r3d_mem_we = dest;
            top->r3d_mem_region = (dest || readback) ? 2 : 5;
            top->r3d_mem_addr = readback ? count-1 : dest ? lane : (log - 0x02e00000)/4 + 2*pos;
            top->r3d_mem_be = be;
            top->r3d_mem_wdata = data(pos);
            top->fb_wr_req = pixel < colours;
            top->fb_wr_rgba_we = top->fb_wr_req;
            top->fb_wr_addr = pixel;
            top->fb_wr_rgba = ~data(pixel);
            top->axi_awready = cycles % 4 == 1;
            top->axi_wready = cycles % 4 == 3;
            top->axi_rvalid = row < 16;
            top->axi_rlast = row == 15;
            for (unsigned i = 0; i < 8; ++i)
                top->axi_rdata[i] = reading_poly ? observed[row*8+i] : data(first + row*8 + i);
            top->eval();
            if (top->axi_awvalid && top->axi_awready) {
                ok &= top->axi_awlen == 0;
                address.push_back(top->axi_awaddr);
            }
            if (top->axi_wvalid && top->axi_wready) {
                ok &= top->axi_wlast;
                Payload q{};
                q.mask = top->axi_wstrb;
                for (int i = 0; i < 8; ++i) q.word[i] = top->axi_wdata[i];
                payload.push_back(q);
            }
            while (committed < address.size() && committed < payload.size()) {
                const auto addr = address[committed];
                const auto& q = payload[committed++];
                constexpr unsigned colour = 0x01d00000; // first work slot
                if (committed > 1 && (address[committed-2] < base) != (addr < base))
                    ++transitions;
                if (addr >= colour && addr < colour + 4*colours && !(addr & 31)) {
                    for (int j = 0; j < 8; ++j)
                        update_word(painted[(addr-colour)/4+j], q.mask >> (4*j), q.word[j]);
                    continue;
                }
                if (addr < base || addr >= base + 4*expected.size() || (addr & 31)) {
                    ok = false;
                    continue;
                }
                for (int j = 0; j < 8; ++j)
                    update_word(observed[(addr-base)/4+j], q.mask >> (4*j), q.word[j]);
            }
            if (top->axi_rvalid && top->axi_rready) ++row;
            if (top->axi_arvalid && top->axi_arready) {
                ok &= row == 16 && top->axi_arlen == 15;
                reading_poly = top->axi_araddr == base;
                if (reading_poly) {
                    ok &= readback && b_q.empty() && aw_q.empty() && w_q.empty() &&
                          committed != 0 && observed == expected;
                } else {
                    ok &= top->axi_araddr >= log;
                    first = (top->axi_araddr - log)/4;
                    ++reading;
                }
                row = 0;
            }
            if (top->r3d_mem_req && top->r3d_mem_ack) {
                if (readback) {
                    ok &= reading_poly && uint32_t(top->r3d_mem_rdata) == expected[count-1];
                    check_read = false;
                } else if (dest) {
                    update_word(expected[lane], be, data(pos));
                    ++pos;
                } else {
                    ok &= uint32_t(top->r3d_mem_rdata) == data(2*pos) &&
                          uint32_t(top->r3d_mem_rdata >> 32) == data(2*pos+1);
                }
                if (!readback) dest = !dest;
            }
            tick();
            if (top->fb_wr_req && top->fb_wr_ack) {
                rgba[pixel] = top->fb_wr_rgba;
                ++pixel;
            }
            if (pos == count && pixel == colours && !check_read && row == 16 && top->axi_idle) break;
        }
        ok &= pos == count && !check_read && top->axi_idle && !top->axi_fault && reading >= count/64 &&
              address.size() == payload.size() && b_q.empty() && aw_q.empty() && w_q.empty();
        chk("log_destination_bytes", ok && expected == observed, mode);
        if (colours)
            chk("log_overlap_colour", pixel == colours && painted == rgba && transitions > 32,
                transitions);
        if (!mode) {
            chk("log_destination_writes", address.size() <= count/4, address.size());
            chk("log_destination_cycles", cycles < 3*count, cycles);
        }
        top->axi_awready = top->axi_wready = 1;
        top->axi_rvalid = top->axi_rlast = 0;
        top->r3d_mem_req = top->r3d_mem_we = 0;
        b_delay = 2;
        tick();
    }

    top->fb_wr_req = top->fb_wr_rgba_we = top->fb_wr_addr = top->fb_wr_rgba = 0;
    top->r3d_mem_region = top->r3d_mem_addr = top->r3d_mem_be = top->r3d_mem_wdata = 0;
    top->guest_rst = top->rst = 1;
    for (int i = 0; i < 4; i++) tick();
    top->rst = 0;
    for (int i = 0; i < 2; i++) tick();

    // Test 1: Single-word loader write to palette window (0x0150_0000 + 4*0x123)
    b_fast = true;
    snoops.clear();
    const uint32_t pal_idx = 0x123u;
    const uint32_t pal_byte = 0x01500000u + pal_idx * 4u;
    top->ldr_req = 1;
    top->ldr_we = 1;
    top->ldr_clear_beat = 0;
    top->ldr_addr = pal_byte >> 2;
    top->ldr_be = 0x3u;
    top->ldr_wdata = 0xABCD5678u;
    bool got_ack = false;
    for (int i = 0; i < 50 && !got_ack; i++) {
        tick();
        if (top->ldr_started) top->ldr_req = 0;
        if (top->ldr_ack) got_ack = true;
    }
    top->ldr_req = 0;
    chk("ldr_pal_word_ack", got_ack, got_ack ? 1u : 0u);
    chk("ldr_pal_word_snoop_exact",
        snoops.size() == 1u && snoops[0].addr == pal_idx &&
            snoops[0].be == 0x3u && snoops[0].wdata == 0x5678u,
        uint32_t(snoops.size()));

    // Test 2: Loader write outside palette window emits zero snoops
    snoops.clear();
    top->ldr_req = 1;
    top->ldr_we = 1;
    top->ldr_clear_beat = 0;
    top->ldr_addr = 0x01400010u >> 2; // Tilegen VRAM, not palette
    top->ldr_be = 0xFu;
    top->ldr_wdata = 0x11223344u;
    got_ack = false;
    for (int i = 0; i < 50 && !got_ack; i++) {
        tick();
        if (top->ldr_started) top->ldr_req = 0;
        if (top->ldr_ack) got_ack = true;
    }
    top->ldr_req = 0;
    chk("ldr_non_pal_zero_snoops", got_ack && snoops.empty(), uint32_t(snoops.size()));

    // Test 3: 32-byte loader clear beat to palette window with 1-cycle AXI B latency
    // Must emit all 8 snoop writes for words {base, 0..7} BEFORE asserting ldr_ack.
    b_fast = true;
    snoops.clear();
    const uint32_t clr_base_word = 0x200u; // byte offset 0x800 in 0x0150_0000
    const uint32_t clr_byte = 0x01500000u + clr_base_word * 4u;
    top->ldr_req = 1;
    top->ldr_we = 1;
    top->ldr_clear_beat = 1;
    top->ldr_addr = clr_byte >> 2;
    top->ldr_be = 0xFu;
    top->ldr_wdata = 0xFFFFFFFFu;
    size_t snoops_at_ack = 0;
    got_ack = false;
    for (int i = 0; i < 50 && !got_ack; i++) {
        tick();
        if (top->ldr_started) top->ldr_req = 0;
        if (top->ldr_ack) {
            got_ack = true;
            snoops_at_ack = snoops.size();
        }
    }
    // Wait a few extra cycles to ensure no spurious 9th snoop
    for (int i = 0; i < 10; i++) tick();
    bool sweep_ok = got_ack && snoops_at_ack == 8u && snoops.size() == 8u;
    for (uint16_t k = 0; k < 8u && sweep_ok; k++) {
        sweep_ok = (snoops[k].addr == uint16_t(clr_base_word + k)) &&
                   (snoops[k].be == 0x3u) && (snoops[k].wdata == 0u);
    }
    chk("ldr_pal_clear_8_before_ack", sweep_ok, uint32_t((snoops_at_ack << 8) | snoops.size()));

    // Test 4: Back-to-back bulk clear with r3d_raster-style 1-cycle req deassertion after ack
    top->guest_rst = 0;
    b_fast = false;
    // The spill client uses all eight words in the beat, unlike the
    // narrower posted clients. Hold B late and stall AW and W independently.
    {
        bool ok = true;
        constexpr unsigned beats = 96;
        auto beat = [](unsigned n) { return (0x7fe0 + n) & 0x7fffu; };
        auto pattern = [](unsigned n, unsigned lane) {
            return 0xabc00000u ^ (n * 0x08080808u) ^ (lane * 0x11111111u);
        };
        unsigned posted = 0, address = 0, data = 0, replies = 0, peak = 0;
        b_delay = 48;
        for (unsigned t = 0; t < 3000 && replies < beats; ++t) {
            top->tri_wr_req = posted < beats;
            top->tri_wr_addr = beat(posted);
            for (unsigned j = 0; j < 8; ++j) top->tri_wr_data[j] = pattern(posted, j);
            top->axi_awready = t % 5 > 1;
            top->axi_wready = t % 7 > 2;
            top->eval();
            if (top->tri_wr_grant) ++posted;
            if (top->axi_awvalid && top->axi_awready) {
                ok &= top->axi_awlen == 0 && top->axi_awaddr == 0x03800000 + beat(address) * 32;
                ++address;
            }
            if (top->axi_wvalid && top->axi_wready) {
                ok &= top->axi_wlast && top->axi_wstrb == 0xffffffffu;
                for (unsigned j = 0; j < 8; ++j) ok &= top->axi_wdata[j] == pattern(data, j);
                ++data;
            }
            if (top->axi_bvalid && top->axi_bready) ++replies;
            tick();
            ok &= posted - replies == top->tri_wr_pending;
            if (peak < posted - replies) peak = posted - replies;
        }
        top->tri_wr_req = 0;
        top->axi_awready = top->axi_wready = 1;
        b_delay = 2;
        tick();
        chk("triangle_write_order_and_credits", ok && posted == beats && address == beats &&
            data == beats && replies == beats && peak > 16 && !top->axi_fault, peak);

        // Cancel a burst during guest reset. AXI still owes every beat.
        // Verify that a subsequent guest receives only its own records.
        for (unsigned pass = 0; pass < 4; ++pass) {
            const bool cancel = pass == 2;
            const unsigned size = (pass & 1) ? 4 : 16;
            unsigned first = pass == 0 ? 0x1ffcu : pass == 1 ? 0x1fffu : pass + 2;
            top->axi_arready = 0;
            top->tri_rd_req = 1;
            top->tri_rd_four = size == 16;
            top->tri_rd_addr = first;
            for (int i = 0; i < 200 && !top->axi_arvalid; ++i) tick();
            for (int i = 0; i < 8; ++i) {
                tick();
                ok &= top->axi_arvalid && top->axi_araddr == 0x03800000 + first * 128 &&
                      top->axi_arlen == size - 1 && !top->tri_rd_valid;
            }
            top->axi_arready = 1;
            tick();
            for (unsigned i = 0; i < size; ++i) {
                top->guest_rst = cancel && i == 6;
                if (top->guest_rst) top->tri_rd_req = 0;
                top->axi_rvalid = top->axi_rlast = 0;
                if (i % 3 == 1) tick();
                top->eval();
                ok &= !top->tri_rd_valid;
                top->axi_rvalid = 1;
                top->axi_rlast = i + 1 == size;
                for (unsigned j = 0; j < 8; ++j) top->axi_rdata[j] = pattern(i + pass * 32, j);
                top->eval();
                ok &= top->axi_rready && bool(top->tri_rd_valid) == (!cancel || i < 6);
                if (top->tri_rd_valid) {
                    ok &= top->tri_rd_last == top->axi_rlast;
                    for (unsigned j = 0; j < 8; ++j)
                        ok &= top->tri_rd_data[j] == pattern(i + pass * 32, j);
                }
                tick();
            }
            top->tri_rd_req = top->axi_rvalid = top->axi_rlast = 0;
            tick();
            ok &= !top->axi_arvalid && !top->tri_rd_valid && !top->axi_fault;
        }
        chk("triangle_read_reset_and_alignment", ok && top->axi_idle, top->axi_idle);

        // A sample miss can reserve the next AR while the triangle
        // burst is still returning. Stall AR and keep the two replies
        // separate, including the halfword selection on the sample.
        top->tri_rd_addr = 4;
        top->tri_rd_four = top->tri_rd_req = 1;
        for (int n = 0; n < 20 && !top->axi_arvalid; ++n) tick();
        bool overlap = top->axi_arvalid && top->axi_araddr == 0x03800200 && top->axi_arlen == 15;
        tick();
        top->snd_mem_req = 1;
        top->snd_mem_we = 0;
        top->snd_mem_region = 3;
        top->snd_mem_addr = 0x255;
        for (int n = 0; n < 16; ++n) {
            top->axi_arready = n >= 8;
            top->axi_rvalid = 1;
            top->axi_rlast = n == 15;
            for (int j = 0; j < 8; ++j) top->axi_rdata[j] = pattern(n, j);
            top->eval();
            if (n >= 6 && n <= 8)
                overlap &= top->axi_arvalid && top->axi_araddr == 0x070004a0 && !top->axi_arlen;
            if (n > 8) overlap &= !top->axi_arvalid;
            overlap &= top->axi_rready && top->tri_rd_valid && !top->snd_mem_ack &&
                       top->tri_rd_data[2] == pattern(n, 2);
            tick();
        }
        top->tri_rd_req = 0;
        top->axi_rvalid = 0;
        for (int n = 0; n < 8 && !top->axi_rready; ++n) tick();
        top->axi_rvalid = 1;
        top->axi_rdata[2] = 0x76543210u;
        top->eval();
        overlap &= top->axi_rready && !top->tri_rd_valid;
        tick();
        overlap &= top->snd_mem_ack && top->snd_mem_rdata == 0x7654;
        top->snd_mem_req = top->axi_rvalid = top->axi_rlast = 0;
        for (int n = 0; n < 8; ++n) {
            tick();
            overlap &= !top->snd_mem_ack && !top->axi_arvalid && !top->tri_rd_valid;
        }
        chk("triangle_sound_handover", overlap && top->axi_idle && !top->axi_fault, top->snd_mem_rdata);
    }

    fb_clr_bursts = 0;
    ds_clr_bursts = 0;
    top->fb_clr_req = 1;
    top->fb_clr_is_fb = 1;
    bool fb_ack_seen = false;
    for (int i = 0; i < 40000; i++) {
        tick();
        if (top->fb_clr_ack && !fb_ack_seen) {
            fb_ack_seen = true;
            // r3d_raster samples fb_clr_ack==1 on the NEXT posedge while fb_clr_req is still 1.
            tick();
            top->fb_clr_req = 0;
            break;
        }
    }
    // Let any buggy duplicate clear trigger and drain
    for (int i = 0; i < 40000 && (i < 64 || !top->axi_idle); i++) tick();
    chk("fb_clr_no_duplicate", fb_ack_seen && fb_clr_bursts == 1488u && ds_clr_bursts == 0u, fb_clr_bursts);

    // Immediately issue depth/stencil clear and verify it runs all 1,488 bursts (not falsely acked)
    top->fb_clr_req = 1;
    top->fb_clr_is_fb = 0;
    bool ds_ack_seen = false;
    for (int i = 0; i < 80000; i++) {
        tick();
        if (top->fb_clr_ack && !ds_ack_seen) {
            ds_ack_seen = true;
            tick();
            top->fb_clr_req = 0;
            break;
        }
    }
    for (int i = 0; i < 80000 && (i < 64 || !top->axi_idle); i++) tick();
    chk("ds_clr_exact_1488", ds_ack_seen && ds_clr_bursts == 1488u && fb_clr_bursts == 1488u, ds_clr_bursts);
    // Keep an unrelated producer backlogged during a colour clear.
    // Count AW and W independently, including W before AW. Check every
    // partial row, the single-beat boundaries and the AXI response drain.
    {
        constexpr unsigned count = 512;
        unsigned pushed = 0, stores = 0, addresses = 0, beats = 0, bursts = 0;
        bool ok = true;
        top->fb_clr_req = 1;
        top->fb_clr_is_fb = 1;
        top->fb_clr_rgba = 0x1234ABCD;
        top->fb_clr_right = 137;
        top->sys_mem_we = 1;
        top->sys_mem_be = 0xFF;
        b_delay = 113;
        for (int i = 0; i < 100000 && !top->fb_clr_ack; ++i) {
            top->axi_awready = i % 19 > 6;
            top->axi_wready = i % 7 != 2;
            if (i >= 100 && pushed < count) {
                top->sys_mem_req = 1;
                top->sys_mem_addr = pushed * 4;
                top->sys_mem_wdata = uint64_t(pushed + 1);
            }
            if (top->axi_awvalid && top->axi_awready) {
                if (top->axi_awlen == 0) {
                    ok &= top->axi_awaddr == addresses * 32;
                    ++addresses;
                } else {
                    ok &= top->axi_awlen == 15 && top->axi_awaddr == 0x01D00000u + bursts * 512;
                    ++bursts;
                }
            }
            if (top->axi_wvalid && top->axi_wready) {
                if (top->axi_wstrb == 0xFF) {
                    ok &= top->axi_wlast && top->axi_wdata[0] == 0 &&
                          top->axi_wdata[1] == __builtin_bswap32(stores + 1);
                    ++stores;
                } else {
                    const unsigned col = beats % 62;
                    uint32_t mask = col < 17 ? 0xFFFFFFFFu : col == 17 ? 0xFu : 0u;
                    ok &= top->axi_wdata[0] == 0x1234ABCDu &&
                          top->axi_wstrb == mask && top->axi_wlast == (beats % 16 == 15);
                    ++beats;
                }
            }
            tick();
            if (sys_write) {
                ok &= top->sys_mem_req;
                top->sys_mem_req = 0;
                ++pushed;
            }
        }
        ok &= pushed == count && addresses == count && stores == count &&
              bursts == 1488 && beats == 1488 * 16 && top->fb_clr_ack &&
              b_q.empty() && aw_q.empty() && w_q.empty() && !top->axi_fault;
        top->sys_mem_req = top->sys_mem_we = 0;
        top->fb_clr_req = 0;
        top->axi_awready = top->axi_wready = 1;
        b_delay = 2;
        tick();
        chk("system_writes_during_clear", ok && top->axi_idle, stores);
    }
    // Rows are 62 beats and bursts are 16 beats. Verify the strobe
    // tracks the row across burst boundaries and data/address stalls.
    struct Rect { unsigned left, right, top, bottom; };
    const Rect fills[] = {
        {0, 1, 0, 384}, {0, 243, 0, 384}, {0, 488, 0, 384},
        {0, 495, 0, 384}, {0, 496, 0, 384}, {3, 484, 43, 332},
        {0, 496, 48, 336}, {495, 496, 383, 384}, {5, 6, 9, 10},
        {13, 22, 0, 1}, {8, 24, 1, 384}
    };
    for (const Rect& r : fills) {
        unsigned beats = 0;
        bool ok = true;
        top->fb_clr_req = 1;
        top->fb_clr_is_fb = 1;
        top->fb_clr_left = r.left;
        top->fb_clr_right = r.right;
        top->fb_clr_top = r.top;
        top->fb_clr_bottom = r.bottom;
        top->fb_clr_rgba = 0x13572468;
        for (int i = 0; i < 90000 && !top->fb_clr_ack; ++i) {
            top->axi_awready = (i % 41 >= 19);
            top->axi_wready = (i % 5 != 3);
            if (top->axi_wvalid) {
                for (unsigned j = 0; j < 8; ++j) {
                    const unsigned x = beats % 62 * 8 + j;
                    ok &= top->axi_wdata[j] == 0x13572468u;
                    const unsigned y = beats / 62;
                    bool inside = x >= r.left && x < r.right && y >= r.top && y < r.bottom;
                    ok &= ((top->axi_wstrb >> (j * 4)) & 15u) == (inside ? 15u : 0u);
                }
                if (top->axi_wready) ++beats;
            }
            tick();
        }
        chk("masked_fill", ok && top->fb_clr_ack && beats == 62 * 384, r.right - r.left);
        top->fb_clr_req = 0;
        top->axi_awready = top->axi_wready = 1;
        tick();
    }
    top->fb_clr_left = 0; top->fb_clr_right = 496;
    top->fb_clr_top = 0; top->fb_clr_bottom = 384;
    top->fb_clr_rgba = 0;


    // A cold tile can be represented by an empty mask after a full
    // clear. Populate two lanes of one beat, then evict the tile. Only
    // the read of the written tile after eviction may go to memory.
    bool zero_ok = true;
    unsigned zero_bursts = 0;
    auto read_cold = [&](unsigned pixel, unsigned depth, unsigned stencil) {
        top->fb_rd_req = 1;
        top->fb_rd_addr = pixel;
        bool replied = false;
        for (unsigned i = 0; i < 80 && !replied; ++i) {
            const bool ar = top->axi_arvalid;
            if (ar) {
                ++zero_bursts;
                zero_ok &= top->axi_araddr == 0x01800200u && top->axi_arlen == 15;
            }
            tick();
            replied = top->fb_rd_ack;
            if (!ar) continue;
            for (int beat = 0; beat < 16; ++beat) {
                for (int lane = 0; lane < 8; ++lane) top->axi_rdata[lane] = 0;
                if (beat == 1) {
                    top->axi_rdata[5] = 0xBF123400u;  // depth 0x3F123400 with LOS
                    top->axi_rdata[7] = 1;            // encoded minus zero
                }
                top->axi_rvalid = 1;
                top->axi_rlast = beat == 15;
                tick();
                zero_ok &= bool(top->fb_rd_ack) == (beat == 1);
                if (top->fb_rd_ack) {
                    replied = true;
                    top->fb_rd_req = 0;
                }
            }
            top->axi_rvalid = 0;
        }
        zero_ok &= replied && top->fb_rd_depth == depth && top->fb_rd_stencil == stencil;
        tick();
        top->fb_rd_req = 0;
    };
    auto write_cold = [&](unsigned pixel, unsigned depth, unsigned stencil) {
        top->fb_wr_addr = pixel;
        top->fb_wr_depth = depth;
        top->fb_wr_stencil = stencil;
        top->fb_wr_ds_we = top->fb_wr_req = 1;
        for (unsigned n = 0; n < 100 && !top->fb_wr_ack; ++n) tick();
        zero_ok &= top->fb_wr_ack;
        tick();
        top->fb_wr_req = 0;
    };
    read_cold(31, 0, 0);
    write_cold(31, 0x80000000u, 0);
    write_cold(29, 0x3F123400u, 0x80);
    read_cold(29, 0x3F123400u, 0x80);
    read_cold(30, 0, 0);
    read_cold(31, 0x80000000u, 0);
    read_cold(24, 0, 0);
    read_cold(16 * 496 + 19 * 16 + 15, 0, 0); // evict tile 1 using tile 81
    zero_ok &= zero_bursts == 0;
    read_cold(31, 0x80000000u, 0);
    read_cold(29, 0x3F123400u, 0x80);
    read_cold(30, 0, 0);
    read_cold(190463, 0, 0);
    chk("clear_then_partial_beat_and_evict", zero_ok && zero_bursts == 1 && !top->axi_fault, zero_bursts);

    // Tile one is already dirty. Touch both ends of the depth
    // surface, then check the exact burst addresses and a repeat
    // clear. Leave the final posted pixel in flight at clear issue.
    write_cold(0, 0x3F800000u, 0x80);
    write_cold(190463, 0x7F800000u, 0);
    const unsigned dirty_tiles[] = {0, 1, 1487};
    for (unsigned pass = 0; pass < 2; ++pass) {
        unsigned bursts = 0;
        top->fb_clr_req = 1;
        top->fb_clr_is_fb = 0;
        for (int i = 0; i < 16000 && !top->fb_clr_ack; ++i) {
            top->axi_awready = i % 47 > 25;
            top->axi_wready = i % 9 != 6;
            if (top->axi_awvalid && top->axi_awready && top->axi_awlen == 15) {
                zero_ok &= bursts < 3 &&
                    top->axi_awaddr == 0x01800000u + dirty_tiles[bursts] * 512;
                ++bursts;
            }
            tick();
        }
        zero_ok &= top->fb_clr_ack && b_q.empty() && bursts == (pass ? 0u : 3u);
        top->axi_awready = top->axi_wready = 1;
        top->fb_clr_req = 0;
        tick();
        read_cold(0, 0, 0);
        read_cold(31, 0, 0);
        read_cold(190463, 0, 0);
        chk(pass ? "skip_clean_depth" : "clear_dirty_only",
            zero_ok && zero_bursts == 1 && !top->axi_fault, bursts);
    }

    // From here on use a different, nonzero backing store. Reset must
    // invalidate both the tile cache and the record of a previous clear.
    top->guest_rst = 1;
    tick();
    top->guest_rst = 0;
    tick();

    // Vary the LOS bit between adjacent pixels, independently of depth.
    auto los = [](unsigned pixel) { return (pixel & 1) << 7; };
    // Two passes over a 128x8 strip at the native 496-pixel pitch. Model
    // fixed read latency and gaps between beats, checking every returned lane.
    unsigned bursts = 0, cycles = 0;
    bool correct = true;
    bool update_during_fill = false, refill_backpressure = false;
    auto read_depth = [&](unsigned pixel, unsigned expected = 0, int write_pixel = -1) {
        const bool same_tile = write_pixel >= 0 && unsigned(write_pixel) / 16 == pixel / 16;
        if (!expected) expected = pixel ^ 0x2bcdef00u;
        top->fb_rd_addr = pixel;
        top->fb_rd_req = 1;
        bool replied = false;
        for (int n = 0; n < 100 && !replied; ++n) {
            bool ar = top->axi_arvalid;
            unsigned addr = top->axi_araddr;
            unsigned beats = 1u + top->axi_arlen;
            tick();
            ++cycles;
            replied = top->fb_rd_ack;
            if (!ar) continue;
            ++bursts;
            unsigned tile = (pixel / 496 / 8) * 31 + (pixel % 496 / 16);
            // The held B response for tile 1 prevents prefetching
            // tile 13 during the tile 12 read (same write group).
            correct &= addr == 0x01800000u + tile * 512 && beats == ((tile & 1) || tile == 12 ? 16u : 32u);
            for (int delay = 0; delay < 20; ++delay) { tick(); ++cycles; }
            for (unsigned beat = 0; beat < beats; ++beat) {
                tick();
                ++cycles;
                for (unsigned lane = 0; lane < 8; ++lane) {
                    unsigned t = tile + beat / 16;
                    unsigned p = (t / 31 * 8 + beat % 16 / 2) * 496
                               + (t % 31) * 16 + (beat % 2) * 8 + lane;
                    top->axi_rdata[lane] = (p ^ 0x2bcdef00u) | (los(p) << 24);
                }
                // A previous fragment finishes shading during this refill.
                // Writes to the same tile wait, other sets can interleave.
                if (write_pixel >= 0 && beat == 2) {
                    top->fb_wr_addr = write_pixel;
                    top->fb_wr_depth = 0x13572468;
                    top->fb_wr_stencil = los(write_pixel);
                    top->fb_wr_ds_we = top->fb_wr_rgba_we = top->fb_wr_req = 1;
                }
                if (same_tile) correct &= !top->fb_wr_ack;
                top->axi_rvalid = 1;
                top->axi_rlast = beat + 1 == beats;
                for (int n = 0; n < 8 && !top->axi_rready; ++n) {
                    refill_backpressure = true;
                    tick();
                    ++cycles;
                }
                correct &= top->axi_rready;
                tick();
                ++cycles;
                const unsigned requested = ((pixel / 496) % 8) * 2 + (pixel % 16) / 8;
                correct &= bool(top->fb_rd_ack) == (beat == requested);
                if (top->fb_rd_ack) {
                    replied = true;
                    top->fb_rd_req = 0;
                }
                if (write_pixel >= 0 && !same_tile && top->fb_wr_ack) {
                    update_during_fill = true;
                    top->fb_wr_req = 0;
                    // Clobber the client pins immediately after the ack.
                    top->fb_wr_addr = 5;
                    top->fb_wr_depth = 0;
                    top->fb_wr_stencil = 0;
                }
                top->axi_rvalid = 0;
            }
        }
        correct &= replied && top->fb_rd_depth == expected
                && top->fb_rd_stencil == los(pixel);
        top->fb_rd_req = 0;
        tick();
    };
    for (unsigned pass = 0; pass < 2; ++pass)
        for (unsigned y = 0; y < 8; ++y)
            for (unsigned x = 0; x < 128; ++x)
                read_depth(y * 496 + x);
    std::printf("depth tile: 2048 reads, %u bursts, %u request cycles\n", bursts, cycles);
    chk("depth_tile", correct && bursts == 4 && !top->axi_fault, bursts);

    // Replace a tile, then update a single lane through
    // both the depth-only and combined color/depth write paths.
    read_depth(16 * 496 + 19 * 16 + 15); // tile 81 hashes to the same set as tile 1
    read_depth(31);
    chk("depth_tag_replacement", correct && bursts == 6, bursts);
    for (unsigned dual = 0; dual <= 1; ++dual) {
        top->fb_wr_addr = 31;
        top->fb_wr_depth = 0x12345678u + dual;
        top->fb_wr_stencil = los(31);
        top->fb_wr_ds_we = 1;
        top->fb_wr_rgba_we = dual;
        top->fb_wr_req = 1;
        for (int n = 0; n < 100 && !top->fb_wr_ack; ++n) tick();
        correct &= top->fb_wr_ack;
        top->fb_wr_req = 0;
        tick();
        read_depth(31, 0x12345678u + dual);
        read_depth(30);
        read_depth(0);
        chk(dual ? "dual_write_hit" : "depth_write_hit",
            correct && bursts == 6 && !top->axi_fault, bursts);
    }

    read_depth(192, 0, 193);
    for (int n = 0; n < 100 && !top->fb_wr_ack; ++n) tick();
    correct &= top->fb_wr_ack;
    top->fb_wr_req = 0;
    tick();
    read_depth(193, 0x13572468);
    read_depth(192);
    chk("dual_write_during_depth_refill", correct && bursts == 7 && !top->axi_fault, bursts);

    // Use a resident line in another set and verify both sides of
    // the interleaved writes, including the stalled refill beat.
    read_depth(272, 0, 31);
    read_depth(31, 0x13572468);
    for (unsigned i = 0; i < 16; ++i) read_depth(272 + i / 2 * 496 + i % 2 * 8);
    chk("dual_write_other_set", correct && update_during_fill && refill_backpressure &&
        bursts == 8 && !top->axi_fault, bursts);

    // Stream one more tile. Return the critical word, then hit a
    // different lane of the completed beat while AXI is paused.
    // The following read must wait for its own beat and there must be
    // no duplicate completion at the end of the burst.
    top->fb_rd_req = 1;
    top->fb_rd_addr = 240;
    for (int n = 0; n < 100 && !top->axi_arvalid; ++n) tick();
    unsigned extra_waits = 0;
    auto read_lane = [&](unsigned pixel, unsigned depth, unsigned stencil, bool immediate) {
        top->fb_rd_addr = pixel;
        top->eval();
        if (immediate && !top->fb_rd_ack) ++extra_waits;
        for (int n = 0; n < 8 && !top->fb_rd_ack; ++n) tick();
        bool hit = top->fb_rd_ack && top->fb_rd_depth == depth &&
                   top->fb_rd_stencil == stencil && !top->axi_arvalid;
        tick();
        return hit;
    };
    bool prefix_ok = top->axi_arvalid && top->axi_araddr == 0x01801e00 && top->axi_arlen == 15;
    tick();
    for (unsigned beat = 0; beat < 16; ++beat) {
        for (unsigned lane = 0; lane < 8; ++lane) {
            top->axi_rdata[lane] = (0x10000 + 8 * beat + lane) | (los(lane) << 24);
        }
        top->axi_rvalid = 1;
        top->axi_rlast = beat == 15;
        prefix_ok &= top->axi_rready;
        tick();
        top->axi_rvalid = 0;
        if (beat == 0) {
            prefix_ok &= top->fb_rd_ack && top->fb_rd_depth == 0x10000;
            tick();
            top->fb_rd_addr = 243;
            tick();
            prefix_ok &= top->fb_rd_ack && top->fb_rd_depth == 0x10003 && top->fb_rd_stencil == los(3);
            tick();
            for (unsigned i = 4; i < 8; ++i)
                prefix_ok &= read_lane(240 + i, 0x10000 + i, los(i), true);
            // A stride of two stays on the registered prefix even
            // when the rest of the AXI fill has not yet arrived.
            for (unsigned i : {1u, 3u, 5u, 7u})
                prefix_ok &= read_lane(240 + i, 0x10000 + i, los(i), true);
            top->fb_rd_addr = 254;
            tick();
            prefix_ok &= !top->fb_rd_ack;
        } else if (beat == 1) {
            prefix_ok &= !top->fb_rd_ack;
            tick();
            prefix_ok &= top->fb_rd_ack && top->fb_rd_depth == 0x1000E && top->fb_rd_stencil == los(14);
            tick();
            prefix_ok &= read_lane(255, 0x1000F, los(15), true);
            // The same reuse applies to a resident word outside this refill.
            for (unsigned i = 64; i < 72; ++i)
                prefix_ok &= read_lane(i, i ^ 0x2bcdef00u, los(i), i != 64);
            top->fb_rd_req = 0;
        } else {
            prefix_ok &= !top->fb_rd_ack && !top->axi_arvalid;
        }
    }
    tick();
    chk("depth_forward_during_fill", prefix_ok && !top->axi_fault, top->fb_rd_depth);

    chk("consecutive_lanes_during_fill", extra_waits == 0, extra_waits);

    // After an ordinary hit, accept one depth sample per clock
    // through the end of the word. Sample ack before each rising edge.
    top->fb_rd_req = 1;
    top->fb_rd_addr = 240;
    tick();
    bool lanes_ok = true;
    for (unsigned lane = 0; lane < 8; ++lane) {
        top->fb_rd_addr = 240 + lane;
        top->eval();
        lanes_ok &= top->fb_rd_ack && top->fb_rd_depth == 0x10000 + lane &&
                    top->fb_rd_stencil == los(lane);
        tick();
    }
    // Keep serving all lanes in both directions. Repeating an
    // address is a new back-to-back request. Crossing the word
    // boundary below still needs a synchronous read.
    extra_waits = 0;
    for (unsigned i : {6u, 4u, 2u, 0u, 0u, 2u, 4u, 6u, 3u, 7u})
        lanes_ok &= read_lane(240 + i, 0x10000 + i, los(i), true);
    chk("checkerboard_depth_lanes", lanes_ok && extra_waits == 0, extra_waits);
    top->fb_rd_addr = 248;
    top->eval();
    lanes_ok &= !top->fb_rd_ack;
    tick();
    lanes_ok &= top->fb_rd_ack && top->fb_rd_depth == 0x10008;
    tick();
    // A store to either the next or an earlier lane must prevent
    // stale forwarding, including when both accesses target lane 1.
    for (uint32_t depth : {0x3F80BEEFu, 0x3F80CAFEu}) {
        if (depth == 0x3F80CAFEu)
            lanes_ok &= read_lane(255, 0x1000F, los(15), true);
        top->fb_wr_addr = top->fb_rd_addr = 249;
        top->fb_wr_req = top->fb_wr_ds_we = 1;
        top->fb_wr_rgba_we = 0;
        top->fb_wr_depth = depth;
        top->fb_wr_stencil = 0x80;
        top->eval();
        lanes_ok &= !top->fb_rd_ack;
        for (int n = 0; n < 20 && !top->fb_wr_ack; ++n) tick();
        lanes_ok &= top->fb_wr_ack && !top->fb_rd_ack;
        tick();
        top->fb_wr_req = 0;
        for (int n = 0; n < 20 && !top->fb_rd_ack; ++n) tick();
        lanes_ok &= top->fb_rd_ack && top->fb_rd_depth == depth &&
                    top->fb_rd_stencil == 0x80 && !top->axi_arvalid;
        tick();
    }
    lanes_ok &= extra_waits == 0;
    top->fb_rd_req = 0;
    tick();
    chk("consecutive_depth_lanes", lanes_ok && !top->axi_fault, top->fb_rd_depth);

    // A cached Z read must still complete in one RAM access if another
    // master is waiting on AXI. A simultaneous update of that same word
    // has to win, even with color and depth posted on separate cycles.
    top->tg_vram_req = 1;
    top->tg_vram_addr = 0x210;
    for (int n = 0; n < 100 && !top->axi_arvalid; ++n) tick();
    bool overlap_ok = top->axi_arvalid && top->axi_araddr == 0x01400840 && !top->axi_arlen;
    tick();
    top->fb_rd_req = 1;
    top->fb_rd_addr = 193;
    tick();
    overlap_ok &= top->fb_rd_ack && top->fb_rd_depth == 0x13572468 && !top->tg_vram_ack;
    const uint32_t cached_depth = top->fb_rd_depth;
    tick();  // consume the registered data
    top->fb_rd_req = 0;
    chk("depth_hit_during_tile_miss", overlap_ok, cached_depth);
    uint32_t updated_depth = 0;
    // LOS reads stencil on entry to ST_LOS_RD, then depth after
    // reciprocal calculation. Both must survive the acknowledgement.
    bool held = true;
    for (int n = 0; n < 16; ++n) {
        tick();
        held &= !top->fb_rd_ack && top->fb_rd_depth == 0x13572468 && top->fb_rd_stencil == los(193);
    }
    chk("depth_hit_preserved_for_los", held, top->fb_rd_depth);
    for (unsigned dual : {0u, 1u}) {
        top->fb_wr_req = top->fb_rd_req = 1;
        top->fb_wr_addr = top->fb_rd_addr = 193;
        top->fb_wr_rgba_we = dual;
        top->fb_wr_ds_we = 1;
        top->fb_wr_depth = 0x10203040u + dual;
        top->fb_wr_stencil = los(dual);
        for (int n = 0; n < 20 && !top->fb_wr_ack; ++n) {
            tick();
            overlap_ok &= !top->fb_rd_ack;
        }
        overlap_ok &= top->fb_wr_ack;
        tick();
        top->fb_wr_req = 0;
        for (int n = 0; n < 20 && !top->fb_rd_ack; ++n) tick();
        updated_depth = top->fb_rd_depth;
        overlap_ok &= top->fb_rd_ack && updated_depth == 0x10203040u + dual &&
                      top->fb_rd_stencil == los(dual) && !top->axi_arvalid;
        tick();
        top->fb_rd_req = 0;
    }
    top->axi_rdata[0] = 0x68000;
    top->axi_rvalid = top->axi_rlast = 1;
    tick();
    top->axi_rvalid = 0;
    for (int n = 0; n < 20 && !top->tg_vram_ack; ++n) tick();
    overlap_ok &= top->tg_vram_ack && top->tg_vram_rdata == 0x68000 && !top->axi_fault;
    top->tg_vram_req = 0;
    tick();
    chk("depth_update_before_hit", overlap_ok, updated_depth);

    // Check both ends of all rows, including the final lane and the
    // non-power-of-two pitch. This also covers every 4 KiB boundary.
    for (unsigned y = 0; y < 384; ++y) {
        read_depth(y * 496);
        read_depth(y * 496 + 495);
    }
    chk("depth_all_row_edges", correct && !top->axi_fault, bursts);

    // Tile patterns, names and line masks alternate. Check all lanes,
    // a conflicting tag, a posted byte write, and the post-reset tag walk.
    unsigned vram_reads = 0;
    bool tile_ok = true;
    auto read_tile = [&](unsigned word, unsigned expected, bool miss) {
        unsigned before = vram_reads;
        top->tg_vram_req = 1;
        top->tg_vram_we = 0;
        top->tg_vram_addr = word;
        for (int n = 0; n < 1100 && !top->tg_vram_ack; ++n) {
            bool ar = top->axi_arvalid;
            unsigned addr = top->axi_araddr;
            tick();
            if (!ar) continue;
            tile_ok &= addr == 0x01400000u + (word & ~7u) * 4 && top->axi_arlen == 0;
            ++vram_reads;
            for (int j = 0; j < 20; ++j) tick();
            for (unsigned j = 0; j < 8; ++j)
                top->axi_rdata[j] = j == (word & 7) ? expected : (word & ~7u) + j;
            top->axi_rvalid = 1;
            top->axi_rlast = 1;
            tick();
            top->axi_rvalid = 0;
        }
        tile_ok &= top->tg_vram_ack && top->tg_vram_rdata == expected;
        tile_ok &= vram_reads == before + unsigned(miss);
        top->tg_vram_req = 0;
        tick();
    };
    // Publish one immutable layout per scan. CPU reads follow the live
    // path even for a word that is already in the display's copy.
    bool map_ok = true;
    auto layout_word = [](unsigned w, unsigned seq) {
        return (w * 0xbea75b9du) ^ (seq * 0xad7412b3u);
    };
    auto fetch_layout = [&](unsigned seq, bool interrupt, bool fault = false) {
        top->tg_snapshot_req = 1;
        for (unsigned block = 0; block < 80; ++block) {
            top->axi_arready = 0;
            for (unsigned n = 0; n < 128 && !top->axi_arvalid; ++n) tick();
            map_ok &= top->axi_arvalid && top->axi_arlen == 15;
            for (unsigned k = 0; k < (block & 3); ++k) tick();
            map_ok &= top->axi_arvalid && top->axi_araddr == 0x014F6000 + block * 512;
            top->axi_arready = 1;
            tick();
            for (unsigned i = 0; i < 16; ++i) {
                if ((i + block) % 7 == 4) tick();
                if (block == 2 && i == 3) {
                    if (interrupt) {
                        top->tg_snapshot_req = 0;
                        top->guest_rst = 1;
                    } else if (seq == 1) {
                        top->tg_vram_req = top->tg_vram_we = 1;
                        top->tg_vram_addr = 0x3e000;
                        top->tg_vram_be = 0xf;
                        top->tg_vram_wdata = layout_word(0x3e000, 2);
                    }
                }
                if (interrupt && block == 2 && i == 6) {
                    top->guest_rst = 0;
                    top->tg_snapshot_req = 1;
                }
                map_ok &= top->axi_rready && !top->tg_snapshot_ack &&
                          !top->fb_scan_ack && !top->tg_vram_ack;
                for (unsigned k = 0; k < 8; ++k)
                    top->axi_rdata[k] = layout_word(0x3d800 + block*128 + i*8 + k, seq);
                top->axi_rresp = fault && block == 79 && i == 15 ? 2 : 0;
                top->axi_rvalid = 1;
                top->axi_rlast = i == 15;
                tick();
                top->axi_rresp = 0;
                top->axi_rvalid = 0;
            }
            if (interrupt && block == 2) {
                map_ok &= !top->tg_snapshot_ack;
                return;
            }
        }
        map_ok &= top->tg_snapshot_ack && !top->tg_vram_ack && !top->fb_scan_ack;
        top->tg_snapshot_req = 0;
        if (seq == 1) {
            for (unsigned i = 0; i < 64 && !top->tg_vram_ack; ++i) tick();
            map_ok &= top->tg_vram_ack;
            top->tg_vram_req = top->tg_vram_we = 0;
        }
        tick();
    };
    auto check_layout = [&](unsigned seq) {
        top->tg_vram_scan = 1;
        for (unsigned i = 0x3d800; i < 0x40000; ++i) {
            top->tg_vram_req = 1;
            top->tg_vram_addr = i;
            for (int n = 0; n < 6 && !top->tg_vram_ack; ++n) tick();
            map_ok &= top->tg_vram_ack && !top->axi_arvalid;
            map_ok &= top->tg_vram_rdata == layout_word(i, seq);
            top->tg_vram_req = 0;
            tick();
        }
        top->tg_vram_scan = 0;
    };
    // The guest already received its write acknowledgement. Capture
    // must wait for the data to reach DDR, including the B response.
    top->axi_awready = top->axi_wready = 0;
    top->tg_vram_req = top->tg_vram_we = 1;
    top->tg_vram_addr = 0x3d807;
    top->tg_vram_wdata = layout_word(0x3d807, 1);
    top->tg_vram_be = 15;
    for (int i = 0; i < 80 && !top->tg_vram_ack; ++i) tick();
    map_ok &= top->tg_vram_ack;
    top->tg_vram_req = top->tg_vram_we = 0;
    top->tg_snapshot_req = 1;
    b_delay = 48;
    bool address_seen = false, data_seen = false, response_seen = false;
    for (int i = 0; i < 128 && !response_seen; ++i) {
        top->axi_wready = i >= 10;
        top->axi_awready = i >= 25;
        if (top->axi_awvalid && top->axi_awready) {
            address_seen = top->axi_awlen == 0 && top->axi_awaddr == 0x014f6000;
        }
        if (top->axi_wvalid && top->axi_wready) {
            data_seen = top->axi_wlast && top->axi_wstrb == 0xf0000000u &&
                        top->axi_wdata[7] == layout_word(0x3d807, 1);
        }
        response_seen = top->axi_bvalid && top->axi_bready;
        map_ok &= !top->axi_arvalid && !top->tg_snapshot_ack && !top->axi_idle;
        tick();
    }
    b_delay = 2;
    map_ok &= address_seen && data_seen && response_seen;
    chk("map_snapshot_write_drain", map_ok && !top->axi_fault,
        (unsigned(address_seen) << 2) | (unsigned(data_seen) << 1) | unsigned(response_seen));
    fetch_layout(1, false);
    check_layout(1);
    read_tile(0x3e000, layout_word(0x3e000, 2), true);
    check_layout(1);
    chk("map_snapshot_cpu_isolation", map_ok && tile_ok && !top->axi_fault, vram_reads);
    fetch_layout(2, true);
    fetch_layout(3, false);
    check_layout(3);
    chk("map_snapshot_abort_restart", map_ok && !top->axi_fault, top->axi_fault);

    vram_reads = 0;
    read_tile(0x350, 0x350, true);
    read_tile(0x3e000, 0x3e000, true);
    for (unsigned i = 0x350; i < 0x358; ++i) read_tile(i, i, false);
    // Equal offsets in different 32 KiB pages coexist. Walk the same
    // eight lanes in both directions without issuing another read.
    read_tile(0x2357, 0x2357, true);
    for (unsigned i = 0x350; i < 0x358; ++i) {
        read_tile(i, i, false);
        read_tile(i + 0x2000, i + 0x2000, false);
    }
    chk("tile_cache_lanes_and_pages", tile_ok, vram_reads);
    // Write the last address (page 1). Page 0 must stay resident.
    top->tg_vram_req = 1;
    top->tg_vram_we = 1;
    top->tg_vram_be = 1;
    top->tg_vram_wdata = 0xAB;
    for (int i = 0; i < 64 && !top->tg_vram_ack; ++i) tick();
    tile_ok &= top->tg_vram_ack;
    top->tg_vram_req = 0;
    tick();
    read_tile(0x357, 0x357, false);
    read_tile(0x2357, 0x23AB, true);
    read_tile(0x2357, 0x23AB, false);
    read_tile(0x3e000, 0x3e000, false);
    chk("tile_posted_invalidation", tile_ok && !top->axi_fault, vram_reads);
    top->guest_rst = 1;
    tick();
    top->guest_rst = 0;
    read_tile(0x357, 0x1234, true);
    chk("tile_reset_miss", tile_ok && !top->axi_fault, vram_reads);

    // With no writes the adjacent rows of 32 separate 8x8 patterns
    // should take one DDR transaction per pattern. Then change pages
    // and offsets together so they *do* alias. Never return another
    // page's tag or payload, even when the low address bits move.
    unsigned before_rows = vram_reads;
    for (unsigned row = 0; row < 8; ++row) {
        for (unsigned page = 0; page < 32; ++page) {
            unsigned w = (page << 13) | 0x40 | row;
            read_tile(w, w, row == 0);
        }
    }
    chk("tile_pattern_rows", tile_ok && vram_reads == before_rows + 32, vram_reads - before_rows);
    for (unsigned n = 0; n < 33; ++n) {
        unsigned page = n % 32;
        unsigned w = (page << 13) | ((0x31a ^ (page * 33)) << 3);
        read_tile(w + 5, w + 5, true);
        read_tile(w + 3, w + 3, false);
    }
    chk("tile_pattern_tag_conflict", tile_ok && !top->axi_fault, vram_reads);

    // Fill one scanout burst. Neither read hit should need a turn on
    // DDR, even if an unrelated Real3D AR is held under backpressure.
    top->fb_scan_req = 1;
    top->fb_scan_addr = 3;
    for (int i = 0; i < 64 && !top->axi_arvalid; ++i) tick();
    bool burst_ok = top->axi_arvalid && top->axi_arlen == 15;
    tick();
    for (unsigned beat = 0; beat < 16; ++beat) {
        burst_ok &= top->axi_rready;
        for (unsigned j = 0; j < 8; ++j) top->axi_rdata[j] = 1000 + beat * 8 + j;
        top->axi_rvalid = 1;
        top->axi_rlast = beat == 15;
        tick();
    }
    top->axi_rvalid = 0;
    top->fb_scan_req = 0;
    chk("scan_fill", burst_ok && top->fb_scan_ack && top->fb_scan_rgba == 1003, top->fb_scan_rgba);
    tick();

    auto cpu_beat = [&]() {
        const unsigned n = 2 * (top->sys_mem_addr & 3);
        return (uint64_t(top->sys_mem_line[7-n]) << 32) | top->sys_mem_line[6-n];
    };
    // A PowerPC refill uses four 64-bit subwords of one 256-bit beat.
    // Let the tag sweeps finish after the preceding guest reset.
    for (unsigned i = 0; i < 1024; ++i) tick();
    top->sys_mem_req = 1;
    top->sys_mem_addr = 0x100;
    for (int i = 0; i < 80 && !top->axi_arvalid; ++i) tick();
    bool ppc_ok = top->axi_arvalid && top->axi_araddr == 0x800 && top->axi_arlen == 15;
    tick();
    top->axi_rvalid = 1; top->axi_rlast = 0;
    for (unsigned j = 0; j < 8; ++j) top->axi_rdata[j] = 0x03020100u + j * 0x04040404u;
    tick();
    top->axi_rvalid = 0;
    ppc_ok &= top->sys_mem_ack && cpu_beat() == 0x0001020304050607ull;
    for (unsigned j = 0; j < 8; ++j)
        ppc_ok &= top->sys_mem_line[7-j] == 0x00010203u + j * 0x04040404u;
    top->sys_mem_req = 0;
    tick();
    // Remaining R beats fill the read-ahead buffer without
    // changing the critical line still in use by the PPC.
    for (unsigned n = 1; n < 16; ++n) {
        top->axi_rvalid = 1;
        top->axi_rlast = n == 15;
        for (unsigned j = 0; j < 8; ++j) top->axi_rdata[j] = n * 256 + j;
        ppc_ok &= top->axi_rready;
        tick();
        ppc_ok &= !top->sys_mem_ack;
        for (unsigned j = 0; j < 8; ++j)
            ppc_ok &= top->sys_mem_line[7-j] == 0x00010203u + j * 0x04040404u;
    }
    top->axi_rvalid = 0;
    tick();
    chk("ppc_prefetch_holds_response", ppc_ok && !top->axi_fault, top->axi_rready);
    top->axi_arready = 0;
    top->r3d_mem_req = 1;
    top->r3d_mem_addr = 0x88;
    for (int i = 0; i < 64 && !top->axi_arvalid; ++i) tick();
    for (unsigned j = 1; j < 4; ++j) {
        top->sys_mem_req = 1;
        top->sys_mem_addr = 0x100 + j;
        tick();
        ppc_ok &= top->sys_mem_ack &&
                  cpu_beat() == 0x0001020304050607ull + j * 0x0808080808080808ull;
        top->sys_mem_req = 0;
        tick();
    }
    chk("ppc_refill_during_ar_stall", ppc_ok && top->axi_arvalid, cpu_beat());
    for (unsigned n = 1; n < 16; ++n) {
        // The same M20K read port serves scanout first.
        top->sys_mem_req = top->fb_scan_req = 1;
        top->fb_scan_addr = n;
        top->sys_mem_addr = 0x100 + 4 * n + 3;
        tick();
        ppc_ok &= !top->sys_mem_ack;
        tick();
        ppc_ok &= top->fb_scan_ack && top->fb_scan_rgba == 1000 + n;
        top->fb_scan_req = 0;
        tick();
        ppc_ok &= top->sys_mem_ack &&
            cpu_beat() == __builtin_bswap64((uint64_t(n * 256 + 7) << 32) | (n * 256 + 6));
        for (unsigned j = 0; j < 8; ++j)
            ppc_ok &= top->sys_mem_line[7-j] == __builtin_bswap32(n * 256 + j);
        top->sys_mem_req = 0;
        tick();
    }
    chk("ppc_prefetch_with_scanout", ppc_ok && top->axi_arvalid, cpu_beat());
    unsigned scan_hits = 0, tile_hits = 0;
    for (unsigned x = 0; x < 128; ++x) {
        top->fb_scan_req = 1;
        top->fb_scan_addr = x;
        top->tg_vram_req = 1;
        top->tg_vram_addr = 0x357;
        tick();
        tick();
        scan_hits += top->fb_scan_ack && top->fb_scan_rgba == 1000 + x;
        tile_hits += top->tg_vram_ack && top->tg_vram_rdata == 0x1234;
        top->fb_scan_req = 0;
        top->tg_vram_req = 0;
        tick();
    }
    chk("concurrent_video_hits_during_ar_stall",
        scan_hits == 128 && tile_hits == 128 && top->axi_arvalid && top->axi_araddr == 0x02000200u &&
        top->axi_arlen == 15 && !top->axi_fault, (scan_hits << 16) | tile_hits);
    bool geo_ok = true;
    auto geo_burst = [&](unsigned base) {
        top->axi_arready = 1;
        for (int i = 0; i < 50 && !top->axi_arvalid; ++i) tick();
        geo_ok &= top->axi_arvalid && top->axi_araddr == 0x02000200u && top->axi_arlen == 15;
        tick();
        for (unsigned row = 0; row < 16; ++row) {
            top->axi_rvalid = 1;
            top->axi_rlast = row == 15;
            for (unsigned i = 0; i < 8; ++i) top->axi_rdata[i] = base + row * 8 + i;
            geo_ok &= top->axi_rready;
            tick();
            geo_ok &= !top->r3d_mem_ack;
        }
        top->axi_rvalid = 0;
        tick();
        geo_ok &= top->r3d_mem_ack && uint32_t(top->r3d_mem_rdata) == base + 8;
        top->r3d_mem_req = 0;
        tick();
    };
    geo_burst(0x7000);
    for (unsigned i = 0; i < 128; ++i) {
        top->r3d_mem_addr = 0x80 + i;
        top->r3d_mem_req = 1;
        tick();
        geo_ok &= top->r3d_mem_ack && uint32_t(top->r3d_mem_rdata) == 0x7000 + i && !top->axi_arvalid;
        top->r3d_mem_req = 0;
        tick();
    }
    chk("r3d_read_after_stall", geo_ok && !top->axi_fault, uint32_t(top->r3d_mem_rdata));
    // The update log and polygon RAM can alias a geometry cache set.
    // A write to the log must preserve both the current 32-byte beat
    // and the other 15 beats of the resident physical line.
    const auto geo_region = top->r3d_mem_region;
    top->r3d_mem_region = 5;
    top->r3d_mem_addr = 0xFE;
    top->r3d_mem_req = top->r3d_mem_we = 1;
    top->r3d_mem_be = 15;
    top->r3d_mem_wdata = 0x7BAD0000;
    top->eval();
    for (int i = 0; i < 64 && !top->r3d_mem_ack; ++i) tick();
    bool alias_ok = top->r3d_mem_ack;
    tick(); // write commits on the acceptance edge
    top->r3d_mem_req = top->r3d_mem_we = 0;
    tick();
    top->r3d_mem_region = geo_region;
    top->r3d_mem_req = 1;
    top->r3d_mem_addr = 0xFE;
    top->eval();
    alias_ok &= top->r3d_mem_ack && uint32_t(top->r3d_mem_rdata) == 0x707E;
    tick();
    top->r3d_mem_addr = 0x88;
    top->eval();
    tick();
    alias_ok &= top->r3d_mem_ack && uint32_t(top->r3d_mem_rdata) == 0x7008 && !top->axi_arvalid;
    top->r3d_mem_req = 0;
    tick();
    chk("log_preserves_aliasing_geo_line", alias_ok, uint32_t(top->r3d_mem_rdata));

    top->r3d_mem_addr = 0x88;
    top->r3d_mem_req = 1;
    top->r3d_mem_we = 1;
    top->r3d_mem_be = 1;
    top->r3d_mem_wdata = 0x48;
    top->eval();
    for (int i = 0; i < 64 && !top->r3d_mem_ack; ++i) tick();
    geo_ok &= top->r3d_mem_ack;
    tick();
    top->r3d_mem_req = top->r3d_mem_we = 0;
    tick();
    top->r3d_mem_req = 1;
    geo_burst(0x7040);
    chk("r3d_posted_write_invalidates", geo_ok && !top->axi_fault, uint32_t(top->r3d_mem_rdata));

    // A partial store to one prefetched line invalidates it. A
    // subsequent refill of the previous line can run before its B
    // response but may not publish the stale overlapping tail.
    bool pf_ok = true;
    top->sys_mem_req = top->sys_mem_we = 1;
    top->sys_mem_addr = 0x10A;
    top->sys_mem_be = 8;
    b_delay = 100;
    for (unsigned i = 0; i < 20; ++i) {
        tick();
        if (sys_write) break;
    }
    pf_ok &= sys_write;
    top->sys_mem_req = top->sys_mem_we = 0;
    tick();
    // Miss on another block using the same index as 0x104.
    auto prefetch = [&](unsigned addr, unsigned n, bool wait_b) {
        top->sys_mem_addr = addr;
        top->sys_mem_req = 1;
        for (unsigned i = 0; i < 160 && !top->axi_arvalid && !top->sys_mem_ack; ++i) tick();
        pf_ok &= !top->sys_mem_ack && top->axi_arvalid &&
                 top->axi_arlen == n - 1 && top->axi_araddr == ((addr << 3) & ~31u);
        if (!top->axi_arvalid) {
            top->sys_mem_req = 0;
            tick();
            return;
        }
        pf_ok &= wait_b == b_q.empty();
        tick();
        for (unsigned j = 0; j < n; ++j) {
            top->axi_rvalid = 1;
            top->axi_rlast = j + 1 == n;
            tick();
            pf_ok &= top->sys_mem_ack == (j == 0);
            top->sys_mem_req = 0;
        }
        top->axi_rvalid = 0;
        tick();
    };
    prefetch(0x904, 15, false);
    prefetch(0x104, 15, false);
    prefetch(0x10A, 1, true);
    b_delay = 2;
    chk("ppc_prefetch_respects_partial_store", pf_ok && !top->axi_fault, b_q.size());

    // Access the returned prefix while the rest of the response drains.
    // Beat 5 fills alongside a partial store to an older cached line.
    // A second partial store targets beat 11 and must wait for that beat.
    top->sys_mem_req = 1;
    top->sys_mem_addr = 0x500;
    for (unsigned i = 0; i < 80 && !top->axi_arvalid; ++i) tick();
    bool tail_ok = top->axi_arvalid && top->axi_araddr == 0x2800 && top->axi_arlen == 15;
    tick();
    for (unsigned i = 0; i < 16; ++i) {
        top->axi_rvalid = 1;
        top->axi_rlast = i == 15;
        for (unsigned j = 0; j < 8; ++j) top->axi_rdata[j] = i * 0x01010101u;
        if (i == 2 || i == 7 || i == 14) {
            top->sys_mem_req = 1;
            top->sys_mem_addr = i == 2 ? 0x504 : i == 7 ? 0x514 : 0x518;
        } else if (i == 5 || i == 10) {
            top->sys_mem_req = top->sys_mem_we = 1;
            top->sys_mem_addr = i == 5 ? 0x120 : 0x52c;
            top->sys_mem_be = 8;
        }
        tail_ok &= top->axi_rready;
        tick();
        const bool reply = i == 0 || i == 3 || i == 5 || i == 8 || i == 12 || i == 15;
        tail_ok &= (top->sys_mem_we ? sys_write : top->sys_mem_ack) == reply && !top->axi_arvalid;
        if (reply) {
            if (!top->sys_mem_we)
                tail_ok &= cpu_beat() == ((top->sys_mem_addr - 0x500) >> 2) * 0x0101010101010101ull;
            top->sys_mem_req = top->sys_mem_we = 0;
        }
    }
    top->axi_rvalid = 0;
    for (unsigned i = 0; i < 30; ++i) tick();
    // Read unaligned lanes so either unwanted hit is distinguishable
    // from a single-beat miss. Both partial stores must be visible.
    prefetch(0x121, 1, true);
    prefetch(0x52d, 1, true);
    chk("ppc_access_during_read_ahead", tail_ok && pf_ok && !top->axi_fault, cpu_beat());

    // Fill the posted write FIFO, release it at one beat per clock,
    // then stall AW and W independently. Verify the values while stalled
    // as well as the accepted order over multiple pointer wraps.
    bool stream_ok = true;
    unsigned queued = 0, aw = 0, w = 0, consecutive = 0;
    bool held_aw = false, held_w = false;
    b_fast = false;
    b_delay = 70;  // exhaust the 32 outstanding-response slots
    top->sys_mem_region = 0;
    top->sys_mem_be = 0xff;
    top->sys_mem_we = top->sys_mem_req = 1;
    auto word = [](unsigned n) { return (n + 1) * 0x01010101u; };
    for (unsigned c = 0; c < 1200; ++c) {
        top->axi_awready = c >= 45 && (c < 62 || c % 5 > 1);
        top->axi_wready = c >= 45 && (c < 62 || c % 7 > 2);
        top->sys_mem_addr = 4 * queued;
        top->sys_mem_wdata = uint64_t(word(queued)) * 0x100000001ull;
        stream_ok &= (!held_aw || top->axi_awvalid) && (!held_w || top->axi_wvalid);
        held_aw = top->axi_awvalid && !top->axi_awready;
        held_w = top->axi_wvalid && !top->axi_wready;
        if (top->axi_awvalid) {
            stream_ok &= top->axi_awaddr == 32 * aw && top->axi_awlen == 0;
            aw += top->axi_awready;
        }
        if (top->axi_wvalid) {
            stream_ok &= top->axi_wdata[0] == word(w) && top->axi_wlast && top->axi_wstrb == 0xffu;
            w += top->axi_wready;
        }
        if (c >= 45 && c < 61) consecutive += top->axi_awvalid && top->axi_wvalid;
        tick();
        if (sys_write && ++queued == 96) top->sys_mem_req = 0;
        if (queued == 96 && top->axi_idle) break;
    }
    stream_ok &= queued == 96 && aw == queued && w == queued && top->axi_idle
              && aw_q.empty() && w_q.empty() && b_q.empty() && !top->axi_fault;
    chk("posted_write_stream", stream_ok && consecutive == 16, consecutive);
    top->sys_mem_we = 0;
    top->axi_awready = top->axi_wready = 1;
    b_delay = 2;

    // Insert a system read behind a graphics burst, both with AR
    // accepted early and with AR backpressured past graphics RLAST.
    for (unsigned mode = 0; mode < 3; ++mode) {
        bool ok = true;
        top->r3d_mem_addr = 0x300u + 128*mode;
        top->r3d_mem_req = 1;
        for (int i = 0; i < 80 && !top->axi_arvalid; ++i) tick();
        ok &= top->axi_arvalid && top->axi_arlen == 15;
        tick();
        top->sys_mem_addr = 0x403 + 4*mode;
        top->sys_mem_req = 1;
        top->axi_arready = mode != 1;
        tick(); // check the prefetched line
        ok &= !top->axi_arvalid && !top->sys_mem_ack;
        tick(); // miss can now claim the address channel
        unsigned accepted = 0;
        for (unsigned j = 0; j < 16; ++j) {
            if (top->axi_arvalid) {
                ok &= top->axi_araddr == 0x2000u + mode*32 && top->axi_arlen == 0;
                accepted += top->axi_arready;
            } else ok &= accepted == 1;
            top->axi_rvalid = 1;
            top->axi_rlast = j == 15;
            for (unsigned k = 0; k < 8; ++k) top->axi_rdata[k] = 0x1000*mode + j*8+k;
            ok &= top->axi_rready;
            tick();
            ok &= !top->sys_mem_ack;
        }
        // Keep the next R response valid across the one-cycle handover.
        top->axi_rvalid = mode != 1;
        for (unsigned k = 0; k < 8; ++k) top->axi_rdata[k] = 0x03020100u + k * 0x04040404u;
        tick();
        ok &= top->r3d_mem_ack && uint32_t(top->r3d_mem_rdata) == 0x1000*mode;
        top->r3d_mem_req = 0;
        if (mode == 1) {
            ok &= !top->axi_rready && top->axi_arvalid && !top->axi_idle;
            top->axi_arready = 1;
            tick();
            ++accepted;
            top->axi_rvalid = 1;
        }
        if (mode == 2) top->guest_rst = 1;
        ok &= top->axi_rready && !top->axi_arvalid && accepted == 1;
        tick();
        if (mode == 2) ok &= !top->sys_mem_ack;
        else ok &= top->sys_mem_ack && cpu_beat() == 0x18191a1b1c1d1e1full;
        top->sys_mem_req = top->axi_rvalid = top->guest_rst = 0;
        tick();
        chk(mode == 0 ? "ppc_follow_early" : mode == 1 ? "ppc_follow_late" : "ppc_follow_reset",
            ok && !top->axi_fault, accepted);
    }

    // Queue texture behind geometry and vice versa. Check the
    // precise AR handover with and without a stall past RLAST.
    // A guest reset while queued cancels publication of both replies.
    for (unsigned mode = 0; mode < 6; ++mode) {
        const bool first_geo = !(mode & 1), stall = mode / 2 == 1, cancel = mode / 2 == 2;
        const unsigned geo = 0x02010000 + mode * 512, tex = 0x03080000 + mode * 512;
        top->r3d_mem_addr = (geo - 0x02000000) / 4 + 29;
        top->tc_mem_addr = (tex - 0x03000000) / 512;
        top->r3d_mem_req = first_geo;
        top->tc_mem_req = !first_geo;
        top->axi_arready = 1;
        for (int i = 0; i < 80 && !top->axi_arvalid; ++i) tick();
        bool ok = top->axi_arvalid && top->axi_araddr == (first_geo ? geo : tex) &&
                  top->axi_arlen == 15;
        tick();
        top->r3d_mem_req = top->tc_mem_req = 1;
        top->axi_arready = !stall;
        tick();
        unsigned accepted = 0;
        auto transfer = [&](bool is_geo, bool first) {
            for (unsigned row = 0; row < 16; ++row) {
                if (top->axi_arvalid) {
                    ok &= first && top->axi_arlen == 15 &&
                          top->axi_araddr == (first_geo ? tex : geo);
                    accepted += top->axi_arready;
                } else ok &= accepted == 1;
                if (cancel && first && row == 3) {
                    top->r3d_mem_req = top->tc_mem_req = 0;
                    top->guest_rst = 1;
                    tick();
                    top->guest_rst = 0;
                }
                top->axi_rvalid = 1;
                top->axi_rlast = row == 15;
                for (unsigned i = 0; i < 8; ++i)
                    top->axi_rdata[i] = (is_geo ? geo : tex) + row * 8 + i;
                ok &= top->axi_rready;
                tick();
                top->axi_rvalid = 0;
                ok &= !top->r3d_mem_ack;
                if (!is_geo && (!cancel || (first && row < 3))) {
                    ok &= top->tc_mem_ack && top->tc_mem_row == row &&
                          top->tc_mem_rdata[7] == tex + row * 8 + 7;
                } else ok &= !top->tc_mem_ack;
            }
            if (!is_geo) top->tc_mem_req = 0;
            tick();
            if (is_geo && !cancel) {
                ok &= top->r3d_mem_ack && uint32_t(top->r3d_mem_rdata) == geo + 29;
                top->r3d_mem_req = 0;
            } else ok &= !top->r3d_mem_ack;
        };
        transfer(first_geo, true);
        if (stall) {
            ok &= top->axi_arvalid && top->axi_araddr == (first_geo ? tex : geo) &&
                  top->axi_arlen == 15 && !top->axi_rready && !top->axi_idle;
            top->axi_arready = 1;
            tick();
            ++accepted;
        }
        transfer(!first_geo, false);
        tick();
        ok &= accepted == 1 && !top->axi_arvalid && !top->tc_mem_ack && !top->r3d_mem_ack;
        chk(first_geo ? "texture_behind_geometry" : "geometry_behind_texture",
            ok && !top->axi_fault, mode);
    }

    // The depth miss may take AR while a texture refill is in flight.
    // Exercise both burst lengths, a stall across RLAST and cancellation
    // of an already accepted address. A cancelled tile must miss again.
    for (unsigned mode = 0; mode < 6; ++mode) {
        const unsigned tile = 16 + 3 * mode;
        const unsigned beats = tile & 1 ? 16 : 32;
        const unsigned pixel = (tile / 31 * 8 + 3) * 496 + tile % 31 * 16 + 11;
        const unsigned addr = 0x01800000 + 512 * tile;
        const bool stall = mode / 2 == 1, cancel = mode / 2 == 2;
        top->tc_mem_addr = 0x890 + mode;
        top->tc_mem_req = 1;
        top->axi_arready = 1;
        for (int i = 0; i < 80 && !top->axi_arvalid; ++i) tick();
        bool ok = top->axi_arvalid && top->axi_araddr == 0x03000000u + 512 * (0x890 + mode)
                  && top->axi_arlen == 15;
        tick();
        top->fb_rd_addr = pixel;
        top->fb_rd_req = 1;
        top->fb_rd_need_rgba = 0;
        top->axi_arready = !stall;
        for (int i = 0; i < 16 && !top->axi_arvalid; ++i) tick();
        auto pending = [&]() {
            return top->axi_arvalid && top->axi_araddr == addr && top->axi_arlen == beats - 1;
        };
        ok &= pending() && top->axi_rready;
        tick();
        for (unsigned row = 0; row < 16; ++row) {
            ok &= (stall ? pending() : !top->axi_arvalid) && top->axi_rready;
            top->axi_rvalid = 1;
            top->axi_rlast = row == 15;
            top->axi_rdata[7] = 0xab00 + row;
            tick();
            ok &= !top->fb_rd_ack && top->tc_mem_ack && top->tc_mem_row == row &&
                  top->tc_mem_rdata[7] == 0xab00 + row;
        }
        top->axi_rvalid = top->tc_mem_req = 0;
        if (cancel) {
            top->guest_rst = 1;
            top->fb_rd_req = 0;
        }
        tick();
        top->guest_rst = 0;
        if (stall) {
            ok &= pending() && !top->axi_rready && !top->axi_idle;
            top->axi_arready = 1;
            tick();
        }
        auto refill = [&](bool discard) {
            for (unsigned row = 0; row < beats; ++row) {
                ok &= top->axi_rready && !top->axi_arvalid;
                top->axi_rvalid = 1;
                top->axi_rlast = row + 1 == beats;
                for (unsigned i = 0; i < 8; ++i)
                    top->axi_rdata[i] = (discard ? 0x300u : 0x80000100u) + row * 8 + i;
                tick();
                ok &= top->fb_rd_ack == (!discard && row == 7) && !top->tc_mem_ack;
                if (top->fb_rd_ack) {
                    ok &= top->fb_rd_depth == 0x13b && top->fb_rd_stencil == 0x80;
                    top->fb_rd_req = 0;
                }
            }
            top->axi_rvalid = 0;
            tick();
        };
        refill(cancel);
        if (cancel) {
            top->fb_rd_req = 1;
            for (int i = 0; i < 80 && !top->axi_arvalid && !top->fb_rd_ack; ++i) tick();
            ok &= !top->fb_rd_ack && pending();
            tick();
            refill(false);
        }
        // Read a different beat in the last tile of the burst as a hit.
        top->fb_rd_addr = pixel + (beats == 32 ? 16 : 0) - 8;
        top->fb_rd_req = 1;
        for (int i = 0; i < 16 && !top->fb_rd_ack; ++i) tick();
        ok &= !top->axi_arvalid && top->fb_rd_ack &&
              top->fb_rd_depth == (beats == 32 ? 0x1b3u : 0x133u);
        top->fb_rd_req = 0;
        tick();
        chk("depth_behind_texture", ok && !top->axi_fault, mode);
    }

    // Polygon and ROM packets stop at a 4 MiB boundary. Log reads
    // stop at 2 MiB and can overlap stores to the replay destination.
    // In all three cases a stale fill must never become visible.
    for (unsigned mode = 0; mode < 9; ++mode) {
        const bool rom = mode == 1, log = mode >= 6;
        const bool store = mode == 2 || mode == 3 || mode == 6 || mode == 7;
        const bool reset = mode == 4, boundary = mode == 5 || mode == 8;
        const bool retry = (store && mode != 6) || reset;
        const unsigned base = log ? 0x02e00000 : rom ? 0x04000000 : 0x02800000;
        const unsigned line = boundary ? (log ? 0x1ffe00 : 0x3ffe00) : 0x20000 + mode * 1024;
        const unsigned trigger = log ? 32 : 97;
        const unsigned item = log ? 16 : 17;
        const unsigned region = log ? 5 : rom ? 3 : 2;
        top->r3d_mem_region = region;
        top->r3d_mem_addr = line / 4 + trigger;
        top->r3d_mem_req = top->axi_arready = 1;
        bool ok = true;
        auto fill = [&](unsigned offset, unsigned data, bool speculative) {
            for (int i = 0; i < 80 && !top->axi_arvalid && !top->r3d_mem_ack; ++i) tick();
            ok &= top->axi_arvalid && top->axi_arlen == 15 &&
                  top->axi_araddr == base + offset && !top->r3d_mem_ack;
            tick();
            for (unsigned row = 0; row < 16; ++row) {
                const bool write = speculative && store && row == (mode == 2 ? 3u : 15u);
                top->guest_rst = speculative && reset && row == 7;
                if (write) {
                    if (mode == 6) top->r3d_mem_region = 2;
                    top->r3d_mem_addr = offset / 4 + item;
                    top->r3d_mem_we = top->r3d_mem_req = 1;
                    top->r3d_mem_be = 15;
                    top->r3d_mem_wdata = log ? 0xee110000ee10ull : 0xee11;
                }
                top->axi_rvalid = 1;
                top->axi_rlast = row == 15;
                for (unsigned i = 0; i < 8; ++i) top->axi_rdata[i] = data + row * 8 + i;
                top->eval();
                ok &= top->axi_rready && top->r3d_mem_ack == write && !top->axi_idle;
                tick();
                top->guest_rst = 0;
                if (write) {
                    top->r3d_mem_we = top->r3d_mem_req = 0;
                    top->r3d_mem_region = region;
                }
            }
            top->axi_rvalid = 0;
            tick();
        };
        fill(line, 0x1000, false);
        ok &= top->r3d_mem_ack && uint32_t(top->r3d_mem_rdata) == 0x1000 + trigger;
        top->r3d_mem_req = 0;
        if (boundary) {
            for (int i = 0; i < 20; ++i) {
                tick();
                ok &= !top->axi_arvalid;
            }
        } else {
            ok &= !top->axi_idle;
            tick();
            fill(line + 512, 0x2000, true);
            top->r3d_mem_addr = (line + 512) / 4 + item;
            top->r3d_mem_req = 1;
            if (retry) fill(line + 512, 0xee00, false);
            else tick();
            ok &= top->r3d_mem_ack && !top->axi_arvalid &&
                  uint32_t(top->r3d_mem_rdata) == (retry ? 0xee00u : 0x2000u) + item;
            top->r3d_mem_req = 0;
            tick();
            if (mode == 6) {
                // Forward the last pair, post its destination, then
                // immediately consume the next resident pair.
                top->r3d_mem_req = 1;
                top->r3d_mem_addr += 6;
                top->eval();
                ok &= top->r3d_mem_ack && top->r3d_mem_rdata == 0x201700002016ull;
                tick();
                top->r3d_mem_region = 2;
                top->r3d_mem_we = 1;
                top->eval();
                ok &= top->r3d_mem_ack;
                tick();
                top->r3d_mem_region = 5;
                top->r3d_mem_we = 0;
                top->r3d_mem_addr += 2;
                top->eval();
                ok &= top->r3d_mem_ack && top->r3d_mem_rdata == 0x201900002018ull;
                tick();
                top->r3d_mem_req = 0;
                tick();
            }
        }
        top->r3d_mem_region = 0;
        chk("geometry_prefetch", ok && !top->axi_fault, mode);
    }

    // A one-beat read keeps its lane and data when a CPU line
    // or texture burst takes AR before the first R response. Also
    // hold the second address across RLAST under AR backpressure.
    for (unsigned mode = 0; mode < 4; ++mode) {
        const bool cpu = !(mode & 1), stall = mode >= 2;
        const unsigned snd = 0x07012000 + mode * 32;
        const unsigned next = cpu ? 0x5200 + mode * 32 : 0x03060000 + mode * 512;
        top->snd_mem_req = 1;
        top->snd_mem_region = 3;
        top->snd_mem_addr = (snd - 0x07000000) / 2 + 15;
        for (int i = 0; i < 80 && !top->axi_arvalid; ++i) tick();
        bool ok = top->axi_arvalid && top->axi_araddr == snd && !top->axi_arlen;
        tick();
        top->sys_mem_addr = next / 8 + 3;
        top->tc_mem_addr = (next & 0x7fffff) / 512;
        top->sys_mem_req = cpu;
        top->tc_mem_req = !cpu;
        top->axi_arready = !stall;
        for (int i = 0; i < 16 && !top->axi_arvalid; ++i) tick();
        ok &= top->axi_arvalid && top->axi_araddr == next &&
              top->axi_arlen == (cpu ? 0 : 15) && top->axi_rready;
        tick();
        top->axi_rvalid = top->axi_rlast = 1;
        top->axi_rdata[7] = 0xcafe1234;
        tick();
        ok &= top->snd_mem_ack && top->snd_mem_rdata == 0xcafe &&
              !top->sys_mem_ack && !top->tc_mem_ack && !top->axi_idle;
        top->snd_mem_req = top->axi_rvalid = 0;
        tick();
        if (stall) {
            ok &= top->axi_arvalid && top->axi_araddr == next &&
                  top->axi_arlen == (cpu ? 0 : 15) && !top->axi_rready;
            top->axi_arready = 1;
            tick();
        }
        for (unsigned row = 0; row < (cpu ? 1u : 16u); ++row) {
            ok &= !top->axi_arvalid && top->axi_rready;
            top->axi_rvalid = 1;
            top->axi_rlast = cpu || row == 15;
            top->axi_rdata[6] = 0x1b1a1918;
            top->axi_rdata[7] = 0x1f1e1d1c + row;
            tick();
            ok &= !top->snd_mem_ack && top->sys_mem_ack == cpu && top->tc_mem_ack == !cpu;
            if (cpu) ok &= cpu_beat() == 0x18191a1b1c1d1e1full;
            else ok &= top->tc_mem_row == row && top->tc_mem_rdata[7] == 0x1f1e1d1c + row;
        }
        top->sys_mem_req = top->tc_mem_req = top->axi_rvalid = 0;
        tick();
        chk(cpu ? "cpu_behind_single" : "texture_behind_single", ok && !top->axi_fault, mode);
    }

    // Two posted stores to different words of the same line. A second
    // group can read while both B responses are pending. A read of
    // another word in the stored line must wait for both responses.
    b_delay = 68;
    bool fence_ok = true;
    for (unsigned j : {0u, 3u}) {
        top->sys_mem_req = top->sys_mem_we = 1;
        top->sys_mem_addr = 0x228 + j;
        for (int t = 0; t < 32; ++t) {
            tick();
            if (sys_write) break;
        }
        fence_ok &= sys_write;
        top->sys_mem_req = top->sys_mem_we = 0;
        tick();
    }
    for (int t = 0; t < 10 && b_q.size() < 2; ++t) tick();
    fence_ok &= b_q.size() == 2;
    for (unsigned addr : {0x22cu, 0x229u}) {
        top->sys_mem_addr = addr;
        top->sys_mem_req = 1;
        for (int t = 0; t < 120 && !top->axi_arvalid; ++t) tick();
        fence_ok &= top->axi_arvalid && top->axi_arlen == 0 &&
                    top->axi_araddr == ((addr << 3) & ~31u);
        fence_ok &= addr == 0x22c ? b_q.size() == 2 : b_q.empty();
        tick();
        top->axi_rvalid = top->axi_rlast = 1;
        tick();
        fence_ok &= top->sys_mem_ack;
        top->axi_rvalid = top->sys_mem_req = 0;
        tick();
    }
    chk("ppc_posted_line_fence", fence_ok && !top->axi_fault, b_q.size());
    b_delay = 2;

    // A translucent colour written before the next priority's depth clear
    // must keep its mark. Exercise the last lane of the final clear beat,
    // a colour-only overwrite (fog), W stalls, and all four frame slots.
    bool marks_ok = true;
    auto clear = [&](bool color) {
        top->fb_clr_req = 1;
        top->fb_clr_is_fb = color;
        for (int i = 0; i < 90000 && !top->fb_clr_ack; ++i) {
            top->axi_wready = (i % 7 != 2);
            tick();
        }
        marks_ok &= top->fb_clr_ack;
        top->axi_wready = 1;
        top->fb_clr_req = 0;
        tick();
    };
    auto begin = [&] {
        top->fb_frame_start = 1;
        tick();
        top->fb_frame_start = 0;
        clear(true);
    };
    auto present = [&](bool scan) {
        top->fb_frame_done = 1;
        top->fb_scan_sof = scan;
        tick();
        top->fb_frame_done = top->fb_scan_sof = 0;
        tick();
    };
    auto put = [&](unsigned pixel, bool mark) {
        top->fb_wr_addr = pixel;
        top->fb_wr_mark = mark;
        top->fb_wr_rgba_we = 1;
        top->fb_wr_ds_we = mark;
        top->fb_wr_req = 1;
        for (int n = 0; n < 64 && !top->fb_wr_ack; ++n) tick();
        marks_ok &= top->fb_wr_ack;
        top->fb_wr_req = 0;
        tick();
    };
    auto scan = [&](unsigned pixel, bool expected) {
        top->fb_scan_req = 1;
        top->fb_scan_addr = pixel;
        for (int n = 0; n < 80 && !top->fb_scan_ack; ++n) {
            bool ar = top->axi_arvalid;
            if (ar) scan_base = top->axi_araddr & 0xFFF00000;
            tick();
            if (!ar) continue;
            marks_ok &= top->axi_arlen == 15;
            for (int j = 0; j < 16; ++j) {
                top->axi_rvalid = 1;
                top->axi_rlast = j == 15;
                tick();
            }
            top->axi_rvalid = 0;
        }
        marks_ok &= top->fb_scan_ack && top->fb_scan_mark == expected;
        top->fb_scan_req = 0;
        tick();
    };
    // One depth beat covers the same eight lanes as one colour beat. Keep W and AW stalled
    // while rendering, then drain them on opposite cycles. Rewriting
    // pixel two must replace its entire value. Holes stay masked.
    begin();
    top->axi_awready = top->axi_wready = 0;
    unsigned stamp = 0;
    uint32_t stamps[8] = {};
    for (unsigned i : {1u, 2u, 2u, 0u, 4u, 5u, 7u}) {
        stamps[i] = ++stamp;
        top->fb_wr_rgba = 0x55AA0000u | stamp;
        top->fb_wr_depth = 0x5E000000u | stamp;
        top->fb_wr_stencil = 0x80;
        put(i, true);
    }
    for (int n = 0; n < 20; ++n) tick();
    unsigned na = 0, nw = 0;
    bool packed_ok = marks_ok && !top->axi_idle;
    for (int n = 0; n < 100 && !top->axi_idle; ++n) {
        top->axi_awready = n & 1;
        top->axi_wready = !(n & 1);
        if (top->axi_awvalid && top->axi_awready) {
            uint32_t addr = top->axi_awaddr;
            packed_ok &= top->axi_awlen == 0 &&
                         (na == 0 ? (addr & 0x03CFFFFFu) == 0x01C00000u
                                  : addr == 0x01800000u);
            ++na;
        }
        if (top->axi_wvalid && top->axi_wready) {
            uint32_t mask = 0;
            for (unsigned i = 0; i < 8; ++i) {
                if (stamps[i] == 0) continue;
                uint32_t base = nw == 0 ? 0x55AA0000u : 0xDE000000u;
                packed_ok &= top->axi_wdata[i] == (base | stamps[i]);
                mask |= 0xFu << (4 * i);
            }
            packed_ok &= top->axi_wlast && top->axi_wstrb == mask;
            ++nw;
        }
        tick();
    }
    top->axi_awready = top->axi_wready = 1;
    chk("combined_pixel_beats", packed_ok && top->axi_idle && na == 2 && nw == 2 &&
                                 !top->axi_fault, (na << 16) | nw);

    begin();
    for (unsigned i = 0; i < 8; ++i) put(i, true);
    put(3, false);
    put(131071, true);
    put(131072, true);
    put(131075, true);
    put(131072, false);
    put(190463, true);
    clear(false);
    present(true);
    for (unsigned i = 0; i < 8; ++i) scan(i, i != 3);
    scan(8, false);
    scan(131071, true);
    scan(131072, false);
    scan(131075, true);
    scan(0, true);
    scan(3, false);
    scan(190463, true);
    chk("mark_survives_depth_clear", marks_ok && !top->axi_fault, marks_ok);
    begin();
    put(3, true);
    present(false);
    begin();
    put(4, true);
    scan(0, true);
    scan(3, false);
    scan(190463, true);
    present(true);
    scan(0, false);
    scan(3, true);
    scan(4, false);
    top->fb_scan_sof = 1;
    tick();
    top->fb_scan_sof = 0;
    tick();
    scan(0, false);
    scan(3, false);
    scan(4, true);
    begin();
    present(true);
    begin();
    present(true);
    scan(0, false);
    scan(131071, false);
    scan(131075, false);
    scan(190463, false);
    chk("marks_follow_front_slot_and_clear", marks_ok && !top->axi_fault, marks_ok);

    // Check both the colour address and a distinct marked pixel for
    // each queued frame while the previous scan still owns its slot.
    auto start_scan = [&](bool fresh, bool done = false) {
        top->fb_frame_done = done;
        top->eval();
        marks_ok &= !top->fb_scan_fresh && top->fb_scan_ready == fresh;
        top->fb_scan_sof = 1;
        tick();
        marks_ok &= scan_fresh == fresh;
        top->fb_scan_sof = top->fb_frame_done = 0;
        tick();
        marks_ok &= !scan_fresh;
    };
    uint32_t bases[4] = {};
    auto draw = [&](unsigned pixel) {
        draw_base = 0;
        begin();
        put(pixel, true);
        marks_ok &= draw_base != 0;
        bases[pixel] = draw_base;
    };
    auto render = [&](unsigned pixel) {
        draw(pixel);
        present(false);
    };
    auto expect = [&](unsigned pixel) {
        for (unsigned i = 0; i < 4; ++i) scan(i, i == pixel);
        if (pixel < 4) marks_ok &= scan_base == bases[pixel];
    };
    render(0);
    render(1);
    draw(2);
    start_scan(true);
    expect(0);
    start_scan(true);
    expect(1);
    present(false);
    expect(1);
    start_scan(true);
    expect(2);
    start_scan(false);
    expect(2);
    chk("scan_two_completions_in_order", marks_ok && !top->axi_fault, marks_ok);

    // A slow scan still protects its front slot as two frames finish.
    render(0);
    render(1);
    expect(2);
    start_scan(true);
    expect(0);
    start_scan(true);
    expect(1);
    // A completion on SOF keeps all three. If a fourth frame
    // needs storage before SOF, drop the oldest waiting one.
    render(1);
    render(2);
    draw(3);
    start_scan(true, true);
    expect(1);
    start_scan(true);
    expect(2);
    start_scan(true);
    expect(3);
    start_scan(false);
    expect(3);
    render(0);
    render(1);
    render(2);
    expect(3);
    draw(3);
    start_scan(true, true);
    expect(1);
    start_scan(true);
    expect(2);
    start_scan(true);
    expect(3);
    start_scan(false);
    expect(3);
    draw(2);
    start_scan(true, true);
    expect(2);
    render(0);
    render(1);
    top->guest_rst = 1;
    tick();
    top->guest_rst = 0;
    start_scan(false);
    expect(4);
    chk("scan_overload_and_reset", marks_ok && !top->axi_fault, marks_ok);

    auto submit_frame = [&] {
        top->fb_flush = 1;
        tick();
        top->fb_flush = 0;
    };
    auto field = [&] {
        top->fb_vblank = 1;
        tick();
        top->fb_vblank = 0;
        tick();
    };
    // Two guest frame boundaries, independent of how often the HDMI
    // side requests a scan. Show an old frame while the tiles catch up.
    render(0);
    start_scan(true);
    submit_frame();
    render(1);
    start_scan(false);
    expect(0);
    field();
    start_scan(false);
    submit_frame();
    render(2);
    draw(3);
    expect(0);
    marks_ok &= bases[0] != bases[1] && bases[0] != bases[2] &&
                bases[0] != bases[3] && bases[1] != bases[2] &&
                bases[1] != bases[3] && bases[2] != bases[3];
    field();
    expect(0);
    start_scan(true);
    expect(1);
    start_scan(false);
    expect(1);
    present(false);
    field();
    start_scan(false);
    expect(1);
    // A flush after the second active edge is too late for this
    // field. Repeated scans must keep the previous surface.
    submit_frame();
    start_scan(false);
    expect(1);
    field();
    start_scan(true);
    expect(2);
    start_scan(true);
    expect(3);
    chk("scan_waits_for_guest_fields", marks_ok && !top->axi_fault, marks_ok);

    // Time waiting in the renderer counts. On the first eligible SOF,
    // a completion and the start of active video may coincide.
    submit_frame();
    field();
    draw(0);
    top->fb_vblank = 1;
    tick();
    top->fb_vblank = 0;
    top->fb_flush = 1;
    start_scan(true, true);
    top->fb_flush = 0;
    expect(0);
    field();
    field();
    draw(1);
    start_scan(false, true);
    expect(0);
    // With no further submissions, show the final draw on edge three.
    field();
    start_scan(true);
    expect(1);
    top->fb_vblank = 1;
    submit_frame();
    top->fb_vblank = 0;
    tick();
    render(2);
    start_scan(false);
    expect(1);
    field();
    start_scan(false);
    expect(1);
    field();
    start_scan(true);
    expect(2);
    chk("scan_guest_edge_and_late_frame", marks_ok && !top->axi_fault, marks_ok);

    // Two queued scenes can have different foreground priorities.
    // Later writes must not change a scan or an already submitted draw.
    top->tg_live_order = top->fb_frame_order = 3;
    submit_frame();
    top->tg_live_order = 5;
    render(3);
    field();
    top->tg_live_order = top->fb_frame_order = 11;
    submit_frame();
    top->tg_live_order = 6;
    render(0);
    field();
    start_scan(true);
    expect(3);
    bool order_ok = top->tg_scan_order == 3;
    start_scan(false);
    order_ok &= top->tg_scan_order == 3;
    field();
    field();
    start_scan(true);
    expect(0);
    order_ok &= top->tg_scan_order == 11;

    // A tile-only update takes effect at a guest field boundary,
    // without changing the order during the scan in progress.
    top->tg_live_order = 4;
    field();
    order_ok &= top->tg_scan_order == 11;
    start_scan(false);
    order_ok &= top->tg_scan_order == 4;
    top->tg_live_order = 8;
    start_scan(false);
    order_ok &= top->tg_scan_order == 4;
    // Even a long stall between accepting a draw and starting the
    // renderer must keep the new priority away from the old scan.
    top->fb_pending = 1;
    top->fb_frame_order = 8;
    submit_frame();
    field();
    field();
    field();
    start_scan(false);
    order_ok &= top->tg_scan_order == 4;
    top->fb_pending = 0;
    draw(1);
    top->fb_frame_order = top->tg_live_order = 2;
    field();
    field();
    start_scan(false);
    order_ok &= top->tg_scan_order == 4;
    start_scan(true, true);
    expect(1);
    order_ok &= top->tg_scan_order == 8;
    top->guest_rst = 1;
    tick();
    order_ok &= top->tg_scan_order == 0;
    top->guest_rst = 0;
    start_scan(false);
    order_ok &= top->tg_scan_order == 2;
    chk("foreground_order_tracks_surface", order_ok && marks_ok && !top->axi_fault, order_ok);

    // Every 128-pixel burst includes 12 words with additional high
    // lanes. Cross all clear and mark RAM boundaries, then reclear.
    begin();
    for (unsigned base : {0u, 65408u, 65536u, 130944u, 131072u, 190336u})
        for (unsigned x = 0; x < 128; ++x)
            put(base+x, ((x * 3 + base / 128) % 7) < 3);
    clear(false);
    present(true);
    for (unsigned base : {0u, 65408u, 65536u, 130944u, 131072u, 190336u})
        for (unsigned x = 0; x < 128; ++x)
            scan(base+x, ((x * 3 + base / 128) % 7) < 3);
    for (int k = 0; k < 2; ++k) {
        begin();
        present(true);
        for (unsigned x = 0; x < 128; ++x) scan(190336+x, false);
    }
    chk("scan_packed_mark_boundaries", marks_ok && !top->axi_fault, marks_ok);

    // From reset the scan owns slot 0 and the draw owns slot 1.
    // Prepare all of slot 2 with independent AW/W stalls. The next
    // transparent draw must reuse it without a second sweep.
    top->guest_rst = 1;
    tick();
    top->guest_rst = 0;
    begin();
    clear(false);
    uint32_t first = fb_clr_bursts;
    unsigned beats = 0;
    bool spare_ok = true;
    for (int n = 0; n < 80000 && !top->axi_idle; ++n) {
        top->axi_awready = n % 23 >= 18;
        top->axi_wready = n % 5 != 3;
        if (top->axi_awvalid && top->axi_awready) {
            spare_ok &= top->axi_awlen == 15 &&
                        top->axi_awaddr == 0x01E00000u + (fb_clr_bursts - first) * 512u;
        }
        if (top->axi_wvalid && top->axi_wready) {
            spare_ok &= top->axi_wstrb == 0xffffffffu && top->axi_wlast == (beats % 16 == 15);
            for (int j = 0; j < 8; ++j) spare_ok &= top->axi_wdata[j] == 0;
            ++beats;
        }
        tick();
    }
    top->axi_awready = top->axi_wready = 1;
    chk("spare_complete_in_order", marks_ok && spare_ok && top->axi_idle &&
        fb_clr_bursts - first == 1488 && beats == 1488 * 16, beats);
    present(false);
    first = fb_clr_bursts;
    begin();
    clear(false);
    // The old scan and the queued frame occupy slots 0 and 1.
    // The draw reused 2, leaving only 3 safe for a background clear.
    top->axi_awready = 0;
    for (int n = 0; n < 32; ++n) tick();
    spare_ok = top->axi_awvalid && top->axi_awaddr == 0x01F00000u && !top->axi_wvalid;
    chk("spare_reuse_and_scan_fence", marks_ok && spare_ok &&
        fb_clr_bursts == first && !top->axi_fault, fb_clr_bursts - first);

    // Finish while the first spare burst is still waiting for its
    // address. Drain it but never reuse a partial.
    start_scan(true);
    present(true);
    top->axi_awready = 1;
    begin();
    chk("partial_spare_needs_full_clear", marks_ok && spare_ok && !top->axi_fault &&
        fb_clr_bursts - first == 1 + 1488 && b_q.empty(), fb_clr_bursts - first);
    present(true);

    // Last texel of page one, high byte only. An immediately following
    // refill must drain this write before reading the tile, including when
    // ARREADY or RVALID deasserts halfway through the transaction.
    bool tex_ok = true;
    top->tex_req = 1;
    top->tex_addr = 0x3fffff;
    top->tex_be = 2;
    top->tex_wdata = 0xface;
    top->axi_awready = top->axi_wready = top->axi_arready = 0;
    for (unsigned i = 0; i < 32 && !top->tex_ack; ++i) tick();
    tex_ok &= top->tex_ack;
    top->tex_req = 0;
    top->tc_mem_req = 1;
    top->tc_mem_addr = 0x3fff;
    for (int i = 0; i < 8; ++i) {
        tick();
        tex_ok &= !top->axi_arvalid;
    }
    tex_ok &= top->axi_awvalid && top->axi_awaddr == 0x037fffe0u
           && top->axi_wvalid && top->axi_wstrb == 0x80000000u
           && (top->axi_wdata[7] >> 16) == 0xfaceu;
    top->axi_awready = top->axi_wready = 1;
    auto accept_tile = [&] {
        for (int i = 0; i < 64 && !top->axi_arvalid; ++i) tick();
        for (int i = 0; i < 4; ++i) {
            tex_ok &= top->axi_arvalid && top->axi_araddr == 0x037ffe00u
                   && top->axi_arlen == 15 && !top->tc_mem_ack;
            tick();
        }
        top->axi_arready = 1;
        tick();
        top->axi_arready = 0;
    };
    auto send_row = [&](unsigned row, bool last, bool error) {
        top->axi_rvalid = 0;
        for (unsigned i = 0; i < row % 3; ++i) {
            tick();
            tex_ok &= !top->tc_mem_ack;
        }
        for (unsigned i = 0; i < 8; ++i) top->axi_rdata[i] = 8 * row + i;
        top->axi_rvalid = 1;
        top->axi_rresp = error ? 2 : 0;
        top->axi_rlast = last;
        tex_ok &= top->axi_rready;
        tick();
        top->axi_rvalid = 0;
        top->axi_rresp = 0;
    };
    accept_tile();
    for (unsigned row = 0; row < 16; ++row) {
        send_row(row, row == 15, false);
        tex_ok &= top->tc_mem_ack && top->tc_mem_row == row;
        for (unsigned i = 0; i < 8; ++i)
            tex_ok &= top->tc_mem_rdata[i] == 8 * row + i;
    }
    tick(); // requester observes the last row
    top->tc_mem_req = 0;
    tick();
    chk("texture_page_last_tile", tex_ok && !top->axi_fault && top->axi_idle, tex_ok);

    // Sound cache, posted byte writes and four non-blocking write groups,
    // strict snd_rd_elig priority over PPC/Real3D reads, and region 5 (upd_log) R/W.
    // Run before texture_error_blocks_publication, which intentionally latches axi_fault.
    {
        bool sc_ok = true;
        top->axi_arready = top->axi_awready = top->axi_wready = 1;
        top->axi_rvalid = top->axi_bvalid = 0;

        auto snd_read = [&](uint32_t region, uint32_t waddr, uint32_t beat0, uint16_t exp, bool check_no_ar = false,
                            uint32_t stride = 1, bool reset_on_ack = false) -> int {
            top->snd_mem_req = 1;
            top->snd_mem_we = 0;
            top->snd_mem_region = region;
            top->snd_mem_addr = waddr;
            int ar_seen = 0;
            for (int i = 0; i < 64 && !top->snd_mem_ack; ++i) {
                bool ar = top->axi_arvalid;
                uint32_t araddr = top->axi_araddr;
                tick();
                if (ar) {
                    ++ar_seen;
                    if (check_no_ar) sc_ok = false;
                    top->axi_rvalid = top->axi_rlast = 1;
                    for (int j = 0; j < 8; ++j) top->axi_rdata[j] = beat0 + j * stride;
                    constexpr uint32_t bases[] = {0x06000000, 0x06100000, 0x06200000, 0x07000000,
                                                  0x06280000, 0x062a0000, 0x12000000, 0x13000000};
                    sc_ok &= araddr == bases[region] + ((waddr * 2) & ~31u);
                    tick();
                    top->axi_rvalid = top->axi_rlast = 0;
                }
            }
            sc_ok &= top->snd_mem_ack && (top->snd_mem_rdata == exp);
            top->snd_mem_req = 0;
            top->guest_rst = reset_on_ack;
            tick();
            top->guest_rst = 0;
            return ar_seen;
        };

        // Each access is a new line. Distinguish both halves of all
        // eight words on the AXI reply, then read the opposite half from RAM.
        for (unsigned lane = 0; lane < 16; ++lane) {
            uint16_t half = ((lane & 1) ? 0x1a00 : 0x2b00) + lane / 2;
            unsigned addr = 0x4000 + 17 * lane;
            sc_ok &= snd_read(3, addr, 0x1a002b00u, half, false, 0x10001u) == 1;
            sc_ok &= snd_read(3, addr ^ 8, 0, half ^ 4, true) == 0;
        }
        chk("snd_miss_all_halfword_lanes", sc_ok, sc_ok);

        // Fill RAM region 0, read it immediately, then verify RAM
        // and ROM both stay resident without more AXI requests.
        int ar1 = snd_read(0, 0x0010, 0xAAAA1111u, 0x1111u);
        int ar_immediate = snd_read(0, 0x0010, 0xDEAD0000u, 0x1111u, true);
        for (int i = 0; i < 12; ++i) tick();
        int ar2 = snd_read(3, 0x0110, 0xBBBB2222u, 0x2222u);
        for (int i = 0; i < 12; ++i) tick();
        int ar3 = snd_read(0, 0x0010, 0xDEAD0000u, 0x1111u, true);
        int ar4 = snd_read(3, 0x0110, 0xDEAD0000u, 0x2222u, true);
        chk("snd_cache_ram_rom_hit", sc_ok && ar1 == 1 && ar_immediate == 0 && ar2 == 1 && ar3 == 0 && ar4 == 0,
            (ar1 << 12) | (ar2 << 8) | (ar3 << 4) | ar4);

        // Post stores separately from their B responses so reads see the
        // new bytes while the matching AXI group is still fenced.
        b_delay = 100;
        auto post_sound = [&](uint32_t addr, uint16_t data, unsigned be, unsigned region = 0) {
            top->snd_mem_req = top->snd_mem_we = 1;
            top->snd_mem_region = region;
            top->snd_mem_addr = addr;
            top->snd_mem_be = be;
            top->snd_mem_wdata = data;
            for (int i = 0; i < 16 && !top->snd_mem_ack; ++i) tick();
            sc_ok &= top->snd_mem_ack;
            top->snd_mem_req = top->snd_mem_we = 0;
            top->snd_mem_be = top->snd_mem_wdata = 0;
            for (int i = 0; i < 24 && !(top->axi_awvalid && top->axi_wvalid); ++i) tick();
            sc_ok &= top->axi_awvalid && top->axi_wvalid &&
                     top->axi_awaddr == ((region == 5 ? 0x062a0000u : 0x06000000u) | ((addr * 2) & ~31u)) &&
                     top->axi_wstrb == (be << ((addr & 15) * 2));
            tick();
        };
        auto return_b = [&] {
            sc_ok &= b_q.size() == 1 && !top->axi_bvalid;
            top->axi_bvalid = 1;
            top->axi_bresp = 0;
            tick();
            top->axi_bvalid = 0;
            tick();
        };

        // Program, RAM and both MPEG banks. Use identical low addresses,
        // then patch only one byte in RAM. Writes to ROM must not escape.
        for (unsigned region : {4u, 6u, 7u, 5u}) {
            unsigned data = 0x5500 + region;
            sc_ok &= snd_read(region, 0xfff0, data, data) == 1;
            sc_ok &= snd_read(region, 0xfff0, 0, data, true) == 0;
            if (region == 5) continue;
            top->snd_mem_req = top->snd_mem_we = 1;
            top->snd_mem_be = 3;
            top->snd_mem_wdata = 0;
            for (int i = 0; i < 32 && !top->snd_mem_ack; ++i) tick();
            sc_ok &= top->snd_mem_ack;
            top->snd_mem_req = top->snd_mem_we = 0;
            for (int i = 0; i < 10; ++i) tick();
            sc_ok &= b_q.empty() && snd_read(region, 0xfff0, 0, data, true) == 0;
        }
        post_sound(0xfff0, 0x9900, 2, 5);
        sc_ok &= snd_read(5, 0xfff0, 0, 0x9905, true) == 0;
        return_b();
        sc_ok &= snd_read(7, 0x7ffff0, 0x2356, 0x2356) == 1;
        chk("snd_dsb2_regions_and_protection", sc_ok && !top->axi_fault, sc_ok);

        // A write immediately after refill must survive the next read.
        sc_ok &= snd_read(0, 0x0030, 0xEEEE6666u, 0x6666u) == 1;
        post_sound(0x0030, 0x7777, 3);
        sc_ok &= snd_read(0, 0x0030, 0, 0x7777, true) == 0;
        return_b();
        chk("snd_cache_write_during_fill", sc_ok, sc_ok);

        // Visit all sixteen halfwords, alternating high and low byte
        // enables. A write hit must leave every adjacent byte unchanged.
        uint16_t expected[16];
        for (unsigned i = 0; i < 16; ++i) {
            const unsigned be = (i & 2) ? 2 : 1;
            const uint16_t old = (i & 1) ? 0xAAAA : 0x1111 + i / 2;
            const uint16_t data = 0x3456 + i * 0x101;
            expected[i] = be == 2 ? (data & 0xFF00) | (old & 0xFF) :
                                    (old & 0xFF00) | (data & 0xFF);
            post_sound(0x0010 + i, data, be);
            sc_ok &= snd_read(0, 0x0010 + i, 0, expected[i], true) == 0;
            return_b();
        }
        for (unsigned i = 0; i < 16; ++i)
            sc_ok &= snd_read(0, 0x0010 + i, 0, expected[i], true) == 0;
        chk("snd_cache_byte_merge_all_lanes", sc_ok, sc_ok);

        // A write miss leaves the DDR read fence in effect. An unrelated
        // group still proceeds. The same group waits through B.
        post_sound(0x0050, 0x55AA, 3);
        sc_ok &= snd_read(0, 0x0020, 0xCCCC3333u, 0x3333u) == 1;
        top->snd_mem_req = 1;
        top->snd_mem_addr = 0x0050;
        for (int i = 0; i < 16; ++i) {
            tick();
            sc_ok &= !top->axi_arvalid && !top->snd_mem_ack;
        }
        return_b();
        sc_ok &= snd_read(0, 0x0050, 0xDDDD55AAu, 0x55AAu) == 1;
        chk("snd_cache_write_group_fence", sc_ok, sc_ok);

        // Eight voices in consecutive 8 KiB buffers, each a line
        // farther into its sample. All eight lines should stay hot.
        unsigned fills = 0, refills = 0;
        for (unsigned i = 0; i < 8; ++i)
            fills += snd_read(0, 0x10000 + i * 0x1010, 0x5C00 + i, 0x5C00 + i);
        for (unsigned i = 0; i < 8; ++i)
            refills += snd_read(0, 0x10000 + i * 0x1010, 0x5C00 + i, 0x5C00 + i);
        chk("snd_cache_voice_strides", sc_ok && fills == 8 && refills == 0, refills);

        // Toggle a page bit and its folded index bit together. A third
        // alias displaces the older of two residents. A nonresident write
        // cannot evict or update either one.
        constexpr unsigned a = 0x0580, b = a ^ 0x1080, c = a ^ 0x2400;
        sc_ok &= snd_read(0, a, 0x1122, 0x1122) == 1;
        sc_ok &= snd_read(0, b, 0x3344, 0x3344) == 1;
        post_sound(b, 0x5600, 2);
        sc_ok &= snd_read(0, b, 0, 0x5644, true) == 0;
        return_b();
        post_sound(c, 0xFFFF, 3);
        return_b();
        sc_ok &= snd_read(0, b, 0, 0x5644, true) == 0;
        sc_ok &= snd_read(0, a, 0, 0x1122, true) == 0;
        sc_ok &= snd_read(0, c, 0xFFFF, 0xFFFF) == 1;
        sc_ok &= snd_read(0, a, 0, 0x1122, true) == 0;
        sc_ok &= snd_read(0, b, 0x5644, 0x5644) == 1;
        b_delay = 2;
        chk("snd_cache_two_way_replacement", sc_ok && !top->axi_fault, sc_ok);

        // Reset on the second half of a refill. Neither the old tag
        // nor a read made during the directory scrub may survive it.
        sc_ok &= snd_read(0, 0xc450, 0x7788, 0x7788, false, 1, true) == 1;
        sc_ok &= snd_read(0, b, 0x1234, 0x1234) == 1;
        for (int i = 0; i < 1024; ++i) tick();
        sc_ok &= snd_read(0, 0xc458, 0x6620, 0x6624) == 1;
        sc_ok &= snd_read(0, a, 0x5678, 0x5678) == 1;
        sc_ok &= snd_read(0, b, 0x9ABC, 0x9ABC) == 1;
        for (int i = 0; i < 4; ++i) tick();
        sc_ok &= snd_read(0, a, 0, 0x5678, true) == 0;
        chk("snd_cache_reset_during_refill", sc_ok && !top->axi_fault, sc_ok);

        // Strict snd_rd_elig priority over sys_rd when both become eligible in RD_IDLE
        bool prio_ok = true;
        top->snd_mem_req = 1; top->snd_mem_we = 0;
        top->snd_mem_region = 3; top->snd_mem_addr = 0x0200; // uncached ROM 0x07000400 (1-cyc lookup)
        top->sys_mem_req = 1; top->sys_mem_we = 0;
        top->sys_mem_region = 1; top->sys_mem_addr = 0x0081; // unaligned ROM (1-cyc pf_lookup, arlen=0)
        std::deque<uint32_t> pending_ar_lens;
        uint32_t first_ar = 0;
        bool saw_first_ar = false;
        for (int i = 0; i < 40 && !(top->snd_mem_ack && top->sys_mem_ack); ++i) {
            if (top->axi_arvalid && top->axi_arready) {
                if (!saw_first_ar) { first_ar = top->axi_araddr; saw_first_ar = true; }
                pending_ar_lens.push_back(top->axi_arlen);
            }
            if (!pending_ar_lens.empty() && top->axi_rready && !top->axi_rvalid) {
                top->axi_rvalid = 1;
                top->axi_rlast = (pending_ar_lens.front() == 0);
                for (int j = 0; j < 8; ++j) top->axi_rdata[j] = 0x44440000u;
                tick();
                if (pending_ar_lens.front() == 0) pending_ar_lens.pop_front();
                else pending_ar_lens.front()--;
                top->axi_rvalid = top->axi_rlast = 0;
            } else {
                tick();
            }
            if (top->snd_mem_ack) top->snd_mem_req = 0;
            if (top->sys_mem_ack) top->sys_mem_req = 0;
        }
        prio_ok = saw_first_ar && (first_ar == 0x07000400u) && !top->axi_fault;
        top->snd_mem_req = 0; top->sys_mem_req = 0; tick();
        chk("snd_strict_read_priority", prio_ok, first_ar | (top->axi_fault ? 1u : 0u));

        // Model a memory controller that stays in write service until
        // both write channels have been quiet for 16 clocks. Also
        // exercise a slow write path with up to 27 responses in
        // flight. Here a gap in new issues is only useful if the
        // existing backlog can drain before the next write.
        enum class Pressure { data, address, backlog, external, responsive };
        auto store_pressure = [&](Pressure mode, unsigned sample, const char* name) {
            unsigned stores = 0, aw = 0, w = 0, quiet = 0;
            unsigned accepted = 0, returned = 0, answered = 0, delay = 0;
            bool ok = true;
            const bool backlog = mode == Pressure::backlog;
            unsigned peak_pending = 0, at_reply = 0;
            b_delay = backlog ? 80 : 2;
            const unsigned start = 32;
            const unsigned expected = 0x07000000u + sample * 2;
            top->sys_mem_region = 0;
            top->sys_mem_we = 1;
            top->sys_mem_be = 0xff;
            top->snd_mem_region = 3;
            top->snd_mem_addr = sample;
            for (unsigned c = 0; c < 4800; ++c) {
                top->sys_mem_req = stores < 1024;
                top->sys_mem_addr = 0x10000 + stores;
                top->sys_mem_wdata = uint64_t(stores + 1);
                top->snd_mem_req = c >= start && !answered;
                top->axi_awready = mode == Pressure::data || c % 5 != 3;
                top->axi_wready = mode == Pressure::data || c % 7 != 2;
                if (backlog) {
                    top->axi_awready = c % 3 == 0;
                    top->axi_wready = c % 3 == 1;
                    if (b_q.size() > peak_pending) peak_pending = b_q.size();
                }
                // Hold one channel across the point where new writes pause.
                if (mode == Pressure::address && c >= 155 && c < 169)
                    top->axi_wready = 0;
                if (mode == Pressure::external && c >= 154 && c < 170)
                    top->axi_awready = 0;
                const bool grant = mode == Pressure::responsive ||
                                   (quiet >= 16 && (!backlog || b_q.empty()));
                top->axi_arready = mode != Pressure::address || grant;
                top->axi_rvalid = top->axi_rlast = accepted && !returned &&
                    (mode == Pressure::external ? c >= start + 1536 : grant);
                top->axi_rdata[0] = 0x4000u + sample;
                top->eval();

                if (top->axi_arvalid) {
                    ok &= top->axi_araddr == expected && !top->axi_arlen;
                    if (top->axi_arready) ++accepted;
                }
                if (top->axi_awvalid) {
                    ok &= top->axi_awaddr == 0x80000 + (aw / 4) * 32 &&
                          !top->axi_awlen && aw < stores;
                    if (top->axi_awready) ++aw;
                }
                if (top->axi_wvalid) {
                    const unsigned lane = w % 4;
                    ok &= top->axi_wlast && w < stores &&
                          top->axi_wstrb == (0xffu << (lane * 8)) &&
                          top->axi_wdata[lane * 2] == 0 &&
                          top->axi_wdata[lane * 2 + 1] == __builtin_bswap32(w + 1);
                    if (top->axi_wready) ++w;
                }
                const bool hold_aw = top->axi_awvalid && !top->axi_awready;
                const bool hold_w = top->axi_wvalid && !top->axi_wready;
                const bool hold_ar = top->axi_arvalid && !top->axi_arready;
                quiet = top->axi_awvalid || top->axi_wvalid ? 0 : quiet + 1;
                if (top->axi_rvalid) {
                    ok &= top->axi_rready;
                    if (top->axi_rready) ++returned;
                }
                tick();
                ok &= (!hold_aw || top->axi_awvalid) && (!hold_w || top->axi_wvalid) &&
                      (!hold_ar || top->axi_arvalid);
                stores += sys_write;
                if (top->snd_mem_ack) {
                    at_reply = aw;
                    ++answered;
                    delay = c - start;
                    ok &= top->snd_mem_rdata == 0x4000u + sample;
                }
                // Let new stores issue again promptly once data arrives.
                if (answered && at_reply < 1024 && c == start + delay + 16)
                    ok &= aw > at_reply;
                if (c == start + 1500 && mode == Pressure::external) ok &= aw > 240;
            }
            if (backlog) ok &= peak_pending >= 24;
            b_delay = 2;
            top->sys_mem_we = 0;
            top->axi_arready = top->axi_awready = top->axi_wready = 1;
            const bool drained = stores == 1024 && stores == aw && stores == w &&
                                 aw_q.empty() && w_q.empty() && b_q.empty() && !top->axi_fault;
            const bool bounded = mode == Pressure::external ? delay == 1536 :
                                 mode == Pressure::responsive ? delay == 3 : delay < 256;
            chk(name, ok && drained && accepted == 1 && returned == 1 &&
                answered == 1 && bounded, delay);
        };
        store_pressure(Pressure::data,       0x3000, "stores_waiting_for_read_data");
        store_pressure(Pressure::address,    0x3020, "stores_waiting_for_read_address");
        store_pressure(Pressure::backlog,    0x3080, "drain_posted_writes_for_read_data");
        store_pressure(Pressure::external,   0x3040, "stores_during_long_read_stall");
        store_pressure(Pressure::responsive, 0x3060, "stores_with_fast_read");

        // 4. Region 3'd5 (upd_log) maps to 0x02E0_0000..0x02FF_FFFF
        bool reg5_ok = true;
        top->r3d_mem_req = 1; top->r3d_mem_we = 1;
        top->r3d_mem_region = 5; top->r3d_mem_addr = 0x000006u;
        top->r3d_mem_be = 0xF; top->r3d_mem_wdata = 0x12345678ABCD4321ULL;
        top->eval();
        for (int i = 0; i < 16 && !top->r3d_mem_ack; ++i) tick();
        reg5_ok &= top->r3d_mem_ack;
        tick();
        top->r3d_mem_req = 0; top->r3d_mem_we = 0;
        bool saw_reg5_aw = false;
        for (int i = 0; i < 24; ++i) {
            if (top->axi_awvalid && top->axi_awaddr == 0x02E00000u && top->axi_wstrb == 0xFF000000u &&
                top->axi_wdata[6] == 0xABCD4321u && top->axi_wdata[7] == 0x12345678u)
                saw_reg5_aw = true;
            tick();
        }
        chk("r3d_region5_upd_log_addr", reg5_ok && saw_reg5_aw && !top->axi_fault, saw_reg5_aw);
        top->axi_arready = 0;
    }

    // The following miss may claim the second AR during a refill,
    // but no data may escape until the actual demand matches it.
    // Hold AR beyond the first RLAST, delay the demand, withdraw
    // it, or reset the guest with the second address in flight.
    for (unsigned mode = 0; mode < 4; ++mode) {
        const unsigned tile = 0x2100 + mode;
        const bool late_ar = mode == 1;
        const bool correct = mode == 0;
        top->tc_mem_addr = 0x3fff;
        top->tc_mem_req = 1;
        accept_tile();
        top->tc_mem_next = 0x4000 | tile;
        tick();
        tex_ok &= top->axi_arvalid && top->axi_arlen == 15 &&
                  top->axi_araddr == 0x03000000 + (tile << 9);
        top->axi_arready = !late_ar;
        for (unsigned row = 0; row < 16; ++row) {
            send_row(row, row == 15, false);
            tex_ok &= top->tc_mem_ack && top->tc_mem_row == row &&
                      bool(top->axi_arvalid) == late_ar;
        }
        top->tc_mem_req = top->tc_mem_next = 0;
        tick();
        if (late_ar) {
            for (int i = 0; i < 10; ++i) {
                tex_ok &= top->axi_arvalid && top->axi_arlen == 15 &&
                          top->axi_araddr == 0x03000000 + (tile << 9) && !top->axi_rready;
                tick();
            }
            top->axi_arready = 1;
            tick();
        }
        top->axi_arready = 0;
        top->axi_rdata[0] = 0;
        top->axi_rvalid = 1;
        top->axi_rlast = 0;
        for (int i = 0; i < 12; ++i) {
            tick();
            tex_ok &= !top->axi_rready && !top->tc_mem_ack && !top->axi_idle;
        }
        top->guest_rst = mode == 3;
        top->tc_mem_req = correct || late_ar;
        top->tc_mem_addr = correct ? tile : 0x3fff;
        for (int i = 0; i < 40 && !top->axi_rready; ++i) tick();
        tex_ok &= top->axi_rready && !top->tc_mem_ack;
        top->guest_rst = 0;
        for (unsigned row = 0; row < 16; ++row) {
            send_row(row, row == 15, false);
            tex_ok &= bool(top->tc_mem_ack) == correct;
            if (correct)
                tex_ok &= top->tc_mem_row == row && top->tc_mem_rdata[7] == row * 8 + 7;
        }
        if (late_ar) {
            // The mismatching demand is still waiting. Issue its own AR.
            accept_tile();
            for (unsigned row = 0; row < 16; ++row) {
                send_row(row, row == 15, false);
                tex_ok &= top->tc_mem_ack && top->tc_mem_row == row;
            }
        }
        top->tc_mem_req = 0;
        tick();
        chk("texture_verify_next_tile", tex_ok && !top->axi_fault && top->axi_idle, mode);
    }
    top->tc_mem_addr = 0x3fff;

    // Hold a texture burst at the head while the CPU and a sample
    // miss exchange places behind it. Stall the third AR through two
    // RLASTs. Cancel at guest reset or loss of memory readiness.
    for (unsigned mode = 0; mode < 12; ++mode) {
        const bool audio_first = mode & 1, late = mode & 2, cancel = mode >= 4;
        const unsigned cpu = 0x62000 + mode * 32, sample = 0x07054000 + mode * 32;
        top->tc_mem_req = 1;
        top->axi_arready = 0;
        accept_tile();
        top->sys_mem_region = 0;
        top->sys_mem_addr = cpu / 8 + 3;
        top->snd_mem_region = 3;
        top->snd_mem_addr = (sample - 0x07000000) / 2 + 13;
        top->sys_mem_req = !audio_first;
        top->snd_mem_req = audio_first;
        bool ok = true;
        auto address = [&](unsigned addr) {
            for (int j = 0; j < 32 && !top->axi_arvalid; ++j) tick();
            ok &= top->axi_arvalid && top->axi_araddr == addr && !top->axi_arlen;
            ok &= !top->snd_mem_ack && !top->sys_mem_ack;
        };
        address(audio_first ? sample : cpu);
        top->axi_arready = 1;
        tick();
        top->axi_arready = 0;
        top->sys_mem_req = top->snd_mem_req = 1;
        address(audio_first ? cpu : sample);
        top->axi_arready = !late;
        tick();
        if (cancel) {
            top->guest_rst = mode < 8;
            top->memory_ready = mode < 8;
            top->tc_mem_req = top->sys_mem_req = top->snd_mem_req = 0;
            tick();
            top->guest_rst = 0;
            top->memory_ready = 1;
        }
        auto check_tail = [&] {
            ok &= !top->axi_idle && bool(top->axi_arvalid) == late;
            if (late) ok &= top->axi_araddr == (audio_first ? cpu : sample) && !top->axi_arlen;
        };
        for (unsigned row = 0; row < 16; ++row) {
            send_row(row, row == 15, false);
            check_tail();
            ok &= bool(top->tc_mem_ack) == !cancel && !top->sys_mem_ack && !top->snd_mem_ack;
        }
        top->tc_mem_req = 0;
        for (unsigned pos = 0; pos < 2; ++pos) {
            const bool audio = pos == 0 ? audio_first : !audio_first;
            top->axi_rvalid = !(pos == 1 && late);
            top->axi_rlast = 1;
            top->axi_rdata[6] = audio ? 0xaced0000 : 0x1b1a1918;
            top->axi_rdata[7] = 0x1f1e1d1c;
            tick();
            if (pos == 0) check_tail();
            if (pos == 1 && late) {
                check_tail();
                ok &= !top->axi_rready;
                top->axi_arready = 1;
                tick();
                top->axi_rvalid = 1;
            }
            ok &= top->axi_rready && !top->tc_mem_ack;
            tick();
            ok &= bool(top->snd_mem_ack) == (audio && !cancel) &&
                  bool(top->sys_mem_ack) == (!audio && !cancel);
            if (top->snd_mem_ack) ok &= top->snd_mem_rdata == 0xaced;
            if (top->sys_mem_ack) ok &= cpu_beat() == 0x18191a1b1c1d1e1full;
            if (audio) top->snd_mem_req = 0;
            else top->sys_mem_req = 0;
            top->axi_rvalid = 0;
        }
        for (int j = 0; j < 20; ++j) {
            tick();
            ok &= !top->axi_arvalid && !top->sys_mem_ack && !top->snd_mem_ack;
        }
        top->axi_arready = 0;
        chk("three_ordered_reads", tex_ok && ok && !top->axi_fault && top->axi_idle, mode);
    }

    // Saturate all eight read ports. Return one address-dependent
    // pattern under independent stalls on AR and R. Each port holds
    // a request through its ack and immediately asks for another.
    {
        constexpr unsigned count = 128;
        unsigned cpu = 0, geo = 0, tex = 0, row = 0, snd = 0;
        unsigned scan = 0, depth = 0, pal = 0, tile = 0;
        struct Reply { unsigned address, left, due; };
        std::deque<Reply> returns;
        auto word = [](uint32_t a) { return ((a ^ (a >> 16)) * 0x15413u) ^ 0x6325abcd; };
        bool ok = true, stalled = false, three = false;
        uint32_t ar = 0, len = 0, rng = 134022;
        top->guest_rst = 1;
        tick();
        top->guest_rst = 0;
        top->sys_mem_region = top->r3d_mem_region = 0;
        top->snd_mem_region = 3;
        top->r3d_mem_we = top->snd_mem_we = top->sys_mem_we = 0;
        top->tg_vram_we = top->tg_pal_we = top->fb_rd_need_rgba = 0;
        for (int j = 0; j < 1026; ++j) tick();
        unsigned cycle = 0;
        for (; cycle < 200000 && ok; ++cycle) {
            const bool complete = cpu+geo+tex+snd+pal+tile+scan+depth == 8*count;
            top->sys_mem_req = cpu < count;
            top->sys_mem_addr = 0x10000 + 4*cpu + 3;
            top->r3d_mem_req = geo < count;
            top->r3d_mem_addr = 128*geo + 22;
            top->tc_mem_req = tex < count;
            top->tc_mem_addr = 350 + tex;
            top->snd_mem_req = snd < count;
            top->snd_mem_addr = 16*snd + (snd & 15);
            top->tg_pal_req = pal < count;
            top->tg_pal_addr = 8*pal + (pal & 7);
            top->tg_vram_req = tile < count;
            top->tg_vram_addr = 8*tile + (tile & 7);
            top->fb_scan_req = scan < count;
            top->fb_scan_addr = 128*scan + (scan & 127);
            top->fb_rd_req = depth < count;
            const unsigned pos = ((depth * 37) & 127);
            top->fb_rd_addr = (8*(depth/31) + pos/16)*496 + 16*(depth%31) + pos%16;
            rng = rng * 1664525u + 1013904223u;
            top->axi_arready = (rng >> 29) >= 3;
            if (!top->axi_rvalid && !returns.empty() && returns.front().due <= cycle && (rng & 0x700)) {
                top->axi_rvalid = 1;
                top->axi_rlast = returns.front().left == 1;
                for (unsigned w = 0; w < 8; ++w)
                    top->axi_rdata[w] = word(returns.front().address + 4*w);
            }
            top->eval();
            if (stalled) ok &= top->axi_arvalid && ar == top->axi_araddr && len == top->axi_arlen;
            ar = top->axi_araddr;
            len = top->axi_arlen;
            stalled = top->axi_arvalid && !top->axi_arready;
            const bool receive = top->axi_rvalid && top->axi_rready;
            if (top->axi_arvalid && top->axi_arready) {
                returns.push_back({ar, len + 1, cycle + 16 + (rng >> 28)});
                ok &= returns.size() <= 3;
                three |= returns.size() == 3;
            }
            if (top->fb_rd_ack) {
                const auto expected = word(0x01800000 + 512*depth + 4*pos);
                ok &= depth < count && top->fb_rd_depth == (expected & 0x7fffffff) &&
                      top->fb_rd_stencil == ((expected >> 24) & 0x80);
                ++depth;
            }
            tick();
            if (receive) {
                top->axi_rvalid = 0;
                returns.front().address += 32;
                if (!--returns.front().left) returns.pop_front();
            }
            if (top->sys_mem_ack) {
                const unsigned a = top->sys_mem_addr * 8;
                ok &= cpu < count && cpu_beat() == __builtin_bswap64((uint64_t(word(a+4)) << 32) | word(a));
                ++cpu;
            }
            if (top->r3d_mem_ack) {
                ok &= geo < count && uint32_t(top->r3d_mem_rdata) == word(0x02000000 + top->r3d_mem_addr*4);
                ++geo;
            }
            if (top->tc_mem_ack) {
                ok &= tex < count && top->tc_mem_row == row;
                for (unsigned i = 0; i < 8; ++i)
                    ok &= top->tc_mem_rdata[i] == word(0x03000000 + 512*(350+tex) + 32*row + 4*i);
                if (++row == 16) { row = 0; ++tex; }
            }
            if (top->snd_mem_ack) {
                const unsigned a = top->snd_mem_addr;
                ok &= snd < count && top->snd_mem_rdata == uint16_t(word(0x07000000 + 2*(a & ~1u)) >> (16*(a&1)));
                ++snd;
            }
            if (top->tg_pal_ack) {
                ok &= pal < count && top->tg_pal_rdata == word(0x01500000 + 4*top->tg_pal_addr);
                ++pal;
            }
            if (top->tg_vram_ack) {
                ok &= tile < count && top->tg_vram_rdata == word(0x01400000 + 4*top->tg_vram_addr);
                ++tile;
            }
            if (top->fb_scan_ack) {
                ok &= scan < count && top->fb_scan_rgba == word(0x01c00000 + 4*top->fb_scan_addr);
                ++scan;
            }
            if (complete && returns.empty() && top->axi_idle) break;
        }
        chk("readers_under_contention", ok && three && cycle < 200000 && !top->axi_fault, cycle);
        top->tc_mem_addr = 0x3fff;
        top->axi_arready = 0;
    }

    // Interrupted bursts must never qualify the row which commits the tag.
    top->tc_mem_req = 1;
    accept_tile();
    send_row(0, true, false);
    tex_ok &= top->axi_fault && !top->tc_mem_ack;
    accept_tile();
    for (unsigned row = 0; row < 16; ++row) {
        send_row(row, row == 15, row == 6);
        tex_ok &= bool(top->tc_mem_ack) == (row < 6);
    }
    accept_tile();
    for (unsigned row = 0; row < 16; ++row) {
        send_row(row, row == 15, false);
        tex_ok &= top->tc_mem_ack && top->tc_mem_row == row;
    }
    top->tc_mem_req = 0;
    tick();
    chk("texture_error_blocks_publication", tex_ok && top->axi_idle, tex_ok);

    // A read error on the last beat must not publish the partial copy.
    // The next lookup must read VRAM, even at a valid name address.
    top->rst = 1;
    tick();
    top->rst = 0;
    tick();
    fetch_layout(4, false, true);
    top->tg_vram_scan = 1;
    read_tile(0x3ffff, 0x4becc19d, true);
    top->tg_vram_scan = 0;
    chk("map_snapshot_reject_error", map_ok && tile_ok && top->axi_fault, top->tg_vram_rdata);

    // Region 3 (Backup RAM vs 315-5881 Security RAM) must preserve sys_mem_addr[14]
    {
        top->rst = 1;
        top->guest_rst = 0;
        top->axi_awready = 1;
        top->axi_wready = 1;
        top->axi_arready = 1;
        top->axi_rvalid = 0;
        top->axi_rresp = 0;
        top->axi_rlast = 0;
        top->axi_bresp = 0;
        top->sys_mem_req = 0;
        top->sys_mem_we = 0;
        top->r3d_mem_req = 0;
        top->tc_mem_req = 0;
        top->tg_vram_req = 0;
        top->tg_pal_req = 0;
        top->fb_scan_req = 0;
        top->snd_mem_req = 0;
        top->ldr_req = 0;
        aw_q.clear();
        w_q.clear();
        b_q.clear();
        w_beats_in_burst = 0;
        b_fast = true;
        tick();
        top->rst = 0;
        tick();

        auto reg3_wr_aw = [&](uint32_t addr, uint32_t* got_aw) -> bool {
            *got_aw = 0;
            bool acked = false, saw_aw = false;
            top->sys_mem_req = 1;
            top->sys_mem_we = 1;
            top->sys_mem_region = 3;
            top->sys_mem_addr = addr;
            top->sys_mem_be = 0xFF;
            top->sys_mem_wdata = 0x0102030405060708ULL;
            for (int c = 0; c < 64; ++c) {
                top->eval();
                if (top->axi_awvalid && top->axi_awready && !saw_aw) {
                    *got_aw = top->axi_awaddr;
                    saw_aw = true;
                }
                if (top->sys_mem_ack) acked = true;
                tick();
                if (acked) top->sys_mem_req = 0;
                if (acked && saw_aw && top->axi_idle) return true;
            }
            top->sys_mem_req = 0;
            return false;
        };

        auto reg3_rd_ar = [&](uint32_t addr, uint32_t* got_ar) -> bool {
            *got_ar = 0;
            bool acked = false, saw_ar = false, feeding = false;
            top->sys_mem_req = 1;
            top->sys_mem_we = 0;
            top->sys_mem_region = 3;
            top->sys_mem_addr = addr;
            top->sys_mem_be = 0xFF;
            for (int c = 0; c < 64; ++c) {
                top->eval();
                bool r_hs = top->axi_rvalid && top->axi_rready;
                if (top->axi_arvalid && top->axi_arready && !saw_ar) {
                    *got_ar = top->axi_araddr;
                    saw_ar = true;
                    feeding = true;
                }
                if (top->sys_mem_ack) acked = true;
                tick();
                if (acked) top->sys_mem_req = 0;
                if (r_hs) {
                    top->axi_rvalid = 0;
                    top->axi_rlast = 0;
                } else if (feeding) {
                    top->axi_rvalid = 1;
                    top->axi_rlast = 1;
                    top->axi_rresp = 0;
                    for (int i = 0; i < 8; ++i) top->axi_rdata[i] = 0x11110000u + uint32_t(i);
                    feeding = false;
                }
                if (acked && saw_ar && !top->axi_rvalid && top->axi_idle) return true;
            }
            top->sys_mem_req = 0;
            top->axi_rvalid = 0;
            top->axi_rlast = 0;
            return false;
        };

        uint32_t aw_bk = 0, aw_sec = 0, ar_bk = 0, ar_sec = 0;
        bool ok_wr_bk  = reg3_wr_aw(0x0000u, &aw_bk);
        bool ok_wr_sec = reg3_wr_aw(0x4000u, &aw_sec);
        bool ok_rd_bk  = reg3_rd_ar(0x0000u, &ar_bk);
        bool ok_rd_sec = reg3_rd_ar(0x4000u, &ar_sec);
        chk("reg3_backup_wr_addr",   ok_wr_bk  && aw_bk  == 0x01000000u && !top->axi_fault, aw_bk);
        chk("reg3_security_wr_addr", ok_wr_sec && aw_sec == 0x01020000u && !top->axi_fault, aw_sec);
        chk("reg3_backup_rd_addr",   ok_rd_bk  && ar_bk  == 0x01000000u && !top->axi_fault, ar_bk);
        chk("reg3_security_rd_addr", ok_rd_sec && ar_sec == 0x01020000u && !top->axi_fault, ar_sec);
    }

    // -------------------------------------------------------------------------
    // 64 MiB VROM window (bit 28 = 0x1000_0000) & palette-snoop exclusion test
    // -------------------------------------------------------------------------
    {
        // Reset cleanly
        top->rst = 1;
        top->guest_rst = 1;
        top->memory_ready = 1;
        top->cfg_vrom64 = 0;
        top->ldr_req = 0;
        top->r3d_mem_req = 0;
        aw_q.clear(); w_q.clear(); b_q.clear();
        snoops.clear();
        w_beats_in_burst = 0;
        b_fast = true;
        tick();
        top->rst = 0;
        tick();

        // Loader write to upper VROM at 0x1014_0010 (aliases lower Tilegen palette offset if bit 28 ignored)
        uint32_t hi_aw = 0;
        bool hi_wr_ok = false;
        top->ldr_req = 1;
        top->ldr_we = 1;
        top->ldr_clear_beat = 0;
        top->ldr_addr = 0x10140010u >> 2;
        top->ldr_be = 0xF;
        top->ldr_wdata = 0xCAFE1234u;
        for (int c = 0; c < 64; ++c) {
            top->eval();
            if (top->axi_awvalid && top->axi_awready) hi_aw = top->axi_awaddr;
            if (top->ldr_ack) { hi_wr_ok = true; break; }
            tick();
        }
        top->ldr_req = 0;
        tick();
        chk("hi_vrom_ldr_aw_and_no_pal_snoop",
            hi_wr_ok && hi_aw == 0x10140000u && snoops.empty() && !top->axi_fault,
            hi_aw);

        // Helper: issue one VROM read via r3d_mem region 3 and serve distinct data per AXI address
        auto vrom_read = [&](uint32_t word_addr, uint32_t* got_ar, uint32_t* got_data) -> bool {
            *got_ar = 0;
            *got_data = 0;
            bool saw_ar = false;
            int beats_left = 0;
            uint32_t burst_base = 0;
            top->r3d_mem_req = 1;
            top->r3d_mem_we = 0;
            top->r3d_mem_region = 3;
            top->r3d_mem_addr = word_addr;
            top->r3d_mem_be = 0xF;
            for (int c = 0; c < 128; ++c) {
                top->eval();
                bool ar_hs = top->axi_arvalid && top->axi_arready;
                bool r_hs  = top->axi_rvalid && top->axi_rready;
                if (ar_hs && !saw_ar) {
                    *got_ar = top->axi_araddr;
                    burst_base = top->axi_araddr;
                    beats_left = int(top->axi_arlen) + 1;
                    saw_ar = true;
                }
                if (top->r3d_mem_ack) {
                    *got_data = uint32_t(top->r3d_mem_rdata & 0xFFFFFFFFu);
                    top->r3d_mem_req = 0;
                    tick();
                    while (top->axi_rvalid || beats_left > 0) {
                        top->eval();
                        if (top->axi_rvalid && top->axi_rready) {
                            beats_left--;
                            if (beats_left > 0) {
                                uint32_t idx = 16u - uint32_t(beats_left);
                                for (int i = 0; i < 8; ++i)
                                    top->axi_rdata[i] = burst_base ^ (idx * 0x100u + uint32_t(i));
                                top->axi_rlast = (beats_left == 1);
                            } else {
                                top->axi_rvalid = 0;
                                top->axi_rlast = 0;
                            }
                        } else if (beats_left > 0 && !top->axi_rvalid) {
                            top->axi_rvalid = 1;
                            top->axi_rresp = 0;
                            uint32_t idx = 16u - uint32_t(beats_left);
                            for (int i = 0; i < 8; ++i)
                                top->axi_rdata[i] = burst_base ^ (idx * 0x100u + uint32_t(i));
                            top->axi_rlast = (beats_left == 1);
                        }
                        tick();
                    }
                    return true;
                }
                tick();
                if (r_hs) {
                    beats_left--;
                    if (beats_left > 0) {
                        uint32_t idx = 16u - uint32_t(beats_left);
                        for (int i = 0; i < 8; ++i)
                            top->axi_rdata[i] = burst_base ^ (idx * 0x100u + uint32_t(i));
                        top->axi_rlast = (beats_left == 1);
                    } else {
                        top->axi_rvalid = 0;
                        top->axi_rlast = 0;
                    }
                } else if (beats_left > 0 && !top->axi_rvalid) {
                    top->axi_rvalid = 1;
                    top->axi_rresp = 0;
                    uint32_t idx = 16u - uint32_t(beats_left);
                    for (int i = 0; i < 8; ++i)
                        top->axi_rdata[i] = burst_base ^ (idx * 0x100u + uint32_t(i));
                    top->axi_rlast = (beats_left == 1);
                }
            }
            top->r3d_mem_req = 0;
            top->axi_rvalid = 0;
            top->axi_rlast = 0;
            return false;
        };

        // cfg_vrom64 = 0: word 0x80_0000 wraps to 0x0400_0000
        top->guest_rst = 1; tick();
        top->cfg_vrom64 = 0;
        top->guest_rst = 0; tick();
        uint32_t ar_wrap = 0, d_wrap = 0;
        bool ok_wrap = vrom_read(0x800000u, &ar_wrap, &d_wrap);
        chk("vrom64_off_wraps_to_low", ok_wrap && ar_wrap == 0x04000000u && d_wrap == 0x04000000u, ar_wrap);

        // cfg_vrom64 = 1: word 0x00_0000 -> 0x0400_0000, word 0x80_0000 -> 0x1000_0000 (same geo_set=0!)
        top->guest_rst = 1; tick();
        top->cfg_vrom64 = 1;
        top->guest_rst = 0; tick();
        uint32_t ar_lo = 0, d_lo = 0, ar_hi = 0, d_hi = 0, ar_lo2 = 0, d_lo2 = 0;
        bool ok_lo  = vrom_read(0x000000u, &ar_lo,  &d_lo);
        bool ok_hi  = vrom_read(0x800000u, &ar_hi,  &d_hi);
        bool ok_lo2 = vrom_read(0x000000u, &ar_lo2, &d_lo2);
        chk("vrom64_on_low_ar",  ok_lo  && ar_lo == 0x04000000u && d_lo == 0x04000000u, ar_lo);
        chk("vrom64_on_high_ar", ok_hi  && ar_hi == 0x10000000u && d_hi == 0x10000000u, ar_hi);
        chk("vrom64_on_tag_no_alias", ok_lo2 && ar_lo2 == 0x04000000u && d_lo2 == 0x04000000u && !top->axi_fault, d_lo2);
    }

    std::printf("%s: m3_bankb_axi (%d failures)\n", fails ? "FAIL" : "PASS", fails);
    delete top;
    return fails ? 1 : 0;
}
