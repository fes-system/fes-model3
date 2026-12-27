// SPDX-License-Identifier: GPL-3.0-or-later
// Focused regression test for m3_r3d_host:
//   - ping_pong (stat_rdata bit 25 at stat_addr=0) MUST NOT flip asynchronously
//     mid-frame when r3d_frame_busy drops after a missed tg_ping_pong_flip.
//   - ping_pong flips strictly on tg_ping_pong_flip when Real3D is idle and no
//     buffered updates are pending.
//   - Writes to cull_hi (region 1) / poly_ram (region 2) while busy or flipped
//     with pending updates are logged to region 5 (upd_log), preserve byte
//     enables, stall RAW reads, and drain atomically at tg_vbl before
//     r3d_frame_start.

#include "Vm3_r3d_host.h"
#include "verilated.h"

#include <cstdint>
#include <cstdio>
#include <vector>

struct HostMem {
    std::vector<uint32_t> cull_hi = std::vector<uint32_t>(1u << 18, 0);
    std::vector<uint32_t> poly    = std::vector<uint32_t>(1u << 20, 0);
    std::vector<uint32_t> fifo    = std::vector<uint32_t>(1u << 18, 0);
    std::vector<uint32_t> upd     = std::vector<uint32_t>(1u << 19, 0);

    static uint32_t apply_be(uint32_t cur, uint32_t val, uint8_t be) {
        for (int b = 0; b < 4; ++b) {
            if ((be >> b) & 1u) {
                uint32_t mask = 0xFFu << (b * 8);
                cur = (cur & ~mask) | (val & mask);
            }
        }
        return cur;
    }

    void service(Vm3_r3d_host* t) {
        t->fifo_mem_ack = 0;
        if (!t->fifo_mem_req) return;
        std::vector<uint32_t>* buf = nullptr;
        switch (t->fifo_mem_region) {
            case 1: buf = &cull_hi; break;
            case 2: buf = &poly; break;
            case 4: buf = &fifo; break;
            case 5: buf = &upd; break;
            default: return;
        }
        uint32_t idx = t->fifo_mem_addr & uint32_t(buf->size() - 1);
        if (t->fifo_mem_we) {
            (*buf)[idx] = apply_be((*buf)[idx], t->fifo_mem_wdata, uint8_t(t->fifo_mem_be));
            if (t->fifo_mem_region == 5) (*buf)[idx+1] = uint32_t(t->fifo_mem_wdata >> 32);
        } else {
            t->fifo_mem_rdata = (*buf)[idx];
            if (t->fifo_mem_region == 5) t->fifo_mem_rdata |= uint64_t((*buf)[idx+1]) << 32;
        }
        t->fifo_mem_ack = 1;
    }
};

static void tick(Vm3_r3d_host* t, HostMem* m = nullptr) {
    t->clk = 0; t->eval();
    if (m) m->service(t);
    t->clk = 1; t->eval();
}

static uint32_t pp_bit(Vm3_r3d_host* t) {
    t->stat_addr = 0;
    t->eval();
    return (t->stat_rdata >> 25) & 1u;
}

static bool bus_write(Vm3_r3d_host* t, HostMem& m, uint8_t reg, uint32_t addr,
                      uint8_t be, uint32_t data, int max_cyc = 64) {
    t->upd_bus_req = 1;
    t->upd_bus_we = 1;
    t->upd_bus_region = reg;
    t->upd_bus_addr = addr;
    t->upd_bus_be = be;
    t->upd_bus_wdata = data;
    for (int i = 0; i < max_cyc; ++i) {
        tick(t, &m);
        if (t->upd_bus_ack) {
            t->upd_bus_req = 0;
            t->upd_bus_we = 0;
            return true;
        }
    }
    t->upd_bus_req = 0;
    t->upd_bus_we = 0;
    return false;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    auto* t = new Vm3_r3d_host;
    HostMem mem;
    t->rst = 1;
    t->stat_addr = 0;
    t->cmd_flush_pulse = 0;
    t->tex_port_we = 0;
    t->tex_port_wdata = 0;
    t->tex_fifo_req = 0;
    t->tex_fifo_wdata = 0;
    t->cfg_we = 0;
    t->cfg_addr = 0;
    t->cfg_wdata = 0;
    t->upd_bus_req = 0;
    t->upd_bus_we = 0;
    t->upd_bus_region = 0;
    t->upd_bus_addr = 0;
    t->upd_bus_be = 0;
    t->upd_bus_wdata = 0;
    t->fifo_mem_ack = 0;
    t->fifo_mem_rdata = 0;
    t->tg_ping_pong_flip = 0;
    t->tg_draw_frame_pulse = 0;
    t->tg_vbl = 0;
    t->block_culling = 0;
    t->txup_busy = 0;
    t->txup_done = 0;
    t->r3d_frame_busy = 0;
    for (int i = 0; i < 4; i++) t->los_val[i] = 0;
    for (int i = 0; i < 4; i++) tick(t);
    t->rst = 0;

    int fails = 0;
    auto chk = [&](const char* name, bool ok, uint32_t got, uint32_t exp) {
        std::printf("  %-36s %s (got=0x%X, exp=0x%X)\n", name, ok ? "PASS" : "FAIL", got, exp);
        if (!ok) fails++;
    };

    uint32_t pp0 = pp_bit(t);
    chk("initial_pp_0", pp0 == 0, pp0, 0);

    // 1. tg_ping_pong_flip while Real3D busy -> MUST NOT flip during flip or when busy drops later.
    t->r3d_frame_busy = 1;
    t->tg_ping_pong_flip = 1;
    tick(t, &mem);
    t->tg_ping_pong_flip = 0;
    chk("no_flip_while_busy", pp_bit(t) == 0, pp_bit(t), 0);

    // Drop busy mid-frame (no tg_ping_pong_flip) -> MUST stay 0!
    t->r3d_frame_busy = 0;
    for (int i = 0; i < 16; i++) tick(t, &mem);
    chk("no_async_flip_after_busy_drop", pp_bit(t) == 0, pp_bit(t), 0);

    // 2. Next tg_ping_pong_flip while idle -> MUST flip 0 -> 1.
    t->tg_ping_pong_flip = 1;
    tick(t, &mem);
    t->tg_ping_pong_flip = 0;
    chk("flip_on_pp_line_when_idle_0_1", pp_bit(t) == 1, pp_bit(t), 1);

    // 3. Another tg_ping_pong_flip while idle -> MUST flip 1 -> 0.
    t->tg_ping_pong_flip = 1;
    tick(t, &mem);
    t->tg_ping_pong_flip = 0;
    chk("flip_on_pp_line_when_idle_1_0", pp_bit(t) == 0, pp_bit(t), 0);

    // 4. Buffered write while r3d_frame_busy==1 must NOT mutate live cull_hi/poly_ram,
    //    must preserve partial byte enables, stall RAW read until idle, and drain atomically.
    mem.cull_hi[0x10] = 0x11223344u;
    mem.poly[0x20]    = 0xAABBCCDDu;
    t->r3d_frame_busy = 1;
    bool w1 = bus_write(t, mem, 1, 0x10, 0x5, 0x00EE00FFu); // bytes 0 & 2 -> 0x11EE33FF
    bool w2 = bus_write(t, mem, 2, 0x20, 0xF, 0xDEADBEEFu);
    chk("buf_wr_while_busy_acked", w1 && w2, (w1 ? 1u : 0u) + (w2 ? 2u : 0u), 3u);
    chk("live_cull_hi_untouched_busy", mem.cull_hi[0x10] == 0x11223344u, mem.cull_hi[0x10], 0x11223344u);
    chk("live_poly_untouched_busy", mem.poly[0x20] == 0xAABBCCDDu, mem.poly[0x20], 0xAABBCCDDu);

    // Attempt RAW read while still busy -> MUST stall (no ack).
    t->upd_bus_req = 1;
    t->upd_bus_we = 0;
    t->upd_bus_region = 1;
    t->upd_bus_addr = 0x10;
    bool stalled_busy = true;
    for (int i = 0; i < 16; ++i) {
        tick(t, &mem);
        if (t->upd_bus_ack) stalled_busy = false;
    }
    chk("raw_read_stalls_while_busy", stalled_busy, stalled_busy ? 1u : 0u, 1u);

    // Release busy -> must drain both writes atomically, then return merged 0x11EE33FF.
    t->r3d_frame_busy = 0;
    bool got_read = false;
    uint32_t rval = 0;
    for (int i = 0; i < 64; ++i) {
        tick(t, &mem);
        if (t->upd_bus_ack) {
            got_read = true;
            rval = t->upd_bus_rdata;
            t->upd_bus_req = 0;
            break;
        }
    }
    chk("raw_read_after_drain", got_read && rval == 0x11EE33FFu, rval, 0x11EE33FFu);
    chk("drained_poly_applied", mem.poly[0x20] == 0xDEADBEEFu, mem.poly[0x20], 0xDEADBEEFu);

    // 5. cfg_pp_upd_size > cfg_pp_size buffers after tg_ping_pong_flip until tg_vbl,
    //    and tg_vbl drains updates strictly before pulsing r3d_frame_start.
    t->cfg_we = 1; t->cfg_addr = 0; t->cfg_wdata = 0x100; tick(t, &mem);
    t->cfg_we = 1; t->cfg_addr = 2; t->cfg_wdata = 0x200; tick(t, &mem);
    t->cfg_we = 0;
    t->tg_ping_pong_flip = 1; tick(t, &mem); t->tg_ping_pong_flip = 0;
    mem.poly[0x30] = 0x01020304u;
    bool w3 = bus_write(t, mem, 2, 0x30, 0xF, 0xCAFEBABEu);
    chk("buf_wr_while_pp_flipped", w3 && mem.poly[0x30] == 0x01020304u, mem.poly[0x30], 0x01020304u);

    t->cmd_flush_pulse = 1;
    t->tg_draw_frame_pulse = 1;
    t->tg_vbl = 1;
    tick(t, &mem);
    t->cmd_flush_pulse = 0;
    t->tg_draw_frame_pulse = 0;
    t->tg_vbl = 0;

    bool start_before_drain = false;
    bool start_seen = false;
    for (int i = 0; i < 64; ++i) {
        tick(t, &mem);
        if (t->r3d_frame_start) {
            if (mem.poly[0x30] != 0xCAFEBABEu) start_before_drain = true;
            start_seen = true;
            break;
        }
    }
    chk("drain_before_frame_start", start_seen && !start_before_drain && mem.poly[0x30] == 0xCAFEBABEu,
        mem.poly[0x30], 0xCAFEBABEu);

    // 6. The producer may replace the whole command after an early
    // acknowledgement. Stall the first log entry and
    // inject a flip and VBlank while the pair is outstanding.
    t->rst = 1; tick(t); t->rst = 0;
    t->fifo_mem_ack = 0;
    mem.cull_hi[0x4] = 0xDEADBEEFu;
    mem.poly[0x5] = 0xCAFEBABEu;
    t->r3d_frame_busy = 1;
    t->upd_bus_req = t->upd_bus_we = 1;
    t->upd_bus_region = 1; t->upd_bus_addr = 4;
    t->upd_bus_wdata = 0x12345678; t->upd_bus_be = 0x5;
    tick(t);
    chk("stage_log_while_stalled", t->upd_bus_ack && t->fifo_mem_req, t->upd_bus_ack, 1);
    t->upd_bus_region = 2; t->upd_bus_addr = 5;
    t->upd_bus_wdata = 0x87654321; t->upd_bus_be = 0xA;
    t->r3d_frame_busy = 0;
    bool held = true;
    const uint64_t expected = (0x12345678ULL << 32) | (5u << 22) | (1u << 20) | 4;
    for (int i = 0; i < 14; ++i) {
        t->tg_ping_pong_flip = i == 1;
        t->cmd_flush_pulse = t->tg_draw_frame_pulse = t->tg_vbl = i == 4;
        t->fifo_mem_ack = 0;
        tick(t);
        held &= !t->upd_bus_ack && !t->r3d_frame_start && !pp_bit(t) &&
            t->fifo_mem_req && t->fifo_mem_we && t->fifo_mem_region == 5 &&
            !t->fifo_mem_addr && t->fifo_mem_wdata == expected;
    }
    tick(t, &mem);
    held &= !t->upd_bus_ack && !t->r3d_frame_start;
    chk("log_stable_and_blocks_flip", held, pp_bit(t), 0);
    int acks = 0, stores = 0, frames = 0;
    for (int i = 0; i < 80; ++i) {
        if (i % 5 == 4) {
            stores += t->fifo_mem_req && t->fifo_mem_we;
            tick(t, &mem);
        } else {
            t->fifo_mem_ack = 0;
            tick(t);
        }
        if (t->upd_bus_ack) {
            ++acks;
            if (acks == 1) {
                t->upd_bus_we = 0;
                t->upd_bus_wdata = 0;
            } else {
                t->upd_bus_req = 0;
                held &= t->upd_bus_rdata == 0x87FE43BE;
            }
        }
        if (t->r3d_frame_start) {
            ++frames;
            held &= stores == 2 && mem.cull_hi[4] == 0xDE34BE78u && mem.poly[5] == 0x87FE43BEu;
        }
    }
    chk("ordered_stores_read_and_frame", held && stores == 2 && frames == 1 && acks == 2,
        (acks << 16) | (stores << 8) | frames, 0x20201);

    delete t;
    std::printf("%s: tb_r3d_host (%d failures)\n", fails ? "FAIL" : "PASS", fails);
    return fails ? 1 : 0;
}
