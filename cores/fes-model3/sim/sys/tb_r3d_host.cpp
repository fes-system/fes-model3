// SPDX-License-Identifier: GPL-3.0-or-later
// Focused regression test for m3_r3d_host:
//   - ping_pong (stat_rdata bit 25 at stat_addr=0) MUST NOT flip asynchronously
//     mid-frame when r3d_frame_busy drops after a missed tg_ping_pong_flip.
//   - ping_pong flips strictly on tg_ping_pong_flip when Real3D is idle and no
//     buffered updates are pending.
//   - Writes to cull_lo (region 0) / cull_hi (region 1) / poly_ram (region 2)
//     while busy or flipped with pending updates are logged to region 5 (upd_log),
//     preserve byte enables, stall RAW reads, and drain through the most recent
//     complete submission before r3d_frame_start. Later writes wait for the next draw.

#include "Vm3_r3d_host.h"
#include "verilated.h"

#include <cstdint>
#include <cstdio>
#include <vector>

struct HostMem {
    std::vector<uint32_t> cull_lo = std::vector<uint32_t>(1u << 20, 0);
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
            case 0: buf = &cull_lo; break;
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
    t->step15 = 0;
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
    t->tg_live_order = 0;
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

    // 7. A new scene uploads a different list pointer before its objects.
    // Finish the older queued scene in that gap. Both submissions must
    // use their own lists, including when a log write is still in flight.
    auto submit = [&]() {
        t->cmd_flush_pulse = t->tg_draw_frame_pulse = 1;
        tick(t, &mem);
        t->cmd_flush_pulse = t->tg_draw_frame_pulse = 0;
    };
    auto start = [&](int limit) {
        t->r3d_frame_busy = 0;
        for (int i = 0; i < limit; ++i) {
            tick(t, &mem);
            if (t->upd_bus_ack && t->upd_bus_req) return false;
            if (t->r3d_frame_start) {
                t->r3d_frame_busy = 1;
                return true;
            }
        }
        return false;
    };
    t->rst = 1; tick(t); t->rst = 0;
    t->r3d_frame_busy = 1;
    mem.cull_hi[0] = mem.cull_hi[7] = mem.cull_hi[8] = 0;
    bool ok = bus_write(t, mem, 1, 0, 15, 8);
    ok &= bus_write(t, mem, 1, 8, 15, 0x1111);
    submit();
    ok &= bus_write(t, mem, 1, 0, 15, 7);
    chk("upload_next_pointer_while_busy", ok && !mem.cull_hi[0], mem.cull_hi[0], 0);
    ok &= start(64);
    chk("queued_frame_uses_its_own_list", ok && mem.cull_hi[0] == 8 &&
        mem.cull_hi[8] == 0x1111, mem.cull_hi[0], 8);
    ok &= bus_write(t, mem, 1, 7, 15, 0x2222);
    t->tg_draw_frame_pulse = 1; tick(t, &mem); t->tg_draw_frame_pulse = 0;
    t->cmd_flush_pulse = 1; tick(t, &mem); t->cmd_flush_pulse = 0;
    ok &= start(64);
    chk("next_frame_replays_remaining_pairs", ok && mem.cull_hi[0] == 7 &&
        mem.cull_hi[7] == 0x2222, mem.cull_hi[0], 7);

    // 8. Two complete submissions while busy select the latest one.
    // Leave the next partial upload for a later frame. A read of it
    // must wait through the render and return the most recent word.
    ok = bus_write(t, mem, 2, 6, 15, 0x1111);
    submit();
    ok &= bus_write(t, mem, 2, 6, 15, 0x2222);
    submit();
    ok &= bus_write(t, mem, 2, 6, 1, 0x33);
    tick(t, &mem);
    t->upd_bus_req = 1;
    t->upd_bus_we = 0;
    t->upd_bus_region = 2;
    t->upd_bus_addr = 6;
    ok &= start(64);
    chk("latest_submission_wins", ok && mem.poly[6] == 0x2222, mem.poly[6], 0x2222);
    for (int i = 0; i < 10; ++i) {
        tick(t, &mem);
        ok &= !t->upd_bus_ack && !t->r3d_frame_start;
    }
    t->r3d_frame_busy = 0;
    for (int i = 0; i < 32 && !t->upd_bus_ack; ++i) tick(t, &mem);
    chk("read_waits_for_later_upload", ok && t->upd_bus_ack && t->upd_bus_rdata == 0x2233,
        t->upd_bus_rdata, 0x2233);
    t->upd_bus_req = 0;

    // 9. Fill the log across a submission, leave a write waiting at the
    // full boundary and resume across the physical end of the ring.
    constexpr uint32_t capacity = 262140, cut = capacity - 4;
    t->rst = 1; tick(t); t->rst = 0;
    t->r3d_frame_busy = 1;
    mem.poly[3] = 0;
    ok = true;
    for (uint32_t i = 1; i <= capacity && ok; ++i) {
        ok &= bus_write(t, mem, 2, 3, 15, i);
        if (i == cut) submit();
    }
    t->upd_bus_req = t->upd_bus_we = 1;
    t->upd_bus_region = 2;
    t->upd_bus_addr = 3;
    t->upd_bus_be = 15;
    t->upd_bus_wdata = capacity + 1;
    for (int i = 0; i < 8; ++i) {
        tick(t, &mem);
        ok &= !t->upd_bus_ack && !t->r3d_frame_start;
    }
    chk("full_log_stalls_writer", ok && !mem.poly[3], mem.poly[3], 0);
    ok &= start(2 * capacity + 32);
    chk("full_log_stops_at_submission", ok && mem.poly[3] == cut, mem.poly[3], cut);
    // Keep the blocked request asserted through the first acknowledgement.
    for (uint32_t i = capacity + 1; i <= capacity + 9 && ok; ++i)
        ok &= bus_write(t, mem, 2, 3, 15, i);
    submit();
    ok &= start(64);
    chk("wrapped_log_replays_suffix", ok && mem.poly[3] == capacity + 9,
        mem.poly[3], capacity + 9);

    // 10. A newer draw arrives just as the first one could launch.
    // Wait for the rest of the second list and start only once.
    t->rst = 1; tick(t); t->rst = 0;
    t->r3d_frame_busy = 1;
    mem.cull_hi[1] = 0;
    ok = bus_write(t, mem, 1, 1, 15, 1);
    submit();
    ok &= bus_write(t, mem, 1, 1, 15, 2);
    t->r3d_frame_busy = 0;
    for (int i = 0; i < 32 && !mem.cull_hi[1]; ++i) tick(t, &mem);
    tick(t, &mem);  // empty texture flush
    submit();
    ok &= !t->r3d_frame_start;
    ok &= start(64);
    t->r3d_frame_busy = 0;
    for (int i = 0; i < 16; ++i) {
        tick(t, &mem);
        ok &= !t->r3d_frame_start;
    }
    chk("resubmit_at_launch", ok && mem.cull_hi[1] == 2, mem.cull_hi[1], 2);

    // Mercury can change during drain. Capture on the complete pair,
    // including late pairs that become eligible only at VBlank.
    auto expect_mode = [&](const char* name, unsigned want) {
        const bool pending = t->fb_pending;
        const unsigned observed = start(16) ? t->r3d_block_culling : 2;
        chk(name, pending && !t->fb_pending && observed == want, observed, want);
    };
    t->rst = 1; tick(t); t->rst = 0;
    t->r3d_frame_busy = 1;
    t->block_culling = 1;
    t->tg_live_order = 6;
    submit();
    t->tg_live_order = 2;
    t->block_culling = 0;
    expect_mode("block_survives_drain", 1);
    chk("foreground_survives_drain", t->fb_frame_order == 6, t->fb_frame_order, 6);
    submit();
    t->block_culling = 1;
    expect_mode("later_block_does_not_cancel", 0);
    tick(t, &mem);  // retire the start pulse before requesting a flip
    t->r3d_frame_busy = 0;
    t->tg_ping_pong_flip = 1; tick(t, &mem); t->tg_ping_pong_flip = 0;
    chk("late_block_flip", pp_bit(t) == 1, pp_bit(t), 1);
    t->block_culling = 0;
    submit();
    t->tg_live_order = 12;
    t->tg_vbl = t->block_culling = 1; tick(t, &mem);
    t->tg_live_order = 15;
    t->tg_vbl = t->block_culling = 0;
    expect_mode("block_sampled_at_vblank", 1);
    chk("foreground_late_pair", t->fb_frame_order == 12, t->fb_frame_order, 12);
    t->block_culling = 1;
    submit();
    t->tg_live_order = 4;
    t->block_culling = 0;
    submit();
    t->tg_live_order = 1;
    t->block_culling = 1;
    expect_mode("replace_pending_block", 0);
    chk("replace_pending_order", t->fb_frame_order == 4, t->fb_frame_order, 4);

    // A flush alone cannot replace the preceding pair. The priority
    // and mask for the next pair are sampled when its draw arrives.
    t->tg_live_order = 7;
    submit();
    t->tg_live_order = 10;
    t->block_culling = 0;
    t->cmd_flush_pulse = 1; tick(t, &mem); t->cmd_flush_pulse = 0;
    expect_mode("unpaired_flush_keeps_block", 1);
    chk("unpaired_flush_keeps_order", t->fb_frame_order == 7, t->fb_frame_order, 7);
    t->tg_live_order = 9;
    t->tg_draw_frame_pulse = 1; tick(t, &mem); t->tg_draw_frame_pulse = 0;
    t->tg_live_order = 3;
    expect_mode("delayed_tile_draw", 0);
    chk("draw_completes_pair", t->fb_frame_order == 9, t->fb_frame_order, 9);

    // 11. Step 1.5 3-word texture port (0x9000_0000): word0=addr, word1=header, word2=trigger.
    t->rst = 1; t->step15 = 1; tick(t); t->rst = 0;
    t->r3d_frame_busy = 0;
    t->txup_busy = 0;
    t->tex_port_we = 1; t->tex_port_wdata = 0x00012345u; tick(t, &mem); // addr (<0x100000 -> poly_ram)
    t->tex_port_we = 1; t->tex_port_wdata = 0x01802003u; tick(t, &mem); // 32-bit header
    t->tex_port_we = 1; t->tex_port_wdata = 0xDEADBEEFu; tick(t, &mem); // third word trigger
    t->tex_port_we = 0;
    // Also queue a VROM upload (>=0x100000)
    t->tex_port_we = 1; t->tex_port_wdata = 0x00234567u; tick(t, &mem);
    t->tex_port_we = 1; t->tex_port_wdata = 0x00E04107u; tick(t, &mem);
    t->tex_port_we = 1; t->tex_port_wdata = 0x00000001u; tick(t, &mem);
    t->tex_port_we = 0;
    t->cmd_flush_pulse = 1; tick(t, &mem); t->cmd_flush_pulse = 0;
    bool got1 = false, got2 = false;
    uint32_t a1 = 0, h1 = 0, a2 = 0, h2 = 0;
    bool d1 = false, d2 = false;
    bool pend_done = false;
    for (int i = 0; i < 64; ++i) {
        t->txup_done = pend_done ? 1 : 0;
        pend_done = false;
        tick(t, &mem);
        if (t->txup_start) {
            if (!got1) { got1 = true; a1 = t->txup_vrom_addr; h1 = t->txup_direct_hdr; d1 = t->txup_direct_en; }
            else if (!got2) { got2 = true; a2 = t->txup_vrom_addr; h2 = t->txup_direct_hdr; d2 = t->txup_direct_en; }
            pend_done = true;
        }
    }
    chk("step15_texport_poly_entry", got1 && d1 && a1 == 0x00012345u && h1 == 0x01802003u, h1, 0x01802003u);
    chk("step15_texport_vrom_entry", got2 && d2 && a2 == 0x00234567u && h2 == 0x00E04107u, h2, 0x00E04107u);

    // 12. Step 1.5 dynamic cull_lo (region 0) frame isolation:
    //     Idle writes commit directly; writes during r3d_frame_busy buffer in
    //     upd_log with full 20-bit address and byte enables, stall RAW reads,
    //     and drain strictly through the submitted boundary before r3d_frame_start.
    t->rst = 1; t->step15 = 1; tick(t); t->rst = 0;
    t->r3d_frame_busy = 0;
    bool cl_idle1 = bus_write(t, mem, 0, 0x30014u, 0xFu, 0x11112222u); // 0x8C0C_0050
    bool cl_idle2 = bus_write(t, mem, 0, 0x80030u, 0xFu, 0xAABBCCDDu); // 0x8C20_00C0
    // ST_UPD_DIRECT asserts early upd_bus_ack before the backing write completes.
    for (int i = 0; i < 4 && t->fifo_mem_req; ++i) tick(t, &mem);
    chk("cull_lo_idle_direct", cl_idle1 && cl_idle2 &&
        mem.cull_lo[0x30014u] == 0x11112222u && mem.cull_lo[0x80030u] == 0xAABBCCDDu,
        mem.cull_lo[0x80030u], 0xAABBCCDDu);

    // Active render: overwrite both cull_lo slots and a cull_hi matrix word,
    // submit Frame A, then overwrite cull_lo again for Frame B.
    t->r3d_frame_busy = 1;
    bool cl_a1 = bus_write(t, mem, 0, 0x30014u, 0xFu, 0x33334444u);
    bool cl_a2 = bus_write(t, mem, 0, 0x80030u, 0x3u, 0x0000EEFFu); // -> 0xAABBEFF -> 0xAABBEEFF
    bool ch_a1 = bus_write(t, mem, 1, 0x02200u, 0xFu, 0x55556666u);
    submit();
    bool cl_b1 = bus_write(t, mem, 0, 0x30014u, 0xFu, 0x99990000u);
    chk("cull_lo_busy_buffered", cl_a1 && cl_a2 && ch_a1 && cl_b1 &&
        mem.cull_lo[0x30014u] == 0x11112222u && mem.cull_lo[0x80030u] == 0xAABBCCDDu,
        mem.cull_lo[0x30014u], 0x11112222u);

    // RAW read from cull_lo while busy must stall until idle drain.
    t->upd_bus_req = 1;
    t->upd_bus_we = 0;
    t->upd_bus_region = 0;
    t->upd_bus_addr = 0x30014u;
    bool cl_stalled = true;
    for (int i = 0; i < 16; ++i) {
        tick(t, &mem);
        if (t->upd_bus_ack) cl_stalled = false;
    }
    t->upd_bus_req = 0;
    chk("cull_lo_raw_read_stalls_busy", cl_stalled, cl_stalled ? 1u : 0u, 1u);

    // Release busy -> Frame A must drain submitted cull_lo/cull_hi values ONLY,
    // leaving Frame B's post-submit cull_lo overwrite in the ring.
    t->r3d_frame_busy = 0;
    bool cl_a_start = start(64);
    chk("cull_lo_frame_a_isolated", cl_a_start &&
        mem.cull_lo[0x30014u] == 0x33334444u &&
        mem.cull_lo[0x80030u] == 0xAABBEEFFu &&
        mem.cull_hi[0x02200u] == 0x55556666u,
        mem.cull_lo[0x30014u], 0x33334444u);

    // Submit Frame B -> Frame B's cull_lo overwrite drains before Frame B starts.
    submit();
    bool cl_b_start = start(64);
    chk("cull_lo_frame_b_applied", cl_b_start && mem.cull_lo[0x30014u] == 0x99990000u,
        mem.cull_lo[0x30014u], 0x99990000u);

    // 13. Premature flush_pend mid-tex_fifo DMA must preserve fifo_wr_ptr / fifo_rd_ptr
    //     for both (13a) 2-word header-only arrivals and (13b) partial packet arrivals.
    auto fifo_push = [&](uint32_t w) -> bool {
        t->tex_fifo_req = 1;
        t->tex_fifo_wdata = w;
        for (int i = 0; i < 16; ++i) {
            tick(t, &mem);
            if (t->tex_fifo_ack) {
                t->tex_fifo_req = 0;
                return true;
            }
        }
        t->tex_fifo_req = 0;
        return false;
    };
    auto wait_txup_start = [&](int cyc, uint32_t& addr, bool& src_fifo, bool& direct_en) -> bool {
        for (int i = 0; i < cyc; ++i) {
            tick(t, &mem);
            if (t->txup_start) {
                addr = t->txup_vrom_addr;
                src_fifo = t->txup_src_fifo;
                direct_en = t->txup_direct_en;
                return true;
            }
        }
        return false;
    };
    // (13a) Header only (2 words: [0x0000020C, 0x01E6F450], pkt_words = (2 + 0x106) / 4 = 66).
    t->rst = 1; t->step15 = 1; tick(t); t->rst = 0;
    t->r3d_frame_busy = 0;
    bool ok_a = fifo_push(0x0000020Cu) && fifo_push(0x01E6F450u);
    t->cmd_flush_pulse = 1; tick(t, &mem); t->cmd_flush_pulse = 0;
    uint32_t ua = 0; bool usf = false, ude = false;
    bool early_a = wait_txup_start(16, ua, usf, ude);
    // Push remaining 64 payload words and flush again.
    for (int i = 0; i < 64; ++i) ok_a = ok_a && fifo_push(0xA5000000u | uint32_t(i));
    t->cmd_flush_pulse = 1; tick(t, &mem); t->cmd_flush_pulse = 0;
    bool launch_a = wait_txup_start(32, ua, usf, ude);
    t->txup_done = 1; tick(t, &mem); t->txup_done = 0;
    for (int i = 0; i < 12; ++i) tick(t, &mem);
    chk("fifo_preserve_2word_hdr_early_flush",
        ok_a && !early_a && launch_a && usf && !ude && ua == 0u &&
            mem.fifo[0] == 0x0000020Cu && mem.fifo[1] == 0x01E6F450u && mem.fifo[65] == 0xA500003Fu,
        ua, 0u);

    // (13b) Early flush_pend latched while r3d_frame_busy==1; 10 words arrive, then busy drops
    //       mid-DMA so ST_FIFO_PARSE sees fifo_wr_ptr==10 < pkt_words==66. Must preserve pointers.
    t->rst = 1; t->step15 = 1; tick(t); t->rst = 0;
    t->r3d_frame_busy = 1;
    t->cmd_flush_pulse = 1; tick(t, &mem); t->cmd_flush_pulse = 0;
    bool ok_b = fifo_push(0x0000020Cu) && fifo_push(0x01E6F450u);
    for (int i = 0; i < 8; ++i) ok_b = ok_b && fifo_push(0xB6000000u | uint32_t(i));
    t->r3d_frame_busy = 0;
    bool early_b = wait_txup_start(24, ua, usf, ude);
    // Push remaining 56 payload words and flush again.
    for (int i = 8; i < 64; ++i) ok_b = ok_b && fifo_push(0xB6000000u | uint32_t(i));
    t->cmd_flush_pulse = 1; tick(t, &mem); t->cmd_flush_pulse = 0;
    bool launch_b = wait_txup_start(32, ua, usf, ude);
    t->txup_done = 1; tick(t, &mem); t->txup_done = 0;
    for (int i = 0; i < 12; ++i) tick(t, &mem);
    // Verify clean FIFO reset after completion: push a fresh 66-word packet at offset 0.
    bool ok_b2 = fifo_push(0x0000020Cu) && fifo_push(0x01E6F450u);
    for (int i = 0; i < 64; ++i) ok_b2 = ok_b2 && fifo_push(0xC7000000u | uint32_t(i));
    t->cmd_flush_pulse = 1; tick(t, &mem); t->cmd_flush_pulse = 0;
    uint32_t ua2 = 99; bool usf2 = false, ude2 = false;
    bool launch_b2 = wait_txup_start(32, ua2, usf2, ude2);
    t->txup_done = 1; tick(t, &mem); t->txup_done = 0;
    chk("fifo_preserve_partial_pkt_mid_dma",
        ok_b && !early_b && launch_b && usf && !ude && ua == 0u &&
            ok_b2 && launch_b2 && usf2 && !ude2 && ua2 == 0u &&
            mem.fifo[65] == 0xC700003Fu,
        ua2, 0u);

    // 14. Async 0x9000_0000 VROM texture port queue without cmd_flush_pulse:
    //     (14a) 160 3-word Step 1.5 descriptors (480 writes, exceeding old 64-entry
    //           depth) drain in exact FIFO order on tg_vbl alone.
    t->rst = 1; t->step15 = 1; tick(t); t->rst = 0;
    t->r3d_frame_busy = 0;
    t->txup_busy = 0;
    t->txup_done = 0;
    bool ok_14a = true;
    for (uint32_t i = 0; i < 160; ++i) {
        if (t->tex_port_full) ok_14a = false;
        t->tex_port_we = 1; t->tex_port_wdata = 0x00100000u + i; tick(t, &mem);
        if (t->tex_port_full) ok_14a = false;
        t->tex_port_we = 1; t->tex_port_wdata = 0x01000000u + i; tick(t, &mem);
        if (t->tex_port_full) ok_14a = false;
        t->tex_port_we = 1; t->tex_port_wdata = i; tick(t, &mem);
    }
    t->tex_port_we = 0;
    t->tg_vbl = 1; tick(t, &mem); t->tg_vbl = 0;
    uint32_t got_14a = 0;
    bool order_14a = true;
    pend_done = false;
    for (int i = 0; i < 1600 && got_14a < 160; ++i) {
        t->txup_done = pend_done ? 1 : 0;
        pend_done = false;
        tick(t, &mem);
        if (t->txup_start) {
            if (!t->txup_direct_en || t->txup_src_fifo ||
                t->txup_vrom_addr != (0x00100000u + got_14a) ||
                t->txup_direct_hdr != (0x01000000u + got_14a)) {
                order_14a = false;
            }
            got_14a++;
            pend_done = true;
        }
    }
    t->txup_done = 0;
    chk("vbl_autodrain_160_step15_desc", ok_14a && order_14a && got_14a == 160, got_14a, 160);

    //     (14b) 600 3-word Step 1.5 descriptors (> 512 capacity) streamed with
    //           cmd_flush_pulse=0 and tg_vbl=0 auto-drain when full without deadlock,
    //           then drain the remaining tail on a single tg_vbl pulse.
    t->rst = 1; t->step15 = 1; tick(t); t->rst = 0;
    t->r3d_frame_busy = 0;
    t->txup_busy = 0;
    t->txup_done = 0;
    uint32_t got_14b = 0;
    bool order_14b = true;
    bool saw_full_14b = false;
    bool ok_14b = true;
    pend_done = false;
    auto step_14b = [&](bool we, uint32_t wdata) {
        t->tex_port_we = we ? 1 : 0;
        t->tex_port_wdata = wdata;
        t->txup_done = pend_done ? 1 : 0;
        pend_done = false;
        tick(t, &mem);
        if (t->txup_start) {
            if (!t->txup_direct_en || t->txup_src_fifo ||
                t->txup_vrom_addr != (0x00200000u + got_14b) ||
                t->txup_direct_hdr != (0x02000000u + got_14b)) {
                order_14b = false;
            }
            got_14b++;
            pend_done = true;
        }
    };
    for (uint32_t i = 0; i < 600 && ok_14b; ++i) {
        const uint32_t words[3] = {0x00200000u + i, 0x02000000u + i, i};
        for (int w = 0; w < 3; ++w) {
            int wait = 0;
            while (t->tex_port_full) {
                saw_full_14b = true;
                step_14b(false, 0);
                if (++wait > 64) { ok_14b = false; break; }
            }
            if (!ok_14b) break;
            step_14b(true, words[w]);
        }
    }
    t->tex_port_we = 0;
    t->tg_vbl = 1; step_14b(false, 0); t->tg_vbl = 0;
    for (int i = 0; i < 6000 && got_14b < 600; ++i) {
        step_14b(false, 0);
    }
    t->txup_done = 0;
    chk("full_autodrain_600_step15_desc", ok_14b && saw_full_14b && order_14b && got_14b == 600,
        got_14b, 600);

    // 15. srally2 1-word-short CPU texture FIFO packets (rawlen % 8 == 4 -> floor(rawlen/8)
    //     words written, so pkt_words == avail_words + 1):
    //     (15a) Two consecutive 65-word packets claiming pkt_words=66 (rawlen=0x0000020C)
    //           flush cleanly and reset pointers to 0 (second packet also across
    //           tg_ping_pong_flip + tg_vbl).
    t->rst = 1; t->step15 = 1; tick(t); t->rst = 0;
    t->r3d_frame_busy = 0;
    t->txup_busy = 0;
    t->txup_done = 0;
    bool ok_15a1 = fifo_push(0x0000020Cu) && fifo_push(0x01E6F450u);
    for (int i = 0; i < 63; ++i) ok_15a1 = ok_15a1 && fifo_push(0xD1000000u | uint32_t(i));
    t->cmd_flush_pulse = 1; tick(t, &mem); t->cmd_flush_pulse = 0;
    uint32_t ua_15a1 = 99; bool usf_15a1 = false, ude_15a1 = true;
    bool launch_15a1 = wait_txup_start(32, ua_15a1, usf_15a1, ude_15a1);
    t->txup_done = 1; tick(t, &mem); t->txup_done = 0;
    for (int i = 0; i < 12; ++i) tick(t, &mem);
    // Second consecutive short packet flushed after tg_ping_pong_flip and released by tg_vbl.
    t->tg_ping_pong_flip = 1; tick(t, &mem); t->tg_ping_pong_flip = 0;
    bool ok_15a2 = fifo_push(0x0000020Cu) && fifo_push(0x01E6F450u);
    for (int i = 0; i < 63; ++i) ok_15a2 = ok_15a2 && fifo_push(0xD2000000u | uint32_t(i));
    t->cmd_flush_pulse = 1; tick(t, &mem); t->cmd_flush_pulse = 0;
    t->tg_vbl = 1; tick(t, &mem); t->tg_vbl = 0;
    uint32_t ua_15a2 = 99; bool usf_15a2 = false, ude_15a2 = true;
    bool launch_15a2 = wait_txup_start(32, ua_15a2, usf_15a2, ude_15a2);
    t->txup_done = 1; tick(t, &mem); t->txup_done = 0;
    for (int i = 0; i < 12; ++i) tick(t, &mem);
    chk("fifo_srally2_short_pkt_flush_and_reset",
        ok_15a1 && launch_15a1 && usf_15a1 && !ude_15a1 && ua_15a1 == 0u &&
            ok_15a2 && launch_15a2 && usf_15a2 && !ude_15a2 && ua_15a2 == 0u &&
            mem.fifo[64] == 0xD200003Eu,
        ua_15a2, 0u);

    //     (15b) In-flight DMA passing through pkt_words - 1 after an earlier flush:
    //           tex_fifo_ack clears fifo_flushed_after_wr, so dropping r3d_frame_busy
    //           at word 65 of 66 must NOT launch prematurely. Pushing word 66 + flush
    //           must launch cleanly at offset 0.
    t->rst = 1; t->step15 = 1; tick(t); t->rst = 0;
    t->r3d_frame_busy = 1;
    t->cmd_flush_pulse = 1; tick(t, &mem); t->cmd_flush_pulse = 0;
    bool ok_15b = fifo_push(0x0000020Cu) && fifo_push(0x01E6F450u);
    for (int i = 0; i < 63; ++i) ok_15b = ok_15b && fifo_push(0xE3000000u | uint32_t(i));
    t->r3d_frame_busy = 0;
    uint32_t ua_15b = 99; bool usf_15b = false, ude_15b = true;
    bool early_15b = wait_txup_start(24, ua_15b, usf_15b, ude_15b);
    ok_15b = ok_15b && fifo_push(0xE300003Fu);
    t->cmd_flush_pulse = 1; tick(t, &mem); t->cmd_flush_pulse = 0;
    bool launch_15b = wait_txup_start(32, ua_15b, usf_15b, ude_15b);
    t->txup_done = 1; tick(t, &mem); t->txup_done = 0;
    chk("fifo_preserve_65_of_66_inflight_dma",
        ok_15b && !early_15b && launch_15b && usf_15b && !ude_15b && ua_15b == 0u &&
            mem.fifo[65] == 0xE300003Fu,
        ua_15b, 0u);

    // 16. Ski Champ trailing 1..2 pad words after command-port flush (0x8800_0000):
    //     (16a) A valid 66-word packet (rawlen=0x0000020C) followed by 1 trailing pad
    //           word and cmd_flush_pulse must upload packet 1 and reset pointers to 0,
    //           so the next packet launches at offset 0 (not shifted by +1 word).
    t->rst = 1; t->step15 = 1; tick(t); t->rst = 0;
    t->r3d_frame_busy = 0;
    t->txup_busy = 0;
    t->txup_done = 0;
    bool ok_16a1 = fifo_push(0x0000020Cu) && fifo_push(0x00F6F060u);
    for (int i = 0; i < 64; ++i) ok_16a1 = ok_16a1 && fifo_push(0xA1000000u | uint32_t(i));
    ok_16a1 = ok_16a1 && fifo_push(0xDEADBEEFu); // 1 trailing pad word
    t->cmd_flush_pulse = 1; tick(t, &mem); t->cmd_flush_pulse = 0;
    uint32_t ua_16a1 = 99; bool usf_16a1 = false, ude_16a1 = true;
    bool launch_16a1 = wait_txup_start(32, ua_16a1, usf_16a1, ude_16a1);
    t->txup_done = 1; tick(t, &mem); t->txup_done = 0;
    for (int i = 0; i < 12; ++i) tick(t, &mem);
    // Second packet must launch at offset 0 with its own header at mem.fifo[0..1].
    bool ok_16a2 = fifo_push(0x0000020Cu) && fifo_push(0x00F6F068u);
    for (int i = 0; i < 64; ++i) ok_16a2 = ok_16a2 && fifo_push(0xA2000000u | uint32_t(i));
    t->cmd_flush_pulse = 1; tick(t, &mem); t->cmd_flush_pulse = 0;
    uint32_t ua_16a2 = 99; bool usf_16a2 = false, ude_16a2 = true;
    bool launch_16a2 = wait_txup_start(32, ua_16a2, usf_16a2, ude_16a2);
    t->txup_done = 1; tick(t, &mem); t->txup_done = 0;
    for (int i = 0; i < 12; ++i) tick(t, &mem);
    chk("fifo_skichamp_discard_1word_tail_after_flush",
        ok_16a1 && launch_16a1 && usf_16a1 && !ude_16a1 && ua_16a1 == 0u &&
            ok_16a2 && launch_16a2 && usf_16a2 && !ude_16a2 && ua_16a2 == 0u &&
            mem.fifo[0] == 0x0000020Cu && mem.fifo[1] == 0x00F6F068u,
        ua_16a2, 0u);

    //     (16b) 2 in-flight header words without cmd_flush_pulse must still be preserved
    //           across a VBlank-triggered flush_pend so the full packet launches cleanly at 0.
    t->rst = 1; t->step15 = 1; tick(t); t->rst = 0;
    t->r3d_frame_busy = 0;
    t->txup_busy = 0;
    t->txup_done = 0;
    bool ok_16b = fifo_push(0x0000020Cu) && fifo_push(0x00F6F070u);
    t->tg_vbl = 1; tick(t, &mem); t->tg_vbl = 0;
    for (int i = 0; i < 12; ++i) tick(t, &mem);
    for (int i = 0; i < 64; ++i) ok_16b = ok_16b && fifo_push(0xB3000000u | uint32_t(i));
    t->cmd_flush_pulse = 1; tick(t, &mem); t->cmd_flush_pulse = 0;
    uint32_t ua_16b = 99; bool usf_16b = false, ude_16b = true;
    bool launch_16b = wait_txup_start(32, ua_16b, usf_16b, ude_16b);
    t->txup_done = 1; tick(t, &mem); t->txup_done = 0;
    chk("fifo_preserve_2word_inflight_without_flush",
        ok_16b && launch_16b && usf_16b && !ude_16b && ua_16b == 0u &&
            mem.fifo[0] == 0x0000020Cu && mem.fifo[1] == 0x00F6F070u && mem.fifo[65] == 0xB300003Fu,
        ua_16b, 0u);

    delete t;
    std::printf("%s: tb_r3d_host (%d failures)\n", fails ? "FAIL" : "PASS", fails);
    return fails ? 1 : 0;
}
