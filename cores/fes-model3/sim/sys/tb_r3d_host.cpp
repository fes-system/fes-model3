// SPDX-License-Identifier: GPL-3.0-or-later
// Focused regression test for m3_r3d_host ping_pong flip synchronization:
//   - ping_pong (stat_rdata bit 25 at stat_addr=0) MUST NOT flip asynchronously
//     mid-frame when r3d_frame_busy drops after a missed tg_ping_pong_flip.
//   - ping_pong flips strictly on tg_ping_pong_flip when Real3D is idle.

#include "Vm3_r3d_host.h"
#include "verilated.h"

#include <cstdint>
#include <cstdio>

static void tick(Vm3_r3d_host* t) {
    t->clk = 0; t->eval();
    t->clk = 1; t->eval();
}

static uint32_t pp_bit(Vm3_r3d_host* t) {
    t->stat_addr = 0;
    t->eval();
    return (t->stat_rdata >> 25) & 1u;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    auto* t = new Vm3_r3d_host;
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
        std::printf("  %-34s %s (got=%u, exp=%u)\n", name, ok ? "PASS" : "FAIL", got, exp);
        if (!ok) fails++;
    };

    uint32_t pp0 = pp_bit(t);
    chk("initial_pp_0", pp0 == 0, pp0, 0);

    // 1. tg_ping_pong_flip while Real3D busy -> MUST NOT flip during flip or when busy drops later.
    t->r3d_frame_busy = 1;
    t->tg_ping_pong_flip = 1;
    tick(t);
    t->tg_ping_pong_flip = 0;
    chk("no_flip_while_busy", pp_bit(t) == 0, pp_bit(t), 0);

    // Drop busy mid-frame (no tg_ping_pong_flip) -> MUST stay 0!
    t->r3d_frame_busy = 0;
    for (int i = 0; i < 16; i++) tick(t);
    chk("no_async_flip_after_busy_drop", pp_bit(t) == 0, pp_bit(t), 0);

    // 2. Next tg_ping_pong_flip while idle -> MUST flip 0 -> 1.
    t->tg_ping_pong_flip = 1;
    tick(t);
    t->tg_ping_pong_flip = 0;
    chk("flip_on_pp_line_when_idle_0_1", pp_bit(t) == 1, pp_bit(t), 1);

    // 3. Another tg_ping_pong_flip while idle -> MUST flip 1 -> 0.
    t->tg_ping_pong_flip = 1;
    tick(t);
    t->tg_ping_pong_flip = 0;
    chk("flip_on_pp_line_when_idle_1_0", pp_bit(t) == 0, pp_bit(t), 0);

    delete t;
    std::printf("%s: tb_r3d_host (%d failures)\n", fails ? "FAIL" : "PASS", fails);
    return fails ? 1 : 0;
}
