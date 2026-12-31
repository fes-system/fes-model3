// SPDX-License-Identifier: GPL-3.0-or-later
// Focused Verilator test for m3_io_5649 simulated Ski Champ drive board (cfg_ski=1).
#include "Vm3_io_5649.h"
#include "verilated.h"

#include <cstdint>
#include <cstdio>

static void tick(Vm3_io_5649* t) {
    t->clk = 0; t->eval();
    t->clk = 1; t->eval();
}

static uint8_t io_rd(Vm3_io_5649* t, uint8_t addr) {
    t->reg_req = 1; t->reg_we = 0; t->reg_addr = addr; t->eval();
    uint8_t v = t->reg_rdata;
    tick(t);
    t->reg_req = 0; t->eval();
    return v;
}

static void io_wr(Vm3_io_5649* t, uint8_t addr, uint8_t val) {
    t->reg_req = 1; t->reg_we = 1; t->reg_addr = addr; t->reg_wdata = val;
    tick(t);
    t->reg_req = 0; t->reg_we = 0; t->eval();
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    auto* t = new Vm3_io_5649;
    t->clk = 0; t->rst = 1; t->cfg_ski = 0;
    t->reg_req = 0; t->reg_we = 0; t->reg_addr = 0; t->reg_wdata = 0;
    t->in_sys_b0 = 0xFF; t->in_sys_b1 = 0xFF; t->in_p1 = 0xFF; t->in_p2 = 0xA5; t->in_dsw = 0x7F;
    t->in_adc = 0x8080808080808080ULL;
    t->eep_host_en = 0; t->eep_host_we = 0; t->eep_host_addr = 0; t->eep_host_wdata = 0;
    for (int i = 0; i < 4; ++i) tick(t);
    t->rst = 0; tick(t);

    int fails = 0, checks = 0;
    auto chk = [&](const char* name, bool ok, uint8_t got, uint8_t want) {
        checks++;
        if (!ok) { std::printf("  FAIL %-30s got=0x%02X want=0x%02X\n", name, got, want); fails++; }
        else       { std::printf("  PASS %-30s (0x%02X)\n", name, got); }
    };

    // cfg_ski=0 passes in_p2 straight through
    uint8_t v = io_rd(t, 3);
    chk("ski_off_passthrough", v == 0xA5, v, 0xA5);

    // Enable cfg_ski=1 (SKI_FRAME_CLKS=4 in Makefile)
    t->cfg_ski = 1;
    tick(t);
    v = io_rd(t, 3); chk("ski_init_f0_CF", v == 0xCF, v, 0xCF);
    // Advance 5 frames (20 clocks; io_rd consumed 1)
    for (int i = 0; i < 19; ++i) tick(t);
    v = io_rd(t, 3); chk("ski_init_f5_CE", v == 0xCE, v, 0xCE);
    for (int i = 0; i < 19; ++i) tick(t);
    v = io_rd(t, 3); chk("ski_init_f10_CD", v == 0xCD, v, 0xCD);
    for (int i = 0; i < 19; ++i) tick(t);
    v = io_rd(t, 3); chk("ski_init_f15_CC", v == 0xCC, v, 0xCC);
    for (int i = 0; i < 30; ++i) tick(t);
    // First read after >=20 frames must return 0x80 once, even after extra frames
    v = io_rd(t, 3); chk("ski_init_f20_80", v == 0x80, v, 0x80);

    // Initialized mode: mode 0 increments status flags each read
    v = io_rd(t, 3); chk("ski_mode0_inc_0", v == 0x00, v, 0x00);
    v = io_rd(t, 3); chk("ski_mode0_inc_1", v == 0x01, v, 0x01);
    v = io_rd(t, 3); chk("ski_mode0_inc_2", v == 0x02, v, 0x02);

    // Mode 1 returns DIP 0xCF; mode 4 returns 0xFF
    io_wr(t, 4, 0xD1);
    v = io_rd(t, 3); chk("ski_mode1_CF", v == 0xCF, v, 0xCF);
    io_wr(t, 4, 0xD4);
    v = io_rd(t, 3); chk("ski_mode4_FF", v == 0xFF, v, 0xFF);
    io_wr(t, 4, 0xD0);
    v = io_rd(t, 3); chk("ski_mode0_resume_3", v == 0x03, v, 0x03);

    // Disabling cfg_ski restores in_p2 and resets ski state
    t->cfg_ski = 0;
    tick(t);
    v = io_rd(t, 3); chk("ski_off_restores_p2", v == 0xA5, v, 0xA5);

    delete t;
    std::printf("%s: m3_io_5649 ski (%d/%d checks, %d failures)\n",
                fails ? "FAIL" : "PASS", checks - fails, checks, fails);
    return fails ? 1 : 0;
}
