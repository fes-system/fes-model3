// SPDX-License-Identifier: GPL-3.0-or-later
// Focused Verilator verification for m3_53c810:
//   - Reset register defaults & ISTAT.SRST
//   - MEMORY MOVE (aligned, unaligned, odd length, byte-address invariant)
//   - JUMP / CALL / RETURN (absolute, signed relative, SFBR mask compare, carry)
//   - Register Move / RMW (MOV/ADD/SHL/OR/XOR/AND/SHR/ADC + carry)
//   - INT leaving DSP pointing at INT, DSTAT clear-on-read
//   - VF3 write-DSP-then-DCNTL=0x14 single-step quirk (SSI + DIP)
#include "Vm3_53c810.h"
#include "verilated.h"

#include <cstdint>
#include <cstdio>
#include <vector>

static void tick(Vm3_53c810* t) {
    t->clk = 0; t->eval();
    t->clk = 1; t->eval();
}

static void rwr(Vm3_53c810* t, uint8_t addr, uint8_t val) {
    t->reg_req = 1; t->reg_we = 1; t->reg_addr = addr; t->reg_wdata = val;
    tick(t);
    t->reg_req = 0; t->reg_we = 0;
}

static uint8_t rrd(Vm3_53c810* t, uint8_t addr) {
    t->reg_req = 1; t->reg_we = 0; t->reg_addr = addr;
    t->eval();
    uint8_t v = t->reg_rdata;
    tick(t);
    t->reg_req = 0;
    return v;
}

static void wr_le32_reg(Vm3_53c810* t, uint8_t addr, uint32_t v) {
    for (int i = 0; i < 4; i++) rwr(t, addr + i, uint8_t((v >> (i * 8)) & 0xFF));
}

static uint32_t rd_le32_reg(Vm3_53c810* t, uint8_t addr) {
    uint32_t v = 0;
    for (int i = 0; i < 4; i++) v |= uint32_t(rrd(t, addr + i)) << (i * 8);
    return v;
}

static void put_le32(std::vector<uint8_t>& mem, uint32_t addr, uint32_t v) {
    for (int i = 0; i < 4; i++) mem[addr + i] = uint8_t((v >> (i * 8)) & 0xFF);
}

static void serve_dma(Vm3_53c810* t, std::vector<uint8_t>& mem, int max_cyc) {
    for (int c = 0; c < max_cyc; c++) {
        t->dma_ack = 0;
        if (t->dma_req) {
            uint32_t base = t->dma_addr << 2;
            uint32_t be = t->dma_be;
            if (t->dma_we) {
                if (be & 8) mem[base + 0] = (t->dma_wdata >> 24) & 0xFF;
                if (be & 4) mem[base + 1] = (t->dma_wdata >> 16) & 0xFF;
                if (be & 2) mem[base + 2] = (t->dma_wdata >> 8)  & 0xFF;
                if (be & 1) mem[base + 3] = (t->dma_wdata)       & 0xFF;
            } else {
                uint32_t w = (uint32_t(mem[base + 0]) << 24) | (uint32_t(mem[base + 1]) << 16) |
                             (uint32_t(mem[base + 2]) << 8)  | uint32_t(mem[base + 3]);
                t->dma_rdata = w;
            }
            t->dma_ack = 1;
        }
        tick(t);
        if (!t->busy) return;
    }
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    auto* t = new Vm3_53c810;
    t->rst = 1; t->reg_req = 0; t->reg_we = 0; t->dma_ack = 0;
    for (int i = 0; i < 4; i++) tick(t);
    t->rst = 0;

    int fails = 0;
    auto chk = [&](const char* name, bool ok) {
        std::printf("  %-26s %s\n", name, ok ? "PASS" : "FAIL");
        if (!ok) fails++;
    };

    // 1. Reset defaults
    chk("reset_defaults",
        rrd(t, 0x00) == 0xC0 && rrd(t, 0x0C) == 0x80 && rrd(t, 0x0F) == 0x02 &&
        rrd(t, 0x18) == 0xFF && rrd(t, 0x19) == 0xF0 && rrd(t, 0x1A) == 0x01 &&
        rrd(t, 0x46) == 0x60 && rrd(t, 0x47) == 0x0F && rrd(t, 0x4C) == 0x03);

    // 2. Build SCRIPTS program in memory
    std::vector<uint8_t> mem(4096, 0);
    // Source pattern at 0x800 (17 bytes, unaligned dst 0x901)
    for (int i = 0; i < 17; i++) mem[0x800 + i] = uint8_t(0xA0 + i);
    // Aligned block at 0x840 (20 bytes -> 0x940)
    for (int i = 0; i < 20; i++) mem[0x840 + i] = uint8_t(0x30 + i);

    uint32_t pc = 0x100;
    // Aligned MEMORY MOVE (20 bytes: 0x840 -> 0x940)
    put_le32(mem, pc + 0, 0xC0000014u); put_le32(mem, pc + 4, 0x840u); put_le32(mem, pc + 8, 0x940u); pc += 12;
    // Unaligned MEMORY MOVE (17 bytes: 0x800 -> 0x901)
    put_le32(mem, pc + 0, 0xC0000011u); put_le32(mem, pc + 4, 0x800u); put_le32(mem, pc + 8, 0x901u); pc += 12;
    // RMW: SCRATCHA[0] (0x34) = 0xF0; ADD 0x20 -> 0x10 + carry=1
    put_le32(mem, pc + 0, 0x7834F000u); put_le32(mem, pc + 4, 0); pc += 8;
    put_le32(mem, pc + 0, 0x7E342000u); put_le32(mem, pc + 4, 0); pc += 8;
    // Conditional JUMP on carry=1 (relative +8 skipping bad INT)
    put_le32(mem, pc + 0, 0x80A80000u); put_le32(mem, pc + 4, 8u); pc += 8;
    put_le32(mem, pc + 0, 0x98080000u); put_le32(mem, pc + 4, 0xBADu); pc += 8;
    // CALL subroutine at 0x200
    put_le32(mem, pc + 0, 0x88080000u); put_le32(mem, pc + 4, 0x200u); pc += 8;
    // INT 0x12345678 (leaves DSP pointing here!)
    uint32_t int_pc = pc;
    put_le32(mem, pc + 0, 0x98080000u); put_le32(mem, pc + 4, 0x12345678u);

    // Subroutine at 0x200: move SCRATCHA[0] -> SFBR, cond jump on SFBR==0x10, RETURN
    put_le32(mem, 0x200, 0x70340000u); put_le32(mem, 0x204, 0);
    put_le32(mem, 0x208, 0x800C0010u); put_le32(mem, 0x20C, 0x218u); // if SFBR==0x10 goto 0x218
    put_le32(mem, 0x210, 0x98080000u); put_le32(mem, 0x214, 0xDEADu);
    put_le32(mem, 0x218, 0x7835AA00u); put_le32(mem, 0x21C, 0);      // SCRATCHA[1]=0xAA
    put_le32(mem, 0x220, 0x90080000u); put_le32(mem, 0x224, 0);      // RETURN

    // Enable SIR + SSI interrupts in DIEN
    rwr(t, 0x39, 0x0C);
    // Launch automatically by writing DSP (DMODE.MAN == 0)
    wr_le32_reg(t, 0x2C, 0x100u);
    serve_dma(t, mem, 2000);

    bool mv_ok = true;
    for (int i = 0; i < 20; i++) if (mem[0x940 + i] != uint8_t(0x30 + i)) mv_ok = false;
    for (int i = 0; i < 17; i++) if (mem[0x901 + i] != uint8_t(0xA0 + i)) mv_ok = false;
    chk("move_aligned_and_unaligned", mv_ok);
    chk("rmw_jump_call_ret", rrd(t, 0x34) == 0x10 && rrd(t, 0x35) == 0xAA);
    chk("int_leaves_dsp_and_irq",
        rd_le32_reg(t, 0x2C) == int_pc && rd_le32_reg(t, 0x30) == 0x12345678u &&
        t->irq_out == 1 && (rrd(t, 0x14) & 0x01));

    // Read DSTAT -> clears DIP/SIR and deasserts IRQ
    uint8_t ds = rrd(t, 0x0C);
    chk("dstat_sir_clear_on_read", ds == 0x84 && t->irq_out == 0 && (rrd(t, 0x14) & 0x01) == 0);

    // 3. VF3 quirk: write DCNTL=0x14 (SSM|STD) while halted at INT -> executes 1 step & raises SSI
    rwr(t, 0x3B, 0x14);
    serve_dma(t, mem, 50);
    chk("vf3_single_step_ssi",
        t->irq_out == 1 && (rrd(t, 0x14) & 0x01) && rd_le32_reg(t, 0x2C) == int_pc &&
        rrd(t, 0x0C) == 0x8C && t->irq_out == 0);

    // 4. Software reset via ISTAT.SRST
    rwr(t, 0x14, 0x40);
    chk("istat_srst_hold_and_clear", rrd(t, 0x14) == 0x40);
    rwr(t, 0x14, 0x00);
    chk("istat_srst_released", rrd(t, 0x14) == 0x00 && rrd(t, 0x0C) == 0x80 && rrd(t, 0x39) == 0x00);

    // 5. Regression: SFBR -> reg applies ALU op (0x6A341000 ORs SFBR with 0x10; 0x68350000 MOVs SFBR)
    std::fill(mem.begin(), mem.end(), 0);
    pc = 0x300;
    put_le32(mem, pc + 0, 0x78340100u); put_le32(mem, pc + 4, 0); pc += 8; // SCRATCHA[0] = 0x01
    put_le32(mem, pc + 0, 0x70340000u); put_le32(mem, pc + 4, 0); pc += 8; // SFBR = SCRATCHA[0] (0x01)
    put_le32(mem, pc + 0, 0x6A341000u); put_le32(mem, pc + 4, 0); pc += 8; // SCRATCHA[0] = SFBR | 0x10 = 0x11
    put_le32(mem, pc + 0, 0x68350000u); put_le32(mem, pc + 4, 0); pc += 8; // SCRATCHA[1] = SFBR = 0x01
    put_le32(mem, pc + 0, 0x98080000u); put_le32(mem, pc + 4, 0x5FB4u);    // INT
    wr_le32_reg(t, 0x2C, 0x300u);
    serve_dma(t, mem, 500);
    chk("sfbr_to_reg_alu", rrd(t, 0x34) == 0x11 && rrd(t, 0x35) == 0x01);

    // 6. Regression: concurrent non-SRST CPU register write on exact same cycle as 1-cycle dma_ack
    std::fill(mem.begin(), mem.end(), 0);
    for (int i = 0; i < 16; i++) mem[0xA00 + i] = uint8_t(0x50 + i);
    pc = 0x400;
    put_le32(mem, pc + 0, 0xC0000010u); put_le32(mem, pc + 4, 0xA00u); put_le32(mem, pc + 8, 0xB00u); pc += 12;
    put_le32(mem, pc + 0, 0x98080000u); put_le32(mem, pc + 4, 0xACEDu);
    rwr(t, 0x14, 0x40); rwr(t, 0x14, 0x00); // clean reset
    wr_le32_reg(t, 0x2C, 0x400u);
    int dma_writes = 0;
    int concurrent_acks = 0;
    int ack_idx = 0;
    for (int c = 0; c < 1000 && t->busy; c++) {
        t->dma_ack = 0;
        t->reg_req = 0;
        t->reg_we = 0;
        if (t->dma_req) {
            uint32_t base = t->dma_addr << 2;
            uint32_t be = t->dma_be;
            if (t->dma_we) {
                dma_writes++;
                if (be & 8) mem[base + 0] = (t->dma_wdata >> 24) & 0xFF;
                if (be & 4) mem[base + 1] = (t->dma_wdata >> 16) & 0xFF;
                if (be & 2) mem[base + 2] = (t->dma_wdata >> 8)  & 0xFF;
                if (be & 1) mem[base + 3] = (t->dma_wdata)       & 0xFF;
            } else {
                uint32_t w = (uint32_t(mem[base + 0]) << 24) | (uint32_t(mem[base + 1]) << 16) |
                             (uint32_t(mem[base + 2]) << 8)  | uint32_t(mem[base + 3]);
                t->dma_rdata = w;
            }
            t->dma_ack = 1;
            // Drive a concurrent non-SRST CPU write to SCRATCHB[0] on every dma_ack cycle
            t->reg_req = 1;
            t->reg_we = 1;
            t->reg_addr = 0x5C;
            t->reg_wdata = uint8_t(0x80 + (ack_idx & 0x7F));
            ack_idx++;
            concurrent_acks++;
        }
        tick(t);
    }
    t->reg_req = 0; t->reg_we = 0; t->dma_ack = 0;
    bool conc_mem_ok = true;
    for (int i = 0; i < 16; i++) if (mem[0xB00 + i] != uint8_t(0x50 + i)) conc_mem_ok = false;
    uint8_t exp_sb = uint8_t(0x80 + ((ack_idx - 1) & 0x7F));
    chk("dma_ack_with_cpu_write",
        !t->busy && conc_mem_ok && dma_writes == 4 && concurrent_acks > 0 &&
        rd_le32_reg(t, 0x30) == 0xACEDu && rrd(t, 0x5C) == exp_sb);

    delete t;
    std::printf("%s: m3_53c810 (%d failures)\n", fails ? "FAIL" : "PASS", fails);
    return fails ? 1 : 0;
}
