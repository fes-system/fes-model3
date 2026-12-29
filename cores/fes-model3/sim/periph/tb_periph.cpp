// SPDX-License-Identifier: GPL-3.0-or-later
// Focused Verilator verification for m3_mpc105, m3_jtag, m3_io_5649 (+ 93C46),
// m3_rtc_72421, m3_usart_8251, and m3_sys_regs via m3_periph_top.
#include "Vm3_periph_top.h"
#include "verilated.h"

#include <cstdint>
#include <cstdio>
#include <vector>

static void tick(Vm3_periph_top* t) {
    t->clk = 0; t->eval();
    t->clk = 1; t->eval();
}

static uint32_t pci_read(Vm3_periph_top* t, int dev, int reg) {
    t->pci_addr_we = 1;
    t->pci_addr_wdata = 0x80000000u | (uint32_t(dev) << 11) | (uint32_t(reg) & 0xFCu);
    tick(t);
    t->pci_addr_we = 0;
    t->pci_data_req = 1; t->pci_data_we = 0; t->pci_data_be = 0xF;
    for (int i = 0; i < 6; i++) {
        tick(t);
        if (t->pci_data_ack) {
            uint32_t v = t->pci_data_rdata;
            t->pci_data_req = 0;
            return v;
        }
    }
    t->pci_data_req = 0;
    return 0xDEADDEADu;
}

static void pci_write(Vm3_periph_top* t, int dev, int reg, uint32_t val, uint8_t be = 0xF) {
    t->pci_addr_we = 1;
    t->pci_addr_wdata = 0x80000000u | (uint32_t(dev) << 11) | (uint32_t(reg) & 0xFCu);
    tick(t);
    t->pci_addr_we = 0;
    t->pci_data_req = 1; t->pci_data_we = 1; t->pci_data_be = be; t->pci_data_wdata = val;
    for (int i = 0; i < 6; i++) {
        tick(t);
        if (t->pci_data_ack) break;
    }
    t->pci_data_req = 0; t->pci_data_we = 0;
}

static void sys_wr(Vm3_periph_top* t, int idx, uint8_t v) {
    t->sys_reg_req = 1; t->sys_reg_we = 1; t->sys_reg_addr = idx; t->sys_reg_wdata = v;
    tick(t);
    t->sys_reg_req = 0; t->sys_reg_we = 0;
}
static uint8_t sys_rd(Vm3_periph_top* t, int idx) {
    t->sys_reg_req = 1; t->sys_reg_we = 0; t->sys_reg_addr = idx;
    t->eval();
    return t->sys_reg_rdata;
}

static int jtag_clk(Vm3_periph_top* t, int tms, int tdi) {
    uint8_t base = 0x80u | (tms ? 0x04u : 0u) | (tdi ? 0x20u : 0u);
    sys_wr(t, 3, base);          // TCK=0 (falling edge updates TDO)
    int tdo = (sys_rd(t, 4) >> 5) & 1;
    sys_wr(t, 3, base | 0x40u);  // TCK=1 (rising edge samples/shifts)
    sys_wr(t, 3, base);          // TCK=0
    return tdo;
}

static void io_wr(Vm3_periph_top* t, int idx, uint8_t v) {
    t->io_reg_req = 1; t->io_reg_we = 1; t->io_reg_addr = idx; t->io_reg_wdata = v;
    tick(t);
    t->io_reg_req = 0; t->io_reg_we = 0;
}
static uint8_t io_rd(Vm3_periph_top* t, int idx) {
    t->io_reg_req = 1; t->io_reg_we = 0; t->io_reg_addr = idx;
    t->eval();
    return t->io_reg_rdata;
}

static int eep_clk(Vm3_periph_top* t, int cs, int di) {
    uint8_t base = 0x01u /*bank 1*/ | (cs ? 0x40u : 0u) | (di ? 0x20u : 0u);
    io_wr(t, 0, base);
    io_wr(t, 0, base | 0x80u);
    tick(t); tick(t); // allow M20K registered read wait if triggered
    int do_bit = (io_rd(t, 1) >> 5) & 1;
    io_wr(t, 0, base);
    return do_bit;
}

static void eep_send_bits(Vm3_periph_top* t, uint32_t bits, int n) {
    for (int i = n - 1; i >= 0; i--) eep_clk(t, 1, (bits >> i) & 1);
}

static uint16_t eep_read_word(Vm3_periph_top* t, int addr) {
    eep_clk(t, 0, 0);
    eep_send_bits(t, (0x6u << 6) | (addr & 0x3F), 9); // 1 10 A5..A0
    uint16_t v = 0;
    for (int i = 0; i < 16; i++) v = uint16_t((v << 1) | eep_clk(t, 1, 0));
    eep_clk(t, 0, 0);
    return v;
}

static void usart_wr(Vm3_periph_top* t, int addr, uint8_t v) {
    t->usart_reg_req = 1; t->usart_reg_we = 1; t->usart_reg_addr = addr; t->usart_reg_wdata = v;
    tick(t);
    t->usart_reg_req = 0; t->usart_reg_we = 0;
}
static uint8_t usart_rd(Vm3_periph_top* t, int addr) {
    t->usart_reg_req = 1; t->usart_reg_we = 0; t->usart_reg_addr = addr;
    t->eval();
    return t->usart_reg_rdata;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    auto* t = new Vm3_periph_top;
    t->rst = 1;
    t->tg_reg_req = 0; t->tg_line_tick = 0; t->tg_line_start = 0; t->tg_vram_ack = 0; t->tg_pal_ack = 0; t->comp_re = 0;
    t->scsi_reg_req = 0; t->scsi_dma_ack = 0;
    t->pci_addr_we = 0; t->pci_data_req = 0; t->pci_dir_we = 0;
    t->io_reg_req = 0; t->eep_host_en = 0; t->eep_host_we = 0;
    t->in_sys_b0 = 0xFE; t->in_sys_b1 = 0xFF; t->in_p1 = 0xAA; t->in_p2 = 0x55; t->in_dsw = 0x7F;
    t->in_adc = 0x7766554433221100ULL;
    t->rtc_tick_1hz = 0; t->rtc_reg_we = 0;
    t->usart_reg_req = 0; t->midi_tx_ready = 1; t->midi_rx_valid = 0;
    t->sys_reg_req = 0;
    for (int i = 0; i < 4; i++) tick(t);
    t->rst = 0;

    int fails = 0;
    auto chk = [&](const char* name, bool ok) {
        std::printf("  %-26s %s\n", name, ok ? "PASS" : "FAIL");
        if (!ok) fails++;
    };

    // 1. MPC105 PCI Bridge
    bool pci_ids = (pci_read(t, 0, 0x00) == 0x00011057u) &&
                   (pci_read(t, 0, 0xA8) == 0x0010FF00u) &&
                   (pci_read(t, 13, 0x00) == 0x16C311DBu) &&
                   (pci_read(t, 14, 0x00) == 0x00011000u) &&
                   (pci_read(t, 16, 0x00) == 0xFFFFFFFFu);
    pci_write(t, 13, 0x10, 0x80000000u);
    pci_write(t, 14, 0x14, 0xC1000000u);
    pci_write(t, 0, 0x80, 0x12345678u, 0xF);
    t->pci_dir_we = 1; t->pci_dir_addr = 0x81; t->pci_dir_wdata = 0xAB; tick(t); t->pci_dir_we = 0;
    tick(t); tick(t); // allow direct write to commit
    chk("mpc105_pci_and_direct", pci_ids && t->r3d_bar0 == 0x80000000u && t->scsi_bar1 == 0xC1000000u &&
                                 pci_read(t, 0, 0x80) == 0x1234AB78u);

    // 2. Step 1.0 JTAG 10-device chain
    // Reset TAP (5x TMS=1), then goto ShiftDR (0, 1, 0, 0)
    for (int i = 0; i < 5; i++) jtag_clk(t, 1, 0);
    jtag_clk(t, 0, 0); jtag_clk(t, 1, 0); jtag_clk(t, 0, 0); jtag_clk(t, 0, 0);
    std::vector<int> dr(196, 0);
    for (int i = 0; i < 196; i++) dr[i] = jtag_clk(t, i == 195 ? 1 : 0, 0);
    auto extract32 = [&](int pos) {
        uint32_t v = 0;
        for (int b = 0; b < 32; b++) v |= uint32_t(dr[pos + b]) << b;
        return v;
    };
    // TDO order: 3DRAM3(1),3DRAM2(1),3DRAM1(1),Mars01(32),Mars00(32),3DRAM0(1),Earth0(32),Venus(32),Mercury(32),Jupiter(32)
    bool id_ok = extract32(3) == 0x116C6057u && extract32(35) == 0x116C6057u &&
                 extract32(68) == 0x216C5057u && extract32(100) == 0x116C4057u &&
                 extract32(132) == 0x216C3057u && extract32(164) == 0x116C7057u;
    chk("jtag_step1_idcodes", id_ok && t->block_culling == 0 && t->sun_clamp_en == 1);

    // 2b. Step 1.5 JTAG 10-device chain IDCODEs
    t->step15 = 1;
    for (int i = 0; i < 5; i++) jtag_clk(t, 1, 0);
    jtag_clk(t, 0, 0); jtag_clk(t, 1, 0); jtag_clk(t, 0, 0); jtag_clk(t, 0, 0);
    std::vector<int> dr15(196, 0);
    for (int i = 0; i < 196; i++) dr15[i] = jtag_clk(t, i == 195 ? 1 : 0, 0);
    auto extract32_15 = [&](int pos) {
        uint32_t v = 0;
        for (int b = 0; b < 32; b++) v |= uint32_t(dr15[pos + b]) << b;
        return v;
    };
    bool id15_ok = extract32_15(3) == 0x216C6057u && extract32_15(35) == 0x216C6057u &&
                   extract32_15(68) == 0x316C5057u && extract32_15(100) == 0x216C4057u &&
                   extract32_15(132) == 0x316C3057u && extract32_15(164) == 0x316C7057u;
    chk("jtag_step15_idcodes", id15_ok);
    t->step15 = 0;

    // Shift IR=0x08 (MODEWORD) into all 6 ASICs (46b: Jup5,Mer5,Ven5,Ear5,R0_4,M0_5,M1_5,R1_4,R2_4,R3_4)
    jtag_clk(t, 1, 0); jtag_clk(t, 0, 0); // UpdateDR -> RTI
    jtag_clk(t, 1, 0); jtag_clk(t, 1, 0); jtag_clk(t, 0, 0); jtag_clk(t, 0, 0); // ShiftIR
    uint64_t ir_pat = 0;
    int bitpos = 0;
    auto push_ir = [&](int w, uint32_t v) { for (int b = 0; b < w; b++) ir_pat |= uint64_t((v >> b) & 1) << (bitpos++); };
    push_ir(4, 0xF); push_ir(4, 0xF); push_ir(4, 0xF); push_ir(5, 8); push_ir(5, 8);
    push_ir(4, 0xF); push_ir(5, 8); push_ir(5, 8); push_ir(5, 8); push_ir(5, 8);
    // Shift MSB-first into TDI (device 0 enters first -> ends up at bitpos-1)
    for (int i = 0; i < 46; i++) jtag_clk(t, i == 45 ? 1 : 0, (ir_pat >> i) & 1);
    jtag_clk(t, 1, 0); jtag_clk(t, 0, 0); // UpdateIR -> RTI
    // Shift DR modewords: Mercury bit 2 = 1 (block_culling), Mars00 bit 18 = 1 (sun_clamp_en=0)
    jtag_clk(t, 1, 0); jtag_clk(t, 0, 0); jtag_clk(t, 0, 0); // ShiftDR
    std::vector<int> mw(196, 0);
    mw[35 + 18] = 1; // Mars00 bit 18
    mw[132 + 2] = 1; // Mercury bit 2
    for (int i = 0; i < 196; i++) jtag_clk(t, i == 195 ? 1 : 0, mw[i]);
    jtag_clk(t, 1, 0); jtag_clk(t, 0, 0); // UpdateDR -> RTI
    chk("jtag_modewords", t->block_culling == 1 && t->sun_clamp_en == 0);

    // 3. 315-5649 I/O + 93C46 EEPROM
    io_wr(t, 0, 0x00); // bank 0
    bool io_b0 = (io_rd(t, 1) == 0xFE) && (io_rd(t, 2) == 0xAA) && (io_rd(t, 3) == 0x55) && (io_rd(t, 6) == 0x7F);
    io_wr(t, 4, 0x3C); io_wr(t, 5, 0xA5);
    bool io_out = (t->out_port_e == 0x3C && t->out_port_f == 0xA5);
    // EEPROM: EWEN -> WRITE addr 5 = 0xBEEF -> READ addr 5 -> ERASE addr 5 -> READ addr 5
    bool blank_ok = (eep_read_word(t, 5) == 0xFFFF);
    eep_send_bits(t, 0x130u, 9); eep_clk(t, 0, 0); // EWEN (1 00 11 0000)
    eep_send_bits(t, (0x5u << 22) | (5u << 16) | 0xBEEFu, 25); eep_clk(t, 0, 0); tick(t); tick(t);
    uint16_t got_w = eep_read_word(t, 5);
    eep_send_bits(t, (0x7u << 6) | 5u, 9); eep_clk(t, 0, 0); tick(t); tick(t);
    uint16_t got_e = eep_read_word(t, 5);
    chk("io_5649_and_93c46", io_b0 && io_out && blank_ok && got_w == 0xBEEFu && got_e == 0xFFFFu);

    // 3b. 315-5649 8-channel ADC read/auto-increment/wrap & explicit channel select
    // Clock each read (matching m3_bus.sv 1-cycle strobe) so adc_ch advances.
    auto io_rd_tick = [&](int idx) -> uint8_t {
        t->io_reg_req = 1; t->io_reg_we = 0; t->io_reg_addr = idx;
        t->eval();
        uint8_t v = t->io_reg_rdata;
        tick(t);
        t->io_reg_req = 0;
        return v;
    };

    // Verify 93C46 RY/BY# busy-low then ready-high handshake after WRITE.
    eep_send_bits(t, 0x130u, 9); eep_clk(t, 0, 0); // EWEN
    eep_send_bits(t, (0x5u << 22) | (6u << 16) | 0xCAFEu, 25);
    io_wr(t, 0, 0x01); // CS=0, bank=1
    io_wr(t, 0, 0x51); // CS=1, DI=0, TCK=0, bank=1
    bool saw_busy = ((io_rd_tick(1) & 0x20u) == 0);
    bool saw_ready = false;
    for (int i = 0; i < 6; i++) {
        if ((io_rd_tick(1) & 0x20u) != 0) { saw_ready = true; break; }
    }
    uint16_t got_ryby = eep_read_word(t, 6);
    chk("93c46_ryby_busy_then_ready", saw_busy && saw_ready && got_ryby == 0xCAFEu);
    io_wr(t, 0xF, 0x00);
    bool adc_ok = true;
    const uint8_t exp_adc[9] = {0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x00};
    for (int i = 0; i < 9; i++) {
        uint8_t v = io_rd_tick(0xF);
        if (v != exp_adc[i]) adc_ok = false;
    }
    io_wr(t, 0xF, 0x05);
    adc_ok = adc_ok && (io_rd_tick(0xF) == 0x55) && (io_rd_tick(0xF) == 0x66);
    chk("io_5649_adc_8ch", adc_ok);

    // 4. RTC-72421
    t->rtc_reg_addr = 0; t->eval();
    bool rtc_bat = ((t->rtc_word_rdata >> 16) & 0xFF) == 0x03;
    t->rtc_reg_we = 1; t->rtc_reg_addr = 0; t->rtc_reg_wdata = 9; tick(t);
    t->rtc_reg_addr = 1; t->rtc_reg_wdata = 5; tick(t);
    t->rtc_reg_addr = 2; t->rtc_reg_wdata = 9; tick(t);
    t->rtc_reg_addr = 3; t->rtc_reg_wdata = 5; tick(t);
    t->rtc_reg_we = 0;
    t->rtc_tick_1hz = 1; tick(t); t->rtc_tick_1hz = 0;
    t->rtc_reg_addr = 0; t->eval(); uint8_t s0 = t->rtc_reg_rdata;
    t->rtc_reg_addr = 4; t->eval(); uint8_t h0 = t->rtc_reg_rdata;
    chk("rtc_72421_bat_and_roll", rtc_bat && s0 == 0 && h0 == 1);

    // 5. System regs + USART IRQ hold-clear + Tilegen IRQ ack + SCSI unmasked IRQ
    sys_wr(t, 2, 0xF5); // CROM bank = ~5 & F = 0xA
    bool bank_ok = (t->crom_bank == 0xA) && (sys_rd(t, 7) == 0xFF);
    usart_wr(t, 1, 0x4E); // mode
    usart_wr(t, 1, 0x05); // cmd: TxEN | RxEN
    sys_wr(t, 5, 0x40);   // enable USART IRQ bit 6
    bool irq_up = (t->ppc_int_n == 0) && ((sys_rd(t, 6) & 0x40) != 0);
    usart_wr(t, 0, 0x90); // MIDI Note On -> clears TxRDY immediately!
    bool irq_dn = (t->ppc_int_n == 1) && ((usart_rd(t, 1) & 0x01) == 0) && t->midi_tx_valid && t->midi_tx_data == 0x90;
    // Wait for TX_CYCLES (overridden to default 21120 or run a quick check? Just check >0 clear!)
    for (int i = 0; i < 21125; i++) tick(t);
    bool irq_back = (t->ppc_int_n == 0) && ((usart_rd(t, 1) & 0x01) != 0);
    // Test Tilegen IRQ ack via 0x10
    sys_wr(t, 5, 0x00); // mask all
    t->tg_line_tick = 1;
    for (int i = 0; i < 26; i++) tick(t); // crosses line 24 -> 25 -> asserts 0x0D
    t->tg_line_tick = 0;
    uint8_t pend_v = sys_rd(t, 6) & 0x0F;
    t->tg_reg_req = 1; t->tg_reg_we = 1; t->tg_reg_addr = 4; t->tg_reg_wdata = 0x0D; tick(t);
    t->tg_reg_req = 0; t->tg_reg_we = 0;
    tick(t); // allow registered Tilegen irq_ack_valid pulse to clear m3_sys_regs
    uint8_t pend_clr = sys_rd(t, 6) & 0x0F;
    if (!(bank_ok && irq_up && irq_dn && irq_back && pend_v == 0x0D && pend_clr == 0x00)) {
        std::fprintf(stderr, "    bank=%d up=%d dn=%d back=%d pend_v=%02x pend_clr=%02x\n",
                     bank_ok, irq_up, irq_dn, irq_back, pend_v, pend_clr);
    }
    chk("sys_usart_tg_irq", bank_ok && irq_up && irq_dn && irq_back && pend_v == 0x0D && pend_clr == 0x00);

    // 6. Regression: USART TxRDY stays clear when TX FIFO is full, even after TX_CYCLES expires
    sys_wr(t, 5, 0x40); // re-enable USART IRQ bit 6
    t->midi_tx_ready = 0;
    for (int i = 0; i < 16; i++) usart_wr(t, 0, uint8_t(0xB0 + i));
    for (int i = 0; i < 21125; i++) tick(t); // wait past TX_CYCLES while FIFO remains full
    bool full_blk = ((usart_rd(t, 1) & 0x01) == 0) && (t->ppc_int_n == 1) &&
                    t->midi_tx_valid && (t->midi_tx_data == 0xB0);
    t->midi_tx_ready = 1;
    tick(t); // pop 1 byte (fifo_cnt: 16 -> 15)
    t->midi_tx_ready = 0;
    bool drained_ok = ((usart_rd(t, 1) & 0x01) == 1) && (t->ppc_int_n == 0) &&
                      t->midi_tx_valid && (t->midi_tx_data == 0xB1);
    chk("usart_fifo_full_txrdy", full_blk && drained_ok);

    delete t;
    std::printf("%s: m3_periph_top (%d failures)\n", fails ? "FAIL" : "PASS", fails);
    return fails ? 1 : 0;
}
