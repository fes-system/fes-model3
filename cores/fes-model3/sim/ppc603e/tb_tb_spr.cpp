// SPDX-License-Identifier: GPL-3.0-or-later
// Directed tests for 603e interrupt delivery and Time Base SPR write aliases (268/269):
//   - Supervisor (MSR[PR]=0): mtspr 268/269 write TBL/TBU (used by bassdx),
//     and standard mtspr 284/285 continue to write TBL/TBU.
//   - User (MSR[PR]=1): mtspr 268/269 raise Program Privilege (0x0700,
//     SRR1_PROG_PRIV) without modifying TBL/TBU.
//   - mfspr 268 still raises Program Illegal (0x0700, SRR1_PROG_ILL).

#include "Vppc603e.h"
#include "verilated.h"

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

struct Asm {
    std::vector<uint32_t> words;
    uint32_t base_pc;
    explicit Asm(uint32_t base) : base_pc(base) {}
    uint32_t pc() const { return base_pc + uint32_t(words.size() * 4); }
    void emit(uint32_t insn) { words.push_back(insn); }
    void addi(int rt, int ra, int16_t si) { emit((14u << 26) | (uint32_t(rt) << 21) | (uint32_t(ra) << 16) | uint16_t(si)); }
    void addis(int rt, int ra, int16_t si) { emit((15u << 26) | (uint32_t(rt) << 21) | (uint32_t(ra) << 16) | uint16_t(si)); }
    void ori(int ra, int rs, uint16_t ui) { emit((24u << 26) | (uint32_t(rs) << 21) | (uint32_t(ra) << 16) | ui); }
    void li(int rt, int16_t v) { addi(rt, 0, v); }
    void lis(int rt, uint16_t hi) { addis(rt, 0, int16_t(hi)); }
    void li32(int rt, uint32_t v) { lis(rt, uint16_t(v >> 16)); if (v & 0xFFFFu) ori(rt, rt, uint16_t(v & 0xFFFFu)); }
    void stw(int rs, int16_t d, int ra) { emit((36u << 26) | (uint32_t(rs) << 21) | (uint32_t(ra) << 16) | uint16_t(d)); }
    void stwx(int rs, int ra, int rb) { emit((31u << 26) | (uint32_t(rs) << 21) | (uint32_t(ra) << 16) | (uint32_t(rb) << 11) | (151u << 1)); }
    void slwi(int ra, int rs, uint32_t n) { emit((21u << 26) | (uint32_t(rs) << 21) | (uint32_t(ra) << 16) | (n << 11) | ((31u - n) << 1)); }
    void mfsr(unsigned rt, unsigned sr) { emit((31u << 26) | (rt << 21) | (sr << 16) | (595u << 1)); }
    void mfsrin(unsigned rt, unsigned rb) { emit((31u << 26) | (rt << 21) | (rb << 11) | (659u << 1)); }
    void mtsr(unsigned sr, unsigned rs) { emit((31u << 26) | (rs << 21) | (sr << 16) | (210u << 1)); }
    void mfspr(int rt, uint32_t spr) {
        emit((31u << 26) | (uint32_t(rt) << 21) | ((spr & 0x1Fu) << 16) | (((spr >> 5) & 0x1Fu) << 11) | (339u << 1));
    }
    void mtspr(uint32_t spr, int rs) {
        emit((31u << 26) | (uint32_t(rs) << 21) | ((spr & 0x1Fu) << 16) | (((spr >> 5) & 0x1Fu) << 11) | (467u << 1));
    }
    void mftb(int rt, uint32_t spr = 268u) {
        emit((31u << 26) | (uint32_t(rt) << 21) | ((spr & 0x1Fu) << 16) | (((spr >> 5) & 0x1Fu) << 11) | (371u << 1));
    }
    void rfi() { emit((19u << 26) | (50u << 1)); }
    void sc() { emit((17u << 26) | 2u); }
    void b_self() { emit(18u << 26); }
};

static inline void put_be32(std::vector<uint8_t>& b, uint32_t off, uint32_t v) {
    b[off + 0] = uint8_t(v >> 24);
    b[off + 1] = uint8_t(v >> 16);
    b[off + 2] = uint8_t(v >> 8);
    b[off + 3] = uint8_t(v);
}
static inline uint32_t get_be32(const std::vector<uint8_t>& b, uint32_t off) {
    return (uint32_t(b[off + 0]) << 24) | (uint32_t(b[off + 1]) << 16) |
           (uint32_t(b[off + 2]) << 8)  | uint32_t(b[off + 3]);
}
static inline uint64_t get_be64(const std::vector<uint8_t>& b, uint32_t off) {
    return (uint64_t(get_be32(b, off)) << 32) | get_be32(b, off + 4);
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    std::vector<uint8_t> rom(65536, 0);
    std::vector<uint8_t> ram(65536, 0);

    // Boot code at 0xFFF0_0100
    Asm boot(0xFFF00100u);
    boot.li(10, 0); // RAM base = 0x0000_0000
    boot.li(20, 0); // 0x0700 exception count
    boot.mfspr(4, 287u); boot.stw(4, 0x30, 10); // capture PVR (step15 mux check)

    // Supervisor alias writes (268/269) and standard writes (284/285)
    boot.li32(3, 0x12345670u); boot.mtspr(268u, 3); boot.mftb(4, 268u); boot.stw(4, 0x00, 10);
    boot.li32(3, 0x89ABCDEFu); boot.mtspr(269u, 3); boot.mftb(5, 269u); boot.stw(5, 0x04, 10);
    boot.li32(3, 0xCAFEBAB0u); boot.mtspr(284u, 3); boot.mftb(6, 268u); boot.stw(6, 0x08, 10);
    boot.li32(3, 0xFEEDFACEu); boot.mtspr(285u, 3); boot.mftb(7, 269u); boot.stw(7, 0x0C, 10);

    // Seed sentinel TB before entering user mode
    boot.li32(3, 0x11112222u); boot.mtspr(284u, 3);
    boot.li32(3, 0x33334444u); boot.mtspr(285u, 3);

    // Drop to user mode (MSR = IP|PR = 0x4040) at 0xFFF0_0300
    boot.li32(3, 0xFFF00300u); boot.mtspr(26u, 3); // SRR0
    boot.li32(3, 0x00004040u); boot.mtspr(27u, 3); // SRR1
    boot.rfi();
    for (size_t i = 0; i < boot.words.size(); i++)
        put_be32(rom, 0x0100u + uint32_t(i * 4), boot.words[i]);

    // User mode probes at 0xFFF0_0300
    Asm user(0xFFF00300u);
    user.li32(3, 0xBAD00001u);
    user.mtspr(268u, 3);   // expect SRR1_PROG_PRIV (0x0004_0000)
    user.li32(3, 0xBAD00002u);
    user.mtspr(269u, 3);   // expect SRR1_PROG_PRIV (0x0004_0000)
    user.mfspr(8, 268u);   // expect SRR1_PROG_ILL  (0x0008_0000)
    user.sc();             // hand back to supervisor at 0xFFF0_0C00
    user.b_self();
    for (size_t i = 0; i < user.words.size(); i++)
        put_be32(rom, 0x0300u + uint32_t(i * 4), user.words[i]);

    // Program exception vector at 0xFFF0_0700: log SRR1, bump SRR0 by 4, rfi
    Asm prog(0xFFF00700u);
    prog.mfspr(9, 27u);    // SRR1
    prog.slwi(11, 20, 2);  // offset = r20 * 4
    prog.addi(12, 11, 0x20);
    prog.stwx(9, 10, 12);  // RAM[0x20 + r20*4] = SRR1
    prog.addi(20, 20, 1);
    prog.mfspr(9, 26u);    // SRR0
    prog.addi(9, 9, 4);
    prog.mtspr(26u, 9);
    prog.rfi();
    for (size_t i = 0; i < prog.words.size(); i++)
        put_be32(rom, 0x0700u + uint32_t(i * 4), prog.words[i]);

    // System call vector at 0xFFF0_0C00: read back TB, record count + sentinel
    Asm sysv(0xFFF00C00u);
    sysv.mftb(4, 268u); sysv.stw(4, 0x10, 10);
    sysv.mftb(5, 269u); sysv.stw(5, 0x14, 10);
    sysv.stw(20, 0x18, 10);
    // Distinct payloads catch register aliases and loss of reserved
    // bits that translation and breakpoint logic do not consume.
    constexpr unsigned regs[] = {
        528, 529, 530, 531, 532, 533, 534, 535, 536, 537, 538, 539, 540, 541, 542, 543,
        272, 273, 274, 275, 25, 282, 982, 1010, 1009
    };
    auto pattern = [](unsigned reg) { return 0x5a5a1234u ^ (reg * 0x0491132du); };
    for (unsigned reg : regs) {
        sysv.mfspr(4, reg);
        sysv.stw(4, 0x100 + 4 * reg, 10);
        sysv.li32(3, pattern(reg));
        sysv.mtspr(reg, 3);
    }
    for (unsigned reg : regs) {
        sysv.mfspr(4, reg);
        sysv.stw(4, 0x1100 + 4 * reg, 10);
    }
    for (unsigned sr = 0; sr < 16; ++sr) {
        sysv.mfsr(4, sr);
        sysv.stw(4, 0x40 + 4 * sr, 10);
        sysv.li32(3, pattern(sr));
        sysv.mtsr(sr, 3);
    }
    for (unsigned sr = 0; sr < 16; ++sr) {
        sysv.mfsr(4, sr);
        sysv.stw(4, 0x80 + 4 * sr, 10);
        // The indexed read selects a different register via the high
        // four bits of the just-written GPR. Ignore all lower bits.
        sysv.li32(5, ((15 - sr) << 28) | 0x0a5236e9u);
        sysv.mfsrin(4, 5);
        sysv.stw(4, 0xc0 + 4 * sr, 10);
        // Consume a segment read as the very next segment selector,
        // with source and destination aliased, then use its result.
        sysv.mfsr(4, sr);
        sysv.mfsrin(4, 4);
        sysv.stw(4, 0x2100 + 4 * sr, 10);
    }
    sysv.li32(3, 0xD04E1234u); sysv.stw(3, 0x1C, 10);
    sysv.b_self();
    for (size_t i = 0; i < sysv.words.size(); i++)
        put_be32(rom, 0x0C00u + uint32_t(i * 4), sysv.words[i]);

    auto* dut = new Vppc603e;
    dut->rst = 1;
    dut->int_n = 1; dut->smi_n = 1; dut->mcp_n = 1; dut->sreset_n = 1;
    dut->tb_tick = 0; // keep TB static so readbacks match written values exactly
    dut->step15 = 0;
    dut->i_ack = 0; dut->i_rdata = 0;
    dut->d_ack = 0; dut->d_rdata = 0;
    dut->snoop_inv_en = 0; dut->snoop_inv_set = 0;

    for (int i = 0; i < 8; i++) { dut->clk = 0; dut->eval(); dut->clk = 1; dut->eval(); }
    dut->rst = 0;

    auto tick = [&]() {
        dut->i_ack = 0;
        if (dut->i_req) {
            uint32_t a = uint32_t(dut->i_addr) << 2;
            if ((a & 0xFFFF0000u) == 0xFFF00000u) dut->i_rdata = get_be32(rom, a & 0xFFFFu);
            else dut->i_rdata = 0;
            dut->i_ack = 1;
        }
        dut->d_ack = 0;
        if (dut->d_req) {
            uint32_t a = uint32_t(dut->d_addr) << 3;
            if (dut->d_we && (a < ram.size())) {
                uint8_t be = uint8_t(dut->d_be);
                uint64_t w = uint64_t(dut->d_wdata);
                for (int b = 0; b < 8; b++) {
                    if ((be >> (7 - b)) & 1) ram[(a + b) & 0xFFFFu] = uint8_t(w >> (56 - b * 8));
                }
            } else if (!dut->d_we && (a < ram.size())) {
                dut->d_rdata = get_be64(ram, a & 0xFFFFu);
            }
            dut->d_ack = 1;
        }
        dut->clk = 0; dut->eval();
        dut->clk = 1; dut->eval();
    };

    int cyc = 0;
    for (; cyc < 5000; cyc++) {
        tick();
        if (dut->checkstop) {
            std::fprintf(stderr, "CHECKSTOP at cyc=%d pc=0x%08X\n", cyc, dut->dbg_pc);
            delete dut;
            return 1;
        }
        if (get_be32(ram, 0x1C) == 0xD04E1234u) break;
    }

    int fails = 0;
    auto chk = [&](const char* name, uint32_t got, uint32_t exp) {
        bool ok = (got == exp);
        std::printf("  %-26s %s (got=0x%08X, exp=0x%08X)\n", name, ok ? "PASS" : "FAIL", got, exp);
        if (!ok) fails++;
    };
    auto chk_mask = [&](const char* name, uint32_t got, uint32_t mask) {
        bool ok = ((got & mask) != 0);
        std::printf("  %-26s %s (got=0x%08X, mask=0x%08X)\n", name, ok ? "PASS" : "FAIL", got, mask);
        if (!ok) fails++;
    };

    for (unsigned reg : regs) {
        char label[32];
        std::snprintf(label, sizeof label, "spr_%u_reset", reg);
        chk(label, get_be32(ram, 0x100 + 4 * reg), 0);
        std::snprintf(label, sizeof label, "spr_%u_readback", reg);
        chk(label, get_be32(ram, 0x1100 + 4 * reg), pattern(reg));
    }
    for (unsigned sr = 0; sr < 16; ++sr) {
        char label[32];
        std::snprintf(label, sizeof label, "sr_%u_reset", sr);
        chk(label, get_be32(ram, 0x40 + 4 * sr), 0);
        std::snprintf(label, sizeof label, "sr_%u_readback", sr);
        chk(label, get_be32(ram, 0x80 + 4 * sr), pattern(sr));
        std::snprintf(label, sizeof label, "sr_%u_indexed", 15 - sr);
        chk(label, get_be32(ram, 0xc0 + 4 * sr), pattern(15 - sr));
        std::snprintf(label, sizeof label, "sr_%u_dependent", sr);
        chk(label, get_be32(ram, 0x2100 + 4 * sr), pattern(pattern(sr) >> 28));
    }
    chk("done_sentinel",        get_be32(ram, 0x1C), 0xD04E1234u);
    chk("sup_mtspr_268_tbl",    get_be32(ram, 0x00), 0x12345670u);
    chk("sup_mtspr_269_tbu",    get_be32(ram, 0x04), 0x89ABCDEFu);
    chk("sup_mtspr_284_tbl",    get_be32(ram, 0x08), 0xCAFEBAB0u);
    chk("sup_mtspr_285_tbu",    get_be32(ram, 0x0C), 0xFEEDFACEu);
    chk("exc_count",            get_be32(ram, 0x18), 3u);
    chk_mask("usr_mtspr_268_priv", get_be32(ram, 0x20), 0x00040000u);
    chk_mask("usr_mtspr_269_priv", get_be32(ram, 0x24), 0x00040000u);
    chk_mask("usr_mfspr_268_ill",  get_be32(ram, 0x28), 0x00080000u);
    chk("tbl_unmodified",       get_be32(ram, 0x10), 0x11112222u);
    chk("tbu_unmodified",       get_be32(ram, 0x14), 0x33334444u);
    chk("pvr_step10",           get_be32(ram, 0x30), 0x00071202u);

    // Reset with step15=1 and verify PVR switches to MPC603e 1.3 (0x0006_0103)
    // and HID1 (SPR 1009) reports 0xC000_0000 (PLL_CFG=4'hC, 1.5x bus).
    put_be32(ram, 0x30, 0u);
    put_be32(ram, 0x100 + 4 * 1009u, 0u);
    put_be32(ram, 0x1100 + 4 * 1009u, 0u);
    dut->step15 = 1;
    dut->rst = 1;
    dut->i_ack = 0;
    dut->d_ack = 0;
    for (int i = 0; i < 4; i++) { dut->clk = 0; dut->eval(); dut->clk = 1; dut->eval(); }
    dut->rst = 0;
    for (int c15 = 0; c15 < 5000; c15++) {
        tick();
        if (dut->checkstop || get_be32(ram, 0x1100 + 4 * 1009u) == pattern(1009u)) break;
    }
    chk("pvr_step15",           get_be32(ram, 0x30), 0x00060103u);
    chk("hid1_step15_default",  get_be32(ram, 0x100 + 4 * 1009u), 0xC0000000u);
    chk("hid1_step15_override", get_be32(ram, 0x1100 + 4 * 1009u), pattern(1009u));
    chk("pvr_step15_no_chkstp", dut->checkstop, 0u);

    // Reset with step20=1 (with step15=0 and step15=1) and verify PVR returns
    // MPC603e 2.2 (0x0007_1202) and HID1 (SPR 1009) defaults to 0x6000_0000.
    for (int s15 : {0, 1}) {
        put_be32(ram, 0x30, 0u);
        put_be32(ram, 0x100 + 4 * 1009u, 0u);
        put_be32(ram, 0x1100 + 4 * 1009u, 0u);
        dut->step15 = s15;
        dut->step20 = 1;
        dut->rst = 1;
        dut->i_ack = 0;
        dut->d_ack = 0;
        for (int i = 0; i < 4; i++) { dut->clk = 0; dut->eval(); dut->clk = 1; dut->eval(); }
        dut->rst = 0;
        for (int c20 = 0; c20 < 5000; c20++) {
            tick();
            if (dut->checkstop || get_be32(ram, 0x1100 + 4 * 1009u) == pattern(1009u)) break;
        }
        chk(s15 ? "pvr_step20_s15_1" : "pvr_step20_s15_0", get_be32(ram, 0x30), 0x00071202u);
        chk(s15 ? "hid1_step20_s15_1" : "hid1_step20_s15_0", get_be32(ram, 0x100 + 4 * 1009u), 0x60000000u);
        chk(s15 ? "hid1_step20_ovr_1" : "hid1_step20_ovr_0", get_be32(ram, 0x1100 + 4 * 1009u), pattern(1009u));
        chk(s15 ? "pvr_step20_nc_1" : "pvr_step20_nc_0", dut->checkstop, 0u);
    }
    dut->step20 = 0;

    // With no load, mispredict or serial instruction to empty the pipe,
    // a pending interrupt must create its own precise boundary.
    auto cached_irq = [&](uint32_t vector, bool enabled, unsigned phase) {
        constexpr uint32_t base = 0xfff00000u;
        Asm loop(base + 0x100);
        loop.li(10, 0);
        loop.li(21, 0);
        loop.mtspr(22, 10); // DEC = 0, the first tick causes underflow
        const bool mcp = vector == 0x200;
        loop.li32(3, mcp ? 0x80008000u : 0x8000u); // HID0[ICE] and optionally EMCP
        loop.mtspr(1008, 3);
        loop.li32(3, 0x40u | (enabled ? (mcp ? 0x1000u : 0x8000u) : 0u)); // IP, ME or EE
        loop.emit((31u << 26) | (3u << 21) | (146u << 1)); // mtmsr r3
        const uint32_t start = loop.pc();
        for (int j = 0; j < 15; ++j) loop.addi(21, 21, 1);
        const uint32_t branch = loop.pc();
        loop.emit((18u << 26) | ((start - branch) & 0x03fffffcu));
        Asm handler(base + vector);
        handler.stw(21, 0, 10); // all and only the increments before SRR0
        handler.rfi();
        for (auto program : {&loop, &handler})
            for (size_t j = 0; j < program->words.size(); ++j)
                put_be32(rom, program->base_pc - base + 4*j, program->words[j]);
        put_be32(ram, 0, 0);
        dut->rst = 1;
        dut->step15 = phase & 1;
        dut->int_n = dut->smi_n = dut->mcp_n = 1;
        dut->tb_tick = dut->i_ack = dut->d_ack = 0;
        for (int j = 0; j < 8; ++j) { dut->clk = 0; dut->eval(); dut->clk = 1; dut->eval(); }
        dut->rst = 0;

        uint32_t next = start, adds = 0, saved = 0;
        unsigned retired = 0, entries = 0;
        const unsigned trigger = 256 + phase;
        unsigned resume = trigger;
        bool sent = false;
        for (int j = 0; j < 1600; ++j) {
            dut->tb_tick = 0;
            if (!sent && retired == trigger) {
                sent = true;
                if (mcp) dut->mcp_n = 0;
                if (vector == 0x500) dut->int_n = 0;
                if (vector == 0x900) dut->tb_tick = 1;
                if (vector == 0x1400) dut->smi_n = 0;
            }
            tick();
            if (dut->checkstop) return mcp && !enabled && sent && !entries;
            if (sent && !entries && (mcp || enabled) && retired > trigger + 16) return false;
            if (!dut->dbg_retire) continue;
            uint32_t pc = dut->dbg_pc;
            if (pc == base + vector) {
                if (!sent || !enabled || ++entries != 1 || dut->dbg_srr0 != next ||
                    !(dut->dbg_srr1 & (mcp ? 0x1000 : 0x8000))) return false;
                saved = adds;
                resume = retired;
                dut->int_n = dut->smi_n = dut->mcp_n = 1;
            } else if (pc >= start && pc <= branch) {
                if (pc != next) return false; // no skipped or replayed instructions across rfi
                next = pc == branch ? start : pc + 4;
                if (pc != branch) ++adds;
                ++retired;
                if (retired == resume + 64)
                    return (!mcp || enabled) && entries == unsigned(enabled) && get_be32(ram, 0) == saved;
            }
        }
        return false;
    };
    for (uint32_t vector : {0x200u, 0x500u, 0x900u, 0x1400u}) {
        for (bool enabled : {false, true}) {
            unsigned passed = 0;
            for (unsigned phase = 0; phase < 16; ++phase)
                passed += cached_irq(vector, enabled, phase);
            char label[32];
            const char *mode = enabled ? "enabled" : (vector == 0x200 ? "checkstop" : "masked");
            std::snprintf(label, sizeof label, "cached_%04x_%s", vector, mode);
            chk(label, passed, 16u);
        }
    }

    delete dut;
    std::printf("%s: tb_tb_spr (%d failures, cyc=%d)\n", fails ? "FAIL" : "PASS", fails, cyc);
    return fails ? 1 : 0;
}
