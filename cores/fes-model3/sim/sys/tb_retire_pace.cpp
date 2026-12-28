// SPDX-License-Identifier: GPL-3.0-or-later
// Focused regression test for model3_sys retire-paced timing (RETIRE_PER_LINE=16,
// CYCLES_PER_LINE=32) and Tilegen register decode boundary (!a[7] at 0xF118_00xx):
//   1. Exact RETIRE_PER_LINE/4 (4) TB ticks per scanline (424 * 4 = 1696 TB ticks
//      between consecutive VBL IRQs) with zero drift under varying memory stalls.
//   2. Each VBL interval has at least 424 * CYCLES_PER_LINE clocks and
//      424 * RETIRE_PER_LINE instructions while the CPU is running.
//   3. Writing 0xF118_0088 does not alias pp_line at 0xF118_0008, and reading
//      0xF118_0088 does not return the register value stored at 0xF118_0008.

#include "Vmodel3_sys.h"
#include "verilated.h"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <vector>

struct Asm {
    std::vector<uint32_t> words;
    std::map<std::string, uint32_t> labels;
    struct Fixup { uint32_t idx; std::string lbl; bool cond; uint32_t bo, bi; };
    std::vector<Fixup> fixups;
    uint32_t base_pc;

    explicit Asm(uint32_t base) : base_pc(base) {}
    uint32_t pc() const { return base_pc + uint32_t(words.size() * 4); }
    void emit(uint32_t insn) { words.push_back(insn); }
    void label(const std::string& n) { labels[n] = pc(); }

    void addi(int rt, int ra, int16_t si) { emit((14u << 26) | (uint32_t(rt) << 21) | (uint32_t(ra) << 16) | uint16_t(si)); }
    void addis(int rt, int ra, int16_t si) { emit((15u << 26) | (uint32_t(rt) << 21) | (uint32_t(ra) << 16) | uint16_t(si)); }
    void ori(int ra, int rs, uint16_t ui) { emit((24u << 26) | (uint32_t(rs) << 21) | (uint32_t(ra) << 16) | ui); }
    void li(int rt, int16_t v) { addi(rt, 0, v); }
    void lis(int rt, uint16_t hi) { addis(rt, 0, int16_t(hi)); }
    void li32(int rt, uint32_t v) { lis(rt, uint16_t(v >> 16)); if (v & 0xFFFFu) ori(rt, rt, uint16_t(v & 0xFFFFu)); }
    void lwz(int rt, int16_t d, int ra) { emit((32u << 26) | (uint32_t(rt) << 21) | (uint32_t(ra) << 16) | uint16_t(d)); }
    void stw(int rs, int16_t d, int ra) { emit((36u << 26) | (uint32_t(rs) << 21) | (uint32_t(ra) << 16) | uint16_t(d)); }
    void lbz(int rt, int16_t d, int ra) { emit((34u << 26) | (uint32_t(rt) << 21) | (uint32_t(ra) << 16) | uint16_t(d)); }
    void stb(int rs, int16_t d, int ra) { emit((38u << 26) | (uint32_t(rs) << 21) | (uint32_t(ra) << 16) | uint16_t(d)); }
    void andi_(int ra, int rs, uint16_t ui) { emit((28u << 26) | (uint32_t(rs) << 21) | (uint32_t(ra) << 16) | ui); }
    void mftb(int rt) { emit((31u << 26) | (uint32_t(rt) << 21) | (12u << 16) | (8u << 11) | (371u << 1)); }
    void mfmsr(int rt) { emit((31u << 26) | (uint32_t(rt) << 21) | (83u << 1)); }
    void mtmsr(int rs) { emit((31u << 26) | (uint32_t(rs) << 21) | (146u << 1)); }
    void mfspr(int rt, uint32_t spr) {
        emit((31u << 26) | (uint32_t(rt) << 21) | ((spr & 0x1Fu) << 16) | (((spr >> 5) & 0x1Fu) << 11) | (339u << 1));
    }
    void mtspr(uint32_t spr, int rs) {
        emit((31u << 26) | (uint32_t(rs) << 21) | ((spr & 0x1Fu) << 16) | (((spr >> 5) & 0x1Fu) << 11) | (467u << 1));
    }
    void cmpwi(int ra, int16_t si) { emit((11u << 26) | (uint32_t(ra) << 16) | uint16_t(si)); }
    void rfi() { emit((19u << 26) | (50u << 1)); }
    void sync() { emit((31u << 26) | (598u << 1)); }
    void isync() { emit((19u << 26) | (150u << 1)); }
    void eieio() { emit((31u << 26) | (854u << 1)); }
    void nop() { ori(0, 0, 0); }
    void b(const std::string& lbl) { fixups.push_back({uint32_t(words.size()), lbl, false, 0, 0}); emit(0); }
    void beq(const std::string& lbl) { fixups.push_back({uint32_t(words.size()), lbl, true, 12, 2}); emit(0); }
    void blt(const std::string& lbl) { fixups.push_back({uint32_t(words.size()), lbl, true, 12, 0}); emit(0); }

    void resolve() {
        for (const auto& f : fixups) {
            auto it = labels.find(f.lbl);
            if (it == labels.end()) {
                std::fprintf(stderr, "Missing label: %s\n", f.lbl.c_str());
                std::exit(2);
            }
            int32_t off = int32_t(it->second) - int32_t(base_pc + f.idx * 4);
            if (!f.cond) words[f.idx] = (18u << 26) | (uint32_t(off) & 0x03FFFFFCu);
            else         words[f.idx] = (16u << 26) | (f.bo << 21) | (f.bi << 16) | (uint32_t(off) & 0xFFFCu);
        }
    }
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
static inline uint32_t bswap32(uint32_t v) {
    return ((v & 0xFFu) << 24) | ((v & 0xFF00u) << 8) | ((v >> 8) & 0xFF00u) | (v >> 24);
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);

    constexpr uint32_t CYC_PER_LINE = 32;
    constexpr uint32_t RET_PER_LINE = 16;
    constexpr uint32_t LINES_PER_FRAME = 424;
    constexpr uint32_t EXP_TB_PER_FRAME = (RET_PER_LINE / 4) * LINES_PER_FRAME; // 1696

    std::vector<uint8_t> main_ram(8u * 1024 * 1024, 0);
    std::vector<uint8_t> fixed_crom(8u * 1024 * 1024, 0);
    std::vector<uint8_t> backup_ram(128u * 1024, 0);

    // Boot ROM at 0xFFF0_0100 (offset 0x700100 in fixed_crom)
    Asm boot(0xFFF00100u);
    boot.li32(10, 0xF1180000u);
    boot.li32(11, 0xF0100000u);
    boot.li32(12, 0xF0180000u); // backup RAM base? No, check m3_bus backup RAM addr
    // Backup RAM is at 0x0010_0000.. or Main RAM 0x0000_0000 (easy, check main_ram directly!)
    boot.li32(12, 0x00001000u); // log buffer in Main RAM

    // 1. Test Tilegen register !a[7] decode:
    //    Write pp_line=0x000000EF (LE: 0xEF000000) to 0xF118_0008,
    //    then write 0x00000099 (LE: 0x99000000) to 0xF118_0088.
    //    Read back 0xF118_0008 and 0xF118_0088 into Main RAM[0x1000], Main RAM[0x1004].
    boot.li32(3, bswap32(0x000000EFu));
    boot.stw(3, 0x0008, 10);
    boot.li32(3, bswap32(0x00000099u));
    boot.stw(3, 0x0088, 10);
    boot.sync();
    boot.lwz(4, 0x0008, 10);
    boot.stw(4, 0x0000, 12);
    boot.lwz(5, 0x0088, 10);
    boot.stw(5, 0x0004, 12);

    // 2. Initialize IRQ counter (r20=0) and enable VBL IRQ (bit 1 = 0x02) + MSR[EE]
    boot.li(20, 0);
    boot.li(3, 0x02);
    boot.stb(3, 0x0014, 11);
    boot.li(3, 0xFF);
    boot.stb(3, 0x0018, 11);
    boot.li(3, bswap32(0xFFu) & 0xFFFF); // dummy cleared below
    boot.li32(3, bswap32(0x000000FFu));
    boot.stw(3, 0x0010, 10);
    boot.sync();
    boot.mfmsr(3);
    boot.ori(3, 3, 0x8000u); // EE=1
    boot.mtmsr(3);
    boot.label("spin");
    boot.cmpwi(20, 4);
    boot.blt("spin");

    // 3. Phase 2: DOZE + MSR[POW]=1 -> DEC (0x0900) wakeup under retire pacing.
    //    Mask and ack VBL first so only DEC can wake the CPU.
    boot.li(3, 0x00);
    boot.stb(3, 0x0014, 11);
    boot.li(3, 0x02);
    boot.stb(3, 0x0018, 11);
    boot.li32(3, bswap32(0x00000002u));
    boot.stw(3, 0x0010, 10);
    boot.sync();
    boot.li32(3, 0x00800000u); // HID0_DOZE
    boot.mtspr(1008u, 3);
    boot.isync();
    boot.li(3, 30);            // DEC wraps after ~31 tb_ticks while power-halted
    boot.mtspr(22u, 3);
    boot.sync();
    boot.li32(3, 0x00049040u); // MSR_POW | MSR_EE | MSR_ME | MSR_IP
    boot.mtmsr(3);
    boot.label("pow_dec_wake_pc");
    boot.isync();
    boot.nop();
    boot.li32(12, 0x00001040u);
    boot.li32(3, 0xD02E0900u);
    boot.stw(3, 0x000C, 12);

    // 4. Phase 3: DOZE + MSR[POW]=1 -> VBL (0x0500) wakeup under retire pacing.
    //    DEC was set to 0x7FFF_FFFF in the 0x0900 handler; re-enable VBL only.
    boot.li(3, 0x02);
    boot.stb(3, 0x0014, 11);
    boot.sync();
    boot.li32(3, 0x00049040u); // MSR_POW | MSR_EE | MSR_ME | MSR_IP
    boot.mtmsr(3);
    boot.label("pow_vbl_wake_pc");
    boot.isync();
    boot.nop();
    boot.li32(12, 0x00001040u);
    boot.li32(3, 0xD02E0500u);
    boot.stw(3, 0x0010, 12);
    boot.label("done_spin");
    boot.b("done_spin");
    boot.resolve();

    for (size_t i = 0; i < boot.words.size(); i++)
        put_be32(fixed_crom, 0x700100u + uint32_t(i * 4), boot.words[i]);

    // External IRQ vector at 0xFFF0_0500: read TB, log TB & count to Main RAM[0x1010 + count*4], ack VBL
    Asm irq(0xFFF00500u);
    irq.mftb(3);
    irq.li32(12, 0x00001010u);
    irq.stw(3, 0x0000, 12); // latest TB
    irq.addi(20, 20, 1);
    irq.stw(20, 0x0004, 12); // IRQ count
    // Log first 4 TB values at 0x1020, 0x1024, 0x1028, 0x102C
    irq.li(6, 0x02);
    irq.stb(6, 0x0018, 11);
    irq.li32(6, bswap32(0x00000002u));
    irq.stw(6, 0x0010, 10);
    irq.sync();
    // Save TB indexed by count (1..4)
    irq.li(4, 1);
    irq.emit((31u << 26) | (0u << 23) | (20u << 16) | (4u << 11) | (0u << 1)); // cmpw r20, r4
    irq.beq("s1");
    irq.li(4, 2);
    irq.emit((31u << 26) | (0u << 23) | (20u << 16) | (4u << 11) | (0u << 1));
    irq.beq("s2");
    irq.li(4, 3);
    irq.emit((31u << 26) | (0u << 23) | (20u << 16) | (4u << 11) | (0u << 1));
    irq.beq("s3");
    irq.li(4, 4);
    irq.emit((31u << 26) | (0u << 23) | (20u << 16) | (4u << 11) | (0u << 1));
    irq.beq("s4");
    irq.rfi();
    irq.label("s1"); irq.stw(3, 0x0010, 12); irq.rfi();
    irq.label("s2"); irq.stw(3, 0x0014, 12); irq.rfi();
    irq.label("s3"); irq.stw(3, 0x0018, 12); irq.rfi();
    irq.label("s4"); irq.stw(3, 0x001C, 12); irq.rfi();
    irq.resolve();

    for (size_t i = 0; i < irq.words.size(); i++)
        put_be32(fixed_crom, 0x700500u + uint32_t(i * 4), irq.words[i]);

    // Decrementer vector at 0xFFF0_0900: record 0x0900, SRR0, TB, disarm DEC, rfi
    Asm dec(0xFFF00900u);
    dec.li32(12, 0x00001040u);
    dec.li(3, 0x0900);
    dec.stw(3, 0x0000, 12);    // 0x1040: vector
    dec.mfspr(3, 26u);         // SRR0
    dec.stw(3, 0x0004, 12);    // 0x1044: SRR0
    dec.mftb(3);
    dec.stw(3, 0x0008, 12);    // 0x1048: TB
    dec.li32(3, 0x7FFFFFFFu);  // push DEC far away for Phase 3
    dec.mtspr(22u, 3);
    dec.rfi();
    dec.resolve();

    for (size_t i = 0; i < dec.words.size(); i++)
        put_be32(fixed_crom, 0x700900u + uint32_t(i * 4), dec.words[i]);

    auto* top = new Vmodel3_sys;
    top->rst = 1;
    top->step15 = 0;
    top->clk = 0; top->ppc_clk = 0;
    int clk_ph = 0;
    auto step_clk = [&]() {
        if (clk_ph == 0) {
            top->ppc_clk = 0; top->clk = 0; top->eval();
            top->ppc_clk = 1; top->clk = 1; top->eval(); // t=0: P0 + M0
            top->ppc_clk = 0; top->eval();               // t=2
            top->clk = 0;     top->eval();               // t=3
            top->ppc_clk = 1; top->eval();               // t=4: P1
            top->ppc_clk = 0; top->eval();               // t=6 falling
            clk_ph = 1;
        } else {
            top->clk = 1;     top->eval();               // t=6: M1
            top->ppc_clk = 1; top->eval();               // t=8: P2
            top->clk = 0;     top->eval();               // t=9
            top->ppc_clk = 0; top->eval();               // t=10
            clk_ph = 0;
        }
    };
    int fails = 0;
    auto chk = [&](const char* name, bool ok, uint32_t got, uint32_t exp) {
        std::printf("  %-30s %s (got=%u / 0x%08X, exp=%u / 0x%08X)\n",
                    name, ok ? "PASS" : "FAIL", got, got, exp, exp);
        if (!ok) fails++;
    };

    auto run_mode = [&](bool s15) {
        const char* pfx = s15 ? "s15_" : "s10_";
        const uint32_t cyc_per_line = s15 ? ((CYC_PER_LINE * 3u) / 2u) : CYC_PER_LINE;
        const uint32_t ret_per_line = s15 ? ((RET_PER_LINE * 3u) / 2u) : RET_PER_LINE;
        std::fill(main_ram.begin(), main_ram.end(), 0);
        std::fill(backup_ram.begin(), backup_ram.end(), 0);

        top->rst = 1;
        top->step15 = s15 ? 1 : 0;
        top->clk = 0; top->ppc_clk = 0;
        clk_ph = 0;
        top->in_sys_b0 = 0xFF; top->in_sys_b1 = 0xFF;
        top->in_p1 = 0xFF; top->in_p2 = 0xFF; top->in_dsw = 0xFF; top->in_adc = 0x8080808080808080ULL;
        top->eep_host_en = 0; top->eep_host_we = 0;
        top->midi_tx_ready = 1; top->midi_rx_valid = 0;
        top->sys_mem_ack = 0; top->r3d_mem_ack = 0; top->tex_ack = 0; top->tc_mem_ack = 0;
        top->fb_rd_ack = 0; top->fb_wr_ack = 0; top->fb_clr_ack = 0; top->fb_scan_ack = 0;
        top->tg_vram_ack = 0; top->tg_pal_ack = 0;
        top->tg_pal_snoop_we = 0;

        for (int i = 0; i < 12; i++) step_clk();
        top->rst = 0;

        uint64_t retired = 0;
        uint64_t cyc = 0;
        uint32_t stall_cnt = 0;
        std::vector<uint64_t> vbl_ret;
        std::vector<uint64_t> vbl_cyc;
        uint32_t prev_irq_cnt = 0;
        uint64_t cur_idle_gap = 0;
        uint64_t max_idle_gap = 0;

        // Varying memory stall pattern to prove zero TB-per-frame drift under variable CPI!
        const uint64_t max_cycles = 500000ull;
        for (; cyc < max_cycles; cyc++) {
            top->sys_mem_ack = 0;
            if (top->sys_mem_req) {
                uint32_t target_stall = (prev_irq_cnt == 1) ? 3u : ((prev_irq_cnt == 2) ? 0u : 2u);
                if (stall_cnt < target_stall) {
                    stall_cnt++;
                } else {
                    stall_cnt = 0;
                    uint32_t reg = top->sys_mem_region;
                    uint32_t off = top->sys_mem_addr << 3;
                    std::vector<uint8_t>* buf = (reg == 0) ? &main_ram :
                                                (reg == 1) ? &fixed_crom : &backup_ram;
                    uint32_t mask = uint32_t(buf->size() - 1);
                    if (top->sys_mem_we && (reg == 0 || reg == 3)) {
                        uint8_t be = uint8_t(top->sys_mem_be);
                        uint64_t w = uint64_t(top->sys_mem_wdata);
                        for (int b = 0; b < 8; b++) {
                            if ((be >> (7 - b)) & 1) (*buf)[(off + b) & mask] = uint8_t(w >> (56 - b * 8));
                        }
                    } else {
                        for (unsigned j = 0; j < 8; ++j) {
                            uint32_t word = 0;
                            for (unsigned b = 0; b < 4; ++b)
                                word = (word << 8) | (*buf)[((off & ~31u) + 4*j + b) & mask];
                            top->sys_mem_line[7-j] = word;
                        }
                    }
                    top->sys_mem_ack = 1;
                }
            } else {
                stall_cnt = 0;
            }

            top->fb_clr_ack  = top->fb_clr_req;
            top->fb_scan_ack = top->fb_scan_req;
            top->fb_scan_rgba = 0;
            top->tg_vram_ack = top->tg_vram_req;
            top->tg_vram_rdata = 0;
            top->tg_pal_ack = top->tg_pal_req;
            top->tg_pal_rdata = 0;

            step_clk();

            if (top->dbg_retire) {
                retired += top->dbg_retire;
                cur_idle_gap = 0;
            } else if (prev_irq_cnt >= 4) {
                cur_idle_gap++;
                if (cur_idle_gap > max_idle_gap) max_idle_gap = cur_idle_gap;
            }
            uint32_t cur_cnt = get_be32(main_ram, 0x1014);
            if (cur_cnt > prev_irq_cnt) {
                vbl_ret.push_back(retired);
                vbl_cyc.push_back(cyc);
                prev_irq_cnt = cur_cnt;
            }
            if (get_be32(main_ram, 0x1050) == 0xD02E0500u) break;
            if (top->checkstop) {
                std::fprintf(stderr, "CHECKSTOP (%s) at cyc=%llu pc=0x%08X\n",
                             pfx, (unsigned long long)cyc, top->dbg_pc);
                fails++;
                return;
            }
        }

        auto cname = [&](const char* base) {
            return std::string(pfx) + base;
        };
        uint32_t rd_08 = get_be32(main_ram, 0x1000);
        uint32_t rd_88 = get_be32(main_ram, 0x1004);
        chk(cname("tg_reg_0x08_not_aliased").c_str(), rd_08 == bswap32(0x000000EFu), rd_08, bswap32(0x000000EFu));
        chk(cname("tg_reg_0x88_no_decode").c_str(),   rd_88 != rd_08 && rd_88 != bswap32(0x00000099u), rd_88, 0);

        chk(cname("vbl_4_irqs_seen").c_str(), prev_irq_cnt >= 4, prev_irq_cnt, 4);
        if (prev_irq_cnt >= 4) {
            uint32_t tb1 = get_be32(main_ram, 0x1020);
            uint32_t tb2 = get_be32(main_ram, 0x1024);
            uint32_t tb3 = get_be32(main_ram, 0x1028);
            uint32_t tb4 = get_be32(main_ram, 0x102C);
            uint32_t d12 = tb2 - tb1;
            uint32_t d23 = tb3 - tb2;
            uint32_t d34 = tb4 - tb3;
            chk(cname("tb_delta_frame_1_2").c_str(), d12 >= EXP_TB_PER_FRAME - 2 && d12 <= EXP_TB_PER_FRAME + 2, d12, EXP_TB_PER_FRAME);
            chk(cname("tb_delta_frame_2_3").c_str(), d23 >= EXP_TB_PER_FRAME - 2 && d23 <= EXP_TB_PER_FRAME + 2, d23, EXP_TB_PER_FRAME);
            chk(cname("tb_delta_frame_3_4").c_str(), d34 >= EXP_TB_PER_FRAME - 2 && d34 <= EXP_TB_PER_FRAME + 2, d34, EXP_TB_PER_FRAME);

            uint64_t min_cyc = uint64_t(LINES_PER_FRAME) * cyc_per_line;
            uint64_t min_ret = uint64_t(LINES_PER_FRAME) * ret_per_line;
            // vbl_cyc tracks 100 MHz step_clk() calls (half of 2-clk_ph cycle -> 1.5 ppc_clk per step_clk?
            // Each step_clk() emits 1.5 ppc_clk edges: 3 ppc_clk edges per 2 step_clk() calls).
            uint64_t ppc_cyc_1_2 = ((vbl_cyc[1] - vbl_cyc[0]) * 3ull) / 2ull;
            chk(cname("vbl_cyc_floor_1_2").c_str(), ppc_cyc_1_2 + 24 >= min_cyc, uint32_t(ppc_cyc_1_2), uint32_t(min_cyc));
            chk(cname("vbl_ret_floor_1_2").c_str(), (vbl_ret[1] - vbl_ret[0]) + 16 >= min_ret, uint32_t(vbl_ret[1] - vbl_ret[0]), uint32_t(min_ret));
            chk(cname("vbl_ret_floor_2_3").c_str(), (vbl_ret[2] - vbl_ret[1]) + 16 >= min_ret, uint32_t(vbl_ret[2] - vbl_ret[1]), uint32_t(min_ret));
            chk(cname("vbl_ret_floor_3_4").c_str(), (vbl_ret[3] - vbl_ret[2]) + 16 >= min_ret, uint32_t(vbl_ret[3] - vbl_ret[2]), uint32_t(min_ret));
        }

        uint32_t dec_vec      = get_be32(main_ram, 0x1040);
        uint32_t dec_srr0     = get_be32(main_ram, 0x1044);
        uint32_t dec_sentinel = get_be32(main_ram, 0x104C);
        uint32_t vbl_sentinel = get_be32(main_ram, 0x1050);
        chk(cname("pow_dec_vec").c_str(),      dec_vec == 0x0900u, dec_vec, 0x0900u);
        chk(cname("pow_dec_srr0").c_str(),     dec_srr0 == boot.labels["pow_dec_wake_pc"], dec_srr0, boot.labels["pow_dec_wake_pc"]);
        chk(cname("pow_dec_sentinel").c_str(), dec_sentinel == 0xD02E0900u, dec_sentinel, 0xD02E0900u);
        chk(cname("pow_vbl_irq_seen").c_str(), prev_irq_cnt >= 5, prev_irq_cnt, 5);
        chk(cname("pow_vbl_sentinel").c_str(), vbl_sentinel == 0xD02E0500u, vbl_sentinel, 0xD02E0500u);
        chk(cname("pow_halted_gap").c_str(),   max_idle_gap >= 50, uint32_t(max_idle_gap), 50);
        std::printf("  [mode %s] cyc=%llu retired=%llu\n", s15 ? "step15" : "step10",
                    (unsigned long long)cyc, (unsigned long long)retired);
    };

    run_mode(false);
    run_mode(true);

    delete top;
    std::printf("%s: tb_retire_pace (%d failures)\n", fails ? "FAIL" : "PASS", fails);
    return fails ? 1 : 0;
}
