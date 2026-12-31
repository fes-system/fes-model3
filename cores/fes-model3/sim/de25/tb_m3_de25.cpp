// SPDX-License-Identifier: GPL-3.0-or-later
// End-to-end Verilator verification for DE25-Nano m3_de25_system:
//   - Realistic stalled 256-bit AXI4 LPDDR4 Bank B slave (independent AW/W/B/AR/R stalls)
//   - Avalon-MM host loader: ID, STATUS, CLR! (preserving ROMs & Backup RAM),
//     staging synthetic boot ROM + DMA scene + VROM texture, EEPROM preload/readback,
//     RUN!, write-block while running, live telemetry, FBR1 raw FB readback, STOP
//   - Full Model 3 Step 1.0 checks (MPC105, JTAG, RTC, CROM bank 1, 53C810A DMA,
//     VBL IRQ, VROM/CPU textures, LOS[0], 2D/3D compositing)
//   - Native FES CPU-HDMI FVC1 capture contract (3x2 MiB slots @ +0x00A0_0000,
//     stride 3200 B, 4 KiB burst boundary checks, TRAILER+3 progress, RAST beacon)
//   - Optional local-only ROM-zip mode: --vf3-zip <path> [--cycles N]

#include "Vm3_de25_system.h"
#include "../sound/m3_dsb2_fixture.h"
#include "verilated.h"

#include <zlib.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <map>
#include <string>
#include <vector>

static constexpr int SCREEN_W = 496;
static constexpr int SCREEN_H = 384;

static constexpr uint32_t CAP_BASE_WORD  = 0x000A0000u;
static constexpr uint32_t CAP_SLOT_WORDS = 0x00020000u;
static constexpr uint32_t CAP_SLOT_BYTES = 2u * 1024u * 1024u;
static constexpr uint32_t CAP_SLOTS      = 3u;
static constexpr uint32_t CAP_WIN_BYTES  = CAP_SLOTS * CAP_SLOT_BYTES;
static constexpr uint32_t CAP_STRIDE_B   = 200u * 16u;
static constexpr uint32_t FVC1_MAGIC     = 0x31435646u;
static constexpr uint32_t RAST_MAGIC     = 0x52415354u;
static constexpr uint32_t PCM2_BASE_WORD = 0x00100500u;
static constexpr uint32_t PCM2_HEAD_WORD = PCM2_BASE_WORD + 4096u;
static constexpr uint32_t PCM2_BYTES     = (4096u + 1u) * 16u;
static constexpr uint32_t PCM2_MAGIC     = 0x324D4350u;

// Preserve bit 28 for both VROM high and MPEG ROM accesses. The
// runtime decoder exposes a 29-bit physical Bank B address.
static constexpr uint32_t BANKB_SIZE      = 512u * 1024 * 1024;
static constexpr uint32_t REG_BASE        = 0x10000000u;
static constexpr uint32_t MAIN_RAM_BASE   = 0x00000000u;
static constexpr uint32_t FIXED_CROM_BASE = 0x00800000u;
static constexpr uint32_t BACKUP_BASE     = 0x01000000u;
static constexpr uint32_t TG_VRAM_BASE    = 0x01400000u;
static constexpr uint32_t VROM_BASE       = 0x04000000u;
static constexpr uint32_t BANKED_BASE     = 0x08000000u;

// -----------------------------------------------------------------------------
// Clean-room minimal PowerPC 603e instruction encoders
// -----------------------------------------------------------------------------
struct Asm {
    std::vector<uint32_t> words;
    std::map<std::string, uint32_t> labels;
    struct Fixup { uint32_t idx; std::string lbl; bool link; bool cond; uint32_t bo, bi; };
    std::vector<Fixup> fixups;
    uint32_t base_pc;

    explicit Asm(uint32_t base = 0) : base_pc(base) {}
    uint32_t pc() const { return base_pc + uint32_t(words.size() * 4); }
    void emit(uint32_t insn) { words.push_back(insn); }
    void label(const std::string& n) { labels[n] = pc(); }

    void addi(int rt, int ra, int16_t si) { emit((14u << 26) | (uint32_t(rt) << 21) | (uint32_t(ra) << 16) | uint16_t(si)); }
    void addis(int rt, int ra, int16_t si) { emit((15u << 26) | (uint32_t(rt) << 21) | (uint32_t(ra) << 16) | uint16_t(si)); }
    void ori(int ra, int rs, uint16_t ui) { emit((24u << 26) | (uint32_t(rs) << 21) | (uint32_t(ra) << 16) | ui); }
    void andi_(int ra, int rs, uint16_t ui) { emit((28u << 26) | (uint32_t(rs) << 21) | (uint32_t(ra) << 16) | ui); }
    void li(int rt, int16_t v) { addi(rt, 0, v); }
    void lis(int rt, uint16_t hi) { addis(rt, 0, int16_t(hi)); }
    void li32(int rt, uint32_t v) {
        lis(rt, uint16_t(v >> 16));
        if (v & 0xFFFFu) ori(rt, rt, uint16_t(v & 0xFFFFu));
    }
    void lwz(int rt, int16_t d, int ra) { emit((32u << 26) | (uint32_t(rt) << 21) | (uint32_t(ra) << 16) | uint16_t(d)); }
    void stw(int rs, int16_t d, int ra) { emit((36u << 26) | (uint32_t(rs) << 21) | (uint32_t(ra) << 16) | uint16_t(d)); }
    void lbz(int rt, int16_t d, int ra) { emit((34u << 26) | (uint32_t(rt) << 21) | (uint32_t(ra) << 16) | uint16_t(d)); }
    void stb(int rs, int16_t d, int ra) { emit((38u << 26) | (uint32_t(rs) << 21) | (uint32_t(ra) << 16) | uint16_t(d)); }
    void cmpwi(int bf, int ra, int16_t si) { emit((11u << 26) | (uint32_t(bf) << 23) | (uint32_t(ra) << 16) | uint16_t(si)); }
    void or_(int ra, int rs, int rb) { emit((31u << 26) | (uint32_t(rs) << 21) | (uint32_t(ra) << 16) | (uint32_t(rb) << 11) | (444u << 1)); }
    void srwi(int ra, int rs, int n) { emit((21u << 26) | (uint32_t(rs) << 21) | (uint32_t(ra) << 16) | (uint32_t((32 - n) & 31) << 11) | (uint32_t(n) << 6) | (31u << 1)); }
    void rlwinm(int ra, int rs, int sh, int mb, int me) {
        emit((21u << 26) | (uint32_t(rs) << 21) | (uint32_t(ra) << 16) | (uint32_t(sh) << 11) | (uint32_t(mb) << 6) | (uint32_t(me) << 1));
    }
    void mfmsr(int rt) { emit((31u << 26) | (uint32_t(rt) << 21) | (83u << 1)); }
    void mtmsr(int rs) { emit((31u << 26) | (uint32_t(rs) << 21) | (146u << 1)); }
    void mfcr(int rt)  { emit((31u << 26) | (uint32_t(rt) << 21) | (19u << 1)); }
    void mtcrf(uint8_t crm, int rs) { emit((31u << 26) | (uint32_t(rs) << 21) | (uint32_t(crm) << 12) | (144u << 1)); }
    void rfi() { emit((19u << 26) | (50u << 1)); }
    void sync() { emit((31u << 26) | (598u << 1)); }
    void eieio() { emit((31u << 26) | (854u << 1)); }
    void b(const std::string& lbl) { fixups.push_back({uint32_t(words.size()), lbl, false, false, 0, 0}); emit(0); }
    void beq(const std::string& lbl) { fixups.push_back({uint32_t(words.size()), lbl, false, true, 12, 2}); emit(0); }
    void bdnz(const std::string& lbl) { fixups.push_back({uint32_t(words.size()), lbl, false, true, 16, 0}); emit(0); }
    void mtctr(int rs) { emit((31u << 26) | (uint32_t(rs) << 21) | (9u << 16) | (467u << 1)); }
    void resolve() {
        for (const auto& f : fixups) {
            auto it = labels.find(f.lbl);
            if (it == labels.end()) {
                std::fprintf(stderr, "Missing label: %s\n", f.lbl.c_str());
                std::exit(2);
            }
            int32_t off = int32_t(it->second) - int32_t(base_pc + f.idx * 4);
            if (!f.cond) {
                words[f.idx] = (18u << 26) | (uint32_t(off) & 0x03FFFFFCu) | (f.link ? 1u : 0u);
            } else {
                words[f.idx] = (16u << 26) | (f.bo << 21) | (f.bi << 16) | (uint32_t(off) & 0xFFFCu) | (f.link ? 1u : 0u);
            }
        }
    }
};

// -----------------------------------------------------------------------------
// Realistic 256-bit AXI4 LPDDR4 Bank B slave with independent channel stalls
// -----------------------------------------------------------------------------
struct AxiBankB {
    std::vector<uint8_t> mem;
    uint32_t rng = 0x9E3779B9u;
    bool stall_en = true;

    struct AwCmd { uint32_t addr; uint32_t len; };
    struct WBeat { std::array<uint8_t, 32> data; uint32_t strb; bool last; };
    std::vector<AwCmd> aw_q;
    std::vector<WBeat> w_q;
    uint32_t w_beat_idx = 0;
    std::vector<int> b_delays;

    bool     ar_active = false;
    uint32_t ar_addr   = 0;
    int      ar_left   = 0;
    int      r_delay   = 0;

    uint64_t aw_cnt = 0, ar_cnt = 0, w_beats = 0, r_beats = 0;
    uint64_t clr_fb_bursts = 0, clr_ds_bursts = 0, spare_bursts = 0;
    bool clear_order_ok = true, check_first_clear = true;

    AxiBankB() : mem(BANKB_SIZE, 0) {}

    uint32_t rnd() {
        rng ^= rng << 13;
        rng ^= rng >> 17;
        rng ^= rng << 5;
        return rng;
    }

    static uint32_t le32(const uint8_t* p) {
        return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
    }
    static uint32_t be32(const uint8_t* p) {
        return (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) | uint32_t(p[3]);
    }
    static void put_le32(std::vector<uint8_t>& dst, uint32_t off, uint32_t v) {
        dst[off + 0] = uint8_t(v);
        dst[off + 1] = uint8_t(v >> 8);
        dst[off + 2] = uint8_t(v >> 16);
        dst[off + 3] = uint8_t(v >> 24);
    }
    static void put_be32(std::vector<uint8_t>& dst, uint32_t off, uint32_t v) {
        dst[off + 0] = uint8_t(v >> 24);
        dst[off + 1] = uint8_t(v >> 16);
        dst[off + 2] = uint8_t(v >> 8);
        dst[off + 3] = uint8_t(v);
    }

    void drive_ready(Vm3_de25_system* top) {
        bool aw_ok = (aw_q.size() < 16u) && (!stall_en || ((rnd() & 3u) != 0u));
        bool w_ok  = (w_q.size()  < 32u) && (!stall_en || ((rnd() & 3u) != 0u));
        bool ar_ok = !ar_active          && (!stall_en || ((rnd() & 3u) != 0u));
        top->axi_awready = aw_ok ? 1 : 0;
        top->axi_wready  = w_ok  ? 1 : 0;
        top->axi_arready = ar_ok ? 1 : 0;
    }

    void drive_resp(Vm3_de25_system* top) {
        top->axi_bvalid = (!b_delays.empty() && b_delays.front() == 0) ? 1 : 0;
        top->axi_bresp  = 0;

        if (ar_active && r_delay == 0) {
            uint32_t off = ar_addr & (BANKB_SIZE - 32u);
            for (int w = 0; w < 8; w++) {
                top->axi_rdata[w] = le32(&mem[off + uint32_t(w * 4)]);
            }
            top->axi_rvalid = 1;
            top->axi_rresp  = 0;
            top->axi_rlast  = (ar_left == 0) ? 1 : 0;
        } else {
            top->axi_rvalid = 0;
            top->axi_rresp  = 0;
            top->axi_rlast  = 0;
        }
    }

    // Call right after posedge clk (sample handshakes from previous values)
    void step_after_edge(Vm3_de25_system* top,
                         bool aw_hs, uint32_t aw_a, uint32_t aw_l,
                         bool w_hs,  const uint32_t* w_d, uint32_t w_s, bool w_last,
                         bool b_hs,
                         bool ar_hs, uint32_t ar_a, uint32_t ar_l,
                         bool r_hs) {
        if (!b_delays.empty() && b_delays.front() > 0) b_delays.front()--;
        if (ar_active && r_delay > 0) r_delay--;

        if (b_hs && !b_delays.empty()) {
            b_delays.erase(b_delays.begin());
        }
        if (aw_hs) {
            uint32_t masked = aw_a & (BANKB_SIZE - 32u);
            aw_q.push_back({masked, aw_l});
            aw_cnt++;
            if (check_first_clear && aw_l == 15u) {
                // First draw from reset. Slot 0 is scanned, slot 1 is
                // rendered and slot 2 may be prepared in the background.
                if (masked >= 0x01C00000u && masked < 0x02000000u) {
                    if (clr_fb_bursts < 1488u) {
                        clear_order_ok &= masked == 0x01D00000u + 512u * clr_fb_bursts;
                        clr_fb_bursts++;
                    } else {
                        clear_order_ok &= clr_ds_bursts == 1488u && spare_bursts < 1488u &&
                                          masked == 0x01E00000u + 512u * spare_bursts;
                        spare_bursts++;
                    }
                }
                if (masked >= 0x01800000u && masked < 0x01A00000u) {
                    clear_order_ok &= masked == 0x01800000u + 512u * clr_ds_bursts;
                    clr_ds_bursts++;
                }
            }
        }
        if (w_hs) {
            WBeat wb{};
            wb.strb = w_s;
            wb.last = w_last;
            for (int i = 0; i < 8; i++) {
                uint32_t v = w_d[i];
                wb.data[size_t(i * 4 + 0)] = uint8_t(v);
                wb.data[size_t(i * 4 + 1)] = uint8_t(v >> 8);
                wb.data[size_t(i * 4 + 2)] = uint8_t(v >> 16);
                wb.data[size_t(i * 4 + 3)] = uint8_t(v >> 24);
            }
            w_q.push_back(wb);
            w_beats++;
        }
        while (!aw_q.empty() && !w_q.empty() && b_delays.size() < 32u) {
            AwCmd cmd = aw_q.front();
            WBeat wb  = w_q.front();
            w_q.erase(w_q.begin());
            uint32_t addr = (cmd.addr + w_beat_idx * 32u) & (BANKB_SIZE - 32u);
            for (int b = 0; b < 32; b++) {
                if ((wb.strb >> b) & 1u) {
                    mem[addr + uint32_t(b)] = wb.data[size_t(b)];
                }
            }
            if (w_beat_idx == cmd.len || wb.last) {
                if (w_beat_idx != cmd.len || !wb.last) {
                    std::fprintf(stderr, "AXI4 write burst mismatch: idx=%u len=%u wlast=%d\n",
                                 w_beat_idx, cmd.len, int(wb.last));
                    std::exit(3);
                }
                aw_q.erase(aw_q.begin());
                w_beat_idx = 0;
                b_delays.push_back(stall_en ? int(rnd() & 3u) : 0);
            } else {
                w_beat_idx++;
            }
        }

        if (ar_hs) {
            ar_active = true;
            ar_addr   = ar_a & (BANKB_SIZE - 32u);
            ar_left   = int(ar_l);
            r_delay   = stall_en ? int(rnd() & 3u) : 0;
            ar_cnt++;
        } else if (r_hs && ar_active) {
            r_beats++;
            if (ar_left == 0) {
                ar_active = false;
            } else {
                ar_left--;
                ar_addr = (ar_addr + 32u) & (BANKB_SIZE - 32u);
                r_delay = stall_en ? int(rnd() & 1u) : 0;
            }
        }
        (void)top;
    }
};

// -----------------------------------------------------------------------------
// FES HPS DDR FVC1 capture window (3 x 2 MiB slots @ word 0x000A_0000)
// -----------------------------------------------------------------------------
struct Fvc1CaptureWin {
    std::vector<uint8_t> mem;
    std::vector<uint8_t> pcm2_mem;
    uint32_t rng = 0x51F7A321u;
    int      burst_rem = 0;
    uint32_t burst_addr = 0;
    uint64_t beats_written = 0;
    uint64_t pcm2_beats = 0;
    uint64_t bursts_seen = 0;
    uint32_t page_violations = 0;
    uint32_t range_violations = 0;
    uint32_t beacon_sent = 0;

    Fvc1CaptureWin() : mem(CAP_WIN_BYTES, 0), pcm2_mem(PCM2_BYTES, 0) {}

    uint32_t rnd() {
        rng ^= rng << 13;
        rng ^= rng >> 17;
        rng ^= rng << 5;
        return rng;
    }

    uint32_t rd32(uint32_t byte_off) const {
        if (byte_off + 4 > mem.size()) return 0;
        return uint32_t(mem[byte_off]) | (uint32_t(mem[byte_off + 1]) << 8) |
               (uint32_t(mem[byte_off + 2]) << 16) | (uint32_t(mem[byte_off + 3]) << 24);
    }

    uint32_t pcm2_rd32(uint32_t byte_off) const {
        if (byte_off + 4 > pcm2_mem.size()) return 0;
        return uint32_t(pcm2_mem[byte_off]) | (uint32_t(pcm2_mem[byte_off + 1]) << 8) |
               (uint32_t(pcm2_mem[byte_off + 2]) << 16) | (uint32_t(pcm2_mem[byte_off + 3]) << 24);
    }

    void drive_wait(Vm3_de25_system* top) {
        top->cap_avm_waitrequest = ((rnd() & 7u) == 0u) ? 1 : 0;
    }

    void step_after_edge(bool wr_hs, uint32_t word_addr, uint8_t bcnt,
                         const uint32_t* wdata, uint16_t be) {
        if (!wr_hs) return;
        uint32_t eff_word = (burst_rem == 0) ? word_addr : burst_addr;
        if (burst_rem == 0) {
            bursts_seen++;
            if (bcnt == 0 || bcnt > 64 || ((word_addr & 0xFFu) + uint32_t(bcnt) > 256u)) {
                page_violations++;
            }
            burst_rem = int(bcnt) - 1;
            burst_addr = eff_word + 1u;
        } else {
            burst_rem--;
            burst_addr++;
        }
        if (eff_word >= PCM2_BASE_WORD && eff_word <= PCM2_HEAD_WORD) {
            uint32_t boff = (eff_word - PCM2_BASE_WORD) * 16u;
            for (int b = 0; b < 16; b++) {
                if ((be >> b) & 1u) {
                    uint32_t w = wdata[b / 4];
                    pcm2_mem[boff + uint32_t(b)] = uint8_t(w >> ((b % 4) * 8));
                }
            }
            pcm2_beats++;
            return;
        }
        if (eff_word < CAP_BASE_WORD || eff_word >= CAP_BASE_WORD + CAP_SLOTS * CAP_SLOT_WORDS) {
            range_violations++;
            return;
        }
        uint32_t boff = (eff_word - CAP_BASE_WORD) * 16u;
        for (int b = 0; b < 16; b++) {
            if ((be >> b) & 1u) {
                uint32_t w = wdata[b / 4];
                mem[boff + uint32_t(b)] = uint8_t(w >> ((b % 4) * 8));
            }
        }
        beats_written++;
    }
};

// Helper to step 1 fabric clock cycle
struct Sim {
    Vm3_de25_system* top;
    AxiBankB axi;
    Fvc1CaptureWin cap;
    uint64_t cyc = 0;
    uint32_t scan_ticks = 0;
    uint64_t last_scan_tick = 0;
    static constexpr unsigned request_phase = 500000;
    static constexpr unsigned deadline = request_phase + 234667; // 160 lines at 66 MHz
    bool cross_window = false;

    int clk_ph = 0;

    explicit Sim(Vm3_de25_system* t) : top(t) {}

    bool tick() {
        axi.drive_ready(top);
        axi.drive_resp(top);
        cap.drive_wait(top);

        // 66 MHz / 60 Hz, deliberately independent of the guest's
        // 2706 x 424 raster. Omit the first line 352 so that the
        // guest crosses a frame boundary without a capture request.
        // An orphan line 512, early lines and VSYNC must not trigger a scan.
        // In the second run, phase the beacons so the guest reaches
        // active video partway through the display window.
        const uint64_t raster = cyc + (cross_window ? request_phase : 0);
        const unsigned phase = raster % 1100000ull;
        if ((phase == request_phase && raster >= 1100000ull) || phase == deadline ||
            phase == 200000 || phase == 1040000) {
            unsigned line = phase == request_phase ? 352 : phase == deadline ? 512 :
                            phase == 200000 ? 144 : 725;
            if (line == 352) {
                ++scan_ticks;
                last_scan_tick = cyc;
            }
            cap.beacon_sent = (uint32_t(1 + raster / 1100000ull) << 10) | line;
            top->beacon_valid = 1;
            top->beacon_word  = cap.beacon_sent;
        } else {
            top->beacon_valid = 0;
        }

        top->ppc_clk = 0;
        top->clk = 0;
        top->eval();

        // Sample synchronous Avalon-MM waitrequest RIGHT before posedge clk
        bool host_accepted = !top->host_waitrequest;

        bool aw_hs = top->axi_awvalid && top->axi_awready;
        uint32_t aw_a = top->axi_awaddr;
        uint32_t aw_l = top->axi_awlen;
        bool w_hs  = top->axi_wvalid && top->axi_wready;
        uint32_t w_d[8];
        for (int i = 0; i < 8; i++) w_d[i] = top->axi_wdata[i];
        uint32_t w_s = top->axi_wstrb;
        bool w_last = top->axi_wlast != 0;
        bool b_hs  = top->axi_bvalid && top->axi_bready;
        bool ar_hs = top->axi_arvalid && top->axi_arready;
        uint32_t ar_a = top->axi_araddr;
        uint32_t ar_l = top->axi_arlen;
        bool r_hs  = top->axi_rvalid && top->axi_rready;

        bool cap_hs = top->cap_avm_write && !top->cap_avm_waitrequest;
        uint32_t cap_a = top->cap_avm_address;
        uint8_t  cap_bc = top->cap_avm_burstcount;
        uint32_t cap_d[4];
        for (int i = 0; i < 4; i++) cap_d[i] = top->cap_avm_writedata[i];
        uint16_t cap_be = top->cap_avm_byteenable;

        // Exact 12-subtick 1.5 GHz VCO 3:2 schedule (ppc_clk=150 MHz, clk=100 MHz).
        if (clk_ph == 0) {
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
        axi.step_after_edge(top, aw_hs, aw_a, aw_l, w_hs, w_d, w_s, w_last, b_hs, ar_hs, ar_a, ar_l, r_hs);
        cap.step_after_edge(cap_hs, cap_a, cap_bc, cap_d, cap_be);
        cyc++;
        return host_accepted;
    }

    void host_write(uint32_t addr, uint32_t data, uint8_t be = 0xF) {
        top->host_address    = addr & 0x3FFFFFFFu;
        top->host_writedata  = data;
        top->host_byteenable = be;
        top->host_write      = 1;
        top->host_read       = 0;
        for (int guard = 0; guard < 2000; guard++) {
            if (tick()) break;
        }
        top->host_write = 0;
    }

    uint32_t host_read(uint32_t addr) {
        top->host_address    = addr & 0x3FFFFFFFu;
        top->host_byteenable = 0xF;
        top->host_read       = 1;
        top->host_write      = 0;
        uint32_t val = 0xDEADBEEFu;
        bool got = false;
        for (int guard = 0; guard < 2000; guard++) {
            bool accepted = tick();
            if (top->host_readdatavalid) { val = top->host_readdata; got = true; }
            if (accepted) break;
        }
        top->host_read = 0;
        for (int guard = 0; guard < 16 && !got; guard++) {
            tick();
            if (top->host_readdatavalid) { val = top->host_readdata; got = true; }
        }
        return val;
    }

    void stage_be32(uint32_t base, uint32_t off, uint32_t v) {
        // BE32 in byte-addressed array -> LE32 word in Bank B
        uint32_t le = ((v & 0xFFu) << 24) | ((v & 0xFF00u) << 8) | ((v >> 8) & 0xFF00u) | (v >> 24);
        host_write(base + off, le);
    }

    uint32_t read_be32_from_axi(uint32_t addr) {
        return AxiBankB::be32(&axi.mem[addr]);
    }
};

static float f2b_f(uint32_t u) { float f; std::memcpy(&f, &u, 4); return f; }
static uint32_t f2b(float f) { uint32_t u; std::memcpy(&u, &f, 4); return u; }
static uint16_t f32_to_pf16(float f) {
    if (f <= 0.0f) return 0x8000u;
    uint32_t b = f2b(f);
    int e = std::clamp(int((b >> 23) & 0xFFu) - 127, -32, 31);
    uint32_t pe = (e >= 0) ? uint32_t(e) : uint32_t(e + 64);
    return uint16_t((pe << 10) | ((b >> 13) & 0x3FFu));
}
static uint32_t pack_vcoord_n(float v, int8_t n) {
    return uint32_t(int32_t(std::lround(v * 128.0f)) << 8) | uint8_t(n);
}
static uint32_t pack_fnorm(float f) {
    return uint32_t(int32_t(std::lround(std::clamp(f, -1.0f, 1.0f) * 4194304.0f)) << 8);
}

// -----------------------------------------------------------------------------
// Stage clean-room synthetic PPC 603e boot ROM + DMA scene + VROM texture via loader
// -----------------------------------------------------------------------------
static void stage_synthetic_boot(Sim& sim) {
    // Banked CROM magic words (Bank 0 & Bank 1)
    sim.stage_be32(BANKED_BASE, 0x00000000u, 0xBA000000u);
    sim.stage_be32(BANKED_BASE, 0x00800000u, 0xBA01C0DEu);

    // 32x32 16-bit solid GREEN texture (0x83E0) at VROM word address 0x1000
    {
        uint32_t off = VROM_BASE + 0x1000u * 4u;
        uint32_t hdr = (0u) | (0u << 7) | (0u << 14) | (0u << 17) |
                       (1u << 21) | (1u << 22) | (1u << 23) | (1u << 24);
        sim.host_write(off + 0, 514u * 8u);
        sim.host_write(off + 4, hdr);
        for (int i = 0; i < 512; i++) {
            sim.host_write(off + 8 + uint32_t(i * 4), 0x83E083E0u);
        }
    }

    // Real3D viewport + cull node + base matrix + red triangle in Main RAM (LE32 in BE stream)
    std::vector<uint32_t> vp(0x26, 0);
    vp[0x01] = 0x01000000u;
    vp[0x02] = 0x00000100u;
    vp[0x03] = f2b(1.0f);
    vp[0x04] = f2b(1.0f); vp[0x07] = f2b(1.0f);
    vp[0x08] = f2b(0.5f); vp[0x09] = f2b(1.0f / (2.0f * 0.7741935f));
    vp[0x0A] = f2b(0.5f); vp[0x0B] = f2b(0.5f);
    float s = 0.70710678f;
    vp[0x0C] = f2b(s); vp[0x0D] = f2b(-s);
    vp[0x0E] = f2b(s); vp[0x0F] = f2b(s);
    vp[0x10] = f2b(s); vp[0x11] = f2b(s);
    vp[0x12] = f2b(s); vp[0x13] = f2b(-s);
    vp[0x14] = uint32_t(SCREEN_W * 4) | (uint32_t(SCREEN_H * 4) << 16);
    vp[0x16] = 0x1000; vp[0x17] = 0x2000;
    vp[0x1C] = (uint32_t(248 * 16)) | (uint32_t(192 * 16) << 16);
    vp[0x21] = f2b(1e-6f);
    vp[0x24] = (0x40u << 8);
    vp[0x25] = (0xFFu << 16);
    for (size_t i = 0; i < vp.size(); i++) sim.host_write(MAIN_RAM_BASE + 0x2000u + uint32_t(i * 4), vp[i]);

    uint32_t cn[8] = {};
    cn[0] = 2u | 0x10u;
    cn[1] = 0x7Fu << 12;
    cn[5] = 0x01000100u;
    cn[6] = 0x01000000u;
    cn[7] = uint32_t(f32_to_pf16(100.0f)) | (uint32_t(f32_to_pf16(100.0f)) << 16);
    for (int i = 0; i < 8; i++) sim.host_write(MAIN_RAM_BASE + 0x2200u + uint32_t(i * 4), cn[i]);

    float id_mat[12] = { 0,0,0, 0,0,-1, 1,0,0, 0,-1,0 };
    for (int i = 0; i < 12; i++) sim.host_write(MAIN_RAM_BASE + 0x2600u + uint32_t(i * 4), f2b(id_mat[i]));

    uint32_t poly[19] = {};
    poly[0] = (32u << 26);
    poly[1] = pack_fnorm(0.0f) | 0x40u | 0x10u | 0x04u | 0x02u;
    poly[2] = pack_fnorm(0.0f);
    poly[3] = pack_fnorm(1.0f);
    poly[4] = (240u << 24) | (16u << 16) | (16u << 8);
    poly[5] = 0x1000u << 8;
    poly[6] = 0x00800000u | 0x00010000u | (16u << 11);
    poly[7] = pack_vcoord_n(-2.5f, 0); poly[8] = pack_vcoord_n(-2.0f, 0); poly[9]  = pack_vcoord_n(-4.0f, 127);
    poly[11] = pack_vcoord_n( 2.5f, 0); poly[12] = pack_vcoord_n(-2.0f, 0); poly[13] = pack_vcoord_n(-4.0f, 127);
    poly[15] = pack_vcoord_n( 0.0f, 0); poly[16] = pack_vcoord_n( 2.0f, 0); poly[17] = pack_vcoord_n(-4.0f, 127);
    for (int i = 0; i < 19; i++) sim.host_write(MAIN_RAM_BASE + 0x2400u + uint32_t(i * 4), poly[i]);

    // NCR 53C810A SCRIPTS program at Main RAM 0x3000
    uint32_t sp = 0x3000u;
    auto s_emit = [&](uint32_t w) { sim.host_write(MAIN_RAM_BASE + sp, w); sp += 4; };
    s_emit(0xC0000000u | uint32_t(vp.size() * 4)); s_emit(0x00002000u); s_emit(0x8E000000u);
    s_emit(0xC0000020u); s_emit(0x00002200u); s_emit(0x8C000400u);
    s_emit(0xC0000030u); s_emit(0x00002600u); s_emit(0x8C004000u);
    s_emit(0xC0000000u | (19u * 4u)); s_emit(0x00002400u); s_emit(0x98000400u);
    s_emit(0x98080000u); s_emit(0xD00DCAFEu);

    // External interrupt handler at 0xFFF0_0500 (preserves CR across IRQ)
    Asm isr(0xFFF00500u);
    isr.li32(3, 0xF00C0100u);
    isr.stw(4, 0, 3); isr.stw(5, 4, 3); isr.stw(6, 8, 3);
    isr.mfcr(4); isr.stw(4, 12, 3);
    isr.li32(4, 0xC0000000u);
    isr.lbz(5, 0x14, 4);
    isr.andi_(5, 5, 0x01);
    isr.beq("chk_vbl");
    isr.lbz(5, 0x0C, 4);
    isr.lwz(6, 0x10 - 0x100, 3); isr.addi(6, 6, 1); isr.stw(6, 0x10 - 0x100, 3);
    isr.stw(5, 0x14 - 0x100, 3);
    isr.label("chk_vbl");
    isr.li32(4, 0xF0100000u);
    isr.lbz(5, 0x18, 4);
    isr.andi_(5, 5, 0x02);
    isr.beq("isr_done");
    isr.li(5, 0x02); isr.stb(5, 0x18, 4);
    isr.lwz(6, 0x18 - 0x100, 3); isr.addi(6, 6, 1); isr.stw(6, 0x18 - 0x100, 3);
    isr.label("isr_done");
    isr.lwz(4, 12, 3); isr.mtcrf(0xFF, 4);
    isr.lwz(4, 0, 3); isr.lwz(5, 4, 3); isr.lwz(6, 8, 3);
    isr.rfi();
    isr.resolve();
    for (size_t i = 0; i < isr.words.size(); i++)
        sim.stage_be32(FIXED_CROM_BASE, 0x700500u + uint32_t(i * 4), isr.words[i]);

    // Reset trampoline at 0xFFF0_0100
    Asm tramp(0xFFF00100u);
    tramp.emit((18u << 26) | ((0xFFF01000u - 0xFFF00100u) & 0x03FFFFFCu));
    sim.stage_be32(FIXED_CROM_BASE, 0x700100u, tramp.words[0]);

    // Main boot program at 0xFFF0_1000
    Asm p(0xFFF01000u);
    p.li32(31, 0xF00C0000u);
    p.li(3, 0);
    for (int off = 0; off < 0x40; off += 4) p.stw(3, int16_t(off), 31);

    // MPC105 PCI probe + direct write
    p.li32(10, 0xF0800CF8u);
    p.li32(11, 0xF0C00CF8u);
    p.li32(3, 0x00000080u); p.stw(3, 0, 10); p.eieio(); p.lwz(4, 0, 11); p.stw(4, 0x20, 31);
    p.li32(3, 0x00680080u); p.stw(3, 0, 10); p.eieio(); p.lwz(4, 0, 11); p.stw(4, 0x24, 31);
    p.li32(3, 0x00700080u); p.stw(3, 0, 10); p.eieio(); p.lwz(4, 0, 11); p.stw(4, 0x28, 31);
    p.li32(12, 0xF8FFF080u); p.li32(3, 0x11223344u); p.stw(3, 0, 12); p.eieio();
    p.li32(3, 0x80000080u); p.stw(3, 0, 10); p.eieio(); p.lwz(4, 0, 11); p.stw(4, 0x2C, 31);

    // JTAG Mars01 IDCODE
    p.li32(13, 0xF0100000u);
    auto emit_jtag_clk = [&](int tms, int tdi) {
        uint8_t base = 0x80u | (tms ? 0x04u : 0u) | (tdi ? 0x20u : 0u);
        p.li(6, base); p.stb(6, 0x0C, 13);
        p.lbz(5, 0x10, 13); p.srwi(5, 5, 5); p.andi_(5, 5, 1);
        p.li(6, base | 0x40u); p.stb(6, 0x0C, 13);
        p.li(6, base); p.stb(6, 0x0C, 13);
    };
    for (int i = 0; i < 5; i++) emit_jtag_clk(1, 0);
    emit_jtag_clk(0, 0); emit_jtag_clk(1, 0); emit_jtag_clk(0, 0); emit_jtag_clk(0, 0);
    for (int i = 0; i < 3; i++) emit_jtag_clk(0, 0);
    p.li(7, 0);
    for (int b = 0; b < 32; b++) {
        emit_jtag_clk(b == 31 ? 1 : 0, 0);
        if (b > 0) p.rlwinm(5, 5, b, 31 - b, 31 - b);
        p.or_(7, 7, 5);
    }
    p.stw(7, 0x30, 31);
    emit_jtag_clk(1, 0); emit_jtag_clk(0, 0);

    // RTC battery check
    p.li32(14, 0xF0140000u);
    p.lbz(4, 1, 14);
    p.stw(4, 0x34, 31);

    // CROM bank 1 switch
    p.li(3, 0xFE); p.stb(3, 0x08, 13); p.eieio();
    p.li32(15, 0xFF000000u); p.lwz(4, 0, 15); p.stw(4, 0x38, 31);

    // 315-5649 + 93C46 EEPROM write addr 3 = 0x5AA5
    p.li32(16, 0xF0040000u);
    auto emit_eep_clk = [&](int cs, int di) {
        uint8_t base = 0x01u | (cs ? 0x40u : 0u) | (di ? 0x20u : 0u);
        p.li(6, base); p.stb(6, 0, 16);
        p.li(6, base | 0x80u); p.stb(6, 0, 16);
        p.li(6, base); p.stb(6, 0, 16);
    };
    auto emit_eep_bits = [&](uint32_t bits, int n) {
        for (int i = n - 1; i >= 0; i--) emit_eep_clk(1, (bits >> i) & 1);
    };
    emit_eep_bits(0x130u, 9); emit_eep_clk(0, 0);
    emit_eep_bits((0x5u << 22) | (3u << 16) | 0x5AA5u, 25); emit_eep_clk(0, 0);
    emit_eep_clk(0, 0); emit_eep_clk(0, 0);

    // Tilegen 2D FG magenta (160..191) + BG dark blue
    p.li32(18, 0xF1000000u);
    p.li32(19, 0xF1100000u);
    p.li32(20, 0xF1180000u);
    p.li32(3, 0x00800000u); p.stw(3, 0, 19);
    p.li32(3, 0x00400000u); p.stw(3, 4, 19);
    p.li32(3, 0x1F7C0000u); p.stw(3, 8, 19);
    p.li32(3, 0x11111111u); for (int i = 0; i < 8; i++) p.stw(3, int16_t(0x20 + i * 4), 18);
    p.li32(3, 0x22222222u); for (int i = 0; i < 8; i++) p.stw(3, int16_t(0x40 + i * 4), 18);
    p.li32(21, 0xF10F7000u); p.li32(3, 0xFFFFFFFFu); p.li(4, 384); p.mtctr(4);
    p.label("mask_loop"); p.stw(3, 0, 21); p.addi(21, 21, 4); p.bdnz("mask_loop");
    p.li32(21, 0xF10FC000u); p.li32(3, 0x00800080u); p.li(4, 32 * 48); p.mtctr(4);
    p.label("nt2_loop"); p.stw(3, 0, 21); p.addi(21, 21, 4); p.bdnz("nt2_loop");
    p.li32(21, 0xF10F8000u); p.li32(3, 0x01000100u);
    for (int row = 20; row < 24; row++)
        for (int pair = 10; pair < 12; pair++)
            p.stw(3, int16_t(row * 128 + pair * 4), 21);
    p.li32(3, 0x00510000u); p.stw(3, 0x20, 20);
    p.li32(3, 0x00000080u); p.stw(3, 0x60, 20); p.stw(3, 0x68, 20);
    p.li32(3, 0x04010000u); p.stw(3, 0x08, 20);

    // Enable MSR.EE and run 53C810A SCRIPTS DMA
    p.mfmsr(3); p.ori(3, 3, 0x8000u); p.mtmsr(3); p.sync();
    p.li32(22, 0xC0000000u);
    p.li(3, 0x04); p.stb(3, 0x39, 22);
    p.li(3, 0x00); p.stb(3, 0x2C, 22);
    p.li(3, 0x30); p.stb(3, 0x2D, 22);
    p.li(3, 0x00); p.stb(3, 0x2E, 22);
    p.li(3, 0x00); p.stb(3, 0x2F, 22);
    p.label("wait_scsi"); p.lwz(4, 0x10, 31); p.cmpwi(0, 4, 0); p.beq("wait_scsi");

    // Upload green texture via VROM port (0x9000_0000)
    p.li32(23, 0x90000000u); p.li32(3, 0x00100000u); p.stw(3, 0, 23);

    // Upload yellow texture via CPU FIFO (0x9400_0000)
    p.li32(24, 0x94000000u);
    p.li32(3, 0x10100000u); p.stw(3, 0, 24);
    uint32_t y_hdr = 1u | (1u << 21) | (1u << 22) | (1u << 23) | (1u << 24);
    uint32_t y_hdr_be = ((y_hdr & 0xFFu) << 24) | ((y_hdr & 0xFF00u) << 8) | ((y_hdr >> 8) & 0xFF00u) | (y_hdr >> 24);
    p.li32(3, y_hdr_be); p.stw(3, 0, 24);
    p.li32(3, 0xE0FFE0FFu); p.li(4, 512); p.mtctr(4);
    p.label("fifo_loop"); p.stw(3, 0, 24); p.bdnz("fifo_loop");

    // Enable VBL IRQ, trigger DrawFrame + Real3D Flush
    p.li(3, 0x02); p.stb(3, 0x14, 13);
    p.li32(3, 0x01000000u); p.stw(3, 0x0C, 20);
    p.li32(25, 0x88000000u); p.stw(3, 0, 25);
    p.label("wait_vbl"); p.lwz(4, 0x18, 31); p.cmpwi(0, 4, 0); p.beq("wait_vbl");

    p.li32(26, 0x84000000u);
    p.label("wait_r3d"); p.lwz(4, 0, 26); p.andi_(5, 4, 0x8000u); p.beq("wait_r3d");
    p.label("wait_los"); p.lwz(4, 0x14, 26); p.cmpwi(0, 4, 0); p.beq("wait_los");
    p.stw(4, 0x3C, 31);

    p.li32(3, 0xCAFEBABEu); p.stw(3, 0x00, 31);
    // Leave the original capture sequence intact, then program only
    // Mercury. The other nine TAPs use BYPASS. Eight precede Mercury
    // at TDO, taking 36 instruction bits and eight data bits.
    auto wait_field = [&](int n) {
        const auto loop = "field_" + std::to_string(n);
        p.label(loop); p.lwz(4, 0x18, 31); p.cmpwi(0, 4, n);
        p.beq(loop + "_ready"); p.b(loop); p.label(loop + "_ready");
    };
    auto mode = [&](bool block) {
        emit_jtag_clk(1, 0); emit_jtag_clk(0, 0); emit_jtag_clk(0, 0);
        for (int i = 0; i < 41; ++i) emit_jtag_clk(i == 40, block && i == 8 + 2);
        emit_jtag_clk(1, 0); emit_jtag_clk(0, 0);
    };
    auto draw = [&]() {
        p.li32(3, 0x01000000u); p.stw(3, 0x0C, 20); p.stw(3, 0, 25);
    };
    wait_field(5);
    emit_jtag_clk(1, 0); emit_jtag_clk(1, 0); emit_jtag_clk(0, 0); emit_jtag_clk(0, 0);
    for (int i = 0; i < 46; ++i) {
        const int bit = (i >= 36 && i < 41) ? ((8 >> (i - 36)) & 1) : 1;
        emit_jtag_clk(i == 45, bit);
    }
    emit_jtag_clk(1, 0); emit_jtag_clk(0, 0);
    mode(true);
    draw();
    wait_field(6);
    // Raise the blue plane over the same white clear. Drop it again
    // with the next triangle, after changing the live Mercury mode.
    p.li32(3, 0x00550000u); p.stw(3, 0x20, 20);
    draw();
    wait_field(7);
    draw();
    wait_field(8);
    mode(false);
    wait_field(10);
    p.li32(3, 0x00510000u); p.stw(3, 0x20, 20);
    draw();
    // A P1 input from the bench arrives partway through a scan.
    // Replace the blue pattern in all eight rows, then publish it.
    // The test IRQ handler clobbers r3. A store held until scan end
    // can span VBlank, so keep both data words in untouched registers.
    p.label("poll_p1");
    p.lbz(4, 8, 16); p.cmpwi(0, 4, 0xFE);
    p.beq("pattern"); p.b("poll_p1");
    p.label("pattern");
    p.li32(7, 0x01000000u); p.stw(7, 0x0C, 20);
    p.li32(8, 0x22222222u);
    for (int i = 0; i < 8; ++i) p.stw(8, int16_t(0x20 + i * 4), 18);
    p.stw(7, 0x0C, 20);
    p.label("halt"); p.b("halt");
    p.resolve();

    for (size_t i = 0; i < p.words.size(); i++)
        sim.stage_be32(FIXED_CROM_BASE, 0x701000u + uint32_t(i * 4), p.words[i]);
}

// -----------------------------------------------------------------------------
// Optional local-only VF3 ZIP loader (writes directly to Bank B backing store)
// -----------------------------------------------------------------------------
static bool zip_extract_file(const std::string& zip_path, const std::string& member, std::vector<uint8_t>& out) {
    FILE* f = std::fopen(zip_path.c_str(), "rb");
    if (!f) return false;
    std::fseek(f, 0, SEEK_END);
    long sz = std::ftell(f);
    std::fseek(f, 0, SEEK_SET);
    std::vector<uint8_t> buf(static_cast<size_t>(sz));
    if (std::fread(buf.data(), 1, buf.size(), f) != buf.size()) { std::fclose(f); return false; }
    std::fclose(f);
    auto u16 = [&](size_t o) { return uint16_t(buf[o] | (buf[o + 1] << 8)); };
    auto u32 = [&](size_t o) { return uint32_t(buf[o] | (buf[o + 1] << 8) | (buf[o + 2] << 16) | (buf[o + 3] << 24)); };
    size_t pos = 0;
    while (pos + 30 <= buf.size() && u32(pos) == 0x04034b50u) {
        uint16_t meth = u16(pos + 8);
        uint32_t csz  = u32(pos + 18);
        uint32_t usz  = u32(pos + 22);
        uint16_t nlen = u16(pos + 26);
        uint16_t elen = u16(pos + 28);
        std::string name(reinterpret_cast<const char*>(&buf[pos + 30]), nlen);
        size_t data_off = pos + 30 + nlen + elen;
        if (name == member) {
            out.assign(usz, 0);
            if (meth == 0) {
                std::memcpy(out.data(), &buf[data_off], std::min(csz, usz));
                return true;
            } else if (meth == 8) {
                z_stream zs{};
                zs.next_in = const_cast<Bytef*>(&buf[data_off]);
                zs.avail_in = csz;
                zs.next_out = out.data();
                zs.avail_out = usz;
                if (inflateInit2(&zs, -MAX_WBITS) != Z_OK) return false;
                int rc = inflate(&zs, Z_FINISH);
                inflateEnd(&zs);
                return rc == Z_STREAM_END;
            }
            return false;
        }
        pos = data_off + csz;
    }
    return false;
}

static bool load_vf3_into_bankb(const std::string& path, AxiBankB& axi) {
    auto load_be = [&](const char* files[4], uint32_t base_off) {
        for (int f = 0; f < 4; f++) {
            std::vector<uint8_t> d;
            if (!zip_extract_file(path, files[f], d)) return false;
            for (size_t i = 0; i + 1 < d.size(); i += 2) {
                uint32_t o = base_off + uint32_t((i / 2) * 8 + f * 2);
                axi.mem[o + 0] = d[i + 1];
                axi.mem[o + 1] = d[i + 0];
            }
        }
        return true;
    };
    const char* crom_files[4] = {"epr-19230d.20", "epr-19229d.19", "epr-19228d.18", "epr-19227d.17"};
    if (!load_be(crom_files, FIXED_CROM_BASE + 0x600000u)) return false;
    const char* b0[4] = {"mpr-19196.4", "mpr-19195.3", "mpr-19194.2", "mpr-19193.1"};
    const char* b1[4] = {"mpr-19200.8", "mpr-19199.7", "mpr-19198.6", "mpr-19197.5"};
    const char* b2[4] = {"mpr-19204.12", "mpr-19203.11", "mpr-19202.10", "mpr-19201.9"};
    const char* b3[4] = {"mpr-19208.16", "mpr-19207.15", "mpr-19206.14", "mpr-19205.13"};
    if (!load_be(b0, BANKED_BASE + 0x0000000u)) return false;
    if (!load_be(b1, BANKED_BASE + 0x1000000u)) return false;
    if (!load_be(b2, BANKED_BASE + 0x2000000u)) return false;
    if (!load_be(b3, BANKED_BASE + 0x3000000u)) return false;
    std::memcpy(&axi.mem[FIXED_CROM_BASE], &axi.mem[BANKED_BASE], 0x600000u);
    std::memcpy(&axi.mem[BANKED_BASE + 0x4000000u], &axi.mem[BANKED_BASE], 0x4000000u);
    for (int f = 0; f < 16; f++) {
        char name[32];
        std::snprintf(name, sizeof(name), "mpr-%d.%d", 19211 + f, 26 + f);
        std::vector<uint8_t> d;
        if (!zip_extract_file(path, name, d)) return false;
        for (size_t i = 0; i + 1 < d.size(); i += 2) {
            size_t o = VROM_BASE + (i / 2) * 32 + size_t(f) * 2;
            axi.mem[o + 0] = d[i + 0];
            axi.mem[o + 1] = d[i + 1];
        }
    }
    std::printf("Loaded VF3 ROM into Bank B (first insn = 0x%08X)\n",
                AxiBankB::be32(&axi.mem[FIXED_CROM_BASE + 0x700100u]));
    return true;
}

// Exercise the real path from a PPC write through both 68000s, the high
// ROM window and the network PCM ring. The main sound CPU runs a silent
// program, so only the optional board can account for the stereo samples.
static int dsb2_test(Sim& sim) {
    constexpr uint32_t cfg = REG_BASE + 0xa8, cmd = REG_BASE + 8;
    sim.host_write(cfg, 0x64); // Step 2.1, DSB2, two 16 MiB banks
    sim.host_write(0x06200000, 0x10000000); // SCSP CPU SSP and PC
    sim.host_write(0x06200004, 0x01000060);
    sim.host_write(0x06200100, 0x60fe60fe);
    auto rom = dsb2test::program();
    for (unsigned i = 0; i < rom.size(); i += 2)
        sim.host_write(0x06280000 + 2*i, rom[i] | (uint32_t(rom[i+1]) << 16));

    const auto frame = dsb2test::noise_frame();
    constexpr uint32_t media = 0x23000000 + dsb2test::start;
    for (unsigned i = 0; i < frame.size(); i += 4) {
        uint32_t data = 0;
        for (unsigned j = 0; j < 4; ++j) data |= uint32_t(frame[i+j]) << (8*j);
        // Load at an odd byte offset using overlapping word transactions.
        sim.host_write((media & ~3u) + i, data << 24, 8);
        sim.host_write((media & ~3u) + i + 4, data >> 8, 7);
    }

    Asm p(0xfff00100);
    // Allow time for the main sound board's reset vector copy.
    p.li(3, 512); p.mtctr(3);
    p.label("boot"); p.bdnz("boot");
    p.li32(17, 0xf0080000);
    p.li(3, 0x4e); p.stb(3, 4, 17);
    p.li(3, 5); p.stb(3, 4, 17);
    for (int v : {0x14, 0, 1, 0x23, 0x24, 0, 3, 0x63, 0x74}) {
        p.li(3, v); p.stb(3, 0, 17);
    }
    p.label("wait"); p.b("wait"); p.resolve();
    for (unsigned i = 0; i < p.words.size(); ++i)
        sim.stage_be32(FIXED_CROM_BASE, 0x700100 + 4*i, p.words[i]);
    sim.host_write(cmd, 0x52554e21);
    for (int i = 0; i < 900000; ++i) sim.tick();

    unsigned seq = sim.cap.pcm2_rd32(4096 * 16);
    unsigned base = ((seq - 1) & 63) * 1024;
    unsigned stereo = 0;
    for (unsigned i = 0; i < 128; ++i) {
        uint32_t lr = sim.cap.pcm2_rd32(base + 64 + 4*i);
        if (uint16_t(lr) && (lr >> 16) && uint16_t(lr) != (lr >> 16)) ++stereo;
    }
    uint32_t crc = ::crc32(0, &sim.cap.pcm2_mem[base + 64], 512);
    uint32_t snd = sim.host_read(REG_BASE + 0x68);
    uint32_t echo = sim.host_read(0x062a0000);
    bool ok = sim.top->running && !sim.top->axi_fault && !sim.top->checkstop &&
              (snd & 1) && (snd >> 16) == 9 && echo == 0x0374a55au &&
              seq && stereo > 96 && sim.cap.pcm2_rd32(base) == seq &&
              sim.cap.pcm2_rd32(base + 4) == PCM2_MAGIC &&
              sim.cap.pcm2_rd32(base + 24) == crc;
    std::printf("%s: Step 2.1 DSB2 MIDI and PCM2 (main %08x echo %08x seq %u stereo %u)\n",
                ok ? "PASS" : "FAIL", snd, echo, seq, stereo);
    sim.host_write(cmd, 0x53544f50);
    return ok ? 0 : 1;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    std::string vf3_zip;
    uint64_t max_cycles = 40000000ull;
    for (int i = 1; i < argc; i++) {
        std::string a = argv[i];
        if (a == "--vf3-zip" && i + 1 < argc) vf3_zip = argv[++i];
        else if (a == "--cycles" && i + 1 < argc) max_cycles = std::strtoull(argv[++i], nullptr, 0);
    }

    auto* top = new Vm3_de25_system;
    Sim sim(top);
    sim.cross_window = Verilated::commandArgsPlusMatch("cross-window")[0] != 0;
    top->rst = 1;
    top->memory_reset = 1;
    top->memory_ready = 0;
    top->host_address = 0;
    top->host_byteenable = 0xF;
    top->host_read = 0;
    top->host_write = 0;
    top->host_writedata = 0;
    top->cap_avm_waitrequest = 0;
    top->beacon_valid = 0;
    top->beacon_word = 0;
    top->cap_rst = 0;
    top->guest_hold = 0;
    top->ext_sys_b0 = 0xFF;
    top->ext_sys_b1 = 0xFF;
    top->ext_p1 = 0xFF;
    top->ext_p2 = 0xFF;
    for (int i = 0; i < 8; i++) sim.tick();
    top->rst = 0;
    top->memory_reset = 0;
    top->memory_ready = 1;
    for (int i = 0; i < 4; i++) sim.tick();

    if (Verilated::commandArgsPlusMatch("dsb2")[0]) {
        int result = dsb2_test(sim);
        delete top;
        return result;
    }

    bool vf3_mode = !vf3_zip.empty();
    if (vf3_mode) {
        if (!load_vf3_into_bankb(vf3_zip, sim.axi)) return 2;
        sim.host_write(REG_BASE + 0x08, 0x52554E21u); // RUN!
        for (uint64_t c = 0; c < max_cycles; c++) {
            sim.tick();
            if (c > 0 && c % 1000000ull == 0) {
                uint32_t st = sim.host_read(REG_BASE + 0x04);
                uint32_t pc = sim.host_read(REG_BASE + 0x18);
                uint32_t rc = sim.host_read(REG_BASE + 0x20);
                std::printf("  [cyc %lluM] pc=0x%08X retired=%u status=0x%08X aw=%llu ar=%llu\n",
                            (unsigned long long)(c / 1000000ull), pc, rc, st,
                            (unsigned long long)sim.axi.aw_cnt, (unsigned long long)sim.axi.ar_cnt);
            }
            if (top->checkstop || top->axi_fault) break;
        }
        uint32_t st = sim.host_read(REG_BASE + 0x04);
        uint32_t pc = sim.host_read(REG_BASE + 0x18);
        uint32_t rc = sim.host_read(REG_BASE + 0x20);
        std::printf("VF3 DE25 smoke done: pc=0x%08X retired=%u status=0x%08X checkstop=%u axi_fault=%u\n",
                    pc, rc, st, top->checkstop, top->axi_fault);
        delete top;
        return (top->checkstop || top->axi_fault) ? 1 : 0;
    }

    int fails = 0;
    auto chk = [&](const char* name, bool ok, uint32_t got = 0) {
        std::printf("  %-30s %s (got=0x%08X)\n", name, ok ? "PASS" : "FAIL", got);
        if (!ok) fails++;
    };

    // 1. ID & initial STATUS
    uint32_t id = sim.host_read(REG_BASE + 0x00);
    uint32_t st0 = sim.host_read(REG_BASE + 0x04);
    chk("loader_id_M3L1", id == 0x4D334C31u, id);
    chk("loader_initial_status", (st0 & 0x07u) == 0x01u, st0);

    // 2. Dirty RAM + sentinel ROM/Backup, trigger CLR!, verify RUN! ignored during clear
    sim.host_write(MAIN_RAM_BASE + 0x00u, 0xDEADBEEFu);
    sim.host_write(TG_VRAM_BASE  + 0x00u, 0xBAD01234u);
    sim.host_write(FIXED_CROM_BASE + 0x00u, 0xA55A1234u);
    sim.host_write(BACKUP_BASE   + 0x00u, 0x55AA4321u);
    sim.host_write(REG_BASE + 0x08, 0x434C5221u); // CLR!
    sim.host_write(REG_BASE + 0x08, 0x52554E21u); // RUN! during clear (must be ignored!)
    bool ran_during_clr = (sim.host_read(REG_BASE + 0x04) & 0x02u) != 0;
    uint32_t cst = 0;
    for (int i = 0; i < 10000; i++) {
        cst = sim.host_read(REG_BASE + 0x0C);
        if (cst == 0x4D334302u || cst == 0x4D334303u) break;
    }
    chk("clear_done_and_run_blocked", !ran_during_clr && cst == 0x4D334302u, cst);
    bool clr_ok = (sim.host_read(MAIN_RAM_BASE) == 0u) &&
                  (sim.host_read(TG_VRAM_BASE) == 0u) &&
                  (sim.host_read(FIXED_CROM_BASE) == 0xA55A1234u) &&
                  (sim.host_read(BACKUP_BASE) == 0x55AA4321u);
    chk("clear_preserves_rom_backup", clr_ok, sim.host_read(BACKUP_BASE));

    // 3. Stage clean-room synthetic PPC boot ROM + DMA scene + VROM texture via loader
    stage_synthetic_boot(sim);
    uint32_t rom_chk = sim.host_read(FIXED_CROM_BASE + 0x700100u);
    chk("loader_stage_readback", rom_chk != 0 && rom_chk != 0xFFFFFFFFu && rom_chk != 0xDEADBEEFu, rom_chk);

    // 4. Launch guest with RUN!, verify host writes to ROM are blocked while running
    sim.host_write(REG_BASE + 0x08, 0x52554E21u); // RUN!
    uint32_t st_run = sim.host_read(REG_BASE + 0x04);
    sim.host_write(FIXED_CROM_BASE + 0x700100u, 0x00000000u); // must be blocked!
    uint32_t rom_after = sim.host_read(FIXED_CROM_BASE + 0x700100u);
    chk("run_and_host_write_blocked", (st_run & 0x02u) != 0 && rom_after == rom_chk, rom_after);

    // 4b. Preload 93C46 EEPROM word 0 = 0x1234 via loader while out of guest reset and verify readback
    sim.host_write(REG_BASE + 0x44, 0x1234u);
    sim.host_write(REG_BASE + 0x40, 0x80000000u | 0u); // write addr 0
    sim.host_write(REG_BASE + 0x40, 0u);               // read addr 0
    for (int i = 0; i < 4; i++) sim.tick();
    uint32_t eep0 = sim.host_read(REG_BASE + 0x44);
    chk("loader_eep_preload_rd", eep0 == 0x1234u, eep0);

    // 6. Run until guest finishes sentinel + Real3D finishes a full frame +
    //    at least 2 FVC1 capture frames committed (verifying slot rotation!)
    bool sentinel_hit = false;
    bool r3d_done_seen = false;
    uint32_t max_tris_out = 0;
    uint32_t fc_at_r3d_done = 0;
    uint32_t fc_after_r3d = 0;
    uint32_t observed = 0;
    bool scan_timing_ok = true;
    bool done = false;
    while (sim.cyc < max_cycles) {
        sim.tick();
        if (!sentinel_hit && AxiBankB::be32(&sim.axi.mem[BACKUP_BASE + 0x00]) == 0xCAFEBABEu) {
            sentinel_hit = true;
        }
        if (sentinel_hit && (sim.cyc % 50000ull) == 12345ull) {
            // Stress concurrent req_ldr Bank B read against active posted writes & fb_clr_req
            uint32_t probe = sim.host_read(BACKUP_BASE + 0x00);
            if (probe != 0xBEBAFECA) {
                std::printf("  concurrent_ldr_readback        FAIL (got=0x%08X exp=0xBEBAFECA)\n", probe);
                fails++;
                break;
            }
        }
        if ((sim.cyc & 0x3FFFu) == 0u) {
            uint32_t t_now = sim.host_read(REG_BASE + 0x28);
            if (t_now > max_tris_out) max_tris_out = t_now;
            if (sentinel_hit) {
                uint32_t st = sim.host_read(REG_BASE + 0x04);
                uint32_t px = sim.host_read(REG_BASE + 0x24);
                uint32_t ci = sim.host_read(REG_BASE + 0x10);
                uint32_t fc = ci >> 16;
                if (fc != observed) {
                    // The trailer records the first pixel time, in machine
                    // clocks, before the rest of the 384 rows are written.
                    uint32_t trailer = (ci & 3u) * CAP_SLOT_BYTES + CAP_SLOT_BYTES - 64u;
                    uint64_t first = uint64_t(sim.cap.rd32(trailer + 8)) |
                                     (uint64_t(sim.cap.rd32(trailer + 12)) << 32);
                    const uint64_t since = first - sim.last_scan_tick;
                    // Only scan 2 has a new image. Repeats must wait
                    // for the deadline, even when the queue is empty.
                    const uint64_t window = Sim::deadline - Sim::request_phase;
                    const uint64_t allowance = 65536;
                    const uint32_t fresh = sim.host_read(REG_BASE + 0x74) >> 16;
                    const bool repeat = since >= window && since < window + allowance;
                    const bool ready = sim.cross_window ? since >= allowance && since < window
                                                        : since < allowance;
                    scan_timing_ok &= fc == observed + 1 && fc == sim.scan_ticks &&
                                      first >= sim.last_scan_tick && fresh == unsigned(fc >= 2) &&
                                      (fc == 2 ? ready : repeat);
                    observed = fc;
                }
                if (!r3d_done_seen && px > 1000 && ((st & 0x20u) == 0u)) {
                    r3d_done_seen = true;
                    fc_at_r3d_done = fc;
                }
                if (r3d_done_seen && fc >= (fc_at_r3d_done + 2u) && fc >= 3u) {
                    fc_after_r3d = fc;
                    done = true;
                    break;
                }
            }
        }
        if (top->checkstop || top->axi_fault) break;
    }

    // 7. Verify all Model 3 Step 1.0 checks via Bank B & loader telemetry
    uint32_t st_end  = sim.host_read(REG_BASE + 0x04);
    uint32_t ci_end  = sim.host_read(REG_BASE + 0x10);
    uint32_t cap_seq = sim.host_read(REG_BASE + 0x14);
    uint32_t cap_drp = sim.host_read(REG_BASE + 0x48);
    uint32_t snd_ov  = sim.host_read(REG_BASE + 0xA4);
    uint32_t retire  = sim.host_read(REG_BASE + 0x20);
    uint32_t px_sh   = sim.host_read(REG_BASE + 0x24);
    uint32_t tris    = sim.host_read(REG_BASE + 0x28);
    if (tris > max_tris_out) max_tris_out = tris;

    // Read EEPROM word 3 written by guest PPC
    sim.host_write(REG_BASE + 0x40, 3u);
    for (int i = 0; i < 4; i++) sim.tick();
    uint32_t eep3 = sim.host_read(REG_BASE + 0x44);

    uint32_t pci0  = sim.read_be32_from_axi(BACKUP_BASE + 0x20);
    uint32_t pci13 = sim.read_be32_from_axi(BACKUP_BASE + 0x24);
    uint32_t pci14 = sim.read_be32_from_axi(BACKUP_BASE + 0x28);
    uint32_t pcid  = sim.read_be32_from_axi(BACKUP_BASE + 0x2C);
    uint32_t jtag  = sim.read_be32_from_axi(BACKUP_BASE + 0x30);
    uint32_t rtc   = sim.read_be32_from_axi(BACKUP_BASE + 0x34);
    uint32_t bank1 = sim.read_be32_from_axi(BACKUP_BASE + 0x38);
    uint32_t los0  = sim.read_be32_from_axi(BACKUP_BASE + 0x3C);
    uint32_t sirq  = sim.read_be32_from_axi(BACKUP_BASE + 0x10);
    uint32_t dstat = sim.read_be32_from_axi(BACKUP_BASE + 0x14);
    uint32_t virq  = sim.read_be32_from_axi(BACKUP_BASE + 0x18);
    uint16_t tex0  = uint16_t(sim.axi.mem[0x03000000u] | (sim.axi.mem[0x03000001u] << 8));
    // x=32, y=0 starts the third 512-byte tile in Bank B.
    uint16_t tex32 = uint16_t(sim.axi.mem[0x03000400u] | (sim.axi.mem[0x03000401u] << 8));

    chk("boot_sentinel_cafebabe", sentinel_hit && !top->checkstop, AxiBankB::be32(&sim.axi.mem[BACKUP_BASE]));
    chk("no_axi_fault_or_drops", (st_end & ((1u << 2) | (1u << 3) | (1u << 7))) == 0u && cap_drp == 0u, st_end);
    chk("snd_overruns_zero", snd_ov == 0u, snd_ov);
    chk("mpc105_dev0_13_14_dir",
        pci0 == 0x57100100u && pci13 == 0xDB11C316u && pci14 == 0x00100100u && pcid == 0x11223344u, pci13);
    chk("jtag_mars01_idcode", jtag == 0x116C6057u, jtag);
    chk("rtc_72421_battery_ok", rtc == 0x03u, rtc);
    chk("crom_bank1_switch", bank1 == 0xBA01C0DEu, bank1);
    chk("io_5649_eeprom_93c46", eep3 == 0x5AA5u, eep3);
    chk("scsi_dma_irq_serviced", sirq >= 1 && dstat == 0x84u, (sirq << 8) | dstat);
    chk("vbl_irq_serviced", virq >= 1, virq);
    chk("tex_vrom_and_cpu_fifo", tex0 == 0x83E0u && tex32 == 0xFFE0u, (uint32_t(tex0) << 16) | tex32);
    chk("telemetry_stats", retire > 100 && max_tris_out >= 1 && px_sh > 1000, px_sh);
    uint32_t los0_le = ((los0 & 0xFFu) << 24) | ((los0 & 0xFF00u) << 8) | ((los0 >> 8) & 0xFF00u) | (los0 >> 24);
    float los0_f = f2b_f(los0_le);
    chk("r3d_los0_hit", los0_f > 0.20f && los0_f < 0.30f, los0_le);

    // 8. Native FES CPU-HDMI FVC1 capture contract checks
    uint32_t slot_idx = ci_end & 3u;
    uint32_t s_base   = slot_idx * CAP_SLOT_BYTES;
    uint32_t t_base   = s_base + (CAP_SLOT_BYTES - 64u);
    uint32_t t_seq    = sim.cap.rd32(t_base + 0);
    uint32_t t_dims   = sim.cap.rd32(t_base + 4);
    uint64_t t_stamp  = uint64_t(sim.cap.rd32(t_base + 8)) | (uint64_t(sim.cap.rd32(t_base + 12)) << 32);
    uint32_t t_magic  = sim.cap.rd32(t_base + 16);
    uint32_t t_ptok   = sim.cap.rd32(t_base + 24);
    uint32_t t_pmeta  = sim.cap.rd32(t_base + 28);
    uint32_t t_ftok   = sim.cap.rd32(t_base + 40);
    uint32_t t_fmagic = sim.cap.rd32(t_base + 44);
    uint32_t s0_bval  = sim.cap.rd32((CAP_SLOT_BYTES - 64u) + 32);
    uint32_t s0_bmag  = sim.cap.rd32((CAP_SLOT_BYTES - 64u) + 36);

    bool beacon_ok = (s0_bmag == RAST_MAGIC) && (s0_bval == sim.cap.beacon_sent);
    bool slot_ok   = done && (t_seq != 0) && (t_seq == cap_seq) &&
                     (t_dims == ((uint32_t(SCREEN_H) << 16) | uint32_t(SCREEN_W))) &&
                     (t_stamp > 0) && (t_magic == FVC1_MAGIC) &&
                     (t_ptok == t_seq) && ((t_pmeta & 0x3FFu) == uint32_t(SCREEN_H)) &&
                     (t_ftok == t_seq) && (t_fmagic == FVC1_MAGIC) &&
                     (sim.cap.page_violations == 0) && (sim.cap.range_violations == 0);
    const uint32_t frames = sim.host_read(REG_BASE + 0x74);
    chk("one_render_and_one_fresh_scan", frames == 0x00010001u, frames);
    chk(sim.cross_window ? "dispatch_inside_window" : "one_capture_per_raster",
        scan_timing_ok && fc_after_r3d == sim.scan_ticks, observed);
    chk("fvc1_rast_beacon", beacon_ok, s0_bval);
    chk("fvc1_slot_committed", slot_ok, t_magic);
    chk("fvc1_slot_rotation", fc_after_r3d >= 2u && (ci_end >> 16) >= 2u, ci_end);

    auto fvc_px = [&](int x, int y) {
        return sim.cap.rd32(s_base + uint32_t(y) * CAP_STRIDE_B + uint32_t(x) * 4u);
    };
    uint32_t p_fg = fvc_px(176, 176);
    uint32_t p_3d = fvc_px(248, 192);
    uint32_t p_bg = fvc_px(10, 10);
    auto is_mag = [](uint32_t p) { return ((p >> 16) & 0xFF) >= 240 && ((p >> 8) & 0xFF) == 0 && (p & 0xFF) >= 240; };
    auto is_red = [](uint32_t p) { return ((p >> 16) & 0xFF) >= 220 && ((p >> 8) & 0xFF) <= 30 && (p & 0xFF) <= 30; };
    auto is_blu = [](uint32_t p) { return ((p >> 16) & 0xFF) == 0 && ((p >> 8) & 0xFF) == 0 && (p & 0xFF) >= 120; };
    chk("fvc1_2d_fg_above_3d", is_mag(p_fg), p_fg);
    chk("fvc1_3d_red_triangle", is_red(p_3d), p_3d);
    chk("fvc1_2d_bg_below_3d", is_blu(p_bg), p_bg);
    chk("fast_clear_exact_once",
        sim.axi.clr_fb_bursts == 1488u && sim.axi.clr_ds_bursts == 1488u,
        uint32_t((sim.axi.clr_fb_bursts << 16) | (sim.axi.clr_ds_bursts & 0xFFFFu)));

    chk("clear_order_and_spare_isolation", sim.axi.clear_order_ok && sim.axi.spare_bursts > 0,
        uint32_t(sim.axi.spare_bursts));
    sim.axi.check_first_clear = false;

    // 8a. Native FES PCM2 stereo 48 kHz audio ring CRC check
    uint32_t p2_head_seq = sim.cap.pcm2_rd32(4096u * 16u + 0u);
    uint32_t p2_head_mag = sim.cap.pcm2_rd32(4096u * 16u + 4u);
    uint32_t p2_slot     = (p2_head_seq > 0) ? ((p2_head_seq - 1u) & 63u) : 0u;
    uint32_t p2_sb       = p2_slot * 1024u;
    uint32_t p2_s_seq    = sim.cap.pcm2_rd32(p2_sb + 0u);
    uint32_t p2_s_mag    = sim.cap.pcm2_rd32(p2_sb + 4u);
    uint32_t p2_s_rate   = sim.cap.pcm2_rd32(p2_sb + 20u);
    uint32_t p2_s_crc    = sim.cap.pcm2_rd32(p2_sb + 24u);
    uint32_t p2_s_ch     = sim.cap.pcm2_rd32(p2_sb + 28u);
    uint32_t p2_want_crc = uint32_t(::crc32(0L, Z_NULL, 0));
    p2_want_crc = uint32_t(::crc32(p2_want_crc, &sim.cap.pcm2_mem[p2_sb + 64u], 512u));
    bool pcm2_ok = (p2_head_seq >= 1u) && (p2_head_mag == PCM2_MAGIC) &&
                   (p2_s_seq == p2_head_seq) && (p2_s_mag == PCM2_MAGIC) &&
                   (p2_s_rate == 48000u) && (p2_s_ch == 2u) &&
                   (p2_s_crc == p2_want_crc);
    chk("pcm2_audio_ring_crc_ok", pcm2_ok, p2_head_seq);

    // Follow the five images all the way through 2D composition.
    // Once the blue plane covers white, the old triangle and the
    // uncovered white must both stay hidden until the new scene.
    uint32_t last = ci_end >> 16;
    unsigned blanks = 0, covered = 0, resumed = 0;
    bool complete = true;
    while (sim.cyc < max_cycles && resumed < 2) {
        sim.tick();
        if ((sim.cyc & 0x3fffu) != 0) continue;
        const uint32_t ci = sim.host_read(REG_BASE + 0x10);
        if ((ci >> 16) == last) continue;
        complete &= (ci >> 16) == last + 1;
        last = ci >> 16;
        s_base = (ci & 3u) * CAP_SLOT_BYTES;
        const auto center = fvc_px(248, 192);
        const auto corner = fvc_px(10, 10);
        complete &= is_mag(fvc_px(176, 176));
        if ((center & 0xffffffu) == 0xffffffu) {
            complete &= (corner & 0xffffffu) == 0xffffffu && !covered && !resumed;
            ++blanks;
        } else if (is_blu(center)) {
            complete &= is_blu(corner) && blanks && !resumed;
            ++covered;
        } else {
            complete &= is_red(center) && is_blu(corner);
            if (blanks) {
                complete &= covered != 0;
                ++resumed;
            }
        }
        if (last > 16) break;
    }
    const auto totals = sim.host_read(REG_BASE + 0x74);
    chk("mercury_block_and_resume", complete && blanks == 1 && covered == 5 && resumed == 2, blanks);
    chk("capture_after_block", last == sim.scan_ticks && !sim.cap.page_violations &&
        !sim.cap.range_violations, last);
    chk("five_completed_scenes", totals == 0x00050005, totals);

    // The full height at x=10 is a repeating 8x8 pattern. Change
    // it after the first 96 rows have reached the capture. The old
    // frame must stay blue through its final row. The next one must
    // show the new magenta background through its final row.
    const auto next_slot = (s_base + CAP_SLOT_BYTES) % CAP_WIN_BYTES;
    const auto progress = next_slot + CAP_SLOT_BYTES - 64u + 24u;
    auto reached_stripe = [&]() {
        return sim.cap.rd32(progress) == last + 1 &&
               (sim.cap.rd32(progress + 4) & 0x3FFu) == 96;
    };
    while (sim.cyc < max_cycles && !reached_stripe()) sim.tick();
    chk("pattern_scan_at_row_96", reached_stripe(), sim.cap.rd32(progress));
    sim.host_write(REG_BASE + 0x34, 0xFFFFFEFFu);
    for (unsigned frame = 0; frame < 2; ++frame) {
        uint32_t ci = 0;
        while (sim.cyc < max_cycles) {
            sim.tick();
            if ((sim.cyc & 0xFFFu) != 0) continue;
            ci = sim.host_read(REG_BASE + 0x10);
            if ((ci >> 16) != last) break;
        }
        chk("pattern_scan_progress", (ci >> 16) == last + 1, ci);
        last = ci >> 16;
        s_base = (ci & 3u) * CAP_SLOT_BYTES;
        unsigned correct = 0;
        for (int y = 0; y < SCREEN_H; ++y)
            correct += frame ? is_mag(fvc_px(10, y)) : is_blu(fvc_px(10, y));
        chk(frame ? "next_pattern" : "stable_pattern", correct == SCREEN_H, correct);
    }
    chk("pattern_capture_ok", !sim.cap.page_violations && !sim.cap.range_violations &&
        !top->axi_fault && !top->checkstop, last);

    // 8b. Verify guest_hold halts running guest while keeping loader accessible
    top->guest_hold = 1;
    sim.tick();
    sim.tick();
    uint32_t st_hold = sim.host_read(REG_BASE + 0x04);
    uint32_t id_hold = sim.host_read(REG_BASE + 0x00);
    chk("guest_hold_halts_and_loader_ok", (st_hold & 0x02u) == 0u && id_hold == 0x4D334C31u, st_hold);
    top->guest_hold = 0;
    sim.tick();
    sim.host_write(REG_BASE + 0x08, 0x52554E21u); // RUN! again for STOP test

    // 9. STOP command
    sim.host_write(REG_BASE + 0x08, 0x53544F50u); // STOP
    uint32_t st_stop = sim.host_read(REG_BASE + 0x04);
    chk("loader_stop_halts_guest", (st_stop & 0x02u) == 0u, st_stop);

    std::printf("%s: m3_de25_system (cyc=%llu, aw=%llu, ar=%llu, cap_beats=%llu, cap_frames=%u, %d failures)\n",
                fails ? "FAIL" : "PASS",
                (unsigned long long)sim.cyc,
                (unsigned long long)sim.axi.aw_cnt,
                (unsigned long long)sim.axi.ar_cnt,
                (unsigned long long)sim.cap.beats_written,
                last, fails);
    delete top;
    return fails ? 1 : 0;
}
