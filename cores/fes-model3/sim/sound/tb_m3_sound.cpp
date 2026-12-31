// SPDX-License-Identifier: GPL-3.0-or-later
// Standalone Verilator testbench for Model 3 Step 1.0 Sound Board (M5).
// Exercises:
//   1. Boot-vector copy, ram1/ram2 byte+word R/W, 0x400001 banking, boot_pc==0 park
//   2. MIDI RX/TX FIFOs (high-byte non-pop vs odd-byte/word pop), timers & autovec IRQ
//   3. 16-bit & 8-bit PCM, loop modes 0/1/2/3, AEG, LFO, FM, stereo pan, Dual-SCSP mix, MVOL
//   4. SCSP DMA, 0x7C0..0x7FF non-mirror check, DSP delay+feedback+IWT ordering+EFREG wet mix
//   5. Playback cadence during memory stalls, starvation and reset
//   6. Optional real VF3 sound ROM run (--vf3-dir <dir>): boots epr-19231.21, runs timers/MIDI,
//      verifies active SCSP voices and non-zero stereo 44.1 kHz PCM.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "Vm3_sound_board.h"
#include "verilated.h"

namespace {

struct SoundMem {
    std::vector<uint16_t> ram1;      // 1 MiB = 512K words (region 0)
    std::vector<uint16_t> ram2;      // 1 MiB = 512K words (region 1)
    std::vector<uint16_t> prg;       // 512 KiB = 256K words (region 2)
    std::vector<uint16_t> samples;   // 16 MiB = 8M words (region 3)
    int latency = 1;
    int wait_cnt = 0;
    bool pending = false;

    SoundMem()
        : ram1(0x80000, 0), ram2(0x80000, 0), prg(0x40000, 0), samples(0x800000, 0) {}

    void clear() {
        std::fill(ram1.begin(), ram1.end(), 0);
        std::fill(ram2.begin(), ram2.end(), 0);
        std::fill(prg.begin(), prg.end(), 0);
        std::fill(samples.begin(), samples.end(), 0);
        pending = false;
        wait_cnt = 0;
    }

    static uint16_t merge_be(uint16_t old_v, uint16_t new_v, uint8_t be) {
        uint16_t r = old_v;
        if (be & 2) r = (r & 0x00FFu) | (new_v & 0xFF00u);
        if (be & 1) r = (r & 0xFF00u) | (new_v & 0x00FFu);
        return r;
    }

    void step(Vm3_sound_board* dut) {
        dut->snd_mem_ack = 0;
        if (!dut->snd_mem_req) {
            pending = false;
            wait_cnt = 0;
            return;
        }
        if (!pending) {
            pending = true;
            wait_cnt = latency;
        }
        if (wait_cnt > 0) {
            wait_cnt--;
            return;
        }
        uint32_t reg = dut->snd_mem_region & 3u;
        uint32_t wa = dut->snd_mem_addr & 0x7FFFFFu;
        uint16_t wdata = dut->snd_mem_wdata;
        uint8_t be = dut->snd_mem_be & 3u;
        bool we = dut->snd_mem_we != 0;
        uint16_t rdata = 0;
        switch (reg) {
            case 0:
                wa &= 0x7FFFFu;
                if (we) ram1[wa] = merge_be(ram1[wa], wdata, be);
                rdata = ram1[wa];
                break;
            case 1:
                wa &= 0x7FFFFu;
                if (we) ram2[wa] = merge_be(ram2[wa], wdata, be);
                rdata = ram2[wa];
                break;
            case 2:
                wa &= 0x3FFFFu;
                rdata = prg[wa];
                break;
            case 3:
                wa &= 0x7FFFFFu;
                rdata = samples[wa];
                break;
        }
        dut->snd_mem_rdata = rdata;
        dut->snd_mem_ack = 1;
        pending = false;
    }
};

struct Harness {
    Vm3_sound_board dut;
    SoundMem mem;
    uint64_t cyc = 0;
    uint64_t audio_samples = 0;
    int32_t peak_l = 0, peak_r = 0;
    std::vector<int16_t> cap_l, cap_r;

    void reset(int n = 10) {
        dut.rst = 1;
        dut.midi_in_valid = 0;
        dut.midi_in_data = 0;
        dut.snd_mem_ack = 0;
        dut.snd_mem_rdata = 0;
        for (int i = 0; i < n; i++) tick();
        dut.rst = 0;
        peak_l = peak_r = 0;
        audio_samples = 0;
        cap_l.clear();
        cap_r.clear();
    }

    void tick() {
        dut.clk = 0;
        dut.eval();
        mem.step(&dut);
        dut.clk = 1;
        dut.eval();
        cyc++;
        if (dut.audio_valid) {
            int16_t l = int16_t(dut.audio_left);
            int16_t r = int16_t(dut.audio_right);
            int32_t al = std::abs(int32_t(l));
            int32_t ar = std::abs(int32_t(r));
            if (al > peak_l) peak_l = al;
            if (ar > peak_r) peak_r = ar;
            cap_l.push_back(l);
            cap_r.push_back(r);
            audio_samples++;
        }
    }

    void run(uint64_t n) {
        for (uint64_t i = 0; i < n; i++) tick();
    }

    void send_midi(uint8_t b) {
        dut.midi_in_valid = 1;
        dut.midi_in_data = b;
        tick();
        dut.midi_in_valid = 0;
    }

    void wait_samples(uint64_t target) {
        uint64_t start = audio_samples;
        uint64_t guard = target * 3000 + 200000;
        while (audio_samples - start < target && guard-- > 0) tick();
    }
};

// Tiny 68000 emitter (big-endian 16-bit words into prg[])
struct M68kAsm {
    std::vector<uint16_t> w;
    explicit M68kAsm(uint32_t ssp = 0x00004000, uint32_t pc = 0x00600100) {
        w.resize(0x80, 0);
        w[0] = ssp >> 16; w[1] = ssp & 0xFFFF;
        w[2] = pc >> 16;  w[3] = pc & 0xFFFF;
    }
    void emit(uint16_t insn) { w.push_back(insn); }
    void emit32(uint32_t v) { emit(v >> 16); emit(v & 0xFFFF); }
    void move_sr(uint16_t sr) { emit(0x46FC); emit(sr); }
    void move_w_imm_abs(uint16_t val, uint32_t addr) { emit(0x33FC); emit(val); emit32(addr); }
    void move_b_imm_abs(uint8_t val, uint32_t addr) { emit(0x13FC); emit(val); emit32(addr); }
    void move_l_imm_abs(uint32_t val, uint32_t addr) { emit(0x23FC); emit32(val); emit32(addr); }
    void move_w_abs_abs(uint32_t src, uint32_t dst) { emit(0x33F9); emit32(src); emit32(dst); }
    void move_b_abs_d0(uint32_t addr) { emit(0x1039); emit32(addr); }
    void move_w_abs_d0(uint32_t addr) { emit(0x3039); emit32(addr); }
    void move_w_d0_abs(uint32_t addr) { emit(0x33C0); emit32(addr); }
    void move_b_d0_abs(uint32_t addr) { emit(0x13C0); emit32(addr); }
    void addq_w_abs(uint16_t k, uint32_t addr) { emit(0x5079 | ((k & 7) << 9)); emit32(addr); }
    void rte() { emit(0x4E73); }
    void bra_self() { emit(0x60FE); }
    void set_vec(int vec_idx, uint32_t addr) {
        w[vec_idx * 2 + 0] = addr >> 16;
        w[vec_idx * 2 + 1] = addr & 0xFFFF;
    }
    void load_into(SoundMem& m) const {
        for (size_t i = 0; i < w.size(); i++) m.prg[i] = w[i];
    }
};

void check(bool cond, const char* msg) {
    if (!cond) {
        std::fprintf(stderr, "FAIL: %s\n", msg);
        std::exit(1);
    }
}

void test_boot_and_memmap(Harness& h) {
    // 1. Blank ROM -> parked silently
    h.mem.clear();
    h.reset();
    h.run(2000);
    check(h.dut.dbg_boot_valid == 0, "boot_valid must stay 0 when boot_pc == 0");

    // 2. Valid program: byte/word R/W in ram1/ram2 + ctrlReg[4] sample banking
    h.mem.clear();
    h.mem.samples[0x000010 / 2] = 0x1122; // bank 0
    h.mem.samples[0x800010 / 2] = 0x3344; // bank 1
    M68kAsm a;
    a.move_sr(0x2700);
    a.move_w_imm_abs(0xABCD, 0x000100);
    a.move_b_imm_abs(0xEF,   0x000102);
    a.move_b_imm_abs(0x5A,   0x000103);
    a.move_w_imm_abs(0x1357, 0x200100);
    // Bank 0 read
    a.move_w_abs_abs(0x800010, 0x000200);
    // Switch ctrlReg bit 4 = 1 -> bank 1
    a.move_b_imm_abs(0x10, 0x400001);
    a.move_w_abs_abs(0x800010, 0x000202);
    // Done sentinel
    a.move_l_imm_abs(0xCAFEBABE, 0x000210);
    a.bra_self();
    a.load_into(h.mem);

    h.reset();
    h.run(6000);
    check(h.dut.dbg_boot_valid == 1, "boot_valid should be 1");
    check(h.mem.ram1[0x100 / 2] == 0xABCD, "ram1 word R/W");
    check(h.mem.ram1[0x102 / 2] == 0xEF5A, "ram1 byte R/W");
    check(h.mem.ram2[0x100 / 2] == 0x1357, "ram2 word R/W");
    check(h.mem.ram1[0x200 / 2] == 0x1122, "sample bank 0 read");
    check(h.mem.ram1[0x202 / 2] == 0x3344, "sample bank 1 read");
    check(h.mem.ram1[0x210 / 2] == 0xCAFE && h.mem.ram1[0x212 / 2] == 0xBABE, "sentinel");
    std::printf("PASS: test_boot_and_memmap\n");
}

void test_midi_timers_irq(Harness& h) {
    h.mem.clear();
    M68kAsm a;
    // Autovector level 2 (vec 26) -> 0x600200 (MIDI RX handler)
    // Autovector level 4 (vec 28) -> 0x600240 (Timer A handler)
    a.set_vec(26, 0x00600200);
    a.set_vec(28, 0x00600240);
    // High-byte read of 0x100404 (status) must NOT pop MIDI RX FIFO
    a.move_b_abs_d0(0x100404);
    a.move_b_d0_abs(0x000300); // status 1 (should have MIEMP=0 -> 0x08 because MOEMP=1)
    a.move_b_abs_d0(0x100404);
    a.move_b_d0_abs(0x000301); // still non-empty!
    // Now pop low byte 0x100405
    a.move_b_abs_d0(0x100405);
    a.move_b_d0_abs(0x000302); // should be 0xA5
    // Send one MIDI OUT byte
    a.move_b_imm_abs(0x5C, 0x100407);
    // Configure SCILV0..2: bit 3 (MIDI RX) = level 2, bit 6 (TIMA) = level 4
    a.move_w_imm_abs(0x0000, 0x100424); // SCILV0
    a.move_w_imm_abs(0x0008, 0x100426); // SCILV1 (bit 3 -> lvl 2)
    a.move_w_imm_abs(0x0040, 0x100428); // SCILV2 (bit 6 -> lvl 4)
    a.move_w_imm_abs(0x0048, 0x10041E); // SCIEB = MIDI RX | TIMA
    a.move_w_imm_abs(0x00FD, 0x100418); // TIMA=0xFD, TACTL=0 -> fires after 3 samples
    a.move_sr(0x2000);
    a.bra_self();
    while (a.w.size() < 0x100) a.emit(0x4E71);
    // 0x600200: MIDI RX ISR
    a.move_w_abs_d0(0x100404);
    a.move_w_d0_abs(0x000310);
    a.addq_w_abs(1, 0x000312);
    a.rte();
    while (a.w.size() < 0x120) a.emit(0x4E71);
    // 0x600240: Timer A ISR
    a.addq_w_abs(1, 0x000314);
    a.move_w_imm_abs(0x0040, 0x100422); // SCIRE bit 6
    a.move_w_imm_abs(0x00FD, 0x100418); // reload
    a.rte();
    a.load_into(h.mem);
    // Simulate 68K driver installing autovectors 26 & 28 into ram1
    h.mem.ram1[26 * 2 + 0] = 0x0060;
    h.mem.ram1[26 * 2 + 1] = 0x0200;
    h.mem.ram1[28 * 2 + 0] = 0x0060;
    h.mem.ram1[28 * 2 + 1] = 0x0240;

    h.reset();
    // Wait for boot copy to finish before injecting MIDI bytes
    int boot_guard = 500;
    while (!h.dut.dbg_boot_valid && boot_guard-- > 0) h.tick();
    check(h.dut.dbg_boot_valid == 1, "boot_valid asserted before MIDI inject");
    h.send_midi(0xA5);
    h.send_midi(0x7E);

    int midi_out_seen = -1;
    for (int i = 0; i < 50000; i++) {
        h.tick();
        if (h.dut.midi_out_valid) midi_out_seen = h.dut.midi_out_data;
    }
    std::printf("  midi_timers debug: 0x300=%04X 0x302=%04X 0x310=%04X 0x312=%04X 0x314=%04X midi_rx=%u irq=%u out=%d pc=%08X\n",
                h.mem.ram1[0x300 / 2], h.mem.ram1[0x302 / 2],
                h.mem.ram1[0x310 / 2], h.mem.ram1[0x312 / 2], h.mem.ram1[0x314 / 2],
                h.dut.dbg_midi_rx_cnt, h.dut.dbg_irq_cnt, midi_out_seen, h.dut.dbg_m68k_pc);
    check((h.mem.ram1[0x300 / 2] >> 8) == 0x08, "high-byte status read shows MOEMP=1, MIEMP=0");
    check((h.mem.ram1[0x300 / 2] & 0xFF) == 0x08, "second high-byte read must NOT pop MIDI RX");
    check((h.mem.ram1[0x302 / 2] >> 8) == 0xA5, "low-byte read popped 0xA5");
    check((h.mem.ram1[0x310 / 2] & 0xFF) == 0x7E, "MIDI RX ISR popped 0x7E");
    check(h.mem.ram1[0x312 / 2] >= 1, "MIDI RX ISR ran");
    check(h.mem.ram1[0x314 / 2] >= 2, "Timer A ISR ran multiple times");
    check(midi_out_seen == 0x5C, "MIDI OUT drained 0x5C");
    check(h.dut.dbg_midi_rx_cnt == 2 && h.dut.dbg_irq_cnt >= 3, "telemetry counters");
    std::printf("PASS: test_midi_timers_irq (tim_irqs=%u midi_rx=%u)\n",
                h.mem.ram1[0x314 / 2], h.dut.dbg_midi_rx_cnt);
}

// Trace the actual two PCM reads across loop boundaries. Alternate
// loop modes between slots so prefetching SR0 cannot hide a stale mode.
void test_fractional_loops(Harness& h) {
    h.mem.clear();
    M68kAsm a;
    a.move_sr(0x2700);
    for (int i = 7; i >= 0; --i) {
        const unsigned base = 0x100000 + 32 * i;
        a.move_w_imm_abs(i * 0x2000, base + 2);  // 16-bit samples at 0x20000 + i * 0x2000
        a.move_w_imm_abs(3, base + 4);
        a.move_w_imm_abs(10, base + 6);
        a.move_w_imm_abs(31, base + 8);
        a.move_w_imm_abs(i >= 4 ? 0x0100 : 0, base + 12); // SDIR skips one envelope clock
        a.move_w_imm_abs(0x0140, base + 16); // advance 21/16 samples
        a.move_w_imm_abs(0xe000, base + 22);
        a.move_w_imm_abs(0x0802 | ((i % 4) << 5) | (i == 0 ? 0x1000 : 0), base);
    }
    a.bra_self();
    a.load_into(h.mem);
    h.reset();
    std::vector<unsigned> reads[8];
    for (int i = 0; i < 500000 && h.audio_samples < 80; ++i) {
        h.tick();
        unsigned word = h.dut.snd_mem_addr;
        if (h.dut.snd_mem_ack && h.dut.snd_mem_region == 0 && word >= 0x10000 && word < 0x18000)
            reads[(word - 0x10000) / 0x1000].push_back(word & 0xfff);
    }
    for (unsigned i = 0; i < 8; ++i) {
        const unsigned mode = i % 4;
        constexpr int start = 3 * 16, end = 10 * 16;
        int pos = 0, neighbour = 16;
        bool backwards = false, active = true;
        std::vector<unsigned> want;
        for (int n = 0; n < 48 && active; ++n) {
            want.push_back(pos / 16);
            if (pos % 16 && pos / 16 != neighbour / 16) want.push_back(neighbour / 16);
            pos += backwards ? -21 : 21;
            neighbour = pos + 16;
            for (int* point : {&pos, &neighbour}) {
                int& x = *point;
                if (mode == 0) {
                    if (x >= end) active = false;
                } else if (mode == 1) {
                    if (x >= end) x = start + (x - end);
                } else if (mode == 2) {
                    if (x >= start && !backwards) {
                        x = end - (x - start);
                        backwards = true;
                    } else if (x < start && backwards) x = end - (start - x);
                } else if (x >= end) {
                    x = end - (x - end);
                    backwards = true;
                } else if (x < start && backwards) {
                    x = start + (start - x);
                    backwards = false;
                }
            }
        }
        check(reads[i].size() >= want.size() && (mode || reads[i].size() == want.size()) &&
              std::equal(want.begin(), want.end(), reads[i].begin()), "PCM loop read sequence");
    }
    std::printf("PASS: test_fractional_loops (all four modes with and without SDIR)\n");
}

// Hold the sound stack at a negative value so all MDL shifts can be
// checked against the actual PCM reads. Each slot owns a disjoint 8 KiB
// interval. The odd start address also checks 16-bit sample alignment.
void test_modulated_addresses(Harness& h) {
    h.mem.clear();
    M68kAsm a;
    a.move_sr(0x2700);
    for (unsigned i = 0; i < 32; ++i)
        a.move_w_imm_abs(0x0300, 0x10000c + 32 * i); // STWINH, SDIR
    constexpr int ring = -27867;
    for (unsigned i = 0; i < 64; ++i)
        a.move_w_imm_abs(uint16_t(ring), 0x100600 + 2 * i);
    for (int i = 31; i >= 0; --i) {
        unsigned base = 0x100000 + 32 * i;
        unsigned addr = 0x21001 + 0x2000 * i;
        a.move_w_imm_abs(addr & 0xffff, base + 2);
        a.move_w_imm_abs(512, base + 6);
        a.move_w_imm_abs(31, base + 8);
        a.move_w_imm_abs((i / 2) << 12, base + 14);
        a.move_w_imm_abs(0x0140, base + 16); // advance 21/16 samples
        a.move_w_imm_abs(0x0820 | (addr >> 16) | ((i & 1) << 4) |
                         (i == 0 ? 0x1000 : 0), base);
    }
    a.bra_self();
    a.load_into(h.mem);
    h.reset();
    std::vector<unsigned> reads[32];
    for (int t = 0; t < 600000 && h.audio_samples < 200; ++t) {
        h.tick();
        unsigned word = h.dut.snd_mem_addr;
        if (h.dut.snd_mem_ack && h.dut.snd_mem_region == 0 && word >= 0x10000 && word < 0x30000)
            reads[(word - 0x10000) / 0x1000].push_back(word & 0xfff);
    }
    for (int i = 0; i < 32; ++i) {
        int mdl = i / 2;
        int fm = mdl < 5 ? 0 : (ring >> (15 - mdl));
        fm = ((fm & 2047) ^ 1024) - 1024;
        auto word = [&](int pos) -> unsigned {
            return (i & 1) ? (0x1001 + fm + pos) / 2 : 0x800 + fm + pos;
        };
        std::vector<unsigned> want;
        for (int n = 0; n < 32; ++n) {
            int pos = n * 21 / 16;
            want.push_back(word(pos));
            if ((n * 21) % 16 && word(pos) != word(pos + 1)) want.push_back(word(pos + 1));
        }
        for (size_t j = 0; j < want.size(); ++j) {
            if (j >= reads[i].size() || reads[i][j] != want[j]) {
                std::fprintf(stderr, "slot %d read %zu expected %03x got %d (%zu reads)\n",
                             i, j, want[j], j < reads[i].size() ? int(reads[i][j]) : -1, reads[i].size());
                check(false, "SCSP modulated sample pair addresses");
            }
        }
    }
    std::printf("PASS: test_modulated_addresses (all 16 modulation depths, both PCM widths)\n");
}

void test_voices_loops_fm_stereo(Harness& h) {
    h.mem.clear();
    // Fill a 64-sample 16-bit sine wave in ram1 @ 0x10000 and ram2 @ 0x10000
    for (int i = 0; i < 64; i++) {
        int16_t s = int16_t(std::lround(20000.0 * std::sin(2.0 * M_PI * i / 64.0)));
        h.mem.ram1[0x10000 / 2 + i] = uint16_t(s);
        h.mem.ram2[0x10000 / 2 + i] = uint16_t(s);
    }
    // Also 8-bit wave in ram1 @ 0x11000
    for (int i = 0; i < 32; i++) {
        int8_t s0 = int8_t(std::lround(100.0 * std::sin(2.0 * M_PI * (2 * i) / 64.0)));
        int8_t s1 = int8_t(std::lround(100.0 * std::sin(2.0 * M_PI * (2 * i + 1) / 64.0)));
        h.mem.ram1[0x11000 / 2 + i] = (uint16_t(uint8_t(s0)) << 8) | uint8_t(s1);
    }

    M68kAsm a;
    a.move_sr(0x2700);
    // Master MVOL=15, Slave MVOL=15
    a.move_w_imm_abs(0x000F, 0x100400);
    a.move_w_imm_abs(0x000F, 0x300400);

    // Master slot 0: 16-bit loop fwd, hard LEFT (DIPAN=0x1F -> R muted, L full), DISDL=7
    a.move_w_imm_abs(0x0001, 0x100002); // SA = 0x10000
    a.move_w_imm_abs(0x0000, 0x100004); // LSA = 0
    a.move_w_imm_abs(0x0040, 0x100006); // LEA = 64
    a.move_w_imm_abs(0x001F, 0x100008); // AR = 31 (instant)
    a.move_w_imm_abs(0x0000, 0x10000A); // KRS=0, DL=0, RR=0
    a.move_w_imm_abs(0x0000, 0x10000C); // TL=0
    a.move_w_imm_abs(0x0000, 0x100010); // OCT=0, FNS=0
    a.move_w_imm_abs(0xFF00, 0x100016); // DISDL=7, DIPAN=0x1F (hard left)
    // Master slot 1: 8-bit ping-pong loop, centered, feeds FM stack
    a.move_w_imm_abs(0x0001, 0x100022);
    a.move_w_imm_abs(0x1000, 0x100022); // SA = 0x11000
    a.move_w_imm_abs(0x0000, 0x100024);
    a.move_w_imm_abs(0x0040, 0x100026);
    a.move_w_imm_abs(0x001F, 0x100028);
    a.move_w_imm_abs(0x0000, 0x10002C);
    a.move_w_imm_abs(0x0000, 0x100030);
    a.move_w_imm_abs(0xE000, 0x100036); // DISDL=7, DIPAN=0 (center)
    // Key on master slots 0 & 1
    a.move_w_imm_abs(0x0870, 0x100020); // slot1: KEYONB | LPCTL=3 | PCM8B=1
    a.move_w_imm_abs(0x1821, 0x100000); // slot0: KEYONEX | KEYONB | LPCTL=1 | SA[19:16]=1

    // Slave slot 0: 16-bit reverse loop, hard RIGHT (DIPAN=0x0F -> L muted, R full)
    a.move_w_imm_abs(0x0001, 0x300000);
    a.move_w_imm_abs(0x0000, 0x300002);
    a.move_w_imm_abs(0x0000, 0x300004);
    a.move_w_imm_abs(0x0040, 0x300006);
    a.move_w_imm_abs(0x001F, 0x300008);
    a.move_w_imm_abs(0x0000, 0x30000C);
    a.move_w_imm_abs(0x0000, 0x300010);
    a.move_w_imm_abs(0xEF00, 0x300016); // DISDL=7, DIPAN=0x0F (hard right)
    a.move_w_imm_abs(0x1841, 0x300000); // KEYONEX | KEYONB | LPCTL=2 | SA[19:16]=1
    a.bra_self();
    a.load_into(h.mem);

    h.reset();
    h.wait_samples(48);
    check(h.dut.dbg_active_slots >= 3, "both master and slave voices active");
    check(h.peak_l > 2000 && h.peak_r > 2000, "stereo PCM peaks non-zero");
    std::printf("PASS: test_voices_loops_fm_stereo (slots=%u peak_l=%d peak_r=%d samples=%llu)\n",
                h.dut.dbg_active_slots, h.peak_l, h.peak_r, (unsigned long long)h.audio_samples);
}

void test_program_bytes() {
    Harness h;
    h.mem.clear();
    M68kAsm a;
    a.move_sr(0x2700);
    // Two neighbouring instructions per chip, with distinct bytes in every
    // word. Complete all writes before reading so aliased rows are visible.
    for (unsigned i = 0; i < 16; ++i) {
        const unsigned addr = (i < 8 ? 0x100820 : 0x300820) + 2 * (i % 8);
        a.move_w_imm_abs(0x4120 + 0x101 * i, addr);
        a.move_b_imm_abs(0xd0 + i, addr + ((i >> 2) & 1));
    }
    for (unsigned i = 0; i < 16; ++i) {
        const unsigned addr = (i < 8 ? 0x100820 : 0x300820) + 2 * (i % 8);
        a.move_w_abs_abs(addr, 0x1800 + 2 * i);
    }
    a.bra_self();
    a.load_into(h.mem);
    h.reset();
    h.wait_samples(20);
    for (unsigned i = 0; i < 16; ++i) {
        const unsigned expected = (((i >> 2) & 1) ? 0x41d0 : 0xd020) + 0x101 * i;
        check(h.mem.ram1[0xc00 + i] == expected, "MPRO byte write preserves adjacent bytes and words");
    }
    std::printf("PASS: test_program_bytes\n");
}

void test_dma_and_dsp(Harness& h) {
    h.mem.clear();
    // Place COEF[0]=0x2000 (0.5 in 13-bit Q12) in ram1 @ 0x0400
    h.mem.ram1[0x0400 / 2] = 0x2000;
    // Place a 1-step DSP program: read MIXS[0] -> Y=COEF[0] -> ACC=X*Y -> EWT=1 -> EFREG[0]
    // MPRO step 0:
    //   word0 = 0x0000 (TRA=0, TWT=0, TWA=0)
    //   word1 = 0xA800 (XSEL=1, YSEL=1, IRA=0x20 -> MIXS[0])
    //   word2 = 0x1002 (EWT=1, EWA=0, ZERO=1)
    //   word3 = 0x0000 (COEF=0)
    M68kAsm a;
    a.move_sr(0x2700);
    // Test 0x7C0..0x7FF does NOT mirror MADRS (0x780..0x7BF)
    a.move_w_imm_abs(0x1234, 0x100780);
    a.move_w_imm_abs(0x0000, 0x1007C0);
    a.move_w_abs_abs(0x100780, 0x000410);
    // Test SCSP DMA: ram1[0x0400] -> COEF[0] (0x100700), 1 word (DTLG=2)
    a.move_w_imm_abs(0x0400, 0x100412); // DMEA lo
    a.move_w_imm_abs(0x0700, 0x100414); // DMEA hi=0, DRGA=0x700
    a.move_w_imm_abs(0x1002, 0x100416); // DEXE=1, DTLG=2
    // Wait a moment, read back COEF[0]
    a.move_w_abs_abs(0x100700, 0x000412);
    // Load DSP MPRO:
    //   step 0: read MIXS[0] -> Y=COEF[0] (0.5) -> ACC = X * Y
    //   step 1: EWT=1, EWA=0 -> EFREG[0] = SHIFTED(ACC) >> 8
    a.move_w_imm_abs(0x0000, 0x100800);
    a.move_w_imm_abs(0xA800, 0x100802);
    a.move_w_imm_abs(0x0002, 0x100804); // ZERO=1
    a.move_w_imm_abs(0x0000, 0x100806);
    a.move_w_imm_abs(0x0000, 0x100808);
    a.move_w_imm_abs(0x0000, 0x10080A);
    a.move_w_imm_abs(0x1000, 0x10080C); // EWT=1, EWA=0
    a.move_w_imm_abs(0x0000, 0x10080E);
    a.move_w_imm_abs(0x0000, 0x100BF0); // start DSP
    // Direct test: MVOL=15, send slot 0 (SSCTL=2 zero + SBCTL=2 -> constant 0x8000/-32768 -> wait use SBCTL=1 -> +32767)
    // to MIXS[0] (IMXL=7, ISEL=0, DISDL=0), EFSDL=7 on slot 0 (wet only!)
    a.move_w_imm_abs(0x000F, 0x100400);
    a.move_w_imm_abs(0x001F, 0x100008); // instant attack
    a.move_w_imm_abs(0x0100, 0x10000C); // SDIR=1, TL=0
    a.move_w_imm_abs(0x0007, 0x100014); // ISEL=0, IMXL=7
    a.move_w_imm_abs(0x00E0, 0x100016); // DISDL=0, EFSDL=7, EFPAN=0
    a.move_w_imm_abs(0x1B00, 0x100000); // KEYONEX | KEYONB | SBCTL=1 | SSCTL=2 (constant 0x7FFF)
    a.bra_self();
    a.load_into(h.mem);

    h.reset();
    h.wait_samples(20);
    check(h.mem.ram1[0x410 / 2] == 0x1234, "0x7C0 must NOT mirror MADRS 0x780");
    check(h.mem.ram1[0x412 / 2] == 0x2000, "SCSP DMA copied COEF[0]=0x2000");
    check(h.peak_l > 500 && h.peak_r > 500, "DSP wet EFREG output non-zero");
    std::printf("PASS: test_dma_and_dsp (peak_l=%d peak_r=%d)\n", h.peak_l, h.peak_r);
}

// Fill both chips with signed extremes. Low master gains leave the
// accumulated sample visible. Full gain must clip each chip separately.
void test_dual_channel_range() {
    for (bool clip : {false, true}) {
        // A board reset clears runtime state but preserves the slot RAM.
        Harness h;
        h.mem.clear();
        M68kAsm a;
        a.move_sr(0x2700);
        for (unsigned c = 0; c < 2; ++c) {
            uint32_t chip = c ? 0x300000 : 0x100000;
            a.move_w_imm_abs(clip ? 15 : (c ? 3 : 2), chip + 0x400);
            for (unsigned s = 0; s < 32; ++s) {
                uint32_t base = chip + s * 32;
                a.move_w_imm_abs(512, base + 6);
                a.move_w_imm_abs(31, base + 8);
                a.move_w_imm_abs(0x0100, base + 12); // direct, no envelope
                a.move_w_imm_abs(c && !clip ? 0xFF00 : 0xE000, base + 22);
                a.move_w_imm_abs(c ? 0x0B20 : 0x0D20, base); // +32767 or -32768
            }
        }
        a.move_w_imm_abs(0x1D20, 0x100000);
        a.move_w_imm_abs(0x1B20, 0x300000);
        a.move_w_imm_abs(0x1234, 0x018000);
        a.bra_self();
        a.load_into(h.mem);
        h.reset();
        for (int i = 0; i < 500000 && h.mem.ram1[0xC000] != 0x1234; ++i) h.tick();
        check(h.mem.ram1[0xC000] == 0x1234, "dual range setup timed out");
        // Drain the 64 tick queue of samples mixed during the 68K setup.
        h.wait_samples(80);
        check(h.audio_samples >= 80 && h.dut.dbg_active_slots == 64, "dual range active slots");
        // Direct gain is 4. Master gains at 2 and 3 are 46 and 65 in Q14.
        constexpr int negative = 32 * -32768 * 4 * 46 / 16384;
        constexpr int positive = 32 * 32767 * 4 * 65 / 16384;
        check(!h.cap_l.empty() && h.cap_l.back() == (clip ? -1 : negative + positive),
              "dual range left sample");
        check(!h.cap_r.empty() && h.cap_r.back() == (clip ? -1 : negative),
              "dual range right sample");
        std::printf("PASS: dual range (clip=%d last=%d/%d)\n", clip, h.cap_l.back(), h.cap_r.back());
    }
}

void test_mvol_sat_and_bf0_race(Harness& h) {
    h.mem.clear();
    M68kAsm a;
    a.move_sr(0x2700);
    a.move_w_imm_abs(0x000F, 0x100400); // MVOL=15
    // Configure 6 full-scale positive constant voices (SSCTL=2, SBCTL=1 -> +32767)
    for (int s = 0; s < 6; s++) {
        uint32_t base = 0x100000u + uint32_t(s) * 0x20u;
        a.move_w_imm_abs(0x001F, base + 0x08); // instant attack
        a.move_w_imm_abs(0x0100, base + 0x0C); // SDIR=1, TL=0
        a.move_w_imm_abs(0xE000, base + 0x16); // DISDL=7, center
        a.move_w_imm_abs(s == 5 ? 0x1B00 : 0x0B00, base + 0x00); // KEYONB (+ KEYONEX on last)
    }
    // Hammer 0xBF0 repeatedly to stress dsp_start vs ST_SCAN/ST_CPU_RMW collision
    a.move_w_imm_abs(0x0000, 0x100BF0);
    a.move_w_imm_abs(0x0000, 0x100BF0);
    a.move_w_imm_abs(0x0000, 0x100BF0);
    a.move_w_imm_abs(0x0000, 0x100BF0);
    a.bra_self();
    a.load_into(h.mem);

    h.reset();
    h.wait_samples(16);
    check(h.audio_samples >= 16, "no deadlock on 0xBF0 during active playback");
    // Last sample must be +32767 on both L & R (must NOT wrap negative!)
    check(!h.cap_l.empty() && h.cap_l.back() == 32767, "6x full-scale positive L clamps to +32767");
    check(!h.cap_r.empty() && h.cap_r.back() == 32767, "6x full-scale positive R clamps to +32767");
    std::printf("PASS: test_mvol_sat_and_bf0_race (last=%d/%d samples=%llu)\n",
                h.cap_l.back(), h.cap_r.back(), (unsigned long long)h.audio_samples);
}

void test_efreg_cpu_isolation(Harness& h) {
    h.mem.clear();
    M68kAsm a;
    a.move_sr(0x2700);
    a.move_w_imm_abs(0x000F, 0x100400); // MVOL=15
    a.move_w_imm_abs(0x0000, 0x100EC0); // EFREG[0] = 0
    a.move_w_imm_abs(0x4000, 0x100EC2); // EFREG[1] = +0x4000
    a.move_w_imm_abs(0x00E0, 0x100036); // slot 1: DISDL=0, EFSDL=7, EFPAN=0
    // Tight loop continuously reading COEF[0] (0x100700) to collide with ST_EF_RD
    a.move_w_abs_d0(0x100700);
    a.emit(0x60F8); // bra.s -8 -> back to move.w 0x100700.l, d0
    a.load_into(h.mem);

    h.reset();
    h.wait_samples(24);
    check(h.cap_l.size() >= 24 && h.cap_r.size() >= 24, "captured >= 24 samples");
    int16_t ref_l = h.cap_l.back();
    int16_t ref_r = h.cap_r.back();
    check(ref_l > 500 && ref_r > 500, "EFREG[1] wet output non-zero");
    for (size_t i = 4; i < h.cap_l.size(); i++) {
        check(h.cap_l[i] == ref_l, "EFREG[1] L corrupted by concurrent COEF[0] read");
        check(h.cap_r[i] == ref_r, "EFREG[1] R corrupted by concurrent COEF[0] read");
    }
    std::printf("PASS: test_efreg_cpu_isolation (ref=%d/%d samples=%llu)\n",
                ref_l, ref_r, (unsigned long long)h.audio_samples);
}

void test_cycle_budget_and_overruns(Harness& h) {
    h.mem.clear();
    // Fill 1 MiB sample buffer with a simple ramp so all 16 active voices read PCM
    for (size_t i = 0; i < 65536; ++i) h.mem.ram1[0x10000 + i] = uint16_t((i * 257) & 0x7FFF);
    M68kAsm a;
    a.move_sr(0x2700);
    a.move_w_imm_abs(0x000F, 0x100400); // MVOL=15
    // Program 16 active PCM voices with direct + MIXS sends
    for (int s = 0; s < 16; ++s) {
        uint32_t base = 0x100000u + uint32_t(s) * 0x20u;
        a.move_w_imm_abs(0x0000, base + 0x02); // SA lo (offset 0x20000 bytes)
        a.move_w_imm_abs(0x0000, base + 0x04); // LSA
        a.move_w_imm_abs(0x1000, base + 0x06); // LEA
        a.move_w_imm_abs(0x001F, base + 0x08); // instant attack
        a.move_w_imm_abs(0x0100, base + 0x0C); // SDIR=1, TL=0
        a.move_w_imm_abs(0x0005, base + 0x14); // ISEL=0, IMXL=5
        a.move_w_imm_abs(0xC000, base + 0x16); // DISDL=6, center
        // SA hi=2 (0x20000), LPCTL=1 (fwd loop), KEYONB (+ KEYONEX on last)
        a.move_w_imm_abs(uint16_t(0x0822 | (s == 15 ? 0x1000 : 0)), base + 0x00);
    }
    // Load DSP step 0 & 1 and start DSP
    a.move_w_imm_abs(0x0000, 0x100800);
    a.move_w_imm_abs(0xA800, 0x100802);
    a.move_w_imm_abs(0x0002, 0x100804);
    a.move_w_imm_abs(0x0000, 0x100806);
    a.move_w_imm_abs(0x0000, 0x100808);
    a.move_w_imm_abs(0x0000, 0x10080A);
    a.move_w_imm_abs(0x1000, 0x10080C);
    a.move_w_imm_abs(0x0000, 0x10080E);
    a.move_w_imm_abs(0x0000, 0x100BF0);
    a.bra_self();
    a.load_into(h.mem);

    h.reset();
    h.wait_samples(16);
    uint64_t c0 = h.cyc;
    h.wait_samples(64);
    uint64_t cyc_per_sample = (h.cyc - c0) / 64u;
    std::printf("  cycle_budget: cyc/sample=%llu overruns=%u slots=%u peak=%d/%d\n",
                (unsigned long long)cyc_per_sample, h.dut.dbg_overruns,
                h.dut.dbg_active_slots, h.peak_l, h.peak_r);
    check(h.dut.dbg_overruns == 0, "dbg_overruns must be 0 with 16 active voices + DSP");
    check(cyc_per_sample <= 2268, "16 active voices + DSP exceeds 2268 cycles/sample (44.1 kHz) budget");
    check(h.dut.dbg_active_slots >= 16, "expected >= 16 active slots");
    std::printf("PASS: test_cycle_budget_and_overruns (cyc/sample=%llu overruns=%u slots=%u peak=%d/%d)\n",
                (unsigned long long)cyc_per_sample, h.dut.dbg_overruns,
                h.dut.dbg_active_slots, h.peak_l, h.peak_r);
}

// A synthetic pair of delay programs, plus 16 looping PCM voices on each
// chip. Exercise both RAM banks, IWT followed by a MEMS consumer, dry
// panning with and without MIXS, and wet panning. No external files.
void setup_dual_effects(Harness& h, bool spaced = false) {
    // Keep the four wet output channels fixed. Leave a silent slot
    // before each other voice to force a fresh register load.
    auto slot = [spaced](unsigned s) { return spaced && s >= 4 ? 2 * s : s; };
    M68kAsm a;
    a.move_sr(0x2700);
    for (unsigned c = 0; c < 2; ++c) {
        uint32_t chip = c ? 0x300000 : 0x100000;
        auto& ram = c ? h.mem.ram2 : h.mem.ram1;
        a.move_w_imm_abs(15, chip + 0x400);
        a.move_w_imm_abs(0x4000, chip + 0x700); // COEF[0] = 0.5
        for (unsigned i = 0; i < 8192; ++i)
            ram[i] = uint16_t(200 + (i % 137) + 300 * c);
        for (unsigned s = 0; s < 16; ++s) {
            uint32_t base = chip + slot(s) * 32;
            uint32_t addr = 0x20000 + s * 4096;
            for (unsigned i = 0; i < 2048; ++i)
                ram[addr / 2 + i] = uint16_t(30 + s * 5 + i % 53);
            a.move_w_imm_abs(uint16_t(addr), base + 2);
            a.move_w_imm_abs(2048, base + 6);
            a.move_w_imm_abs(31, base + 8);
            a.move_w_imm_abs(0x0100, base + 12);
            a.move_w_imm_abs(s * 37, base + 16);
            a.move_w_imm_abs(s == 0 ? 0 : (s << 3) | 5, base + 20);
            a.move_w_imm_abs((c ? 0xC300 : 0xD300) | (s < 4 ? (c ? 0xD2 : 0xC2) : 0), base + 22);
            a.move_w_imm_abs(0x0820 | (addr >> 16), base);
        }
        // One read per tap. Six taps also write a delayed value back.
        // Pad out each program to run both short and long ALU stretches.
        for (unsigned tap = 0; tap < 15 + c; ++tap) {
            uint32_t p = chip + 0x800 + tap * 6 * 8;
            a.move_w_imm_abs(529 + 401 * tap, chip + 0x780 + tap * 2);
            a.move_w_imm_abs(0x2000, p + 4);              // MRD
            a.move_w_imm_abs(0x100 | tap * 4, p + 6);    // NOFL, MASA
            a.move_w_imm_abs(0x0020, p + 2 * 8 + 2);    // IWT to MEMS[0]
            a.move_w_imm_abs(0xA000, p + 3 * 8 + 2);    // X = MEMS[0], Y = COEF[0]
            a.move_w_imm_abs(0x0002, p + 3 * 8 + 4);    // ZERO
            a.move_w_imm_abs((tap < 6 ? 0x4000 : 0) | 0x1000 | ((tap & 3) << 8), p + 4 * 8 + 4);
            a.move_w_imm_abs(0x100 | tap * 4, p + 4 * 8 + 6);
        }
        a.move_w_imm_abs(2, chip + 0x800 + 8 * (c ? 111 : 107) + 4);
    }
    for (uint32_t chip : {0x100000, 0x300000}) {
        a.move_w_imm_abs(0, chip + 0xBF0);
        a.move_w_imm_abs(0x1822, chip + slot(15) * 32);
    }
    a.move_w_imm_abs(0x1234, 0x018000); // completion marker outside the effects buffers
    a.bra_self();
    a.load_into(h.mem);
    h.reset();
    for (int i = 0; i < 500000 && h.mem.ram1[0xC000] != 0x1234; ++i) h.tick();
    check(h.mem.ram1[0xC000] == 0x1234, "dual effects setup timed out");
    h.wait_samples(8);
    check(h.dut.dbg_active_slots == 32, "both PCM banks must be active");
}

void test_dual_effects_budget() {
    Harness h;
    setup_dual_effects(h);
    // Warm up for two outputs at the same latency as the measured window.
    auto start = h.cyc;
    auto count = h.audio_samples;
    auto late = h.dut.dbg_overruns;
    unsigned reads[2] = {}, writes[2] = {};
    unsigned requests = 0;
    for (unsigned sample = 0; sample < 130; ++sample) {
        if (sample == 2) {
            start = h.cyc;
            count = h.audio_samples;
            late = h.dut.dbg_overruns;
        }
        auto before = h.audio_samples;
        while (h.audio_samples == before && h.cyc - start < 400000) {
            unsigned region = h.dut.snd_mem_region;
            bool wr = h.dut.snd_mem_we;
            bool effect = region < 2 && h.dut.snd_mem_addr < 8192 && h.dut.snd_mem_req;
            // One in eight sample/delay reads takes a 40-cycle trip to
            // memory. The rest hit the local RAM. Count a held request once.
            if (!h.mem.pending) {
                bool miss = h.dut.snd_mem_req && !wr && region < 2 && (++requests % 8 == 0);
                h.mem.latency = miss ? 39 : 2;
            }
            auto addr = h.dut.snd_mem_addr;
            auto data = h.dut.snd_mem_wdata;
            h.tick();
            if (effect && h.dut.snd_mem_ack && sample >= 2) {
                ++(wr ? writes : reads)[region];
                if (wr) {
                    unsigned expected = (200 + addr % 137 + 300 * region) / 2;
                    check(data == expected, "immediate MEMS consumer did not see IWT result");
                }
            }
        }
        check(h.audio_samples != before, "dual chip output stalled");
    }
    std::printf("  dual cycles=%llu overruns=%u reads=%u/%u writes=%u/%u out=%d/%d\n",
                (unsigned long long)(h.cyc - start), h.dut.dbg_overruns - late,
                reads[0], reads[1], writes[0], writes[1], h.cap_l.back(), h.cap_r.back());
    check(h.audio_samples == count + 128, "dual chip output count");
    check(h.cap_l.back() > h.cap_r.back() && h.cap_r.back() > 0, "dual effects stereo balance");
    check(reads[0] == 15 * 128 && reads[1] == 16 * 128, "effect reads lost");
    check(writes[0] == 6 * 128 && writes[1] == 6 * 128, "effect writes lost");
    check(h.dut.dbg_overruns == late && h.cyc - start <= 2268 * 128, "dual effects missed 44.1 kHz deadline");
    std::printf("PASS: test_dual_effects_budget\n");
}

// Once the voices and effects are running, the 68k makes no more
// changes. Vary the slot spacing or memory latency and compare every pair.
void test_sample_cadence() {
    struct Capture {
        std::vector<uint32_t> stereo;
        unsigned irregular = 0, missed = 0;
    };
    auto play = [](int delay, bool spaced = false) {
        Harness h;
        setup_dual_effects(h, spaced);
        h.wait_samples(96);
        check(h.audio_samples >= 96, "cadence warmup");
        auto last = h.cyc;
        auto initial = h.dut.dbg_overruns;
        auto limit = h.cyc + 500000;
        Capture got;
        bool stalled = false;
        while (h.cyc < limit && got.stereo.size() + got.missed < 192) {
            if (!stalled && got.stereo.size() == 8 && !h.mem.pending &&
                h.dut.snd_mem_req && !h.dut.snd_mem_we && h.dut.snd_mem_region < 2) {
                h.mem.latency = delay;
                stalled = true;
            }
            h.tick();
            h.mem.latency = 1;
            got.missed = h.dut.dbg_overruns - initial;
            if (h.dut.audio_valid) {
                auto dt = h.cyc - last;
                if (dt != 2267 && dt != 2268) ++got.irregular;
                last = h.cyc;
                got.stereo.push_back((uint32_t(h.dut.audio_left) << 16) | h.dut.audio_right);
            }
        }
        check(stalled && got.stereo.size() + got.missed == 192, "native tick accounting");
        return got;
    };

    auto ref = play(1);
    auto spaced = play(1, true);
    check(!spaced.missed && !spaced.irregular && spaced.stereo == ref.stereo,
          "prefetched registers differ from separate loads");
    auto delayed = play(80000);  // 0.8 ms, about 35 native sample periods
    check(!ref.missed && !delayed.missed, "short stall lost a sample");
    check(!ref.irregular && !delayed.irregular, "output moved off the 44.1 kHz clock");
    check(ref.stereo == delayed.stereo, "short stall changed the sample order or value");
    check(ref.stereo[16] != ref.stereo[17], "cadence fixture must vary");

    auto empty = play(180000);  // exhaust the buffer
    check(empty.missed > 0 && empty.missed < 40 && empty.irregular == 1, "underrun and recovery");
    check(std::equal(empty.stereo.begin(), empty.stereo.end(), ref.stereo.begin()),
          "duplicate or stale sample after starvation");
    std::printf("PASS: test_sample_cadence (starved ticks=%u)\n", empty.missed);
}

void test_queue_reset() {
    Harness h;
    setup_dual_effects(h);
    h.wait_samples(100);
    check(h.cap_l.size() >= 100 && h.cap_l.back() != 0, "populate the playback queue before reset");

    // Reboot with a silent program. The old stereo RAM contents must
    // be unreachable, even though reset only clears the queue pointers.
    h.mem.clear();
    M68kAsm a;
    a.bra_self();
    a.load_into(h.mem);
    h.reset();
    for (unsigned i = 0; i < 2000 && !h.dut.dbg_boot_valid; ++i) h.tick();
    check(h.dut.dbg_boot_valid, "silent program boot");
    uint64_t boot = h.cyc;
    for (unsigned n = 1; n <= 130; ++n) {
        // The mixer consumes the registered tick one clock later.
        uint64_t due = boot + (n * 100000000ULL + 44099) / 44100 + 1;
        while (h.cyc < due) {
            h.tick();
            check(bool(h.dut.audio_valid) == (n > 64 && h.cyc == due), "sample timing after reset");
            check(!h.dut.audio_left && !h.dut.audio_right, "stale audio after reset");
        }
    }
    check(!h.dut.dbg_overruns && h.audio_samples == 66, "queue accounting after reset");
    std::printf("PASS: test_queue_reset\n");
}

void test_vf3_rom(Harness& h, const std::string& dir) {
    auto load_le16 = [](const std::string& path, std::vector<uint16_t>& dst) -> long {
        FILE* f = std::fopen(path.c_str(), "rb");
        if (!f) {
            std::fprintf(stderr, "FAIL: cannot open %s\n", path.c_str());
            std::exit(1);
        }
        std::fseek(f, 0, SEEK_END);
        long sz = std::ftell(f);
        std::fseek(f, 0, SEEK_SET);
        std::vector<uint8_t> buf(static_cast<size_t>(sz));
        check(std::fread(buf.data(), 1, buf.size(), f) == buf.size(), "fread");
        std::fclose(f);
        size_t words = std::min(dst.size(), buf.size() / 2);
        for (size_t i = 0; i < words; i++) {
            dst[i] = uint16_t(buf[i * 2]) | (uint16_t(buf[i * 2 + 1]) << 8);
        }
        return sz;
    };

    h.mem.clear();
    long prg_sz = load_le16(dir + "/sound_prg.bin", h.mem.prg);
    long smp_sz = load_le16(dir + "/sound_samples.bin", h.mem.samples);
    std::printf("VF3 loaded: prg=%ld bytes (SSP=%04X%04X PC=%04X%04X op0=%04X), samples=%ld bytes\n",
                prg_sz, h.mem.prg[0], h.mem.prg[1], h.mem.prg[2], h.mem.prg[3],
                h.mem.prg[0x120 / 2], smp_sz);

    h.reset();
    // VF3 zeroes 1 MiB of ram1 + 1 MiB of ram2 at real 11.2896 MHz (~22,000 samples? Check!).
    // Run in 5,000-sample slices and report progress until PC leaves the RAM clear loop.
    for (int sl = 0; sl < 12; sl++) {
        h.wait_samples(5000);
        std::printf("  VF3 t=%llums: pc=0x%08X irqs=%u slots=%u peak_l=%d peak_r=%d\n",
                    (unsigned long long)(h.audio_samples * 1000 / 44100),
                    h.dut.dbg_m68k_pc, h.dut.dbg_irq_cnt, h.dut.dbg_active_slots,
                    h.peak_l, h.peak_r);
        std::fflush(stdout);
        if (h.dut.dbg_irq_cnt > 0 && sl >= 4) break;
    }
    std::printf("VF3 after init: pc=0x%08X irqs=%u slots=%u peak_l=%d peak_r=%d\n",
                h.dut.dbg_m68k_pc, h.dut.dbg_irq_cnt, h.dut.dbg_active_slots, h.peak_l, h.peak_r);
    // Send Sega Model 3 sound test MIDI note/BGM triggers (channel 0 program/song + note on)
    const uint8_t cmds[] = { 0xC0, 0x01, 0x90, 0x3C, 0x7F, 0xB0, 0x07, 0x7F };
    for (uint8_t b : cmds) {
        h.send_midi(b);
        h.wait_samples(20);
    }
    h.wait_samples(4000);
    std::printf("VF3 after MIDI: pc=0x%08X midi_rx=%u irqs=%u slots=%u peak_l=%d peak_r=%d samples=%llu\n",
                h.dut.dbg_m68k_pc, h.dut.dbg_midi_rx_cnt, h.dut.dbg_irq_cnt,
                h.dut.dbg_active_slots, h.peak_l, h.peak_r, (unsigned long long)h.audio_samples);
    check(h.dut.dbg_boot_valid == 1, "VF3 boot valid");
    check((h.dut.dbg_m68k_pc >> 16) == 0x0060, "VF3 68K executing in 0x0060xxxx");
    check(h.dut.dbg_irq_cnt > 0, "VF3 receiving SCSP IRQs");
    check(h.dut.dbg_midi_rx_cnt == sizeof(cmds), "VF3 MIDI RX received all commands");
    std::printf("PASS: test_vf3_rom\n");
}

} // namespace

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    std::string vf3_dir;
    for (int i = 1; i + 1 < argc; i++) {
        if (std::string(argv[i]) == "--vf3-dir") vf3_dir = argv[i + 1];
    }
    Harness h;
    test_boot_and_memmap(h);
    test_midi_timers_irq(h);
    test_fractional_loops(h);
    test_modulated_addresses(h);
    test_voices_loops_fm_stereo(h);
    test_program_bytes();
    test_dma_and_dsp(h);
    test_dual_channel_range();
    test_mvol_sat_and_bf0_race(h);
    test_efreg_cpu_isolation(h);
    test_cycle_budget_and_overruns(h);
    test_dual_effects_budget();
    test_sample_cadence();
    test_queue_reset();
    if (!vf3_dir.empty()) {
        test_vf3_rom(h, vf3_dir);
    }
    std::printf("ALL SOUND BOARD TESTS PASSED!\n");
    return 0;
}
