// SPDX-License-Identifier: GPL-3.0-or-later
// Boot a small original 68000 program. Only its IRQ1 handler talks to the
// decoder. All observations are from the external bus and stereo outputs.
#include "Vm3_dsb2.h"
#include "m3_dsb2_fixture.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <vector>

using dsb2test::Bytes;
using dsb2test::start;
using Stereo = std::array<int, 2>;
constexpr Stereo dry = {21000, -23000};

static void require(bool ok, const char *name, int cycle = -1) {
    if (!ok) {
        std::fprintf(stderr, "FAIL DSB2 %s (cycle %d)\n", name, cycle);
        std::exit(1);
    }
}

struct Bench {
    Vm3_dsb2 d;
    const Bytes frame = dsb2test::noise_frame();
    const std::array<uint16_t, 0x128> rom = dsb2test::program();
    std::array<uint16_t, 0x10000> ram{};
    unsigned clocks = 0, scsp = 0, words = 0, waits = 0, stalls = 0;
    unsigned held_addr = 0, held_region = 0, held_be = 0, held_data = 0;
    bool held_write = false;
    unsigned bank = 7;

    Bench() {
        d.clk = 0;
        d.enable = 0;
        d.banked = 1;
        d.dsb1_mode = 0;
        d.scsp_req = d.scsp_we = 0;
        d.scsp_region = 3;
        d.scsp_be = 3;
        d.scsp_addr = 0x123;
        d.scsp_wdata = 0xabcd;
        d.scsp_left = dry[0];
        d.scsp_right = dry[1];
        d.midi_valid = 0;
        d.mem_ack = d.mem_rdata = 0;
        reset();
    }

    void reset() {
        d.rst = 1;
        d.scsp_req = 0;
        d.midi_valid = 0;
        waits = 0;
        for (int i = 0; i < 8; ++i) tick();
        d.rst = 0;
    }

    void respond() {
        const unsigned a = held_addr;
        if (held_region == 3) {
            require(!held_write && a == 0x123 && held_be == 3, "SCSP request changed", clocks);
            d.mem_rdata = 0x5678;
        } else if (held_region == 4) {
            require(!held_write && a < rom.size(), "program ROM", clocks);
            d.mem_rdata = rom[a];
        } else if (held_region == 5) {
            require(a < ram.size(), "work RAM", clocks);
            if (held_write) {
                if (held_be & 2) ram[a] = (ram[a] & 0x00ff) | (held_data & 0xff00);
                if (held_be & 1) ram[a] = (ram[a] & 0xff00) | (held_data & 0x00ff);
            }
            d.mem_rdata = ram[a];
        } else {
            require(held_region == bank && !held_write, "stream bank", clocks);
            const unsigned per_frame = frame.size() / 2 + 1;
            require(a == start / 2 + words % per_frame, "stream cursor", clocks);
            auto byte = [&](unsigned i) { return i - start < frame.size() ? frame[i - start] : 0x55; };
            d.mem_rdata = byte(2 * a) | (byte(2 * a + 1) << 8);
            ++words;
        }
    }

    Stereo tick() {
        if (!d.rst && clocks % 17 == 0) d.scsp_req = 1;
        d.mem_ack = 0;
        d.eval();
        if (waits) {
            require(d.mem_req && d.mem_region == held_region && d.mem_addr == held_addr &&
                    d.mem_we == held_write && (!held_write ||
                    (held_be == d.mem_be && held_data == d.mem_wdata)), "lost stalled request", clocks);
        } else if (d.mem_req && !d.rst) {
            held_addr = d.mem_addr;
            held_region = d.mem_region;
            held_be = d.mem_be;
            held_data = d.mem_wdata;
            held_write = d.mem_we;
            waits = 1 + clocks % 11;
            if (held_region >= 6 && words % 53 == 1) { waits += 75; ++stalls; }
        }
        if (waits && --waits == 0) {
            d.mem_ack = 1;
            respond();
            d.eval();
        }
        bool done = d.mem_ack && held_region == 3;
        require(d.scsp_ack == done, "misdirected acknowledge", clocks);
        if (!d.enable && !d.rst)
            require(d.mem_req == d.scsp_req && d.mem_region == d.scsp_region &&
                    d.mem_addr == d.scsp_addr, "disabled passthrough", clocks);
        d.clk = 1;
        d.eval();
        d.clk = 0;
        d.eval();
        if (done) { d.scsp_req = 0; ++scsp; }
        ++clocks;
        return {int16_t(d.audio_left), int16_t(d.audio_right)};
    }

    void send(std::initializer_list<uint8_t> bytes) {
        for (auto v : bytes) {
            d.midi_data = v;
            d.midi_valid = 1;
            tick();
        }
        d.midi_valid = 0;
    }
};

// Align once at the first audible output. From there compare the stereo
// pins every machine clock, including interpolation, volume and saturation.
static void check_audio(Bench &b) {
    Bytes loop = b.frame;
    loop.insert(loop.end(), b.frame.begin(), b.frame.end());
    const auto pcm = mp2twin::decode(loop);
    require(pcm.size() == 2304, "reference length");
    constexpr int64_t unit = 1LL << 28;
    constexpr int64_t step = (32000 * unit + 50000000) / 100000000;
    bool started = false, clipped = false;
    unsigned before = b.clocks;
    for (int64_t phase = step - 1; phase < int64_t(pcm.size()) * unit; phase += step) {
        const size_t n = phase / unit;
        int alpha = (phase % unit) >> 20;
        auto mix = [&](int prev, int cur, int gain, int base) {
            int v = prev + (((cur - prev) * alpha) >> 8);
            int out = base + ((v * gain) >> 8);
            int limited = std::clamp(out, -32768, 32767);
            if (out != limited) clipped = true;
            return limited;
        };
        Stereo want = {mix(n ? pcm[n-1].l : 0, pcm[n].l, 255, dry[0]),
                       mix(n ? pcm[n-1].r : 0, pcm[n].r, 160, dry[1])};
        if (!started && want == dry) continue;
        Stereo got = b.tick();
        if (!started) {
            while (got == dry && b.clocks - before < 500000) got = b.tick();
            require(got != dry, "no PCM", b.clocks);
            started = true;
        }
        if (got != want) {
            std::fprintf(stderr, "sample %zu phase %d got %d,%d want %d,%d\n", n, alpha,
                         got[0], got[1], want[0], want[1]);
            require(false, "stereo mix", b.clocks);
        }
    }
    require(started && clipped, "clipping exercised");
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    require(argc == 2 && mp2twin::read_window(argv[1]), "reference window");
    Bench b;
    for (unsigned i = 0; i < 1000; ++i) require(b.tick() == dry, "disabled audio");
    b.reset();
    b.d.enable = 1;
    for (unsigned i = 0; i < 20000; ++i) require(b.tick() == dry, "idle audio");
    require(b.ram[0] == 0xa55a, "RAM byte lanes and CPU boot");
    // Right gain, start, end, play, loop start. Include both opcode variants.
    b.send({0xa1, 160, 0x15, 0, 1, 0x23, 0x24, 0, 3, 0x63, 0x74, 0x14, 0, 1, 0x23});
    check_audio(b);
    require(b.ram[1] == 0x0323, "UART data and status");
    require(b.ram[4] >= 71 && b.ram[4] <= 73, "1 kHz interrupts");
    require(b.scsp > 100000 && b.stalls > 10, "concurrent SCSP traffic and ROM stalls");
    b.send({0x85});
    for (int i = 0; i < 20000; ++i) b.tick();
    unsigned after_stop = b.words;
    for (int i = 0; i < 100000; ++i) require(b.tick() == dry, "silence after stop");
    require(b.words == after_stop, "fetch after stop");
    b.reset();
    b.d.banked = 0;
    b.words = 0;
    b.bank = 6;
    for (int i = 0; i < 20000; ++i) require(b.tick() == dry, "silence on reset");
    b.send({0x14, 0, 1, 0x23, 0x25, 0, 3, 0x63, 0xa4, 0x75});
    bool audible = false;
    for (int i = 0; i < 3800000; ++i) audible |= b.tick() != dry;
    require(audible && b.words == b.frame.size()/2 + 1, "one-shot window, unbanked");
    for (int i = 0; i < 40000; ++i) require(b.tick() == dry, "one-shot drain");
    b.send({0x24, 0, 4, 0x63});
    for (int i = 0; i < 40000; ++i) require(b.tick() == dry, "end address restarted playback");
    require(b.words == b.frame.size()/2 + 1, "changed exhausted window");
    std::printf("PASS: DSB2 CPU, IRQ1/2, live MP2 loop, stereo mix and stop (%u clocks, %u SCSP accesses)\n",
                b.clocks, b.scsp);

    // DSB1 (Z80) mode: boot, RAM byte lanes, IM 1 MIDI IRQ, status/data ports,
    // E2..E4 start + position readback, E5..E7 end (loopEnd==0 preserves end),
    // E8 inverted 7-bit volume, E9 channel select, E0 play/stop, live MP2 decode.
    {
        static const std::array<uint16_t, 64> zrom = {
            0x31f3, 0xfff0, 0x5a3e, 0x0032, 0x3e80, 0x32a5, 0x8001, 0x56ed,
            0x18fb, 0x00fe, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
            0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
            0x0000, 0x0000, 0x0000, 0x0000, 0xc5f5, 0xe5d5, 0xf1db, 0x0232,
            0xdb80, 0x4ff0, 0xfefe, 0x0c28, 0xf1db, 0x02e6, 0xfa28, 0xf0db,
            0x79ed, 0x1818, 0xf1db, 0x02e6, 0xfa28, 0xf0db, 0x324f, 0x8003,
            0x78ed, 0x7957, 0x07e6, 0x0421, 0x8580, 0x726f, 0x0c21, 0x3480,
            0xd1e1, 0xf1c1, 0xedfb, 0x004d, 0x0000, 0x0000, 0x0000, 0x0000,
        };
        struct ZBench {
            Vm3_dsb2 d;
            Bytes frame = dsb2test::noise_frame();
            std::array<uint16_t, 0x4000> ram{};
            unsigned clocks = 0, scsp = 0, words = 0, waits = 0;
            unsigned held_addr = 0, held_region = 0, held_be = 0, held_data = 0;
            bool held_write = false;
            ZBench() {
                d.clk = 0; d.rst = 1; d.enable = 0; d.banked = 0; d.dsb1_mode = 1;
                d.scsp_req = d.scsp_we = 0; d.scsp_region = 3; d.scsp_be = 3;
                d.scsp_addr = 0x123; d.scsp_wdata = 0xabcd;
                d.scsp_left = dry[0]; d.scsp_right = dry[1];
                d.midi_valid = 0; d.mem_ack = d.mem_rdata = 0;
                for (int i = 0; i < 8; ++i) tick();
                d.rst = 0; d.enable = 1;
            }
            void respond() {
                const unsigned a = held_addr;
                if (held_region == 3) {
                    require(!held_write && a == 0x123 && held_be == 3, "DSB1 SCSP request", clocks);
                    d.mem_rdata = 0x5678;
                } else if (held_region == 4) {
                    require(!held_write && a < zrom.size(), "DSB1 ROM addr", clocks);
                    d.mem_rdata = zrom[a];
                } else if (held_region == 5) {
                    require(a < ram.size(), "DSB1 RAM addr", clocks);
                    if (held_write) {
                        if (held_be & 2) ram[a] = (ram[a] & 0x00ff) | (held_data & 0xff00);
                        if (held_be & 1) ram[a] = (ram[a] & 0xff00) | (held_data & 0x00ff);
                    }
                    d.mem_rdata = ram[a];
                } else {
                    require(held_region == 6 && !held_write, "DSB1 stream bank must be 6", clocks);
                    const unsigned per_frame = frame.size() / 2 + 1;
                    require(a == start / 2 + words % per_frame, "DSB1 stream cursor", clocks);
                    auto byte = [&](unsigned i) { return i - start < frame.size() ? frame[i - start] : 0x55; };
                    d.mem_rdata = byte(2 * a) | (byte(2 * a + 1) << 8);
                    ++words;
                }
            }
            Stereo tick() {
                if (!d.rst && clocks % 19 == 0) d.scsp_req = 1;
                d.mem_ack = 0;
                d.eval();
                if (waits) {
                    require(d.mem_req && d.mem_region == held_region && d.mem_addr == held_addr &&
                            d.mem_we == held_write && (!held_write ||
                            (held_be == d.mem_be && held_data == d.mem_wdata)), "DSB1 lost stalled req", clocks);
                } else if (d.mem_req && !d.rst) {
                    held_addr = d.mem_addr; held_region = d.mem_region;
                    held_be = d.mem_be; held_data = d.mem_wdata; held_write = d.mem_we;
                    waits = 1 + clocks % 7;
                }
                if (waits && --waits == 0) {
                    d.mem_ack = 1; respond(); d.eval();
                }
                bool done = d.mem_ack && held_region == 3;
                require(d.scsp_ack == done, "DSB1 misdirected ack", clocks);
                d.clk = 1; d.eval(); d.clk = 0; d.eval();
                if (done) { d.scsp_req = 0; ++scsp; }
                ++clocks;
                return {int16_t(d.audio_left), int16_t(d.audio_right)};
            }
            void send(std::initializer_list<uint8_t> bytes) {
                for (auto v : bytes) { d.midi_data = v; d.midi_valid = 1; tick(); }
                d.midi_valid = 0;
            }
            uint8_t rbyte(uint16_t addr) {
                uint16_t w = ram[(addr & 0x7fff) >> 1];
                return (addr & 1) ? uint8_t(w >> 8) : uint8_t(w & 0xff);
            }
        } zb;

        for (int i = 0; i < 60000; ++i) require(zb.tick() == dry, "DSB1 idle audio");
        require(zb.ram[0] == 0xa55a, "DSB1 Z80 boot & RAM byte lanes", zb.clocks);
        // Set vol=0x00 (max), stereo=0, start=0x000123, end=0x000363, play=1.
        zb.send({0xe8, 0x00, 0xe9, 0x00,
                 0xe2, 0x00, 0xe3, 0x01, 0xe4, 0x23,
                 0xe5, 0x00, 0xe6, 0x03, 0xe7, 0x63,
                 0xe0, 0x01});
        // Update loop start mid-playback and write end=0 (must keep 0x000363).
        // One 32 kHz MP2 frame is 36 ms = 3.6M clocks at 100 MHz.
        bool audible = false;
        for (int i = 0; i < 4500000; ++i) {
            if (zb.tick() != dry) audible = true;
            if (i == 250000) zb.send({0xe2, 0x00, 0xe3, 0x01, 0xe4, 0x23, 0xe5, 0x00, 0xe6, 0x00, 0xe7, 0x00});
        }
        require(audible, "DSB1 no PCM output", zb.clocks);
        require(zb.rbyte(0x8002) == 0x03, "DSB1 status 0xF1 bits", zb.clocks);
        require(zb.words > zb.frame.size() / 2 + 1, "DSB1 loop did not wrap with end=0", zb.clocks);
        // Read playback position via E2..E4 and verify it sits inside [start, end).
        zb.send({0xfe, 0xe2, 0xfe, 0xe3, 0xfe, 0xe4});
        for (int i = 0; i < 120000; ++i) zb.tick();
        uint32_t pos = (uint32_t(zb.rbyte(0x8004 + 2)) << 16) |
                       (uint32_t(zb.rbyte(0x8004 + 3)) << 8) |
                        uint32_t(zb.rbyte(0x8004 + 4));
        require(pos >= start && pos <= start + zb.frame.size() + 2, "DSB1 position readback", zb.clocks);
        // Channel select mono L (1) -> both outputs match relative to dry!
        zb.send({0xe9, 0x01});
        for (int i = 0; i < 60000; ++i) zb.tick();
        bool saw_mono_l = false;
        for (int i = 0; i < 100000; ++i) {
            Stereo s = zb.tick();
            int dl = s[0] - dry[0], dr = s[1] - dry[1];
            if (dl != 0 && s[0] > -32700 && s[0] < 32700 && s[1] > -32700 && s[1] < 32700) {
                require(dl == dr, "DSB1 mono L routing", zb.clocks);
                saw_mono_l = true;
            }
        }
        require(saw_mono_l, "DSB1 mono L exercised", zb.clocks);
        // Volume mute (0x7F -> gain 0) -> dry audio!
        zb.send({0xe8, 0x7f});
        for (int i = 0; i < 60000; ++i) zb.tick();
        for (int i = 0; i < 20000; ++i) require(zb.tick() == dry, "DSB1 volume mute");
        // Stop (E0=0) -> silence & stop fetching!
        zb.send({0xe0, 0x00});
        for (int i = 0; i < 60000; ++i) zb.tick();
        unsigned after_stop = zb.words;
        for (int i = 0; i < 100000; ++i) require(zb.tick() == dry, "DSB1 silence after stop");
        require(zb.words == after_stop, "DSB1 fetch after stop", zb.clocks);
        require(zb.rbyte(0x800c) >= 16, "DSB1 IRQ count", zb.clocks);
        std::printf("PASS: DSB1 Z80, IM1 MIDI IRQ, E2..E4 pos=0x%06x, E8/E9, loop, stop (%u clocks, %u words)\n",
                    pos, zb.clocks, zb.words);
    }
    return 0;
}
