// SPDX-License-Identifier: GPL-3.0-or-later
// Boot a small original 68000 program. Only its IRQ1 handler talks to the
// decoder. All observations are from the external bus and stereo outputs.
#include "Vm3_dsb2.h"
#include "fmv_mp2_twin.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <vector>

using Bytes = std::vector<uint8_t>;
using Stereo = std::array<int, 2>;
constexpr unsigned start = 0x123;  // odd first byte, even final byte
constexpr Stereo dry = {21000, -23000};

static void require(bool ok, const char *name, int cycle = -1) {
    if (!ok) {
        std::fprintf(stderr, "FAIL DSB2 %s (cycle %d)\n", name, cycle);
        std::exit(1);
    }
}

// One 32 kHz stereo frame, 128 kbit/s, three-level grouped codes. Different
// noise on each side so a byte swap or an incorrect stereo route is visible.
static Bytes noise_frame() {
    mp2twin::Put p(576);
    p.put(0xfffd8800u, 32);
    const auto table = mp2twin::make_table('a');
    for (int sb = 0; sb < table.sblimit; ++sb)
        for (int ch = 0; ch < 2; ++ch) p.put(sb == 0, table.nbal[sb]);
    p.put(2, 2); p.put(2, 2);
    p.put(3, 6); p.put(4, 6);
    uint32_t s = 123;
    for (int i = 0; i < 24; ++i) {
        s = 1664525u * s + 1013904223u;
        p.put((s >> 8) % 27, 5);
    }
    return p.b;
}

struct Bench {
    Vm3_dsb2 d;
    const Bytes frame = noise_frame();
    std::array<uint16_t, 0x10000> rom{}, ram{};
    unsigned clocks = 0, scsp = 0, words = 0, waits = 0, stalls = 0;
    unsigned held_addr = 0, held_region = 0, held_be = 0, held_data = 0;
    bool held_write = false;
    unsigned bank = 7;

    Bench() {
        auto emit = [&](unsigned a, std::initializer_list<uint16_t> program) {
            std::copy(program.begin(), program.end(), rom.begin() + a / 2);
        };
        emit(0, {0x00f1, 0xfffc, 0, 0x0100}); // SSP, PC
        emit(25 * 4, {0, 0x0200, 0, 0x0240});
        emit(0x100, {
            0x33fc, 0x5555, 0x00f1, 0xfffe, // write last word of work RAM
            0x13fc, 0x00a5, 0x00f1, 0xfffe, // replace high byte
            0x13fc, 0x005a, 0x00f1, 0xffff, // replace low byte
            0x33f9, 0x00f1, 0xfffe, 0x00f0, 0x0000, // read back to base
            0x13fc, 0, 0x00d0, 1,           // select upper ROM when fitted
            0x46fc, 0x2000,                 // enable interrupts
            0x60fe                          // idle
        });
        emit(0x200, {
            0x13f9, 0x00c0, 3, 0x00f0, 2,    // sample UART status
            0x1039, 0x00c0, 1,               // read data byte into D0
            0x13c0, 0x00f0, 3,               // record it
            0x13c0, 0x00e0, 3,               // write the command FIFO
            0x4e73                          // RTE
        });
        emit(0x240, {0x5279, 0x00f0, 8, 0x4e73}); // IRQ2 increments word at F00008

        d.clk = 0;
        d.enable = 0;
        d.banked = 1;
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
    std::printf("PASS: DSB2 CPU, IRQ1/2, live MP2 loop, stereo mix and stop (%u clocks, %u SCSP accesses)\n",
                b.clocks, b.scsp);
    return 0;
}
