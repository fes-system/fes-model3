// SPDX-License-Identifier: GPL-3.0-or-later
// Synthetic DSB2 data and firmware shared by the board and DE25 tests.
#pragma once
#include "fmv_mp2_twin.h"

#include <algorithm>
#include <array>
#include <initializer_list>
#include <vector>

namespace dsb2test {

using Bytes = std::vector<uint8_t>;
constexpr unsigned start = 0x123;  // odd first byte, even final byte

// One 32 kHz stereo frame, 128 kbit/s, three-level grouped codes. Different
// noise on each side so a byte swap or an incorrect stereo route is visible.
inline Bytes noise_frame() {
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

inline std::array<uint16_t, 0x128> program() {
    std::array<uint16_t, 0x128> rom{};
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

    return rom;
}

}  // namespace dsb2test
