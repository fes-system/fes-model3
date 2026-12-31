// SPDX-License-Identifier: GPL-3.0-or-later
// From fes-system/fes-cdi, cores/fes-cdi/sim/fmv_mp2_twin.h at 626f3f080672.
// The Layer II decoder's twin (cdi_fmv_mp2's arithmetic, as its header gives
// it) and a writer of Layer II streams from ISO 11172-3's syntax (2.4.1), for
// the benches of cdi_fmv_mp2 and cdi_fmv_audio. The includer gives rnd(),
// range() and chance(), and reads the window into `window` (read_window).
#pragma once
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <regex>
#include <sstream>
#include <string>
#include <vector>

uint32_t rnd();
int range(int lo, int hi);
bool chance(int n);

namespace mp2twin {

// ---- The standard's tables (B.2a-d as rows of levels, B.1's bit rates and frequencies).
const int kRowA0[16] = {0, 3, 7, 15, 31, 63, 127, 255, 511, 1023, 2047, 4095, 8191, 16383, 32767, 65535};
const int kRowA3[16] = {0, 3, 5, 7, 9, 15, 31, 63, 127, 255, 511, 1023, 2047, 4095, 8191, 65535};
const int kRowA11[8] = {0, 3, 5, 7, 9, 15, 31, 65535};
const int kRowA23[4] = {0, 3, 5, 65535};
const int kRowC0[16] = {0, 3, 5, 9, 15, 31, 63, 127, 255, 511, 1023, 2047, 4095, 8191, 16383, 32767};
const int kRowC2[8] = {0, 3, 5, 9, 15, 31, 63, 127};
const int kBitrate[15] = {0, 32, 48, 56, 64, 80, 96, 112, 128, 160, 192, 224, 256, 320, 384};
const int kRate[3] = {44100, 48000, 32000};

struct Table { int sblimit; int nbal[32]; const int *levels[32]; char name; };
inline Table make_table(char which) {
    Table t{}; t.name = which;
    if (which == 'a' || which == 'b') {
        t.sblimit = which == 'a' ? 27 : 30;
        for (int sb = 0; sb < t.sblimit; ++sb) {
            if (sb < 3) { t.nbal[sb] = 4; t.levels[sb] = kRowA0; }
            else if (sb < 11) { t.nbal[sb] = 4; t.levels[sb] = kRowA3; }
            else if (sb < 23) { t.nbal[sb] = 3; t.levels[sb] = kRowA11; }
            else { t.nbal[sb] = 2; t.levels[sb] = kRowA23; }
        }
    } else {
        t.sblimit = which == 'c' ? 8 : 12;
        for (int sb = 0; sb < t.sblimit; ++sb) {
            if (sb < 2) { t.nbal[sb] = 4; t.levels[sb] = kRowC0; }
            else { t.nbal[sb] = 3; t.levels[sb] = kRowC2; }
        }
    }
    return t;
}
inline char table_for(int fs_index, int per_channel) {
    if (per_channel <= 48) return fs_index == 2 ? 'd' : 'c';
    if (per_channel <= 80) return 'a';
    return fs_index == 1 ? 'a' : 'b';
}
inline bool grouped(int L) { return L == 3 || L == 5 || L == 9; }
inline int code_bits(int L) { if (L == 3) return 5; if (L == 5) return 7; if (L == 9) return 10; int n = 0; while ((1 << n) < L + 1) ++n; return n; }
inline int sample_bits(int L) { int n = 0; while ((1 << n) < L) ++n; return n; }

struct Header { int bitrate, fs_index, padding, mode, mode_ext, protection, channels, bytes; };
inline bool parse_header(const uint8_t *h, Header &o) {
    if (h[0] != 0xff || (h[1] & 0xf0) != 0xf0) return false;
    if (((h[1] >> 1) & 3) != 2) return false;
    const int bi = h[2] >> 4, fi = (h[2] >> 2) & 3;
    if (bi == 0 || bi == 15 || fi == 3) return false;
    o.protection = !(h[1] & 1); o.bitrate = kBitrate[bi]; o.fs_index = fi; o.padding = (h[2] >> 1) & 1;
    o.mode = h[3] >> 6; o.mode_ext = (h[3] >> 4) & 3; o.channels = o.mode == 3 ? 1 : 2;
    o.bytes = 144000 * o.bitrate / kRate[fi] + o.padding;
    return true;
}

// ---- The twin: the RTL's arithmetic, as its header gives it.
inline int window[512];
inline int64_t recip(int L) { return int64_t(std::llround(std::ldexp(1.0, 25 + sample_bits(L)) / double(L))); }
inline int64_t mant(int j) { return int64_t(std::llround(std::ldexp(1.0, 25) * std::pow(2.0, -double(j) / 3.0))); }
inline int64_t cosq(int n) { return int64_t(std::llround(std::ldexp(1.0, 25) * std::cos(double(n & 127) * M_PI / 64.0))); }
inline int64_t sat(int64_t v, int bits) { const int64_t hi = (int64_t(1) << (bits - 1)) - 1, lo = -(int64_t(1) << (bits - 1)); return v > hi ? hi : v < lo ? lo : v; }
inline int64_t sample(int c, int L, int i) {
    const int b = sample_bits(L);
    const int64_t n = 2 * int64_t(c) - (L - 1);
    const int64_t v = (n * recip(L) + (int64_t(1) << (b - 1))) >> b;
    const int q = i / 3, j = i % 3;
    return (v * mant(j) + (int64_t(1) << (24 + q))) >> (25 + q);
}
struct Bits {
    const uint8_t *p; size_t n, pos = 0;
    uint32_t get(int k) { uint32_t v = 0; while (k--) { v = v << 1 | (pos < n * 8 ? (p[pos >> 3] >> (7 - (pos & 7))) & 1 : 0); ++pos; } return v; }
};
struct Out { int16_t l, r; int rate; bool operator==(const Out &o) const { return l == o.l && r == o.r && rate == o.rate; } };
struct Twin {
    int64_t V[2][1024] = {};
    void synth(int ch, const int64_t S[32], int16_t out[32]) {
        int64_t *v = V[ch];
        std::memmove(v + 64, v, sizeof(int64_t) * 960);
        for (int i = 0; i < 64; ++i) {
            int64_t a = 0;
            for (int k = 0; k < 32; ++k) a += cosq((16 + i) * (2 * k + 1)) * S[k];
            v[i] = sat((a + (int64_t(1) << 28)) >> 29, 27);
        }
        for (int j = 0; j < 32; ++j) {
            int64_t a = 0;
            for (int i = 0; i < 8; ++i) { a += v[128 * i + j] * window[64 * i + j]; a += v[128 * i + 96 + j] * window[64 * i + 32 + j]; }
            out[j] = int16_t(sat((a + (int64_t(1) << 20)) >> 21, 16));
        }
    }
    void frame(const uint8_t *f, std::vector<Out> &pcm) {
        Header h{}; parse_header(f, h);
        const int per_ch = h.mode == 3 ? h.bitrate : h.bitrate / 2;
        const Table t = make_table(table_for(h.fs_index, per_ch));
        const int nch = h.channels, sbl = t.sblimit;
        const int bound = h.mode == 1 ? 4 * (h.mode_ext + 1) : sbl;
        Bits b{f, size_t(h.bytes)}; b.pos = 32 + (h.protection ? 16 : 0);
        int alloc[2][32] = {}, scfsi[2][32] = {}, scf[2][32][3] = {};
        for (int sb = 0; sb < sbl; ++sb) {
            if (sb < bound) for (int c = 0; c < nch; ++c) alloc[c][sb] = int(b.get(t.nbal[sb]));
            else { alloc[0][sb] = int(b.get(t.nbal[sb])); if (nch == 2) alloc[1][sb] = alloc[0][sb]; }
        }
        for (int sb = 0; sb < sbl; ++sb) for (int c = 0; c < nch; ++c) if (alloc[c][sb]) scfsi[c][sb] = int(b.get(2));
        for (int sb = 0; sb < sbl; ++sb) for (int c = 0; c < nch; ++c) if (alloc[c][sb]) {
            int *s = scf[c][sb];
            switch (scfsi[c][sb]) {
            case 0: s[0] = int(b.get(6)); s[1] = int(b.get(6)); s[2] = int(b.get(6)); break;
            case 1: s[0] = s[1] = int(b.get(6)); s[2] = int(b.get(6)); break;
            case 2: s[0] = s[1] = s[2] = int(b.get(6)); break;
            default: s[0] = int(b.get(6)); s[1] = s[2] = int(b.get(6)); break;
            }
        }
        int64_t S[2][3][32];
        for (int gr = 0; gr < 12; ++gr) {
            std::memset(S, 0, sizeof S);
            for (int sb = 0; sb < sbl; ++sb) {
                const int nc = sb < bound ? nch : 1;
                for (int c = 0; c < nc; ++c) {
                    const int a = alloc[c][sb];
                    if (!a) continue;
                    const int L = t.levels[sb][a], bits = code_bits(L);
                    int code[3];
                    if (grouped(L)) { int w = int(b.get(bits)); for (int k = 0; k < 3; ++k) { code[k] = w % L; w /= L; } }
                    else for (int k = 0; k < 3; ++k) code[k] = int(b.get(bits));
                    for (int k = 0; k < 3; ++k) {
                        if (sb < bound) S[c][k][sb] = sample(code[k], L, scf[c][sb][gr / 4]);
                        else for (int cc = 0; cc < nch; ++cc) S[cc][k][sb] = sample(code[k], L, scf[cc][sb][gr / 4]);
                    }
                }
            }
            for (int k = 0; k < 3; ++k) {
                int16_t out[2][32];
                for (int c = 0; c < nch; ++c) synth(c, S[c][k], out[c]);
                for (int j = 0; j < 32; ++j) pcm.push_back({out[0][j], out[nch == 2 ? 1 : 0][j], h.fs_index});
            }
        }
    }
};
// The twin's decode of a whole stream: a frame where a header is and the frame is all there, else a byte skipped.
inline std::vector<Out> decode(const std::vector<uint8_t> &d) {
    Twin t; std::vector<Out> pcm;
    size_t p = 0;
    while (p + 4 <= d.size()) {
        Header h{};
        if (!parse_header(&d[p], h)) { ++p; continue; }
        if (p + size_t(h.bytes) > d.size()) break;
        t.frame(&d[p], pcm); p += size_t(h.bytes);
    }
    return pcm;
}

// ---- The writer.
struct Put {
    std::vector<uint8_t> b; size_t pos = 0;
    explicit Put(size_t n) : b(n, 0) {}
    void put(uint32_t v, int k) { while (k--) { if (pos < b.size() * 8 && ((v >> k) & 1)) b[pos >> 3] |= uint8_t(0x80 >> (pos & 7)); ++pos; } }
};
struct Cover { long tables[4] = {}, modes[4] = {}, crc = 0, padded = 0, classes[17] = {}, scfsi[4] = {}, intensity = 0, scf63 = 0, past = 0, overrun = 0, junk = 0, false_sync = 0, frames = 0; };
const int kClasses[17] = {3, 5, 7, 9, 15, 31, 63, 127, 255, 511, 1023, 2047, 4095, 8191, 16383, 32767, 65535};
inline int class_index(int L) { for (int i = 0; i < 17; ++i) if (kClasses[i] == L) return i; return 0; }

inline void write_frame(std::vector<uint8_t> &o, Cover &cv) {
    const int bi = range(1, 14), fi = range(0, 2), pad = chance(3) ? 1 : 0, mode = range(0, 3), ext = range(0, 3), prot = chance(3);
    const int bytes = 144000 * kBitrate[bi] / kRate[fi] + pad;
    Put p{size_t(bytes)};
    p.put(0xfff, 12); p.put(1, 1); p.put(2, 2); p.put(prot ? 0 : 1, 1);
    p.put(uint32_t(bi), 4); p.put(uint32_t(fi), 2); p.put(uint32_t(pad), 1); p.put(rnd() & 1, 1);
    p.put(uint32_t(mode), 2); p.put(uint32_t(ext), 2); p.put(rnd() & 15, 4);
    if (prot) p.put(rnd() & 0xffff, 16);
    const int nch = mode == 3 ? 1 : 2, per = mode == 3 ? kBitrate[bi] : kBitrate[bi] / 2;
    const Table t = make_table(table_for(fi, per));
    const int sbl = t.sblimit, bound = mode == 1 ? 4 * (ext + 1) : sbl;
    ++cv.tables[t.name - 'a']; ++cv.modes[mode]; cv.crc += prot; cv.padded += pad; ++cv.frames;
    // Mostly small allocations, as the bits allow; now and then anything.
    const bool wild = chance(6);
    int alloc[2][32] = {}, scfsi[2][32] = {};
    for (int sb = 0; sb < sbl; ++sb) {
        const int nc = sb < bound ? nch : 1;
        for (int c = 0; c < nc; ++c) {
            const int top = (1 << t.nbal[sb]) - 1;
            int a = wild ? range(0, top) : chance(3) ? 0 : sb < 8 ? range(1, std::min(top, 6)) : range(0, std::min(top, 2));
            alloc[c][sb] = a; p.put(uint32_t(a), t.nbal[sb]);
            if (a) ++cv.classes[class_index(t.levels[sb][a])];
        }
        if (sb >= bound && nch == 2) { alloc[1][sb] = alloc[0][sb]; if (alloc[0][sb]) ++cv.intensity; }
    }
    for (int sb = 0; sb < sbl; ++sb) for (int c = 0; c < nch; ++c) if (alloc[c][sb]) { scfsi[c][sb] = range(0, 3); p.put(uint32_t(scfsi[c][sb]), 2); ++cv.scfsi[scfsi[c][sb]]; }
    for (int sb = 0; sb < sbl; ++sb) for (int c = 0; c < nch; ++c) if (alloc[c][sb]) {
        const int n = scfsi[c][sb] == 0 ? 3 : scfsi[c][sb] == 2 ? 1 : 2;
        for (int k = 0; k < n; ++k) { const int i = chance(40) ? 63 : range(0, 62); cv.scf63 += i == 63; p.put(uint32_t(i), 6); }
    }
    for (int gr = 0; gr < 12; ++gr)
        for (int sb = 0; sb < sbl; ++sb) {
            const int nc = sb < bound ? nch : 1;
            for (int c = 0; c < nc; ++c) {
                if (!alloc[c][sb]) continue;
                const int L = t.levels[sb][alloc[c][sb]], bits = code_bits(L);
                if (grouped(L)) {
                    int w = chance(20) ? int(rnd() & ((1u << bits) - 1)) : range(0, L * L * L - 1);
                    cv.past += w >= L * L * L; p.put(uint32_t(w), bits);
                } else for (int k = 0; k < 3; ++k) {
                    int v = chance(20) ? int(rnd() & ((1u << bits) - 1)) : range(0, L - 1);
                    cv.past += v >= L; p.put(uint32_t(v), bits);
                }
            }
        }
    if (p.pos > size_t(bytes) * 8) ++cv.overrun;
    else { const size_t used = (p.pos + 7) / 8; for (size_t k = used; k < size_t(bytes); ++k) p.b[k] = uint8_t(rnd()); }   // ancillary data
    o.insert(o.end(), p.b.begin(), p.b.end());
}
inline void write_junk(std::vector<uint8_t> &o, Cover &cv) {
    const int n = range(1, 40);
    for (int k = 0; k < n; ++k) {
        if (chance(4) && k + 4 <= n) {      // a false sync: a header with something wrong
            const int what = range(0, 3);
            o.push_back(0xff);
            o.push_back(uint8_t(what == 0 ? 0xF0 | (3 << 1) | 1 : 0xFD));                         // layer I
            o.push_back(uint8_t(what == 1 ? 0xF0 : what == 2 ? 0x00 : 0x1C));                     // bit rate 15, 0, frequency 3
            o.push_back(uint8_t(rnd())); k += 3; ++cv.false_sync;
        } else o.push_back(uint8_t(rnd() & 0xfe));   // (never hFF: a real sync would start a frame)
    }
    ++cv.junk;
}


// The window from the RTL's own table.
inline bool read_window(const char *path) {
    std::ifstream f(path); std::stringstream ss; ss << f.rdbuf(); const std::string s = ss.str();
    const size_t a = s.find("(table begins)"), b = s.find("(table ends)");
    if (a == std::string::npos || b == std::string::npos) return false;
    const std::string t = s.substr(a, b - a);
    std::regex num("(-?)18'sd(\\d+)"); int n = 0;
    for (std::sregex_iterator it(t.begin(), t.end(), num), e; it != e && n < 512; ++it) window[n++] = ((*it)[1] == "-" ? -1 : 1) * std::stoi((*it)[2]);
    return n == 512;
}

}  // namespace mp2twin
