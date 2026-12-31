// SPDX-License-Identifier: GPL-3.0-or-later
// From fes-system/fes-cdi, cores/fes-cdi/sim/fmv_mp2_tb.cpp at 626f3f080672.
// cdi_fmv_mp2 against a twin of its arithmetic (the header's), bit for bit,
// on Layer II streams this bench writes from ISO 11172-3's syntax (2.4.1):
// every bit rate and sampling frequency (so tables B.2a-d), the four modes
// with every joint stereo bound, the CRC word, padding, random allocations
// (every quantisation class, grouped and not, codes past the last level
// among them), the four scale factor selections, scale factor 63 now and
// then, frames whose allocation runs past their end, ancillary bytes, and
// bytes that are not a frame between frames (false syncs among them).
// The input comes with gaps and the output is held at random; a stream is
// now and then cut by a reset, and what came out before it must be the
// start of what the twin decodes. The twin and the writer are
// fmv_mp2_twin.h's; the window D[512] is read from the RTL's own table (its
// path is the bench's argument), and the twin works out every other
// constant itself.
//
// Checks: every sample (and the sampling frequency's index with it); the
// counts of what the streams covered.
//
// Prints PASS <name> or FAIL <name>: <detail> per check; exits 1 on a failure.
#include "Vcdi_fmv_mp2.h"
#include "verilated.h"
#include "fmv_mp2_twin.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

uint32_t noise = 11173;
uint32_t rnd() { noise = noise * 1664525u + 1013904223u; return noise >> 8; }
int range(int lo, int hi) { return lo + int(rnd() % uint32_t(hi - lo + 1)); }
bool chance(int n) { return rnd() % uint32_t(n) == 0; }

using namespace mp2twin;

namespace {

int failures = 0;
void check(const std::string &name, bool ok, const std::string &detail = "") {
    if (ok) std::printf("PASS %s\n", name.c_str());
    else { std::printf("FAIL %s: %s\n", name.c_str(), detail.c_str()); ++failures; }
}
struct Run { std::vector<Out> got; unsigned max_frame = 0; };
// Feed a stream (or cut it with a reset at `cut` bytes) and take what comes out.
Run feed(Vcdi_fmv_mp2 &top, const std::vector<uint8_t> &in, size_t cut, bool slow, size_t expect) {
    Run r;
    auto clock = [&]() { top.clk = 1; top.eval(); top.clk = 0; top.eval(); };
    top.reset = 1; top.in_valid = 0; top.out_ready = 0; clock(); top.reset = 0;
    size_t at = 0;
    unsigned idle = 0, clocks = 0;
    const size_t end = std::min(cut, in.size());
    while (idle < 300000) {
        top.in_valid = at < end && !(slow && chance(3));
        top.in_data = at < end ? in[at] : 0;
        top.out_ready = !(slow && chance(2));
        top.eval();
        const bool took = top.in_valid && top.in_ready;
        ++clocks;
        const bool produced = top.out_valid && top.out_ready;
        if (produced) {
            r.got.push_back({int16_t(top.out_left), int16_t(top.out_right), int(top.out_rate)});
            if (r.got.size() % 1152 == 0) {
                r.max_frame = std::max(r.max_frame, clocks);
                clocks = 0;
            }
        }
        clock();
        if (took) ++at;
        idle = (took || produced) ? 0 : idle + 1;
        if (cut < in.size() && at >= end) break;
        if (r.got.size() > expect + 100000) break;
    }
    if (at != end) check("consumed input before timeout", false, std::to_string(at));
    return r;
}

size_t first_diff(const std::vector<Out> &a, const std::vector<Out> &b) { size_t i = 0; while (i < a.size() && i < b.size() && a[i] == b[i]) ++i; return i; }

}  // namespace

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    if (argc < 2 || !read_window(argv[1])) { check("the window read from the RTL", false, argc < 2 ? "no path given" : argv[1]); return 1; }
    Vcdi_fmv_mp2 top;
    Cover cv;
    long streams = 0, cuts = 0, bad = 0, bad_cut = 0, samples = 0;
    unsigned max_frame = 0;
    for (int s = 0; s < 120; ++s) {
        // Keep the stimulus independent of the number of cycles spent
        // applying random backpressure on earlier streams.
        noise = 11173 + uint32_t(s) * 65537u;
        std::vector<uint8_t> in;
        for (int f = range(1, 5); f; --f) { if (chance(3)) write_junk(in, cv); write_frame(in, cv); }
        const std::vector<Out> want = decode(in);
        const bool slow = s % 2 == 1;
        if (chance(5)) {
            const size_t cut = size_t(range(1, int(in.size()) - 1));
            const Run r = feed(top, in, cut, slow, want.size());
            ++cuts;
            if (!(r.got.size() <= want.size() && std::equal(r.got.begin(), r.got.end(), want.begin())) && ++bad_cut <= 5)
                std::printf("     stream %d cut at %zu: %zu samples out not the start of the twin's\n", s, cut, r.got.size());
            continue;
        }
        const Run r = feed(top, in, in.size(), slow, want.size());
        max_frame = std::max(max_frame, r.max_frame);
        ++streams; samples += long(want.size());
        if (!(r.got == want) && ++bad <= 5) {
            const size_t d = first_diff(r.got, want);
            // (the frame it is in: its header)
            size_t p = 0, n = 0; Header h{};
            while (p + 4 <= in.size()) { if (!parse_header(&in[p], h)) { ++p; continue; } if (n++ == d / 1152) break; p += size_t(h.bytes); }
            if (p + 4 > in.size()) {
                std::printf("     stream %d: unexpected output after final frame at %zu\n", s, d);
                continue;
            }
            std::printf("     stream %d (%zu bytes%s): %zu samples of %zu, first difference at %zu (%d %d, twin %d %d), in a frame %02x%02x%02x%02x\n", s, in.size(), slow ? ", slow" : "",
                        r.got.size(), want.size(), d, d < r.got.size() ? r.got[d].l : 0, d < r.got.size() ? r.got[d].r : 0, want[d].l, want[d].r, in[p], in[p + 1], in[p + 2], in[p + 3]);
        }
    }
    std::printf("     %ld streams whole (%ld samples), %ld cut; %ld frames: tables a %ld b %ld c %ld d %ld; modes %ld %ld %ld %ld; CRC %ld, padded %ld\n",
                streams, samples, cuts, cv.frames, cv.tables[0], cv.tables[1], cv.tables[2], cv.tables[3], cv.modes[0], cv.modes[1], cv.modes[2], cv.modes[3], cv.crc, cv.padded);
    std::printf("     maximum %u clocks per complete 1152-sample frame\n", max_frame);
    check("48 kHz budget at 100 MHz", max_frame > 0 && max_frame < 2400000);
    long classes_seen = 0; for (long n : cv.classes) classes_seen += n > 0;
    std::printf("     %ld of 17 classes; selections %ld %ld %ld %ld; %ld intensity subbands; %ld scale factors 63; %ld codes past the last level;\n"
                "     %ld frames past their end; %ld runs of junk (%ld false syncs)\n",
                classes_seen, cv.scfsi[0], cv.scfsi[1], cv.scfsi[2], cv.scfsi[3], cv.intensity, cv.scf63, cv.past, cv.overrun, cv.junk, cv.false_sync);
    check("every sample of every stream as the twin's", bad == 0, std::to_string(bad));
    check("a stream cut by a reset: what came out, the start of the twin's", bad_cut == 0, std::to_string(bad_cut));
    bool covered = classes_seen == 17 && cv.intensity > 0 && cv.scf63 > 0 && cv.past > 0 && cv.overrun > 0 && cv.false_sync > 0 && cv.crc > 0 && cv.padded > 0 && cuts > 0;
    for (int i = 0; i < 4; ++i) covered = covered && cv.tables[i] > 0 && cv.modes[i] > 0 && cv.scfsi[i] > 0;
    check("the streams covered every kind", covered);
    return failures ? 1 : 0;
}
