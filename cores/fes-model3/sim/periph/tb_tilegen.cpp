// SPDX-License-Identifier: GPL-3.0-or-later
// Independent Verilator verification for m3_tilegen:
//   - 4bpp & 8bpp tile pattern packing and name table halfword order
//   - Per-layer X/Y scroll wrap & horizontal line-scroll table
//   - Screen-space MSB-first stencil mask & tile-pair mask-switch quirk
//   - Pair A/B signed 8-bit color offsets (2 * int8_t) & clamp
//   - Independent Above3D priority + straight-alpha 3D compositing
//   - 424-line raster timing (irq_vblank_end, ping_pong_flip, irq_vbl, ack)
#include "Vm3_tilegen.h"
#include "verilated.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <vector>

static void tick(Vm3_tilegen* t) {
    t->clk = 0; t->eval();
    t->clk = 1; t->eval();
}

// Service one outstanding row, including a draw that was left
// waiting for VRAM during an overlapping compositor check.
static int finish_line(Vm3_tilegen* t, const std::vector<uint32_t>& vram,
                       const std::vector<uint16_t>& pal, bool stall = false, bool delayed = false) {
    unsigned wait = 0;
    int cyc = 0;
    bool held = false;
    unsigned held_addr = 0;
#ifdef STREAM_PALETTE
    bool pending = false;
    unsigned addr = 0;
#endif
    while (!t->line_done && cyc < 20000) {
        t->vram_ack = 0; t->pal_ack = 0;
        if (held && (!t->vram_req || held_addr != t->vram_addr)) {
            std::fprintf(stderr, "FAIL: VRAM request changed under backpressure\n");
            return -1;
        }
        t->vram_rdata = 0xdeadbeef;
        // Delayed mode models fast name reads and alternating short and
        // long pattern accesses. Keep the port held until the response.
        if (delayed && t->vram_req && !held) {
            unsigned a = t->vram_addr;
            wait = a >= 0x3D800 ? 1 : (a & 1) ? 2 : 18;
        }
        if (wait) {
            --wait;
        } else if (t->vram_req && (!stall || (cyc % 7) >= 4)) {
            t->vram_rdata = vram[t->vram_addr];
            t->vram_ack = 1;
        }
        held = t->vram_req && !t->vram_ack;
        held_addr = t->vram_addr;
#ifdef STREAM_PALETTE
        // Model the local synchronous M20K port, including the last return
        // after pal_req has fallen.
        t->pal_ack = pending;
        t->pal_rdata = pal[addr];
        pending = t->pal_req;
        addr = t->pal_addr;
#else
        if (t->pal_req && (cyc % 3)) { t->pal_rdata = pal[t->pal_addr]; t->pal_ack = 1; }
#endif
        tick(t); cyc++;
    }
    t->vram_ack = 0;
    t->pal_ack = 0;
    return cyc;
}

static void reg_wr(Vm3_tilegen* t, uint32_t off, uint32_t val) {
    t->reg_req = 1; t->reg_we = 1; t->reg_addr = off >> 2; t->reg_wdata = val;
    tick(t);
    t->reg_req = 0; t->reg_we = 0;
}

static uint8_t expand_ch_ref(uint32_t c5, int8_t off) {
    int base = int((c5 << 3) | (c5 >> 2));
    int sum = base + 2 * int(off);
    return uint8_t(std::clamp(sum, 0, 255));
}

static uint8_t div255_ref(int x) {
    int t = x + 128;
    t = t + (t >> 8);
    return uint8_t(std::min(255, t >> 8));
}

static uint32_t ref_render_pixel(
    const std::vector<uint32_t>& vram,
    const std::vector<uint16_t>& pal,
    const std::array<uint32_t, 32>& regs,
    int y, int x, uint32_t r3d_rgba
) {
    auto lreg = [&](int l) { return regs[0x18 + l]; };
    uint32_t above3d = (regs[0x08] >> 8) & 0xF;
    uint32_t is4bit  = (regs[0x08] >> 12) & 0xF;
    uint32_t mask_w  = vram[0x3DC00 + y];

    uint32_t bot = 0, top = 0; // bit 24 = opaque

    for (int i = 2; i-- > 0; ) {
        int prim = i * 2, alt = prim + 1;
        bool en0 = (lreg(prim) >> 31) != 0;
        bool en1 = (lreg(alt)  >> 31) != 0;
        if (!en0 && !en1) continue;
        uint16_t pmask = (i == 0) ? uint16_t(mask_w >> 16) : uint16_t(mask_w & 0xFFFF);
        auto mbit = [&](int px) { return (pmask >> (15 - ((px >> 5) & 15))) & 1; };
        int sx_arr[2], sy_arr[2];
        for (int k = 0; k < 2; k++) {
            uint32_t lr = lreg(prim + k);
            sy_arr[k] = (lr >> 16) & 0x1FF;
            if ((lr >> 15) & 1) {
                uint32_t sw = vram[0x3D800 + (prim + k) * 256 + (y >> 1)];
                sx_arr[k] = ((y & 1) ? sw : (sw >> 16)) & 0x1FF;
            } else {
                sx_arr[k] = lr & 0x1FF;
            }
        }
        uint32_t off_r = regs[i == 0 ? 0x10 : 0x11];
        int8_t or_ = int8_t(off_r & 0xFF), og = int8_t((off_r >> 8) & 0xFF), ob = int8_t((off_r >> 16) & 0xFF);

        for (int cx = 0; cx < 496; ) {
            int l = mbit(cx) ? 0 : 1;
            bool msw = mbit(cx) != mbit(cx + 15);
            if ((l == 0 && en0) || (l == 1 && en1)) {
                int lidx = prim + l;
                int x_eff = msw ? (cx - 16) : cx;
                int pair_x = (x_eff + sx_arr[l]) & 0x1FF;
                int pair_y = (y + sy_arr[l]) & 0x1FF;
                int h_start = (cx + sx_arr[l]) & 15;
                int h_end = msw ? (16 - (cx & 15)) : 16;
                int vf = pair_y & 7;
                if (h_start >= h_end) { cx += 32 - (cx & 31); continue; }
                uint32_t nt = vram[0x3E000 + lidx * 2048 + ((pair_y >> 3) * 32) + (pair_x >> 4)];
                for (int hi = h_start; hi < h_end && cx < 496; hi++, cx++) {
                    uint16_t t = (hi < 8) ? uint16_t(nt >> 16) : uint16_t(nt & 0xFFFF);
                    uint32_t pi;
                    if ((is4bit >> lidx) & 1) {
                        uint32_t pidx = ((t & 0x3FFF) << 1) | ((t >> 15) & 1);
                        uint32_t pw = vram[pidx * 8 + vf];
                        uint32_t px = (pw >> ((7 - (hi & 7)) * 4)) & 0xF;
                        pi = (t & 0x7FF0) | px;
                    } else {
                        uint32_t pidx = (t & 0x3FFF);
                        uint32_t pw = vram[pidx * 16 + vf * 2 + ((hi >> 2) & 1)];
                        uint32_t px = (pw >> ((3 - (hi & 3)) * 8)) & 0xFF;
                        pi = (t & 0x7F00) | px;
                    }
                    uint16_t pe = pal[pi];
                    if (!(pe & 0x8000)) {
                        uint32_t col = (1u << 24) |
                            (uint32_t(expand_ch_ref(pe & 0x1F, or_)) << 16) |
                            (uint32_t(expand_ch_ref((pe >> 5) & 0x1F, og)) << 8) |
                            uint32_t(expand_ch_ref((pe >> 10) & 0x1F, ob));
                        if (cx == x) {
                            if ((above3d >> lidx) & 1) top = col;
                            else bot = col;
                        }
                    }
                }
            } else {
                cx += 32 - (cx & 31);
            }
        }
    }

    if (top & (1u << 24)) return top & 0xFFFFFF;
    uint32_t bg = (bot & (1u << 24)) ? (bot & 0xFFFFFF) : 0u;
    int a3 = int(r3d_rgba & 0xFF), ia3 = 255 - a3;
    if (a3 == 255) return r3d_rgba >> 8;
    if (a3 == 0)   return bg;
    uint32_t r = div255_ref(int((r3d_rgba >> 24) & 0xFF) * a3 + int((bg >> 16) & 0xFF) * ia3);
    uint32_t g = div255_ref(int((r3d_rgba >> 16) & 0xFF) * a3 + int((bg >> 8)  & 0xFF) * ia3);
    uint32_t b = div255_ref(int((r3d_rgba >> 8)  & 0xFF) * a3 + int((bg)       & 0xFF) * ia3);
    return (r << 16) | (g << 8) | b;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    auto* t = new Vm3_tilegen;
    t->rst = 1; t->reg_req = 0; t->reg_we = 0; t->line_tick = 0; t->line_start = 0;
    t->vram_ack = 0; t->pal_ack = 0; t->comp_re = 0; t->comp_page = 1; t->r3d_rgba = 0;
    for (int i = 0; i < 4; i++) tick(t);
    t->rst = 0;

    // Exercise every word, including locations with no display tap.
    // Check an immediate read after write and a reset with a write held.
    for (unsigned i = 0; i < 32; ++i) {
        reg_wr(t, 4 * i, 0xbadc0000u + i);
        t->eval();
        if (t->reg_rdata != 0xbadc0000u + i) return 1;
    }
    for (unsigned pass = 0; pass < 2; ++pass) {
        if (pass) {
            t->rst = 1;
            reg_wr(t, 0x60, 0xffffffffu);
            t->rst = 0;
        }
        for (unsigned i = 0; i < 32; ++i) {
            t->reg_addr = i;
            t->eval();
            if (t->reg_rdata != (pass ? 0u : 0xbadc0000u + i)) {
                std::fprintf(stderr, "FAIL: readback word %u after reset=%u\n", i, pass);
                return 1;
            }
        }
    }

    std::vector<uint32_t> vram(262144, 0);
    std::vector<uint16_t> pal(32768, 0x8000); // all transparent by default
    std::array<uint32_t, 32> regs{};

    // Palette entries (tBGR555: bit15=0 opaque)
    pal[0x001] = (0 << 10) | (0 << 5) | 31;     // bright red
    pal[0x002] = (0 << 10) | (31 << 5) | 0;     // bright green
    pal[0x011] = (31 << 10) | (0 << 5) | 0;     // bright blue
    pal[0x012] = (31 << 10) | (31 << 5) | 0;    // cyan
    pal[0x105] = (16 << 10) | (16 << 5) | 16;   // grey (8bpp)
    pal[0x106] = 0x801F;                         // transparent!
    pal[0x107] = (0 << 10) | (20 << 5) | 31;    // orange

    // Tile 4bpp idx=2 (word 16..23): solid pixel=1/2 alternating
    for (int r = 0; r < 8; r++) vram[2 * 8 + r] = 0x12121212u;
    // Tile 4bpp idx=3 (word 24..31): pixel=1 in left half, transparent=0 in right
    for (int r = 0; r < 8; r++) vram[3 * 8 + r] = 0x11110000u;
    // Tile 8bpp idx=1 (word 16..31): pixels 5,6(trans),7,5
    for (int r = 0; r < 8; r++) {
        vram[1 * 16 + r * 2 + 0] = 0x05060705u;
        vram[1 * 16 + r * 2 + 1] = 0x07050605u;
    }

    // Name tables for line y=5 (row 0, scrolling by 0 or line-scroll)
    // Layer 0 (A, 4bpp, above3d=1): tile even = idx 2 (bit15=0, [13:0]=1), odd = idx 3 (bit15=1, [13:0]=1)
    // palBase = 0x0000
    uint16_t t4_a0 = 0x0001;          // idx = (1<<1)|0 = 2
    uint16_t t4_a1 = 0x8001;          // idx = (1<<1)|1 = 3
    for (int p = 0; p < 32; p++) vram[0x3E000 + 0 * 2048 + 0 * 32 + p] = (uint32_t(t4_a0) << 16) | t4_a1;
    // Layer 1 (A', 4bpp, below3d=0): palBase = 0x0010
    uint16_t t4_ap = 0x0011; // idx=2, palBase=0x10
    for (int p = 0; p < 32; p++) vram[0x3E000 + 1 * 2048 + 0 * 32 + p] = (uint32_t(t4_ap) << 16) | t4_ap;
    // Layer 2 (B, 8bpp, below3d=0): idx=1, palBase=0x100
    uint16_t t8_b = 0x0101;
    for (int p = 0; p < 32; p++) vram[0x3E000 + 2 * 2048 + 0 * 32 + p] = (uint32_t(t8_b) << 16) | t8_b;
    // Layer 3 (B', 8bpp, above3d=1) — disabled to test disabled mask strip skipping

    // Row 5 stencil mask: A-pair toggles mid-pair to exercise mask-switch quirk; B-pair enables B across all
    vram[0x3DC00 + 5] = (0xF0F0u << 16) | 0xFFFFu;
    // Line scroll for Layer 0 on odd line 5 (low 16b of word 5>>1 = 2)
    vram[0x3D800 + 0 * 256 + (5 >> 1)] = (0u << 16) | 5u;

    // Configure registers
    regs[0x02] = 239; // reg 0x08 ping-pong line
    regs[0x08] = (0x3u << 12) | (0x9u << 8); // A,A' 4bpp; A,B' above3d
    regs[0x10] = (uint32_t(uint8_t(-10)) << 16) | (uint32_t(uint8_t(10)) << 8) | 5u; // Pair A offset (+10,+20,-20)
    regs[0x11] = (uint32_t(uint8_t(20)) << 16) | (uint32_t(uint8_t(-20)) << 8) | 0u; // Pair B offset
    regs[0x18] = (1u << 31) | (1u << 15) | 0u; // L0 enabled, line scroll on
    regs[0x19] = (1u << 31) | 3u;              // L1 enabled, X scroll=3
    regs[0x1A] = (1u << 31) | 1u;              // L2 enabled, X scroll=1
    regs[0x1B] = 0u;                           // L3 disabled

    for (uint32_t i = 0; i < 32; i++) reg_wr(t, i * 4, regs[i]);

    // Trigger draw_frame_pulse (0x0C) and irq_ack (0x10) check
    t->reg_req = 1; t->reg_we = 1; t->reg_addr = 3; t->reg_wdata = 1;
    tick(t);
    int draw_ok = t->draw_frame_pulse ? 1 : 0;
    t->reg_req = 0; t->reg_we = 0;

#ifdef LATCH_DISPLAY
    // Capture the layer settings on row zero. The game then prepares the
    // next field while the external display is still reading this one.
    t->line_y = 0; t->line_start = 1; tick(t); t->line_start = 0;
    if (finish_line(t, vram, pal, true) < 0 || !t->line_done) return 1;
    t->vram_ack = 0; t->pal_ack = 0;
    for (unsigned i : {0x08, 0x10, 0x11, 0x18, 0x19, 0x1A}) {
        reg_wr(t, 4 * i, 0);
        t->eval();
        if (t->reg_rdata != 0) {
            std::fprintf(stderr, "FAIL: game cannot see updated register %02x\n", i);
            return 1;
        }
    }
#endif

    // Render line 5
    t->line_y = 5; t->line_start = 1; tick(t); t->line_start = 0;
    int cyc = finish_line(t, vram, pal, true);
    if (!t->line_done) { std::fprintf(stderr, "FAIL: tilegen line timeout\n"); return 1; }

    // Clearing the following page must leave the completed one intact.
    t->pal_ack = 0;
    t->vram_ack = 0;
    t->line_y = 6; t->line_start = 1; tick(t); t->line_start = 0;
    for (int i = 0; i < 500; ++i) tick(t);
    // Compare all 496 pixels with translucent 3D background
    int bad = 0;
    for (int x = 0; x < 496; x++) {
        uint32_t r3d = (uint32_t((x * 3) & 0xFF) << 24) | (0x40u << 16) | (0xC0u << 8) | uint32_t((x & 1) ? 128 : ((x & 3) == 0 ? 0 : 255));
        t->comp_re = 1; t->comp_x = x; t->r3d_rgba = r3d;
        tick(t); // read M20K
        t->comp_re = 0;
        tick(t); // compositor register
        uint32_t got = t->comp_rgb;
        uint32_t exp = ref_render_pixel(vram, pal, regs, 5, x, r3d);
        if (got != exp) {
            if (bad < 8) std::fprintf(stderr, "  diff x=%d got=%06x exp=%06x\n", x, got, exp);
            bad++;
        }
    }

    // Verify 424-line raster timer events
    int cnt_vbe = 0, cnt_pp = 0, cnt_vbl = 0, pp_at = -1, vbl_at = -1;
    for (int l = 0; l < 424; l++) {
        t->line_tick = 1; tick(t); t->line_tick = 0;
        if (t->irq_vblank_end) cnt_vbe++;
        if (t->ping_pong_flip) { cnt_pp++; pp_at = int(t->active_y); }
        if (t->irq_vbl)        { cnt_vbl++; vbl_at = int(t->active_y); }
    }
    bool timing_ok = (cnt_vbe == 1 && cnt_pp == 1 && pp_at == 239 && cnt_vbl == 1 && vbl_at == 383 && draw_ok);

    // Row 6 was deliberately stalled while checking row 5. Finish it
    // before replacing VRAM or pulsing line_start for the next row.
    finish_line(t, vram, pal);
    if (!t->line_done) { std::fprintf(stderr, "FAIL: row 6 did not drain\n"); return 1; }

#ifdef LATCH_DISPLAY
    // The following scan must see the stores that disabled each layer.
    t->vram_ack = 0; t->pal_ack = 0;
    t->line_y = 0; t->line_start = 1; tick(t); t->line_start = 0;
    if (finish_line(t, vram, pal) < 0 || !t->line_done) return 1;
    t->vram_ack = 0; t->pal_ack = 0;
    t->line_y = 5; t->line_start = 1; tick(t); t->line_start = 0;
    if (finish_line(t, vram, pal, true) < 0 || !t->line_done) return 1;
    for (int x = 0; x < 496; ++x) {
        t->comp_x = x;
        t->r3d_rgba = 0;
        t->comp_re = 1; tick(t);
        t->comp_re = 0; tick(t);
        if (t->comp_rgb) {
            std::fprintf(stderr, "FAIL: previous scan still visible at x=%d\n", x);
            return 1;
        }
    }
#endif

    // Exercise both mask transitions at x=32 and x=64 for all 16
    // sub-tile scroll offsets. Even rows are stored in page 0.
    t->comp_page = 0;
    bool skip_ok = true;
    int skip_bad = 0;
    {
        std::vector<uint32_t> svram(262144, 0);
        std::vector<uint16_t> spal(32768, 0x8000);
        std::array<uint32_t, 32> sregs{};
        // Palette: 0x001 = pure green (L0), 0x002 = pure blue (L1)
        spal[0x001] = (0 << 10) | (31 << 5) | 0;
        spal[0x002] = (31 << 10) | (0 << 5) | 0;
        // 4bpp tiles idx=2 (pixel 1) and idx=4 (pixel 2)
        for (int r = 0; r < 8; r++) {
            svram[2 * 8 + r] = 0x11111111u;
            svram[4 * 8 + r] = 0x22222222u;
        }
        // L0 (idx=2, palBase=0) & L1 (idx=4, palBase=0) across row 0
        for (int p = 0; p < 32; p++) {
            svram[0x3E000 + 0 * 2048 + p] = 0x00010001u;
            svram[0x3E000 + 1 * 2048 + p] = 0x00020002u;
        }
        // Row 0 mask: bit15=1 (x=0..31 -> L0), bit14=0 (x=32..63 -> L1), rest 1
        svram[0x3DC00 + 0] = (0xBFFFu << 16);
        sregs[0x08] = (0x3u << 12) | (0x3u << 8); // L0,L1 4bpp, above3d
        sregs[0x18] = (1u << 31) | 0u;
        sregs[0x19] = (1u << 31) | 0u;
        for (int sx0 = 0; sx0 < 16; sx0++) {
            sregs[0x18] = (1u << 31) | uint32_t(sx0);
            for (uint32_t i = 0; i < 32; i++) reg_wr(t, i * 4, sregs[i]);
            t->line_y = 0; t->line_start = 1; tick(t); t->line_start = 0;
            finish_line(t, svram, spal, sx0 & 1);
            if (!t->line_done) { skip_ok = false; break; }
            for (int x = 0; x < 496; x++) {
                t->comp_re = 1; t->comp_x = x; t->r3d_rgba = 0;
                tick(t);
                t->comp_re = 0;
                tick(t);
                uint32_t got = t->comp_rgb;
                uint32_t exp = ref_render_pixel(svram, spal, sregs, 0, x, 0);
                if (got != exp) {
                    if (skip_bad < 8) std::fprintf(stderr, "  mask-skip diff sx0=%d x=%d got=%06x exp=%06x\n", sx0, x, got, exp);
                    skip_bad++;
                }
            }
        }
        skip_ok = skip_ok && (skip_bad == 0);

        // Reuse a single page, including a warm reset and a tag wrap.
        // Leave the first opaque line in RAM and disable both layers.
        // Transparency must survive every subsequent use of the page.
        auto render_row = [&]() {
            t->line_y = 0;
            t->line_start = 1;
            tick(t);
            t->line_start = 0;
            return finish_line(t, svram, spal);
        };
        auto verify_row = [&](bool visible) {
            for (int x : {0, 31, 32, 63, 64, 495}) {
                t->comp_x = x;
                t->comp_re = 1;
                t->r3d_rgba = 0;
                tick(t);
                t->comp_re = 0;
                tick(t);
                if (bool(t->comp_rgb) != visible) skip_ok = false;
            }
        };
        for (int pass = 0; pass < 2; ++pass) {
            t->rst = 1; tick(t); t->rst = 0;
            for (unsigned i = 0; i < sregs.size(); ++i) reg_wr(t, i * 4, sregs[i]);
            render_row();
            if (!t->line_done) skip_ok = false;
            verify_row(true);
            if (pass == 0) { t->rst = 1; tick(t); t->rst = 0; }
            reg_wr(t, 0x60, 0);
            reg_wr(t, 0x64, 0);
            unsigned short_rows = 0;
            for (int i = 0; i < 256; ++i) {
                if (render_row() < 496) ++short_rows;
                if (!t->line_done) skip_ok = false;
                verify_row(false);
            }
            if (short_rows < 254) skip_ok = false;
            std::printf("  transparent row reuse after %s, %u short rows\n",
                        pass ? "opaque line" : "warm reset", short_rows);
        }
    }

    // Check transitions between tiles, plane pairs and pixel widths.
    // Randomise transparency so stale pixels on either layer stay visible.
    unsigned seed = 0x51cadab1;
    auto random_word = [&]() {
        seed = 1664525u * seed + 1013904223u;
        return seed ^ (seed >> 16);
    };
    for (auto& v : vram) v = random_word();
    for (auto& v : pal) v = uint16_t(random_word());
    const unsigned start_seed = seed;
    unsigned cycles[3] = {};
    for (unsigned mode = 0; mode < 3; ++mode) {
        seed = start_seed;
        for (unsigned n = 0; n < 32; ++n) {
            regs.fill(0);
            unsigned order = random_word() & 15;
            unsigned width = (n & 15);
            regs[0x08] = (width << 12) | (order << 8);
            for (unsigned i = 0; i < 4; ++i) {
                unsigned enabled = n < 16 ? 1 : random_word() & 1;
                regs[0x18+i] = (enabled << 31) | (random_word() & 0x01ff81ffu);
            }
            t->tg_scan_order = order;
            for (unsigned i = 0; i < regs.size(); ++i) reg_wr(t, i * 4, regs[i]);
            for (int y : {0, 7}) {
                t->line_y = y;
                t->line_start = 1;
                tick(t);
                t->line_start = 0;
                int clocks = finish_line(t, vram, pal, mode == 1, mode == 2);
                if (clocks < 0 || !t->line_done || t->pal_req || t->vram_req) return 1;
                cycles[mode] += unsigned(clocks);
                t->comp_page = y & 1;
                for (int x = 0; x < 496; ++x) {
                    uint32_t rgba = random_word();
                    t->comp_x = x;
                    t->comp_re = 1;
                    t->r3d_rgba = rgba;
                    tick(t);
                    t->comp_re = 0;
                    tick(t);
                    uint32_t expected = ref_render_pixel(vram, pal, regs, y, x, rgba);
                    if (expected != t->comp_rgb) {
                        if (bad++ < 5) std::fprintf(stderr,
                            "FAIL: pattern mode %u trial %u row %d x %d got %06x expected %06x\n",
                            mode, n, y, x, unsigned(t->comp_rgb), expected);
                    }
                }
            }
        }
    }
    std::printf("  mixed-width 192 rows, %u immediate / %u stalls / %u delayed cycles\n",
                cycles[0], cycles[1], cycles[2]);

#ifdef STREAM_PALETTE
    // Serial fetch then emit needs over 167k cycles on the same 64 rows.
    if (cycles[2] > 145000) {
        std::fprintf(stderr, "FAIL: pattern fetch no longer overlaps palette reads\n");
        return 1;
    }
#endif

    delete t;
    bool ok = (bad == 0) && timing_ok && skip_ok;
    std::printf("m3_tilegen: %s  bad_px=%d/496  skip_bad=%d  cyc=%d  draw=%d  vbe=%d  pp=%d@%d  vbl=%d@%d\n",
                ok ? "PASS" : "FAIL", bad, skip_bad, cyc, draw_ok, cnt_vbe, cnt_pp, pp_at, cnt_vbl, vbl_at);
    return ok ? 0 : 1;
}
