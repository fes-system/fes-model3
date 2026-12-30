// SPDX-License-Identifier: GPL-3.0-or-later
// End-to-end Verilator verification for Sega Model 3 Step 1.0 model3_sys:
//   - Default mode: clean-room synthetic PPC 603e boot ROM exercising
//       * MPC105 PCI config probe (Dev 0, 13, 14) + BAR1 + direct 0xF8FFF080 write
//       * JTAG TAP bit-bang Step 1.0 IDCODE read & modeword write
//       * 315-5649 I/O + 93C46 EEPROM write/read, RTC-72421 battery check (0x03)
//       * CROM bank switch (bank 1 @ 0xFF000000), Backup RAM, MIDI USART TX
//       * NCR 53C810A SCRIPTS DMA copying Real3D scene from Main RAM + external IRQ
//       * Real3D VROM texture port (0x90000000) & CPU Texture FIFO (0x94000000)
//       * Tilegen 2D foreground (above 3D) & background (below 3D) + compositor
//       * VBL IRQ servicing, LOS register read, and final 0xCAFEBABE marker
//   - Optional local-only ROM-zip mode: --vf3-zip <path> [--cycles N] [--ppm <out.ppm>]
//     (never invoked by default `make test`; no ROM data or hardcoded paths).

#include "Vmodel3_sys.h"
#include "verilated.h"

#include <zlib.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <vector>

static constexpr int SCREEN_W = 496;
static constexpr int SCREEN_H = 384;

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
    void oris(int ra, int rs, uint16_t ui) { emit((25u << 26) | (uint32_t(rs) << 21) | (uint32_t(ra) << 16) | ui); }
    void andi_(int ra, int rs, uint16_t ui) { emit((28u << 26) | (uint32_t(rs) << 21) | (uint32_t(ra) << 16) | ui); }
    void li(int rt, int16_t v) { addi(rt, 0, v); }
    void lis(int rt, uint16_t hi) { addis(rt, 0, int16_t(hi)); }
    void li32(int rt, uint32_t v) {
        lis(rt, uint16_t(v >> 16));
        if (v & 0xFFFFu) ori(rt, rt, uint16_t(v & 0xFFFFu));
    }
    void lwz(int rt, int16_t d, int ra) { emit((32u << 26) | (uint32_t(rt) << 21) | (uint32_t(ra) << 16) | uint16_t(d)); }
    void stw(int rs, int16_t d, int ra) { emit((36u << 26) | (uint32_t(rs) << 21) | (uint32_t(ra) << 16) | uint16_t(d)); }
    void lwbrx(int rt, int ra, int rb) { emit((31u << 26) | (uint32_t(rt) << 21) | (uint32_t(ra) << 16) | (uint32_t(rb) << 11) | (534u << 1)); }
    void stwbrx(int rs, int ra, int rb) { emit((31u << 26) | (uint32_t(rs) << 21) | (uint32_t(ra) << 16) | (uint32_t(rb) << 11) | (662u << 1)); }
    void lbz(int rt, int16_t d, int ra) { emit((34u << 26) | (uint32_t(rt) << 21) | (uint32_t(ra) << 16) | uint16_t(d)); }
    void stb(int rs, int16_t d, int ra) { emit((38u << 26) | (uint32_t(rs) << 21) | (uint32_t(ra) << 16) | uint16_t(d)); }
    void cmpwi(int bf, int ra, int16_t si) { emit((11u << 26) | (uint32_t(bf) << 23) | (uint32_t(ra) << 16) | uint16_t(si)); }
    void cmplw(int bf, int ra, int rb) { emit((31u << 26) | (uint32_t(bf) << 23) | (uint32_t(ra) << 16) | (uint32_t(rb) << 11) | (32u << 1)); }
    void or_(int ra, int rs, int rb) { emit((31u << 26) | (uint32_t(rs) << 21) | (uint32_t(ra) << 16) | (uint32_t(rb) << 11) | (444u << 1)); }
    void srwi(int ra, int rs, int n) { emit((21u << 26) | (uint32_t(rs) << 21) | (uint32_t(ra) << 16) | (uint32_t((32 - n) & 31) << 11) | (uint32_t(n) << 6) | (31u << 1)); }
    void rlwinm(int ra, int rs, int sh, int mb, int me) {
        emit((21u << 26) | (uint32_t(rs) << 21) | (uint32_t(ra) << 16) | (uint32_t(sh) << 11) | (uint32_t(mb) << 6) | (uint32_t(me) << 1));
    }
    void mfmsr(int rt) { emit((31u << 26) | (uint32_t(rt) << 21) | (83u << 1)); }
    void mtmsr(int rs) { emit((31u << 26) | (uint32_t(rs) << 21) | (146u << 1)); }
    void rfi() { emit((19u << 26) | (50u << 1)); }
    void sync() { emit((31u << 26) | (598u << 1)); }
    void eieio() { emit((31u << 26) | (854u << 1)); }
    void nop() { ori(0, 0, 0); }
    void blr() { emit((19u << 26) | (20u << 21) | (16u << 1)); }
    void b(const std::string& lbl) { fixups.push_back({uint32_t(words.size()), lbl, false, false, 0, 0}); emit(0); }
    void bl(const std::string& lbl) { fixups.push_back({uint32_t(words.size()), lbl, true, false, 0, 0}); emit(0); }
    void beq(const std::string& lbl) { fixups.push_back({uint32_t(words.size()), lbl, false, true, 12, 2}); emit(0); }
    void bne(const std::string& lbl) { fixups.push_back({uint32_t(words.size()), lbl, false, true, 4, 2}); emit(0); }
    void bdz(const std::string& lbl) { fixups.push_back({uint32_t(words.size()), lbl, false, true, 18, 0}); emit(0); }
    void bdnz(const std::string& lbl) { fixups.push_back({uint32_t(words.size()), lbl, false, true, 16, 0}); emit(0); }
    void mtctr(int rs) { emit((31u << 26) | (uint32_t(rs) << 21) | (9u << 16) | (467u << 1)); }
    void mfspr(int rt, int spr) {
        uint32_t sprf = uint32_t(((spr & 0x1F) << 5) | ((spr >> 5) & 0x1F));
        emit((31u << 26) | (uint32_t(rt) << 21) | (sprf << 11) | (339u << 1));
    }
    void mtspr(int spr, int rs) {
        uint32_t sprf = uint32_t(((spr & 0x1F) << 5) | ((spr >> 5) & 0x1F));
        emit((31u << 26) | (uint32_t(rs) << 21) | (sprf << 11) | (467u << 1));
    }
    void resolve() {
        for (const auto& f : fixups) {
            auto it = labels.find(f.lbl);
            if (it == labels.end()) {
                std::fprintf(stderr, "Missing label: %s\n", f.lbl.c_str());
                std::exit(2);
            }
            int32_t cur = int32_t(base_pc + f.idx * 4);
            int32_t dst = int32_t(it->second);
            int32_t off = dst - cur;
            if (!f.cond) {
                words[f.idx] = (18u << 26) | (uint32_t(off) & 0x03FFFFFCu) | (f.link ? 1u : 0u);
            } else {
                words[f.idx] = (16u << 26) | (f.bo << 21) | (f.bi << 16) | (uint32_t(off) & 0xFFFCu) | (f.link ? 1u : 0u);
            }
        }
    }
};

// -----------------------------------------------------------------------------
// Backing memories for model3_sys
// -----------------------------------------------------------------------------
struct SysMem {
    std::vector<uint8_t> main_ram;     // 8 MiB BE
    std::vector<uint8_t> fixed_crom;   // 8 MiB BE (0xFF800000..0xFFFFFFFF)
    std::vector<uint8_t> banked_crom;  // 128 MiB BE (16 x 8 MiB)
    std::vector<uint8_t> backup_ram;   // 128 KiB Backup RAM + 128 KiB Security Board RAM

    std::vector<uint32_t> cull_lo;     // 4 MiB LE (1M words)
    std::vector<uint32_t> cull_hi;     // 1 MiB LE (256K words)
    std::vector<uint32_t> poly_ram;    // 4 MiB LE (1M words)
    std::vector<uint32_t> vrom;        // 32 MiB LE (8M words)
    std::vector<uint32_t> tex_fifo;    // 1 MiB LE (256K words)
    std::vector<uint32_t> upd_log;     // 2 MiB LE (512K words, region 5)
    std::vector<uint16_t> tex_ram;     // 8 MiB (4M u16)

    std::vector<uint32_t> fb_rgba, fb_depth;
    std::vector<uint8_t>  fb_mark, fb_stencil;

    std::vector<uint32_t> tg_vram;     // 1 MiB LE (256K words)
    std::vector<uint32_t> tg_pal;      // 128 KiB LE (32K words)

    std::vector<uint8_t>  vid_frame;   // 496*384*3 RGB888
    uint32_t frames_captured = 0;

    void init() {
        main_ram.assign(8u * 1024 * 1024, 0);
        fixed_crom.assign(8u * 1024 * 1024, 0);
        banked_crom.assign(128u * 1024 * 1024, 0);
        backup_ram.assign(256u * 1024, 0);
        cull_lo.assign(1u << 20, 0);
        cull_hi.assign(1u << 18, 0);
        poly_ram.assign(1u << 20, 0);
        vrom.assign(1u << 23, 0);
        tex_fifo.assign(1u << 18, 0);
        upd_log.assign(1u << 19, 0);
        tex_ram.assign(4u << 20, 0);
        fb_rgba.assign(SCREEN_W * SCREEN_H, 0);
        fb_depth.assign(SCREEN_W * SCREEN_H, 0);
        fb_mark.assign(SCREEN_W * SCREEN_H, 0);
        fb_stencil.assign(SCREEN_W * SCREEN_H, 0);
        tg_vram.assign(1u << 18, 0);
        tg_pal.assign(1u << 15, 0);
        vid_frame.assign(SCREEN_W * SCREEN_H * 3, 0);
    }

    static void put_be32(std::vector<uint8_t>& buf, uint32_t off, uint32_t v) {
        buf[off + 0] = uint8_t(v >> 24);
        buf[off + 1] = uint8_t(v >> 16);
        buf[off + 2] = uint8_t(v >> 8);
        buf[off + 3] = uint8_t(v);
    }
    static uint32_t get_be32(const std::vector<uint8_t>& buf, uint32_t off) {
        return (uint32_t(buf[off + 0]) << 24) | (uint32_t(buf[off + 1]) << 16) |
               (uint32_t(buf[off + 2]) << 8)  | uint32_t(buf[off + 3]);
    }
    static void put_le32_in_be(std::vector<uint8_t>& buf, uint32_t off, uint32_t v) {
        buf[off + 0] = uint8_t(v & 0xFF);
        buf[off + 1] = uint8_t((v >> 8) & 0xFF);
        buf[off + 2] = uint8_t((v >> 16) & 0xFF);
        buf[off + 3] = uint8_t((v >> 24) & 0xFF);
    }
    static uint32_t apply_be32(uint32_t old_v, uint32_t new_v, uint8_t be) {
        uint32_t m = 0;
        if (be & 1) m |= 0x000000FFu;
        if (be & 2) m |= 0x0000FF00u;
        if (be & 4) m |= 0x00FF0000u;
        if (be & 8) m |= 0xFF000000u;
        return (old_v & ~m) | (new_v & m);
    }
    static uint32_t f2b(float f) { uint32_t b; std::memcpy(&b, &f, 4); return b; }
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
};

// -----------------------------------------------------------------------------
// Build clean-room synthetic PPC 603e boot ROM + DMA scene + VROM textures
// -----------------------------------------------------------------------------
static constexpr uint32_t ISSUE_DATA = 0x00022000;
static constexpr uint32_t BLOCKED_DATA = 0x80000018;

static uint32_t build_synthetic_boot(SysMem& m, uint32_t& trap_pc, uint32_t& store_pc) {
    // Magic words for CROM bank test
    SysMem::put_be32(m.banked_crom, 0x00000000u, 0xBA000000u); // Bank 0
    SysMem::put_be32(m.banked_crom, 0x00800000u, 0xBA01C0DEu); // Bank 1

    // 1. Place a 32x32 16-bit solid GREEN texture (ARGB1555: A=1,R=0,G=31,B=0 = 0x83E0)
    //    at VROM word address 0x1000 (for 0x90000000 VROM texture port test).
    //    Packet header word 0 = byte_size = 2 + (32*32*2) = 2050 -> num_words = (2 + 1025)/4 = 256... wait:
    //    Formula: num_words = (2 + vrom[addr]/2)/4. Header is 2 words (len + hdr), 32x32 16b = 512 u32 words.
    //    So total words = 514 -> vrom[addr] = (514*4 - 2)*2 = 4108!
    auto write_tex_pkt = [&](std::vector<uint32_t>& dst, uint32_t off, uint16_t texel, int tx, int ty) {
        uint32_t hdr = (uint32_t(tx / 32) & 0x3Fu) | ((uint32_t(ty / 32) & 0x1Fu) << 7) |
                       (0u << 14) /*32*/ | (0u << 17) /*32*/ |
                       (1u << 21) | (1u << 22) | (1u << 23) /*16-bit*/ | (1u << 24) /*no mips*/;
        dst[off + 0] = 514u * 8u; // 4112 -> (2 + 4112/2)/4 = 514 words (2 hdr + 512 data)
        dst[off + 1] = hdr;
        uint32_t pair = uint32_t(texel) | (uint32_t(texel) << 16);
        for (int i = 0; i < 512; i++) dst[off + 2 + i] = pair;
    };
    write_tex_pkt(m.vrom, 0x1000, 0x83E0u /*green*/, 0, 0);

    // 2. Stage Real3D scene (viewport + cull node + bright RED flat triangle) in Main RAM
    //    so NCR 53C810A SCRIPTS DMA copies them into cull_hi/cull_lo/poly_ram!
    std::vector<uint32_t> vp(0x26, 0);
    vp[0x00] = 0; // pri=0
    vp[0x01] = 0x01000000u; // next=end
    vp[0x02] = 0x00000100u; // child=cull_lo[0x100]
    vp[0x03] = SysMem::f2b(1.0f);
    vp[0x04] = SysMem::f2b(1.0f); vp[0x05] = 0; vp[0x06] = 0; vp[0x07] = SysMem::f2b(1.0f);
    float cv = 0.5f, cw = 1.0f / (2.0f * 0.7741935f);
    vp[0x08] = SysMem::f2b(cv); vp[0x09] = SysMem::f2b(cw);
    vp[0x0A] = SysMem::f2b(0.5f); vp[0x0B] = SysMem::f2b(0.5f);
    float s = 0.70710678f;
    vp[0x0C] = SysMem::f2b(s); vp[0x0D] = SysMem::f2b(-s);
    vp[0x0E] = SysMem::f2b(s); vp[0x0F] = SysMem::f2b(s);
    vp[0x10] = SysMem::f2b(s); vp[0x11] = SysMem::f2b(s);
    vp[0x12] = SysMem::f2b(s); vp[0x13] = SysMem::f2b(-s);
    vp[0x14] = uint32_t(SCREEN_W * 4) | (uint32_t(SCREEN_H * 4) << 16);
    vp[0x16] = 0x1000; vp[0x17] = 0x2000;
    vp[0x1C] = (uint32_t(248 * 16)) | (uint32_t(192 * 16) << 16); // LOS sample at screen center
    vp[0x21] = SysMem::f2b(1e-6f);
    vp[0x24] = (0x40u << 8); // ambient 0.25
    vp[0x25] = (0xFFu << 16);
    for (size_t i = 0; i < vp.size(); i++) SysMem::put_le32_in_be(m.main_ram, 0x2000u + uint32_t(i * 4), vp[i]);

    // Cull node (8 words) -> poly_ram[0x100] (bit 24 selects poly_ram vs cull_lo)
    uint32_t cn[8] = {};
    cn[0] = 2u | 0x10u; // model node, use_translate=true at (0,0,0)
    cn[1] = 0x7Fu << 12;
    cn[5] = 0x01000100u; // poly_ram word 0x100
    cn[6] = 0x01000000u; // no sibling
    cn[7] = uint32_t(SysMem::f32_to_pf16(100.0f)) | (uint32_t(SysMem::f32_to_pf16(100.0f)) << 16);
    for (int i = 0; i < 8; i++) SysMem::put_le32_in_be(m.main_ram, 0x2200u + uint32_t(i * 4), cn[i]);

    // 12-word Real3D base matrix (inverts the Z,X,Y fix-up so model coords == view coords)
    // DMA to cull_lo[0x1000] (0x8C00_4000, matching vp[0x16]=0x1000)
    float id_mat[12] = { 0,0,0, 0,0,-1, 1,0,0, 0,-1,0 };
    for (int i = 0; i < 12; i++) SysMem::put_le32_in_be(m.main_ram, 0x2600u + uint32_t(i * 4), SysMem::f2b(id_mat[i]));

    // Bright RED opaque triangle covering center of screen (z=-4)
    uint32_t poly[19] = {};
    poly[0] = (32u << 26); // tri
    poly[1] = SysMem::pack_fnorm(0.0f) | 0x40u /*uv_scale_1*/ | 0x10u /*double_sided*/ | 0x04u /*last*/ | 0x02u /*rgb*/;
    poly[2] = SysMem::pack_fnorm(0.0f);
    poly[3] = SysMem::pack_fnorm(1.0f);
    poly[4] = (240u << 24) | (16u << 16) | (16u << 8); // bright red (240,16,16)
    poly[5] = 0x1000u << 8;
    poly[6] = 0x00800000u /*opaque*/ | 0x00010000u /*unlit*/ | (16u << 11);
    poly[7] = SysMem::pack_vcoord_n(-2.5f, 0); poly[8] = SysMem::pack_vcoord_n(-2.0f, 0); poly[9]  = SysMem::pack_vcoord_n(-4.0f, 127); poly[10] = 0;
    poly[11] = SysMem::pack_vcoord_n( 2.5f, 0); poly[12] = SysMem::pack_vcoord_n(-2.0f, 0); poly[13] = SysMem::pack_vcoord_n(-4.0f, 127); poly[14] = 0;
    poly[15] = SysMem::pack_vcoord_n( 0.0f, 0); poly[16] = SysMem::pack_vcoord_n( 2.0f, 0); poly[17] = SysMem::pack_vcoord_n(-4.0f, 127); poly[18] = 0;
    for (int i = 0; i < 19; i++) SysMem::put_le32_in_be(m.main_ram, 0x2400u + uint32_t(i * 4), poly[i]);

    // 3. NCR 53C810A SCRIPTS program at Main RAM 0x3000 (LE32 words)
    uint32_t sp = 0x3000u;
    auto s_emit = [&](uint32_t w) { SysMem::put_le32_in_be(m.main_ram, sp, w); sp += 4; };
    s_emit(0xC0000000u | uint32_t(vp.size() * 4)); s_emit(0x00002000u); s_emit(0x8E000000u); // copy viewport -> cull_hi[0]
    s_emit(0xC0000020u); s_emit(0x00002200u); s_emit(0x8C000400u);                          // copy cull node -> cull_lo[0x100]
    s_emit(0xC0000030u); s_emit(0x00002600u); s_emit(0x8C004000u);                          // copy identity mat -> cull_lo[0x1000]
    s_emit(0xC0000000u | (19u * 4u)); s_emit(0x00002400u); s_emit(0x98000400u);             // copy tri -> poly_ram[0x100]
    s_emit(0x98080000u); s_emit(0xD00DCAFEu);                                               // INT -> triggers PPC ext IRQ

    // 3b. Second SCRIPTS program at Main RAM 0x3100 for D-cache <-> DMA coherency test
    SysMem::put_be32(m.main_ram, 0x20100u, 0xAAAA5555u);
    sp = 0x3100u;
    s_emit(0xC0000004u); s_emit(0x00020000u); s_emit(0x00020100u); // copy 4 bytes 0x20000 -> 0x20100
    s_emit(0x98080000u); s_emit(0xD00D0002u);                      // INT (polled before EE=1)

    // 4. External interrupt handler at 0xFFF0_0500 (fixed_crom offset 0x700500)
    Asm isr(0xFFF00500u);
    // Save r3, r4, r5 in scratch Backup RAM 0xF00C_0100..0xF00C_010C
    isr.li32(3, 0xF00C0100u);
    isr.stw(4, 0, 3);
    isr.stw(5, 4, 3);
    isr.stw(6, 8, 3);
    // Check 53C810 ISTAT (0xC000_0014): if DIP (bit 0), read DSTAT (0xC000_000C) and increment scsi_irq_cnt at 0xF00C_0010
    isr.li32(4, 0xC0000000u);
    isr.lbz(5, 0x14, 4);
    isr.andi_(5, 5, 0x01);
    isr.beq("chk_vbl");
    isr.lbz(5, 0x0C, 4); // clear-on-read DSTAT -> clears SCSI IRQ
    isr.lwz(6, 0x10 - 0x100, 3);
    isr.addi(6, 6, 1);
    isr.stw(6, 0x10 - 0x100, 3);
    isr.stw(5, 0x14 - 0x100, 3); // save DSTAT
    isr.label("chk_vbl");
    // Check board IRQ pending (0xF010_0018): if bit 1 (0x02), W1C ack and increment vbl_irq_cnt at 0xF00C_0018
    isr.li32(4, 0xF0100000u);
    isr.lbz(5, 0x18, 4);
    isr.andi_(5, 5, 0x02);
    isr.beq("isr_done");
    isr.li(5, 0x02);
    isr.stb(5, 0x18, 4);
    isr.lwz(6, 0x18 - 0x100, 3);
    isr.addi(6, 6, 1);
    isr.stw(6, 0x18 - 0x100, 3);
    isr.label("isr_done");
    isr.lwz(4, 0, 3);
    isr.lwz(5, 4, 3);
    isr.lwz(6, 8, 3);
    isr.rfi();
    isr.resolve();
    for (size_t i = 0; i < isr.words.size(); i++)
        SysMem::put_be32(m.fixed_crom, 0x700500u + uint32_t(i * 4), isr.words[i]);

    // 5. Reset trampoline at 0xFFF0_0100 -> jump to main boot program at 0xFFF0_1000
    //    (keeps 0xFFF0_0500 external interrupt handler completely clear of main code!)
    Asm tramp(0xFFF00100u);
    tramp.emit((18u << 26) | ((0xFFF01000u - 0xFFF00100u) & 0x03FFFFFCu));
    SysMem::put_be32(m.fixed_crom, 0x700100u, tramp.words[0]);

    // 6. Main boot program at 0xFFF0_1000 (fixed_crom offset 0x701000)
    Asm p(0xFFF01000u);
    // Clear status area in Backup RAM 0xF00C_0000..0xF00C_004F
    p.li32(31, 0xF00C0000u);
    p.li(3, 0);
    for (int off = 0; off < 0x50; off += 4) p.stw(3, int16_t(off), 31);

    // Step A: MPC105 PCI probe (Dev 0, 13, 14) + BAR1 write + direct 0xF8FFF080 write
    p.li32(10, 0xF0800CF8u);
    p.li32(11, 0xF0C00CF8u);
    // Read Dev 0 reg 0 -> expect 0x57100100 (BE bytes of LE 0x00011057)
    p.li32(3, 0x00000080u); // bswap32(0x80000000)
    p.stw(3, 0, 10); p.eieio();
    p.lwz(4, 0, 11);
    p.stw(4, 0x20, 31);
    // Read Dev 13 (Real3D Mercury) reg 0 -> expect bswap32(0x16C311DB) = 0xDB11C316
    p.li32(3, 0x00680080u); // bswap32(0x80006800)
    p.stw(3, 0, 10); p.eieio();
    p.lwz(4, 0, 11);
    p.stw(4, 0x24, 31);
    // Read Dev 14 (53C810) reg 0 -> expect bswap32(0x00011000) = 0x00100100
    p.li32(3, 0x00700080u); // bswap32(0x80007000)
    p.stw(3, 0, 10); p.eieio();
    p.lwz(4, 0, 11);
    p.stw(4, 0x28, 31);
    // Direct write to MPC105 reg 0x80..0x83 (0xF8FFF080) and read back via PCI CONFIG_DATA
    p.li32(12, 0xF8FFF080u);
    p.li32(3, 0x11223344u);
    p.stw(3, 0, 12); p.eieio();
    p.li32(3, 0x80000080u); // bswap32(0x80000080)
    p.stw(3, 0, 10); p.eieio();
    p.lwz(4, 0, 11);
    p.stw(4, 0x2C, 31);

    // Step B: JTAG TAP reset -> ShiftDR -> capture 196-bit IDCODEs (grab bits [3..34] = Mars01 0x116C6057)
    p.li32(13, 0xF0100000u);
    // Helper lambda to emit one jtag_clk(tms, tdi) returning TDO bit in r5
    auto emit_jtag_clk = [&](int tms, int tdi) {
        uint8_t base = 0x80u | (tms ? 0x04u : 0u) | (tdi ? 0x20u : 0u);
        p.li(6, base);
        p.stb(6, 0x0C, 13);
        p.lbz(5, 0x10, 13);
        p.srwi(5, 5, 5);
        p.andi_(5, 5, 1);
        p.li(6, base | 0x40u);
        p.stb(6, 0x0C, 13);
        p.li(6, base);
        p.stb(6, 0x0C, 13);
    };
    for (int i = 0; i < 5; i++) emit_jtag_clk(1, 0); // Test-Logic-Reset
    emit_jtag_clk(0, 0); emit_jtag_clk(1, 0); emit_jtag_clk(0, 0); emit_jtag_clk(0, 0); // Shift-DR
    for (int i = 0; i < 3; i++) emit_jtag_clk(0, 0); // skip 3D-RAM 3,2,1 bypass bits
    p.li(7, 0); // accumulate Mars01 IDCODE in r7
    for (int b = 0; b < 32; b++) {
        emit_jtag_clk(b == 31 ? 1 : 0, 0);
        if (b > 0) p.rlwinm(5, 5, b, 31 - b, 31 - b);
        p.or_(7, 7, 5);
    }
    p.stw(7, 0x30, 31);
    emit_jtag_clk(1, 0); emit_jtag_clk(0, 0); // Update-DR -> RTI

    // Step C: RTC-72421 battery check byte +1 == 0x03
    p.li32(14, 0xF0140000u);
    p.lbz(4, 1, 14);
    p.stw(4, 0x34, 31);

    // Step D: CROM bank switch -> bank 1 (write ~1 & 0xF = 0xFE to 0xF010_0008), read 0xFF00_0000
    p.li(3, 0xFE);
    p.stb(3, 0x08, 13);
    p.eieio();
    p.li32(15, 0xFF000000u);
    p.lwz(4, 0, 15);
    p.stw(4, 0x38, 31);

    // Step E: 315-5649 + 93C46 EEPROM (EWEN -> WRITE addr 3 = 0x5AA5)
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
    emit_eep_bits(0x130u, 9); emit_eep_clk(0, 0); // EWEN
    emit_eep_bits((0x5u << 22) | (3u << 16) | 0x5AA5u, 25); emit_eep_clk(0, 0);
    emit_eep_clk(0, 0); emit_eep_clk(0, 0);

    // Step F: MIDI USART init + transmit 0x90
    p.li32(17, 0xF0080000u);
    p.li(3, 0x4E); p.stb(3, 4, 17); // mode
    p.li(3, 0x05); p.stb(3, 4, 17); // cmd: TxEN | RxEN
    p.li(3, 0x90); p.stb(3, 0, 17); // TX byte

    // Step G: Configure Tilegen
    //   - Layer 0 (above 3D, 4bpp): solid MAGENTA (31,0,31 = 0x7C1F) at tile (x=160..191, y=160..191)
    //   - Layer 2 (below 3D, 4bpp): solid DARK BLUE (0,0,16 = 0x4000) across entire screen
    //   - Notice 4bpp name table word at 0xF10F8000 + lidx*0x2000 + row*128 + pair*4
    //   - Palette 0 = transparent (0x8000); Pal 1 = dark blue (0x4000); Pal 2 = magenta (0x7C1F)
    p.li32(18, 0xF1000000u); // Tilegen VRAM
    p.li32(19, 0xF1100000u); // Tilegen Palette
    p.li32(20, 0xF1180000u); // Tilegen Regs
    // Pal[0] = 0x8000 (transp), Pal[1] = 0x4000 (dark blue), Pal[2] = 0x7C1F (magenta)
    p.li32(3, 0x00800000u); p.stw(3, 0, 19); // bswap32(0x00008000)
    p.li32(3, 0x00400000u); p.stw(3, 4, 19); // bswap32(0x00004000)
    p.li32(3, 0x1F7C0000u); p.stw(3, 8, 19); // bswap32(0x00007C1F)
    // Pattern 1 (4bpp tile idx 0, bank 1 -> pidx=1 -> offset pidx*32 = 0x20): all pixel 1 (0x11111111)
    p.li32(3, 0x11111111u);
    for (int i = 0; i < 8; i++) p.stw(3, int16_t(0x20 + i * 4), 18);
    // Pattern 2 (4bpp tile idx 1, bank 0 -> pidx=2 -> offset 0x40): all pixel 2 (0x22222222)
    p.li32(3, 0x22222222u);
    for (int i = 0; i < 8; i++) p.stw(3, int16_t(0x40 + i * 4), 18);
    // Stencil mask: all 1s (0xFFFFFFFF -> select primary layer 0 for Pair A, layer 2 for Pair B)
    p.li32(21, 0xF10F7000u);
    p.li32(3, 0xFFFFFFFFu);
    p.li(4, 384); p.mtctr(4);
    p.label("mask_loop");
    p.stw(3, 0, 21); p.addi(21, 21, 4); p.bdnz("mask_loop");
    // Layer 2 name table (0xF10F8000 + 2*0x2000 = 0xF10FC000): fill all 32*48=1536 pairs with tile 0x8000 (pidx=1)
    p.li32(21, 0xF10FC000u);
    p.li32(3, 0x00800080u); // bswap32(0x80008000)
    p.li(4, 32 * 48); p.mtctr(4);
    p.label("nt2_loop");
    p.stw(3, 0, 21); p.addi(21, 21, 4); p.bdnz("nt2_loop");
    // Layer 0 name table (0xF10F8000): fill rows 20..23 (y=160..191), pairs 10..11 (x=160..191) with tile 0x0001 (pidx=2)
    p.li32(21, 0xF10F8000u);
    p.li32(3, 0x01000100u); // bswap32(0x00010001)
    for (int row = 20; row < 24; row++) {
        for (int pair = 10; pair < 12; pair++) {
            p.stw(3, int16_t(row * 128 + pair * 4), 21);
        }
    }
    // Tilegen regs: 0x20 = (is4bit=0x5 << 12) | (above3d=0x1 << 8) = 0x5100 -> LE bswap32 = 0x00510000
    p.li32(3, 0x00510000u); p.stw(3, 0x20, 20);
    // Enable Layer 0 (0x60) & Layer 2 (0x68): bit 31 = 1 -> bswap32(0x80000000) = 0x00000080
    p.li32(3, 0x00000080u);
    p.stw(3, 0x60, 20);
    p.stw(3, 0x68, 20);
    // Ping-pong flip line reg 0x08 = 383 (0x17F -> bswap32 = 0x7F010000, matching Lost World)
    p.li32(3, 0x7F010000u); p.stw(3, 0x08, 20);

    // A denied data access should take DSI even while a divide is
    // pending. Preserve DAR and SRR0, then resume after the bad load.
    Asm dsi(0xFFF00300u);
    dsi.mfspr(28, 19);
    dsi.mfspr(29, 26);
    dsi.addi(30, 29, 4);
    dsi.mtspr(26, 30);
    dsi.rfi();
    for (size_t i = 0; i < dsi.words.size(); ++i)
        SysMem::put_be32(m.fixed_crom, 0x700300 + 4*i, dsi.words[i]);

    Asm fp(0xFFF00700u);
    fp.mfspr(28, 27);
    fp.mfspr(29, 26);
    fp.addi(30, 29, 4);
    fp.mtspr(26, 30);
    fp.rfi();
    for (size_t i = 0; i < fp.words.size(); ++i)
        SysMem::put_be32(m.fixed_crom, 0x700700 + 4*i, fp.words[i]);

    // Step G.5: D-cache (W=0, M=1) <-> 53C810 DMA coherency test (no dcbf/dcbst!)
    p.li32(3, 0x000000FEu); p.mtspr(536, 3); // DBAT0U: 0x0000_0000 (8 MiB, Vs=1)
    p.li32(3, 0x0000001Au); p.mtspr(537, 3); // DBAT0L: W=0, I=0, M=1, G=1, RW
    p.li32(3, 0xC00000FEu); p.mtspr(538, 3); // DBAT1U: 0xC000_0000 (8 MiB, Vs=1)
    p.li32(3, 0xC000002Au); p.mtspr(539, 3); // DBAT1L: W=0, I=1, M=0, G=1, RW
    p.li32(3, 0xF0001FFEu); p.mtspr(540, 3); // DBAT2U: 0xF000_0000 (256 MiB, Vs=1)
    p.li32(3, 0xF000002Au); p.mtspr(541, 3); // DBAT2L: W=0, I=1, M=0, G=1, RW
    p.li32(3, 0x80000002u); p.mtspr(542, 3); // DBAT3U: 128 KiB, Vs
    p.li(3, 0); p.mtspr(543, 3);              // DBAT3L: no access
    p.li32(3, 0x0000CC00u); p.mtspr(1008, 3); // HID0: ICE | DCE | ICFI | DCFI
    p.li32(3, 0x0000C000u); p.mtspr(1008, 3); // HID0: ICE | DCE
    p.mfmsr(3); p.ori(3, 3, 0x0010u); p.mtmsr(3); p.sync(); // MSR.DR=1
    // Exercise RAM write-through misses, hits and partial stores
    // with an external memory that holds off acknowledgement.
    p.mfmsr(5); p.ori(3, 5, 0x2000); p.mtmsr(3); // enable FP
    p.li32(27, ISSUE_DATA);
    p.li32(3, 0x3FC00000u); p.stw(3, 0, 27);
    p.li32(4, 0x3F000000u); p.stw(4, 4, 27);
    p.emit((48u << 26) | (1u << 21) | (27u << 16));      // lfs f1,0(r27) = 1.5
    p.emit((48u << 26) | (2u << 21) | (27u << 16) | 4);  // lfs f2,4(r27) = 0.5
    // A cached load to a different FPR can reach the write port
    // with an older multiply. Check both results, then target the
    // pending divide destination and check the younger load wins.
    while (p.pc() & 31u) p.ori(0, 0, 0);
    p.emit((59u << 26) | (8u << 21) | (1u << 16) | (2u << 6) | (25u << 1)); // fmuls f8,f1,f2
    p.emit((48u << 26) | (9u << 21) | (27u << 16) | 4);   // lfs f9,4(r27)
    p.emit((52u << 26) | (8u << 21) | (27u << 16) | 96);
    p.emit((52u << 26) | (9u << 21) | (27u << 16) | 100);
    p.emit((63u << 26) | (10u << 21) | (1u << 16) | (2u << 11) | (18u << 1)); // fdiv f10,f1,f2
    p.emit((48u << 26) | (10u << 21) | (27u << 16));       // lfs f10,0(r27)
    p.emit((52u << 26) | (10u << 21) | (27u << 16) | 104);
    // A cached load feeds all three operands on its write edge.
    // Replace the same FPR and store it immediately. Finally hold
    // the consumer behind an older divide and use both forwarded
    // values when the divide completes.
    while (p.pc() & 31u) p.ori(0, 0, 0);
    p.emit((48u << 26) | (13u << 21) | (27u << 16));       // lfs f13,0(r27)
    p.emit((59u << 26) | (14u << 21) | (13u << 16) | (13u << 11) | (13u << 6) | (29u << 1));
    p.emit((52u << 26) | (14u << 21) | (27u << 16) | 116); // stfs f14,116(r27) = 3.75
    p.emit((48u << 26) | (13u << 21) | (27u << 16) | 4);   // lfs f13,4(r27)
    p.emit((52u << 26) | (13u << 21) | (27u << 16) | 120); // stfs f13,120(r27) = 0.5
    p.emit((63u << 26) | (15u << 21) | (1u << 16) | (2u << 11) | (18u << 1)); // fdiv f15,f1,f2
    p.emit((48u << 26) | (13u << 21) | (27u << 16));       // lfs f13,0(r27)
    p.emit((59u << 26) | (14u << 21) | (13u << 16) | (13u << 11) | (15u << 6) | (29u << 1));
    p.emit((52u << 26) | (14u << 21) | (27u << 16) | 124); // stfs f14,124(r27) = 6
    // Dependent consumers use the just-completed result on all
    // three FPR inputs, including a read/modify/write and a store.
    while (p.pc() & 31u) p.ori(0, 0, 0);
    p.emit((59u << 26) | (11u << 21) | (1u << 16) | (2u << 11) | (21u << 1)); // fadds f11,f1,f2 = 2
    p.emit((59u << 26) | (11u << 21) | (11u << 16) | (11u << 6) | (25u << 1)); // fmuls f11,f11,f11 = 4
    p.emit((59u << 26) | (11u << 21) | (11u << 16) | (11u << 11) | (11u << 6) | (29u << 1)); // fmadds = 20
    p.emit((59u << 26) | (12u << 21) | (1u << 16) | (11u << 11) | (20u << 1)); // fsubs f12,f1,f11 = -18.5
    p.emit((52u << 26) | (12u << 21) | (27u << 16) | 112);
    // Cancel three leading bits, then feed the result into a
    // fused operation with an exponent gap of six. Negating an
    // exactly cancelling product must preserve negative zero.
    p.emit((59u << 26) | (16u << 21) | (2u << 16) | (2u << 6) | (25u << 1)); // 0.25
    p.emit((59u << 26) | (17u << 21) | (16u << 16) | (2u << 6) | (25u << 1)); // 0.125
    p.emit((59u << 26) | (18u << 21) | (1u << 16) | (17u << 11) | (20u << 1)); // 1.375
    p.emit((59u << 26) | (18u << 21) | (1u << 16) | (18u << 11) | (20u << 1)); // 0.125
    p.emit((59u << 26) | (20u << 21) | (18u << 16) | (1u << 11) | (18u << 6) | (29u << 1));
    p.emit((59u << 26) | (19u << 21) | (1u << 16) | (8u << 11) | (2u << 6) | (30u << 1));
    p.emit((52u << 26) | (18u << 21) | (27u << 16) | 128);
    p.emit((52u << 26) | (19u << 21) | (27u << 16) | 132);
    p.emit((52u << 26) | (20u << 21) | (27u << 16) | 136);
    // Retire through a cached loop with a dependent integer load.
    // The branch can sit in the fetch buffer behind the load. Check
    // both the forwarded word and fall-through after CTR reaches zero.
    p.li(10, 7);
    p.mtctr(10);
    p.li(11, 0);
    while (p.pc() & 31u) p.ori(0, 0, 0);
    p.label("cache_branch");
    p.addi(11, 11, 1);
    p.lwz(10, 4, 27);
    p.emit((31u << 26) | (11u << 21) | (11u << 16) | (10u << 11) | (266u << 1)); // add r11,r11,r10
    p.bdnz("cache_branch");
    p.stw(11, 108, 27);
    p.li32(6, BLOCKED_DATA);
    p.li(7, 42);
    p.emit((63u << 26) | (3u << 21) | (1u << 16) | (2u << 11) | (18u << 1)); // fdiv f3,f1,f2
    uint32_t fault_pc = p.pc();
    p.lwz(7, 0, 6);
    p.emit((59u << 26) | (4u << 21) | (3u << 16) | (1u << 11) | (2u << 6) | (29u << 1)); // fmadds f4,f3,f2,f1
    p.stw(28, 8, 27);
    p.stw(29, 12, 27);
    p.emit((63u << 26) | (5u << 21) | (3u << 16) | (4u << 11) | (21u << 1)); // fadd f5,f3,f4
    p.emit((52u << 26) | (5u << 21) | (27u << 16) | 16); // stfs f5,16(r27)
    p.stw(7, 20, 27);
    p.stb(7, 1, 27);
    p.lwz(8, 0, 27);
    p.stw(8, 24, 27);
    // Cross both a beat and a line at byte 61. The second beat
    // must wait for the first post, and the reload must see both.
    p.li32(8, 0xD39B7EACu);
    p.stw(8, 61, 27);
    p.lwz(9, 61, 27);
    p.stw(9, 72, 27);
    // A split load and two independent aligned loads. Use both
    // results immediately, including the last direct writeback.
    while (p.pc() & 31u) p.ori(0, 0, 0);
    p.lwz(10, 61, 27);
    p.lwz(11, 4, 27);
    p.lwz(12, 72, 27);
    p.or_(12, 12, 11);
    p.stw(10, 140, 27);
    p.stw(12, 144, 27);
    p.emit((48u << 26) | (21u << 21) | (27u << 16) | 4);   // lfs f21,4(r27)
    p.emit((48u << 26) | (22u << 21) | (27u << 16) | 16);  // lfs f22,16(r27)
    p.emit((52u << 26) | (22u << 21) | (27u << 16) | 148); // stfs f22,148(r27)
    p.emit((52u << 26) | (21u << 21) | (27u << 16) | 152); // stfs f21,152(r27)
    // The DSI belongs to the store. A younger increment must retire
    // exactly once after RFI.
    p.li(10, 100);
    while ((p.pc() & 31u) > 12u) p.ori(0, 0, 0);
    store_pc = p.pc();
    p.stw(9, 0, 6);
    p.addi(10, 10, 1);
    p.stw(29, 156, 27);
    p.stw(10, 160, 27);
    p.stw(28, 164, 27);
    p.sync();
    // FE0/FE1 + invalid-operation enable. Keep both stores and
    // the trapping 0/0 on one I-cache line. The first store blocks
    // the bus and the second is still pending when the FP op arrives.
    p.emit((63u << 26) | (6u << 21) | (1u << 16) | (1u << 11) | (20u << 1)); // fsub f6,f1,f1
    p.emit((63u << 26) | (24u << 21) | (38u << 1)); // mtfsb1 24
    p.ori(3, 5, 0x2900);
    p.mtmsr(3);
    p.li(28, 0);
    p.li(29, 0);
    while ((p.pc() & 31u) > 20u) p.ori(0, 0, 0);
    p.stw(7, 80, 27);
    p.stw(9, 84, 27);
    trap_pc = p.pc();
    p.emit((63u << 26) | (7u << 21) | (6u << 16) | (6u << 11) | (18u << 1)); // fdiv f7,f6,f6
    p.stw(28, 88, 27);
    p.stw(29, 92, 27);
    p.mtmsr(5);

    p.li32(27, 0x00020000u);
    p.lwz(4, 0x100, 27);            // pre-cache stale 0xAAAA5555 at 0x0002_0100
    p.li32(3, 0x13572468u);
    p.stw(3, 0, 27);                // cached write to 0x0002_0000 (no dcbf/dcbst)
    p.li32(22, 0xC0000000u);
    p.li(3, 0x00); p.stb(3, 0x2C, 22); // DSP = 0x0000_3100
    p.li(3, 0x31); p.stb(3, 0x2D, 22);
    p.li(3, 0x00); p.stb(3, 0x2E, 22);
    p.li(3, 0x00); p.stb(3, 0x2F, 22);
    p.label("wait_coh_dma");
    p.lbz(5, 0x14, 22);             // poll ISTAT.DIP
    p.andi_(5, 5, 0x01);
    p.beq("wait_coh_dma");
    p.lbz(5, 0x0C, 22);             // read DSTAT to clear DIP/SIR
    p.lwz(4, 0x100, 27);            // must see DMA-updated 0x13572468 via snoop_inv!
    p.stw(4, 0x1C, 31);
    p.mfmsr(3); p.li32(5, 0xFFFFFFEFu);
    p.emit((31u << 26) | (3u << 21) | (3u << 16) | (5u << 11) | (28u << 1)); // and r3, r3, r5 (DR=0)
    p.mtmsr(3); p.li(3, 0); p.mtspr(1008, 3); p.sync(); // HID0=0

    // Step H: Enable PPC external interrupts (MSR.EE=1) and launch NCR 53C810A SCRIPTS DMA
    p.mfmsr(3);
    p.ori(3, 3, 0x8000u); // EE=1
    p.mtmsr(3);
    p.sync();
    p.li32(22, 0xC0000000u);
    p.li(3, 0x04); p.stb(3, 0x39, 22); // DIEN.SIR = 1
    p.li(3, 0x00); p.stb(3, 0x2C, 22); // DSP = 0x00003000 (auto-starts on byte 0x2F)
    p.li(3, 0x30); p.stb(3, 0x2D, 22);
    p.li(3, 0x00); p.stb(3, 0x2E, 22);
    p.li(3, 0x00); p.stb(3, 0x2F, 22);
    // Wait until scsi_irq_cnt (0xF00C_0010) >= 1
    p.label("wait_scsi");
    p.lwz(4, 0x10, 31);
    p.cmpwi(0, 4, 0);
    p.beq("wait_scsi");

    // Step I: Upload green texture via VROM Texture Port (0x9000_0000)
    p.li32(23, 0x90000000u);
    p.li32(3, 0x00100000u); // bswap32(0x00001000)
    p.stw(3, 0, 23);

    // Step J: Upload yellow texture (0xFFE0) via CPU Texture FIFO (0x9400_0000) at (32, 0)
    p.li32(24, 0x94000000u);
    p.li32(3, 0x10100000u); p.stw(3, 0, 24); // bswap32(4112 = 0x1010)
    uint32_t y_hdr = (1u & 0x3Fu) /*x=32*/ | (0u << 14) | (0u << 17) | (1u << 21) | (1u << 22) | (1u << 23) | (1u << 24);
    uint32_t y_hdr_be = ((y_hdr & 0xFFu) << 24) | ((y_hdr & 0xFF00u) << 8) | ((y_hdr >> 8) & 0xFF00u) | (y_hdr >> 24);
    p.li32(3, y_hdr_be); p.stw(3, 0, 24);
    p.li32(3, 0xE0FFE0FFu); // bswap32(0xFFE0FFE0)
    p.li(4, 512); p.mtctr(4);
    p.label("fifo_loop");
    p.stw(3, 0, 24); p.bdnz("fifo_loop");

    // Step K: Enable VBL IRQ (0xF010_0014 = 0x02), verify pp_line == 383 flips
    // ping_pong (0 -> 1) at line 383 without colliding with VBlank entry, then trigger DrawFrame + Flush.
    p.li32(26, 0x84000000u);
    p.lwz(4, 0, 26);
    p.stw(4, 0x44, 31);
    p.li(3, 0x02); p.stb(3, 0x14, 13);
    p.label("wait_pp383_vbl");
    p.lwz(4, 0x18, 31);
    p.cmpwi(0, 4, 0);
    p.beq("wait_pp383_vbl");
    p.lwz(4, 0, 26);
    p.stw(4, 0x48, 31);

    p.li32(3, 0x01000000u); p.stw(3, 0x0C, 20); // Tilegen DrawFrame (0xF118_000C)
    p.li32(25, 0x88000000u);
    p.stw(3, 0, 25); // Real3D Flush (0x8800_0000)

    // Wait for Real3D to become busy (bit 23 of LE status = bit 15 of BE word at 0x8400_0000 == 0),
    // then overwrite cull_lo[0x100] (0x8C00_0414) and cull_lo[0x1000] (0x8C00_4014) mid-render.
    // Doing this before wait_vbl catches the active frame even if it starts before VBlank.
    // The host update log must keep the in-flight frame intact and expose the write on readback.
    p.label("wait_r3d_busy");
    p.lwz(4, 0, 26);
    p.andi_(5, 4, 0x8000u);
    p.bne("wait_r3d_busy");
    p.li32(27, 0x8C000400u);
    p.li32(3, 0x00000001u); // bswap32(0x01000000u): null child pointer if applied live
    p.stw(3, 0x14, 27);
    p.li32(27, 0x8C004000u);
    p.li(3, 0);
    p.stw(3, 0x14, 27); // zero matrix entry if applied live

    // Wait for next VBL IRQ (vbl_irq_cnt @ 0xF00C_0018 >= 2)
    p.label("wait_vbl");
    p.lwz(4, 0x18, 31);
    p.cmpwi(0, 4, 1);
    p.beq("wait_vbl");

    // Wait for Real3D done (bit 23 of LE status = bit 15 of BE word at 0x8400_0000)
    p.label("wait_r3d");
    p.lwz(4, 0, 26);
    p.andi_(5, 4, 0x8000u);
    p.beq("wait_r3d");
    // Read back buffered cull_lo overwrite after render finishes
    p.li32(27, 0x8C000400u);
    p.lwz(4, 0x14, 27);
    p.stw(4, 0x40, 31);
    // Read LOS[0] (0x8400_0014)
    p.lwz(4, 0x14, 26);
    p.stw(4, 0x3C, 31);

    // Final PASS sentinel!
    p.li32(3, 0xCAFEBABEu);
    p.stw(3, 0x00, 31);
    p.label("halt");
    p.b("halt");
    p.resolve();

    for (size_t i = 0; i < p.words.size(); i++)
        SysMem::put_be32(m.fixed_crom, 0x701000u + uint32_t(i * 4), p.words[i]);
    return fault_pc;
}

// -----------------------------------------------------------------------------
// Optional local-only VF3 ZIP loader (uses zlib inflate)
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

static bool load_vf3_zip(const std::string& path, SysMem& m) {
    auto load_interleave_be = [&](const char* files[4], std::vector<uint8_t>& dst, uint32_t base_off) {
        for (int f = 0; f < 4; f++) {
            std::vector<uint8_t> d;
            if (!zip_extract_file(path, files[f], d)) {
                std::fprintf(stderr, "Failed to extract %s from %s\n", files[f], path.c_str());
                return false;
            }
            // stride=8, chunk_size=2, byte_swap=true -> each 16-bit chunk swapped into BE stream
            for (size_t i = 0; i + 1 < d.size(); i += 2) {
                uint32_t o = base_off + uint32_t((i / 2) * 8 + f * 2);
                dst[o + 0] = d[i + 1];
                dst[o + 1] = d[i + 0];
            }
        }
        return true;
    };
    const char* crom_files[4] = {"epr-19230d.20", "epr-19229d.19", "epr-19228d.18", "epr-19227d.17"};
    if (!load_interleave_be(crom_files, m.fixed_crom, 0x600000u)) return false;

    const char* bank0[4] = {"mpr-19196.4", "mpr-19195.3", "mpr-19194.2", "mpr-19193.1"};
    const char* bank1[4] = {"mpr-19200.8", "mpr-19199.7", "mpr-19198.6", "mpr-19197.5"};
    const char* bank2[4] = {"mpr-19204.12", "mpr-19203.11", "mpr-19202.10", "mpr-19201.9"};
    const char* bank3[4] = {"mpr-19208.16", "mpr-19207.15", "mpr-19206.14", "mpr-19205.13"};
    if (!load_interleave_be(bank0, m.banked_crom, 0x0000000u)) return false;
    if (!load_interleave_be(bank1, m.banked_crom, 0x1000000u)) return false;
    if (!load_interleave_be(bank2, m.banked_crom, 0x2000000u)) return false;
    if (!load_interleave_be(bank3, m.banked_crom, 0x3000000u)) return false;
    // Mirror first 6 MiB of banked_crom below fixed CROM, and mirror 64 MiB banked_crom to upper half
    std::memcpy(&m.fixed_crom[0], &m.banked_crom[0], 0x600000u);
    std::memcpy(&m.banked_crom[0x4000000u], &m.banked_crom[0], 0x4000000u);

    // Interleave 16 VROM chips (stride=32, chunk_size=2, LE32 words)
    std::vector<uint8_t> vbytes(32u * 1024 * 1024, 0);
    for (int f = 0; f < 16; f++) {
        char name[32];
        std::snprintf(name, sizeof(name), "mpr-%d.%d", 19211 + f, 26 + f);
        std::vector<uint8_t> d;
        if (!zip_extract_file(path, name, d)) {
            std::fprintf(stderr, "Failed to extract %s\n", name);
            return false;
        }
        for (size_t i = 0; i + 1 < d.size(); i += 2) {
            size_t o = (i / 2) * 32 + size_t(f) * 2;
            vbytes[o + 0] = d[i + 0];
            vbytes[o + 1] = d[i + 1];
        }
    }
    for (size_t i = 0; i < m.vrom.size(); i++) {
        m.vrom[i] = uint32_t(vbytes[i * 4 + 0]) | (uint32_t(vbytes[i * 4 + 1]) << 8) |
                    (uint32_t(vbytes[i * 4 + 2]) << 16) | (uint32_t(vbytes[i * 4 + 3]) << 24);
    }
    std::printf("Loaded VF3 ROM set from %s (first insn @ 0xFFF00100 = 0x%08X)\n",
                path.c_str(), SysMem::get_be32(m.fixed_crom, 0x700100u));
    return true;
}

static bool load_vs215_zip(const std::string& path, SysMem& m) {
    auto load_interleave_be = [&](const char* files[4], std::vector<uint8_t>& dst, uint32_t base_off) {
        for (int f = 0; f < 4; f++) {
            std::vector<uint8_t> d;
            std::string alt = std::string("vs215/") + files[f];
            if (!zip_extract_file(path, alt, d) && !zip_extract_file(path, files[f], d)) {
                std::fprintf(stderr, "Failed to extract %s from %s\n", files[f], path.c_str());
                return false;
            }
            for (size_t i = 0; i + 1 < d.size(); i += 2) {
                uint32_t o = base_off + uint32_t((i / 2) * 8 + f * 2);
                dst[o + 0] = d[i + 1];
                dst[o + 1] = d[i + 0];
            }
        }
        return true;
    };
    const char* crom_files[4] = {"epr-19897.20", "epr-19898.19", "epr-19899.18", "epr-19900.17"};
    if (!load_interleave_be(crom_files, m.fixed_crom, 0x600000u)) return false;
    const char* bank0[4] = {"mpr-19772.4", "mpr-19771.3", "mpr-19770.2", "mpr-19769.1"};
    const char* bank1[4] = {"mpr-19776.8", "mpr-19775.7", "mpr-19774.6", "mpr-19773.5"};
    const char* bank2[4] = {"mpr-19780.12", "mpr-19779.11", "mpr-19778.10", "mpr-19777.9"};
    const char* bank3[4] = {"mpr-19784.16", "mpr-19783.15", "mpr-19782.14", "mpr-19781.13"};
    if (!load_interleave_be(bank0, m.banked_crom, 0x0000000u)) return false;
    if (!load_interleave_be(bank1, m.banked_crom, 0x1000000u)) return false;
    if (!load_interleave_be(bank2, m.banked_crom, 0x2000000u)) return false;
    if (!load_interleave_be(bank3, m.banked_crom, 0x3000000u)) return false;
    std::memcpy(&m.fixed_crom[0], &m.banked_crom[0], 0x600000u);
    std::memcpy(&m.banked_crom[0x4000000u], &m.banked_crom[0], 0x4000000u);

    std::vector<uint8_t> vbytes(32u * 1024 * 1024, 0);
    for (int f = 0; f < 16; f++) {
        char name[32];
        std::snprintf(name, sizeof(name), "mpr-%d.%d", 19787 + f, 26 + f);
        std::vector<uint8_t> d;
        if (!zip_extract_file(path, name, d)) {
            std::fprintf(stderr, "Failed to extract %s\n", name);
            return false;
        }
        for (size_t i = 0; i + 1 < d.size(); i += 2) {
            size_t o = (i / 2) * 32 + size_t(f) * 2;
            vbytes[o + 0] = d[i + 0];
            vbytes[o + 1] = d[i + 1];
        }
    }
    for (size_t i = 0; i < m.vrom.size(); i++) {
        m.vrom[i] = uint32_t(vbytes[i * 4 + 0]) | (uint32_t(vbytes[i * 4 + 1]) << 8) |
                    (uint32_t(vbytes[i * 4 + 2]) << 16) | (uint32_t(vbytes[i * 4 + 3]) << 24);
    }
    std::printf("Loaded VS215 ROM set from %s (first insn @ 0xFFF00100 = 0x%08X)\n",
                path.c_str(), SysMem::get_be32(m.fixed_crom, 0x700100u));
    return true;
}

static void save_ppm(const std::string& path, const std::vector<uint8_t>& rgb) {
    FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) return;
    std::fprintf(f, "P6\n%d %d\n255\n", SCREEN_W, SCREEN_H);
    std::fwrite(rgb.data(), 1, rgb.size(), f);
    std::fclose(f);
    std::printf("Saved PPM frame: %s\n", path.c_str());
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    std::string vf3_zip;
    std::string vs215_zip;
    std::string ppm_path;
    uint64_t max_cycles = 16000000ull;
    for (int i = 1; i < argc; i++) {
        std::string a = argv[i];
        if (a == "--vf3-zip" && i + 1 < argc) vf3_zip = argv[++i];
        else if (a == "--vs215-zip" && i + 1 < argc) vs215_zip = argv[++i];
        else if (a == "--cycles" && i + 1 < argc) max_cycles = std::strtoull(argv[++i], nullptr, 0);
        else if (a == "--ppm" && i + 1 < argc) ppm_path = argv[++i];
    }

    SysMem m;
    m.init();
    bool vs215_mode = !vs215_zip.empty();
    bool vf3_mode = !vf3_zip.empty() || vs215_mode;
    uint32_t fault_pc = 0, trap_pc = 0, store_pc = 0;
    if (vs215_mode) {
        if (!load_vs215_zip(vs215_zip, m)) return 2;
    } else if (vf3_mode) {
        if (!load_vf3_zip(vf3_zip, m)) return 2;
    } else {
        fault_pc = build_synthetic_boot(m, trap_pc, store_pc);
    }

    auto* top = new Vmodel3_sys;
    top->rst = 1;
    top->step15 = vs215_mode ? 1 : 0;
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
    top->in_sys_b0 = 0xFF; top->in_sys_b1 = 0xFF;
    top->in_p1 = 0xFF; top->in_p2 = 0xFF; top->in_dsw = 0xFF; top->in_adc = 0x8080808080808080ULL;
    top->eep_host_en = 0; top->eep_host_we = 0; top->eep_host_addr = 0; top->eep_host_wdata = 0;
    top->midi_tx_ready = 1; top->midi_rx_valid = 0; top->midi_rx_data = 0;
    unsigned tex_row = 0;
    top->sys_mem_ack = 0; top->r3d_mem_ack = 0; top->tex_ack = 0; top->tc_mem_ack = 0;
    top->fb_rd_ack = 0; top->fb_wr_ack = 0; top->fb_scan_ack = 0; top->fb_clr_ack = 0;
    top->tg_pal_snoop_we = 0; top->tg_pal_snoop_addr = 0; top->tg_pal_snoop_be = 0; top->tg_pal_snoop_wdata = 0;
    top->tg_vram_ack = 0; top->tg_pal_ack = 0;

    for (int i = 0; i < 12; i++) step_clk();
    top->rst = 0;

    std::vector<uint8_t> midi_rx;
    uint32_t last_pc = 0;
    uint32_t max_vid_y = 0;
    // Model the completed and scanned slots, including the case where
    // the renderer finishes halfway through the first active scan.
    auto latest_rgba = m.fb_rgba, scan_rgba = m.fb_rgba;
    auto latest_mark = m.fb_mark, scan_mark = m.fb_mark;
    bool rendered = false, scanning_render = false;
    uint64_t retired = 0;
    uint64_t if_wait = 0, if_lsu = 0, if_kill = 0, lsu = 0, misses = 0;
    uint64_t scsi_busy_cyc = 0;
    uint64_t irq_low_cyc = 0;
    uint32_t max_tris_out = 0;
    uint32_t cur_frame_px = 0;
    uint32_t last_frame_px = 0;
    int      last_frame_complete_rows = 0;
    std::array<uint32_t, SCREEN_H> cur_row_px{};
    bool sentinel_hit = false;
    bool r3d_seen = false;
    bool cull_lo_written_while_busy = false;
    bool cull_lo_log_seen_while_busy = false;
    uint64_t cyc = 0;

    bool tg_held = false, tg_we = false;
    uint32_t tg_addr = 0, tg_data = 0, tg_mask = 0;
    unsigned tg_wr_wait = 0, tg_rd_wait = 0;
    unsigned delay = 0, stores = 0, fills = 0, code_reads = 0;
    uint64_t held_data = 0;
    uint32_t held_addr = 0, held_be = 0;
    for (; cyc < max_cycles; cyc++) {
        // Serve fast 64-bit BE sys_mem
        top->sys_mem_ack = 0;
        bool slow_write = !vf3_mode && top->sys_mem_req && top->sys_mem_we &&
                          top->sys_mem_region == 0 && (top->sys_mem_addr >> 4) == (ISSUE_DATA >> 7);
        if (delay && (!slow_write || top->sys_mem_addr != held_addr ||
                      top->sys_mem_wdata != held_data || top->sys_mem_be != held_be)) {
            std::fprintf(stderr, "FAIL: RAM write changed before memory acknowledgement\n");
            return 1;
        }
        if (slow_write && !delay) {
            delay = 23;
            held_addr = top->sys_mem_addr;
            held_data = top->sys_mem_wdata;
            held_be = top->sys_mem_be;
            ++stores;
        }
        if (top->sys_mem_req && (!delay || --delay == 0)) {
            uint32_t reg = top->sys_mem_region;
            uint32_t off = top->sys_mem_addr << 3;
            std::vector<uint8_t>* buf = (reg == 0) ? &m.main_ram :
                                        (reg == 1) ? &m.fixed_crom :
                                        (reg == 2) ? &m.banked_crom : &m.backup_ram;
            uint32_t mask = uint32_t(buf->size() - 1);
            if (top->sys_mem_we && (reg == 0 || reg == 3)) {
                uint8_t be = uint8_t(top->sys_mem_be);
                uint64_t w = uint64_t(top->sys_mem_wdata);
                for (int b = 0; b < 8; b++) {
                    if ((be >> (7 - b)) & 1) (*buf)[(off + b) & mask] = uint8_t(w >> (56 - b * 8));
                }
            } else {
                if (reg == 1 && (off >> 5) == ((fault_pc & 0x7FFFFFu) >> 5)) ++code_reads;
                if (reg == 0 && (off >> 5) == (ISSUE_DATA >> 5)) ++fills;
                for (unsigned j = 0; j < 8; ++j) {
                    uint32_t word = 0;
                    for (unsigned b = 0; b < 4; ++b)
                        word = (word << 8) | (*buf)[((off & ~31u) + 4*j + b) & mask];
                    top->sys_mem_line[7-j] = word;
                }
            }
            top->sys_mem_ack = 1;
        }

        // Serve LE r3d_mem (32-bit except for 64-bit log entries) (0=cull_lo, 1=cull_hi, 2=poly_ram, 3=vrom, 4=tex_fifo, 5=upd_log)
        top->r3d_mem_ack = 0;
        if (top->r3d_mem_req) {
            uint32_t reg = top->r3d_mem_region;
            uint32_t a = top->r3d_mem_addr;
            std::vector<uint32_t>* buf = (reg == 0) ? &m.cull_lo :
                                         (reg == 1) ? &m.cull_hi :
                                         (reg == 2) ? &m.poly_ram :
                                         (reg == 3) ? &m.vrom :
                                         (reg == 5) ? &m.upd_log : &m.tex_fifo;
            uint32_t idx = a & uint32_t(buf->size() - 1);
            if (top->r3d_mem_we && reg != 3) {
                if (reg == 0 && top->dbg_render_busy && (idx == 0x105u || idx == 0x1005u))
                    cull_lo_written_while_busy = true;
                if (reg == 5 && top->dbg_render_busy &&
                    (((top->r3d_mem_wdata >> 20) & 3u) == 0u) &&
                    ((top->r3d_mem_wdata & 0xFFFFFu) == 0x105u))
                    cull_lo_log_seen_while_busy = true;
                (*buf)[idx] = SysMem::apply_be32((*buf)[idx], top->r3d_mem_wdata, uint8_t(top->r3d_mem_be));
                if (top->r3d_mem_region == 5) (*buf)[idx+1] = uint32_t(top->r3d_mem_wdata >> 32);
            } else {
                top->r3d_mem_rdata = (*buf)[idx];
                if (top->r3d_mem_region == 5) top->r3d_mem_rdata |= uint64_t((*buf)[idx+1]) << 32;
            }
            top->r3d_mem_ack = 1;
        }

        // Serve 16-bit tex_ram write port
        top->tex_ack = 0;
        if (top->tex_req) {
            uint32_t idx = top->tex_addr & uint32_t(m.tex_ram.size() - 1);
            uint16_t cur = m.tex_ram[idx];
            uint16_t nv = top->tex_wdata;
            if (top->tex_be & 1) cur = (cur & 0xFF00u) | (nv & 0x00FFu);
            if (top->tex_be & 2) cur = (cur & 0x00FFu) | (nv & 0xFF00u);
            m.tex_ram[idx] = cur;
            top->tex_ack = 1;
        }

        // Serve one row of a 16x16 texture tile per cycle
        top->tc_mem_ack = 0;
        if (top->tc_mem_req) {
            const unsigned tile = top->tc_mem_addr;
            const unsigned base = ((tile / 128) * 16 + tex_row) * 2048 + (tile % 128) * 16;
            top->tc_mem_row = tex_row;
            tex_row = (tex_row + 1) % 16;
            for (int i = 0; i < 8; i++) {
                top->tc_mem_rdata[i] = uint32_t(m.tex_ram[base + i * 2]) | (uint32_t(m.tex_ram[base + i * 2 + 1]) << 16);
            }
            top->tc_mem_ack = 1;
        }

        // Serve framebuffer R/W + scanout
        top->fb_rd_ack = 0;
        if (top->fb_rd_req && top->fb_rd_addr < uint32_t(SCREEN_W * SCREEN_H)) {
            uint32_t a = top->fb_rd_addr;
            top->fb_rd_rgba = m.fb_rgba[a];
            top->fb_rd_depth = m.fb_depth[a]; top->fb_rd_stencil = m.fb_stencil[a];
            top->fb_rd_ack = 1;
        }
        top->fb_wr_ack = 0;
        if (top->fb_wr_req && top->fb_wr_addr < uint32_t(SCREEN_W * SCREEN_H)) {
            uint32_t a = top->fb_wr_addr;
            if (top->fb_wr_rgba_we) { m.fb_rgba[a] = top->fb_wr_rgba; m.fb_mark[a] = top->fb_wr_mark; }
            if (top->fb_wr_ds_we)   { m.fb_depth[a] = top->fb_wr_depth; m.fb_stencil[a] = uint8_t(top->fb_wr_stencil); }
            top->fb_wr_ack = 1;
        }
        if (top->fb_frame_done) {
            latest_rgba = m.fb_rgba;
            latest_mark = m.fb_mark;
            rendered = true;
        }
        if (top->fb_scan_sof) {
            scan_rgba = latest_rgba;
            scan_mark = latest_mark;
            scanning_render = rendered;
        }
        top->fb_scan_ack = 0;
        if (top->fb_scan_req && top->fb_scan_addr < uint32_t(SCREEN_W * SCREEN_H)) {
            top->fb_scan_rgba = scan_rgba[top->fb_scan_addr];
            top->fb_scan_mark = scan_mark[top->fb_scan_addr];
            top->fb_scan_ack = 1;
        }

        // Serve Tilegen VRAM & Palette
        top->tg_vram_ack = 0;
        if (tg_held && (!top->tg_vram_req || top->tg_vram_we != tg_we ||
                        top->tg_vram_addr != tg_addr || top->tg_vram_be != tg_mask ||
                        (tg_we && top->tg_vram_wdata != tg_data))) {
            std::fprintf(stderr, "FAIL: Tilegen grant changed before acknowledgement\n");
            return 1;
        }
        // Exercise both the immediate grant and the locked owner while
        // the synthetic CPU populates VRAM during active Tilegen reads.
        tg_held = !vf3_mode && top->tg_vram_req && (cyc % 11 < 6);
        if (tg_held) {
            tg_addr = top->tg_vram_addr;
            tg_we = top->tg_vram_we;
            tg_mask = top->tg_vram_be;
            tg_data = top->tg_vram_wdata;
            if (tg_we) ++tg_wr_wait;
            else ++tg_rd_wait;
        } else if (top->tg_vram_req) {
            uint32_t idx = top->tg_vram_addr & uint32_t(m.tg_vram.size() - 1);
            if (top->tg_vram_we) m.tg_vram[idx] = SysMem::apply_be32(m.tg_vram[idx], top->tg_vram_wdata, uint8_t(top->tg_vram_be));
            else top->tg_vram_rdata = m.tg_vram[idx];
            top->tg_vram_ack = 1;
        }
        top->tg_pal_ack = 0;
        if (top->tg_pal_req) {
            uint32_t idx = top->tg_pal_addr & uint32_t(m.tg_pal.size() - 1);
            if (top->tg_pal_we) m.tg_pal[idx] = SysMem::apply_be32(m.tg_pal[idx], top->tg_pal_wdata, uint8_t(top->tg_pal_be));
            else top->tg_pal_rdata = m.tg_pal[idx];
            top->tg_pal_ack = 1;
        }

        step_clk();

        if (top->midi_tx_valid && top->midi_tx_ready) midi_rx.push_back(uint8_t(top->midi_tx_data));
        if (top->dbg_retire) { retired += top->dbg_retire; last_pc = top->dbg_pc; }
        if_wait += top->dbg_if_wait;
        if_lsu += top->dbg_if_lsu;
        if_kill += top->dbg_if_kill;
        lsu += top->dbg_lsu_stall;
        misses += top->dbg_ic_miss;
        if (top->dbg_r3d_busy) r3d_seen = true;
        if (top->dbg_tris_out > max_tris_out) max_tris_out = top->dbg_tris_out;
        if (top->dbg_scsi_busy) scsi_busy_cyc++;
        if (!top->dbg_ppc_int_n) irq_low_cyc++;

        if (top->vid_de && top->vid_x < SCREEN_W && top->vid_y < SCREEN_H) {
            if (top->vid_y > max_vid_y) max_vid_y = top->vid_y;
            cur_frame_px++;
            cur_row_px[top->vid_y]++;
            size_t p = (size_t(top->vid_y) * SCREEN_W + top->vid_x) * 3;
            m.vid_frame[p + 0] = uint8_t((top->vid_rgb >> 16) & 0xFF);
            m.vid_frame[p + 1] = uint8_t((top->vid_rgb >> 8)  & 0xFF);
            m.vid_frame[p + 2] = uint8_t(top->vid_rgb & 0xFF);
        }
        if (top->vid_frame_done) {
            m.frames_captured++;
            last_frame_px = cur_frame_px;
            int complete_rows = 0;
            for (int y = 0; y < SCREEN_H; y++) {
                if (cur_row_px[y] == uint32_t(SCREEN_W)) complete_rows++;
            }
            last_frame_complete_rows = complete_rows;
            cur_frame_px = 0;
            cur_row_px.fill(0);
            if (vf3_mode) std::printf("  [cyc %llu] VF3 frame %u captured (tris=%u px=%u pc=0x%08X)\n",
                                      (unsigned long long)cyc, m.frames_captured, top->dbg_tris_out, top->dbg_px_shaded, last_pc);
        }
        if (top->checkstop) {
            std::printf("CHECKSTOP at cyc=%llu pc=0x%08X inst=0x%08X\n",
                        (unsigned long long)cyc, last_pc, top->dbg_inst);
            break;
        }
        if (vf3_mode && (cyc > 0) && (cyc % 1000000ull == 0)) {
            std::printf("  [cyc %lluM] retired=%llu pc=0x%08X tris=%u px=%u midi=%zu int_n=%u\n",
                        (unsigned long long)(cyc / 1000000ull), (unsigned long long)retired,
                        last_pc, top->dbg_tris_out, top->dbg_px_shaded, midi_rx.size(), top->dbg_ppc_int_n);
        }
        if (!vf3_mode) {
            if (SysMem::get_be32(m.backup_ram, 0x00) == 0xCAFEBABEu) sentinel_hit = true;
            if (sentinel_hit && scanning_render && top->vid_frame_done) break;
        }
    }

    if (!ppm_path.empty() && m.frames_captured > 0) save_ppm(ppm_path, m.vid_frame);

    if (vf3_mode) {
        std::printf("VF3 smoke done: cyc=%llu retired=%llu last_pc=0x%08X checkstop=%u frames=%u tris=%u px=%u midi=%zu\n",
                    (unsigned long long)cyc, (unsigned long long)retired, last_pc,
                    top->checkstop, m.frames_captured, top->dbg_tris_out, top->dbg_px_shaded, midi_rx.size());
        delete top;
        return top->checkstop ? 1 : 0;
    }

    // Read back EEPROM addr 3 via host port
    top->eep_host_en = 1; top->eep_host_we = 0; top->eep_host_addr = 3;
    step_clk();
    uint16_t eep3 = top->eep_host_rdata;
    top->eep_host_en = 0;

    int fails = 0;
    auto chk = [&](const char* name, bool ok, uint32_t got = 0) {
        std::printf("  %-28s %s (got=0x%08X)\n", name, ok ? "PASS" : "FAIL", got);
        if (!ok) fails++;
    };

    uint32_t pci0  = SysMem::get_be32(m.backup_ram, 0x20);
    uint32_t pci13 = SysMem::get_be32(m.backup_ram, 0x24);
    uint32_t pci14 = SysMem::get_be32(m.backup_ram, 0x28);
    uint32_t pcid  = SysMem::get_be32(m.backup_ram, 0x2C);
    uint32_t jtag  = SysMem::get_be32(m.backup_ram, 0x30);
    uint32_t rtc   = SysMem::get_be32(m.backup_ram, 0x34);
    uint32_t bank1 = SysMem::get_be32(m.backup_ram, 0x38);
    uint32_t los0  = SysMem::get_be32(m.backup_ram, 0x3C);
    uint32_t sirq  = SysMem::get_be32(m.backup_ram, 0x10);
    uint32_t dstat = SysMem::get_be32(m.backup_ram, 0x14);
    uint32_t virq  = SysMem::get_be32(m.backup_ram, 0x18);

    chk("boot_sentinel_cafebabe", sentinel_hit && !top->checkstop, SysMem::get_be32(m.backup_ram, 0x00));
    chk("mpc105_dev0_id", pci0 == 0x57100100u, pci0);
    chk("mpc105_dev13_mercury", pci13 == 0xDB11C316u, pci13);
    chk("mpc105_dev14_53c810", pci14 == 0x00100100u, pci14);
    chk("mpc105_direct_write", pcid == 0x11223344u, pcid);
    chk("jtag_mars01_idcode", jtag == 0x116C6057u, jtag);
    chk("rtc_72421_battery_ok", rtc == 0x03u, rtc);
    chk("crom_bank1_switch", bank1 == 0xBA01C0DEu, bank1);
    chk("io_5649_eeprom_93c46", eep3 == 0x5AA5u, eep3);
    chk("midi_usart_tx_0x90", !midi_rx.empty() && midi_rx[0] == 0x90u, midi_rx.empty() ? 0 : midi_rx[0]);
    uint32_t dcoh  = SysMem::get_be32(m.backup_ram, 0x1C);
    auto result = [&](int off) { return SysMem::get_be32(m.main_ram, ISSUE_DATA + off); };
    // A snapshot can cover two CPU cycles. Allow a pending sample at
    // either boundary when comparing the registered events with live LSU.
    chk("fetch_wait", if_wait > 0 && if_wait + if_lsu <= 2 * cyc, if_wait);
    chk("fetch_overlap", if_lsu > 0 && if_lsu <= lsu + 1, if_lsu);
    chk("discarded_demands", if_kill > 0 && if_kill <= misses, if_kill);
    chk("i_refill_one_system_read", code_reads == 1, code_reads);
    chk("d_refill_one_system_read", fills == 1, fills);
    chk("post_store_count", stores == 23 && delay == 0, stores);
    chk("cache_loop_loaded_sum", result(108) == 7u * 0x3F000001u, result(108));
    chk("pending_fp_multiply", result(96) == 0x3F400000u, result(96));
    chk("pending_fp_load", result(100) == 0x3F000000u, result(100));
    chk("dependent_fpr_store", result(112) == 0xC1940000u, result(112));
    chk("load_fused_inputs", result(116) == 0x40700000u, result(116));
    chk("load_store_single", result(120) == 0x3F000000u, result(120));
    chk("load_hold_divide", result(124) == 0x40C00000u, result(124));
    chk("subtract_normalize", result(128) == 0x3E000000u, result(128));
    chk("fused_negative_zero", result(132) == 0x80000000u, result(132));
    chk("fused_align", result(136) == 0x3FC20000u, result(136));
    chk("pending_fp_waw", result(104) == 0x3FC00000u, result(104));
    chk("post_store_fp_srr0", result(92) == trap_pc, result(92));
    chk("post_store_fp_srr1", (result(88) & 0x00100000u) != 0, result(88));
    chk("post_store_fp_prior", result(80) == 42 && result(84) == 0xD39B7EACu, result(84));
    chk("split_then_load", result(140) == 0xD39B7EACu, result(140));
    chk("adjacent_loads", result(144) == (0xD39B7EACu | 0x3F000000u), result(144));
    chk("adjacent_fpr", result(148) == 0x40C00000u && result(152) == 0x3F000000u, result(148));
    chk("denied_store_pc", result(156) == store_pc, result(156));
    chk("denied_store_resume", result(160) == 101, result(160));
    chk("denied_store_dar", result(164) == BLOCKED_DATA, result(164));
    chk("split_store_bytes", result(61) == 0xD39B7EACu, result(61));
    chk("split_load_after_store", result(72) == 0xD39B7EACu, result(72));
    chk("pending_fp_dsi_srr0", result(12) == fault_pc, result(12));
    chk("pending_fp_dsi_dar", result(8) == BLOCKED_DATA, result(8));
    chk("pending_fp_dependency", result(16) == 0x40C00000, result(16));
    chk("fault_kept_gpr", result(20) == 42, result(20));
    chk("write_through_partial", result(0) == 0x3F2A0000 && result(24) == result(0), result(24));
    chk("dma_dcache_coherent", dcoh == 0x13572468u, dcoh);
    chk("scsi_dma_irq_serviced", sirq >= 1 && dstat == 0x84u, (sirq << 8) | dstat);
    chk("vbl_irq_serviced", virq >= 1, virq);
    chk("tex_vrom_port_green", m.tex_ram[0] == 0x83E0u, m.tex_ram[0]);
    chk("tex_cpu_fifo_yellow", m.tex_ram[32] == 0xFFE0u, m.tex_ram[32]);
    chk("r3d_render_stats", max_tris_out >= 1 && top->dbg_px_shaded > 1000 && r3d_seen, top->dbg_px_shaded);
    uint32_t cull_lo_rb = SysMem::get_be32(m.backup_ram, 0x40);
    chk("cull_lo_buffered_no_live_wr", !cull_lo_written_while_busy && cull_lo_log_seen_while_busy,
        (cull_lo_written_while_busy ? 1u : 0u) | (cull_lo_log_seen_while_busy ? 2u : 0u));
    chk("cull_lo_readback_after_render", cull_lo_rb == 0x00000001u, cull_lo_rb);
    uint32_t pp383_pre  = SysMem::get_be32(m.backup_ram, 0x44);
    uint32_t pp383_post = SysMem::get_be32(m.backup_ram, 0x48);
    chk("pp_line_383_flipped",
        (pp383_pre & 0x00000002u) == 0u && (pp383_post & 0x00000002u) != 0u,
        (pp383_pre << 16) ^ pp383_post);
    uint32_t los0_le = ((los0 & 0xFFu) << 24) | ((los0 & 0xFF00u) << 8) | ((los0 >> 8) & 0xFF00u) | (los0 >> 24);
    float los0_f = 0.0f;
    std::memcpy(&los0_f, &los0_le, 4);
    chk("r3d_los0_hit", los0_f > 0.20f && los0_f < 0.30f, los0_le);

    // Sample composited frame:
    //   - (176, 176): Layer 0 above-3D MAGENTA tile (0xFF, 0x00, 0xFF -> expanded 0xFF00FF or 0xF800F8)
    //   - (248, 192): Unoccluded 3D bright RED triangle (240, 16, 16)
    //   - (10,  10):  Layer 2 below-3D DARK BLUE tile (0, 0, 132)
    auto px_at = [&](int x, int y) {
        size_t o = (size_t(y) * SCREEN_W + x) * 3;
        return (uint32_t(m.vid_frame[o + 0]) << 16) | (uint32_t(m.vid_frame[o + 1]) << 8) | m.vid_frame[o + 2];
    };
    uint32_t p_fg = px_at(176, 176);
    uint32_t p_3d = px_at(248, 192);
    uint32_t p_bg = px_at(10, 10);
    // Vertical orientation check on upright red triangle (-2.5,-2.0),(2.5,-2.0),(0,+2.0) at z=-4:
    //   (160, 100) is near the narrow top apex -> must be dark-blue Tilegen BG
    //   (160, 280) is near the wide bottom base -> must be 3D red triangle
    uint32_t p_top = px_at(160, 100);
    uint32_t p_bot = px_at(160, 280);
    bool fg_ok  = ((p_fg  >> 16) & 0xFF) >= 240 && ((p_fg  >> 8) & 0xFF) == 0 && (p_fg  & 0xFF) >= 240;
    bool r3_ok  = ((p_3d  >> 16) & 0xFF) >= 220 && ((p_3d  >> 8) & 0xFF) <= 30 && (p_3d  & 0xFF) <= 30;
    bool bg_ok  = ((p_bg  >> 16) & 0xFF) == 0   && ((p_bg  >> 8) & 0xFF) == 0 && (p_bg  & 0xFF) >= 120;
    bool top_ok = ((p_top >> 16) & 0xFF) == 0   && ((p_top >> 8) & 0xFF) == 0 && (p_top & 0xFF) >= 120;
    bool bot_ok = ((p_bot >> 16) & 0xFF) >= 220 && ((p_bot >> 8) & 0xFF) <= 30 && (p_bot & 0xFF) <= 30;
    chk("comp_2d_fg_above_3d", fg_ok, p_fg);
    chk("comp_3d_red_triangle", r3_ok, p_3d);
    chk("comp_2d_bg_below_3d", bg_ok, p_bg);
    chk("comp_3d_upright_top_bg", top_ok, p_top);
    chk("comp_3d_upright_bot_red", bot_ok, p_bot);
    chk("tg_stalled_grants", tg_wr_wait > 0 && tg_rd_wait > 0, tg_wr_wait + tg_rd_wait);
    chk("scan_after_render", scanning_render, m.frames_captured);
    chk("vid_frame_384x496_complete",
        m.frames_captured >= 1 && last_frame_px == uint32_t(SCREEN_W * SCREEN_H) &&
        last_frame_complete_rows == SCREEN_H, last_frame_px);

    // Step 2.0 platform smoke (MPC106 0xFEC0/0xFEE0, 0xC2 Real3D DMA, 0xC0 unmapped, PVR/HID1)
    {
        std::fill(m.fixed_crom.begin() + 0x700000, m.fixed_crom.end(), 0);
        std::fill(m.backup_ram.begin(), m.backup_ram.begin() + 0x100, 0);
        SysMem::put_be32(m.main_ram, 0x1000u, 0x11223344u);
        SysMem::put_be32(m.main_ram, 0x1004u, 0x55667788u);

        Asm s20(0xFFF00100u);
        s20.li32(30, 0xF00C0000u); // Backup RAM base
        // PVR (287) and HID1 (1009)
        s20.mfspr(3, 287); s20.stw(3, 0x04, 30);
        s20.mfspr(3, 1009); s20.stw(3, 0x08, 30);
        // MPC106 CONFIG_ADDR (0xFEC0_0CF8) and CONFIG_DATA (0xFEE0_0CFC)
        s20.li32(10, 0xFEC00CF8u);
        s20.li32(11, 0xFEE00CFCu);
        // Dev 0 ID
        s20.li32(3, 0x00000080u); s20.stw(3, 0, 10); s20.sync(); s20.lwz(4, 0, 11); s20.stw(4, 0x0C, 30);
        // Dev 13 ID (0x8000_6800 LE -> 0x0068_0080 BE)
        s20.li32(3, 0x00680080u); s20.stw(3, 0, 10); s20.sync(); s20.lwz(4, 0, 11); s20.stw(4, 0x10, 30);
        // Dev 16 ID (0x8000_8000 LE -> 0x0080_0080 BE)
        s20.li32(3, 0x00800080u); s20.stw(3, 0, 10); s20.sync(); s20.lwz(4, 0, 11); s20.stw(4, 0x14, 30);
        // 0xC0 SCSI unmapped read -> must return 0xFFFF_FFFF
        s20.li32(12, 0xC0000000u); s20.lwz(4, 0, 12); s20.stw(4, 0x18, 30);
        // 0xC2 Real3D DMA command ID (0x2000_0000 LE -> 0x0000_0020 BE) -> expect 0xDB11_C316 BE
        s20.li32(13, 0xC2000000u);
        s20.li32(3, 0x00000020u); s20.stw(3, 0x10, 13); s20.sync();
        s20.lwz(4, 0x14, 13); s20.stw(4, 0x1C, 30);
        // DMA copy 2 words from 0x0000_1000 to 0xF800_0080 (Backup RAM + 0x80), IRQ en = 1
        s20.li(3, 0x01); s20.stb(3, 0x0E, 13); s20.sync();
        s20.li32(3, 0x00100000u); s20.stw(3, 0x00, 13); // src = 0x0000_1000 LE
        s20.li32(3, 0x80000CF0u); s20.stw(3, 0x04, 13); // dst = 0xF00C_0080 LE
        s20.li32(3, 0x02000000u); s20.stw(3, 0x08, 13); // len = 2 LE
        s20.label("dma_wait");
        s20.lbz(4, 0x0C, 13); s20.andi_(4, 4, 0x80); s20.cmpwi(0, 4, 0); s20.bne("dma_wait");
        s20.lbz(4, 0x0C, 13); s20.stw(4, 0x20, 30);     // status with irq_pend bit 0
        s20.li(3, 0x01); s20.stb(3, 0x0D, 13); s20.sync(); // ack IRQ
        s20.lbz(4, 0x0C, 13); s20.stw(4, 0x24, 30);     // status after ack (0)
        // Done sentinel
        s20.li32(3, 0x57E20002u); s20.stw(3, 0x00, 30);
        s20.label("s20_halt"); s20.b("s20_halt");
        s20.resolve();
        for (size_t i = 0; i < s20.words.size(); i++)
            SysMem::put_be32(m.fixed_crom, 0x700100u + uint32_t(i * 4), s20.words[i]);

        top->step15 = 0;
        top->step20 = 1;
        top->rst = 1;
        top->sys_mem_ack = 0; top->r3d_mem_ack = 0; top->tex_ack = 0; top->tc_mem_ack = 0;
        top->fb_rd_ack = 0; top->fb_wr_ack = 0; top->fb_scan_ack = 0; top->tg_vram_ack = 0; top->tg_pal_ack = 0;
        for (int i = 0; i < 12; i++) step_clk();
        top->rst = 0;

        bool s20_done = false;
        for (int c20 = 0; c20 < 40000; c20++) {
            top->sys_mem_ack = 0;
            if (top->sys_mem_req) {
                uint32_t reg = top->sys_mem_region;
                uint32_t off = top->sys_mem_addr << 3;
                std::vector<uint8_t>* buf = (reg == 0) ? &m.main_ram :
                                            (reg == 1) ? &m.fixed_crom :
                                            (reg == 2) ? &m.banked_crom : &m.backup_ram;
                uint32_t mask = uint32_t(buf->size() - 1);
                if (top->sys_mem_we && (reg == 0 || reg == 3)) {
                    uint8_t be = uint8_t(top->sys_mem_be);
                    uint64_t w = uint64_t(top->sys_mem_wdata);
                    for (int b = 0; b < 8; b++)
                        if ((be >> (7 - b)) & 1) (*buf)[(off + b) & mask] = uint8_t(w >> (56 - b * 8));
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
            step_clk();
            if (SysMem::get_be32(m.backup_ram, 0x00) == 0x57E20002u) { s20_done = true; break; }
            if (top->checkstop) break;
        }
        chk("s20_done_sentinel", s20_done && !top->checkstop, SysMem::get_be32(m.backup_ram, 0x00));
        chk("s20_pvr", SysMem::get_be32(m.backup_ram, 0x04) == 0x00071202u, SysMem::get_be32(m.backup_ram, 0x04));
        chk("s20_hid1", SysMem::get_be32(m.backup_ram, 0x08) == 0x60000000u, SysMem::get_be32(m.backup_ram, 0x08));
        chk("s20_mpc106_dev0", SysMem::get_be32(m.backup_ram, 0x0C) == 0x57100200u, SysMem::get_be32(m.backup_ram, 0x0C));
        chk("s20_mpc106_dev13", SysMem::get_be32(m.backup_ram, 0x10) == 0xDB118617u, SysMem::get_be32(m.backup_ram, 0x10));
        chk("s20_mpc106_dev16", SysMem::get_be32(m.backup_ram, 0x14) == 0xDB112718u, SysMem::get_be32(m.backup_ram, 0x14));
        chk("s20_c0_unmapped", SysMem::get_be32(m.backup_ram, 0x18) == 0xFFFFFFFFu, SysMem::get_be32(m.backup_ram, 0x18));
        chk("s20_r3d_dma_id", SysMem::get_be32(m.backup_ram, 0x1C) == 0xDB11C316u, SysMem::get_be32(m.backup_ram, 0x1C));
        chk("s20_r3d_dma_irq_pend", SysMem::get_be32(m.backup_ram, 0x20) == 0x01u, SysMem::get_be32(m.backup_ram, 0x20));
        chk("s20_r3d_dma_irq_ack", SysMem::get_be32(m.backup_ram, 0x24) == 0x00u, SysMem::get_be32(m.backup_ram, 0x24));
        chk("s20_r3d_dma_word0", SysMem::get_be32(m.backup_ram, 0x80) == 0x11223344u, SysMem::get_be32(m.backup_ram, 0x80));
        chk("s20_r3d_dma_word1", SysMem::get_be32(m.backup_ram, 0x84) == 0x55667788u, SysMem::get_be32(m.backup_ram, 0x84));
        top->step20 = 0;

        // ---------------------------------------------------------------------
        // Step 2.1 + 315-5881 Security Board end-to-end PPC integration check
        // Exercises 0xFE18_0000 Security RAM (non-aliasing with Backup RAM at 0xFE0C_0000),
        // 0xFE1A_0014/10/18/00/1C (stwbrx/lwbrx, busy polling, real vs298 key=0x29234E96),
        // and Step 2.1 17-device JTAG IDCodes (Jupiter=0x516C7057, Earth0/1=0x516C5057).
        // ---------------------------------------------------------------------
        std::fill(m.fixed_crom.begin() + 0x700000, m.fixed_crom.end(), 0);
        std::fill(m.backup_ram.begin(), m.backup_ram.end(), 0);
        const uint16_t s21_ct[10] = {
            0x9794u, 0xC452u, 0xD3FBu, 0x6C5Du, 0xA980u,
            0x9D3Fu, 0xEC2Au, 0x84BFu, 0xD1B4u, 0xDE2Bu
        };
        const uint16_t s21_exp[8] = {
            0xCAFEu, 0xBABEu, 0x1234u, 0x5678u,
            0x9ABCu, 0xDEF0u, 0x0011u, 0x2233u
        };
        // Pre-seed Main RAM sentinel to ensure Backup RAM[0x00] stays separate from Security RAM[0x00]
        SysMem::put_be32(m.backup_ram, 0x00, 0xBADC0FFEu);
        Asm s21(0xFFF00100u);
        s21.li32(30, 0xFE0C0000u); // Backup RAM base
        s21.li32(29, 0xFE180000u); // Security RAM base
        s21.li32(28, 0xFE1A0000u); // 315-5881 regs base
        // Write 0x14 = 0
        s21.li(3, 0);
        s21.li(4, 0x14);
        s21.stwbrx(3, 28, 4);
        // Populate 10 ciphertext words using stwbrx at 4-byte stride (r3 holds BE16
        // source word, matching vs298's lhzu+stwbrx so Security RAM[31:16] == s21_ct[i])
        for (int i = 0; i < 10; i++) {
            uint16_t be16 = uint16_t(((s21_ct[i] & 0xFFu) << 8) | (s21_ct[i] >> 8));
            s21.li32(3, be16);
            s21.li(4, i * 4);
            s21.stwbrx(3, 29, 4);
        }
        // Set addrlo (0x10) = 0, subkey (0x18) = 0x4D33
        s21.li(3, 0);
        s21.li(4, 0x10);
        s21.stwbrx(3, 28, 4);
        s21.li32(3, 0x4D33u);
        s21.li(4, 0x18);
        s21.stwbrx(3, 28, 4);
        s21.sync();
        // Dummy first read of 0x1C -> returns 0xFFFF_0000 (lwbrx -> 0x0000_FFFF)
        s21.li(4, 0x1C);
        s21.lwbrx(3, 28, 4);
        s21.stw(3, 0x04, 30);
        // Poll 0x00 bit 0 (via lwbrx) and read 8 decrypted words into Backup RAM[0x10..0x2C]
        s21.li(27, 0);
        for (int i = 0; i < 8; i++) {
            std::string pl = "s21_poll_" + std::to_string(i);
            s21.label(pl);
            s21.lwbrx(3, 28, 27);
            s21.andi_(3, 3, 1);
            s21.bne(pl);
            s21.li(4, 0x1C);
            s21.lwbrx(3, 28, 4);
            s21.stw(3, int16_t(0x10 + i * 4), 30);
        }
        // Read Backup RAM[0x00] back into Main RAM? No, verify Backup RAM[0x00] untouched by 0xFE18 writes!
        // Done sentinel at Backup RAM[0x08]
        s21.li32(3, 0x57E20021u);
        s21.stw(3, 0x08, 30);
        s21.label("s21_halt"); s21.b("s21_halt");
        s21.resolve();
        for (size_t i = 0; i < s21.words.size(); i++)
            SysMem::put_be32(m.fixed_crom, 0x700100u + uint32_t(i * 4), s21.words[i]);

        top->step15 = 0;
        top->step20 = 0;
        top->step21 = 1;
        top->sec_key = 0x29234E96u;
        top->rst = 1;
        top->sys_mem_ack = 0; top->r3d_mem_ack = 0; top->tex_ack = 0; top->tc_mem_ack = 0;
        top->fb_rd_ack = 0; top->fb_wr_ack = 0; top->fb_scan_ack = 0; top->tg_vram_ack = 0; top->tg_pal_ack = 0;
        for (int i = 0; i < 12; i++) step_clk();
        top->rst = 0;

        bool s21_done = false;
        for (int c21 = 0; c21 < 60000; c21++) {
            top->sys_mem_ack = 0;
            if (top->sys_mem_req) {
                uint32_t reg = top->sys_mem_region;
                uint32_t off = top->sys_mem_addr << 3;
                std::vector<uint8_t>* buf = (reg == 0) ? &m.main_ram :
                                            (reg == 1) ? &m.fixed_crom :
                                            (reg == 2) ? &m.banked_crom : &m.backup_ram;
                uint32_t mask = uint32_t(buf->size() - 1);
                if (top->sys_mem_we && (reg == 0 || reg == 3)) {
                    uint8_t be = uint8_t(top->sys_mem_be);
                    uint64_t w = uint64_t(top->sys_mem_wdata);
                    for (int b = 0; b < 8; b++)
                        if ((be >> (7 - b)) & 1) (*buf)[(off + b) & mask] = uint8_t(w >> (56 - b * 8));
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
            step_clk();
            if (SysMem::get_be32(m.backup_ram, 0x08) == 0x57E20021u) { s21_done = true; break; }
            if (top->checkstop) break;
        }
        chk("s21_done_sentinel", s21_done && !top->checkstop, SysMem::get_be32(m.backup_ram, 0x08));
        chk("s21_backup_no_alias", SysMem::get_be32(m.backup_ram, 0x00) == 0xBADC0FFEu, SysMem::get_be32(m.backup_ram, 0x00));
        chk("s21_sec_dummy_first", SysMem::get_be32(m.backup_ram, 0x04) == 0x0000FFFFu, SysMem::get_be32(m.backup_ram, 0x04));
        for (int i = 0; i < 8; i++) {
            uint32_t got = SysMem::get_be32(m.backup_ram, uint32_t(0x10 + i * 4));
            uint32_t want = uint32_t(((s21_exp[i] & 0xFFu) << 8) | (s21_exp[i] >> 8));
            char label[32];
            std::snprintf(label, sizeof(label), "s21_sec_word_%d", i);
            chk(label, got == want, got);
        }
        top->step21 = 0;
        top->sec_key = 0;
    }

    delete top;
    std::printf("%s: model3_sys (cyc=%llu, retired=%llu, last_pc=0x%08X, scsi_busy=%llu, irq_low=%llu, max_y=%u, frames=%u, %d failures)\n",
                fails ? "FAIL" : "PASS", (unsigned long long)cyc, (unsigned long long)retired,
                last_pc, (unsigned long long)scsi_busy_cyc, (unsigned long long)irq_low_cyc,
                max_vid_y, m.frames_captured, fails);
    return fails ? 1 : 0;
}
