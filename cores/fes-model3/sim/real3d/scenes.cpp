// SPDX-License-Identifier: GPL-3.0-or-later
// Original synthetic Real3D test scenes covering geometry,
// culling/LOD, texture unpack/formats, mipmaps/microtextures, lighting/specular,
// fog layers, checkerboard translucency, priority/overlay/LOS, and perf bench.
#include "scenes.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <sstream>

namespace r3d_ref {

namespace {

inline uint16_t f32_to_pf16(float f) {
    if (f <= 0.0f) return 0x8000u; // smallest representable (2^-32)
    uint32_t b = f32_to_bits(f);
    int e = int((b >> 23) & 0xFFu) - 127;
    if (e < -32) e = -32;
    if (e > 31)  e = 31;
    uint32_t pe = (e >= 0) ? uint32_t(e) : uint32_t(e + 64);
    uint32_t pm = (b >> 13) & 0x3FFu;
    return uint16_t((pe << 10) | pm);
}

inline uint32_t pack_vcoord(float v) {
    int32_t iv = int32_t(std::lround(v * 128.0f));
    return uint32_t(iv) << 8;
}

inline uint32_t pack_vcoord_n(float v, int8_t n) {
    return pack_vcoord(v) | uint8_t(n);
}

inline float clampf_local(float x) {
    return x < -1.0f ? -1.0f : (x > 1.0f ? 1.0f : x);
}

inline uint32_t pack_fnorm_safe(float f) {
    int32_t iv = int32_t(std::lround(std::clamp(f, -1.0f, 1.0f) * 4194304.0f));
    return uint32_t(iv) << 8;
}

inline uint32_t encode_tex_hdr(int x_px, int y_px, int page, int w_code, int h_code,
                               int type, bool sixteen_bit, bool write_msb, bool write_lsb) {
    return (uint32_t(x_px / 32) & 0x3Fu) |
           ((uint32_t(y_px / 32) & 0x1Fu) << 7) |
           ((uint32_t(w_code) & 7u) << 14) |
           ((uint32_t(h_code) & 7u) << 17) |
           ((uint32_t(page) & 1u) << 20) |
           (write_lsb ? (1u << 21) : 0u) |
           (write_msb ? (1u << 22) : 0u) |
           (sixteen_bit ? (1u << 23) : 0u) |
           ((uint32_t(type) & 0xFFu) << 24);
}

// Re-encode a linear width*height 16-bit image into Real3D 8x8/8x4/8x2 tiled packet
// in VROM at vrom_word_addr, then upload via Step 1.0 single-word texture port.
static constexpr unsigned ENC_8X8[64] = {
     1,  0,  5,  4,  9,  8, 13, 12,
     3,  2,  7,  6, 11, 10, 15, 14,
    17, 16, 21, 20, 25, 24, 29, 28,
    19, 18, 23, 22, 27, 26, 31, 30,
    33, 32, 37, 36, 41, 40, 45, 44,
    35, 34, 39, 38, 43, 42, 47, 46,
    49, 48, 53, 52, 57, 56, 61, 60,
    51, 50, 55, 54, 59, 58, 63, 62
};
static constexpr unsigned ENC_8X4[32] = {
     1,  0,  5,  4,  3,  2,  7,  6,
     9,  8, 13, 12, 11, 10, 15, 14,
    17, 16, 21, 20, 19, 18, 23, 22,
    25, 24, 29, 28, 27, 26, 31, 30
};
static constexpr unsigned ENC_8X2[16] = {
     1, 0, 3, 2, 5, 4, 7, 6, 9, 8, 11, 10, 13, 12, 15, 14
};

void swizzle_16bit_level(std::vector<uint16_t>& out, const uint16_t* img, int w, int h) {
    int tx = std::min(8, w);
    int ty = std::min(8, h);
    const unsigned* enc = (tx == 8) ? ENC_8X8 : (tx == 4) ? ENC_8X4 : ENC_8X2;
    for (int y = 0; y < h; y += ty) {
        for (int x = 0; x < w; x += tx) {
            std::vector<uint16_t> tile(size_t(tx) * ty, 0);
            for (int yy = 0; yy < ty; yy++) {
                for (int xx = 0; xx < tx; xx++) {
                    tile[enc[yy * tx + xx]] = img[(y + yy) * w + (x + xx)];
                }
            }
            out.insert(out.end(), tile.begin(), tile.end());
        }
    }
}

void swizzle_8bit_level(std::vector<uint16_t>& out, const uint8_t* img, int w, int h) {
    int tx = std::min(8, w);
    int ty = std::min(8, h);
    const unsigned* enc = (tx == 8) ? ENC_8X8 : (tx == 4) ? ENC_8X4 : ENC_8X2;
    for (int y = 0; y < h; y += ty) {
        for (int x = 0; x < w; x += tx) {
            std::vector<uint16_t> tile(std::max(1, (tx * ty) / 2), 0);
            for (int yy = 0; yy < ty; yy++) {
                for (int xx = 0; xx < tx; xx++) {
                    int shift = 8 * ((xx & 1) ^ 1);
                    uint32_t idx = (uint32_t(yy) ^ 1u) * uint32_t(tx) + (uint32_t(xx) ^ 1u) - (uint32_t(tx) & 1u);
                    size_t widx = enc[idx] / 2;
                    tile[widx] |= uint16_t(img[(y + yy) * w + (x + xx)] << shift);
                }
            }
            out.insert(out.end(), tile.begin(), tile.end());
        }
    }
}

void upload_via_vrom(RefRenderer& r, uint32_t vrom_word_addr, uint32_t hdr, const std::vector<uint16_t>& payload) {
    size_t u32_cnt = (payload.size() + 1) / 2;
    uint32_t total_words = uint32_t(2 + u32_cnt);
    r.vrom[vrom_word_addr] = total_words * 8u; // (2 + len/2)/4 == total_words
    r.vrom[vrom_word_addr + 1] = hdr;
    for (size_t i = 0; i < u32_cnt; i++) {
        uint16_t lo = payload[i * 2];
        uint16_t hi = (i * 2 + 1 < payload.size()) ? payload[i * 2 + 1] : 0;
        r.vrom[vrom_word_addr + 2 + i] = uint32_t(lo) | (uint32_t(hi) << 16);
    }
    r.write_tex_port(vrom_word_addr);
}

// Writes the classic Model 3 coordinate base matrix at matrix slot 0 (cancels
// InitMatrixStack's Z,X,Y fix-up so model space = right-handed view space).
void write_base_matrix(RefRenderer& r, uint32_t base_addr, uint32_t slot = 0,
                       float tx = 0, float ty = 0, float tz = 0) {
    uint32_t p = base_addr + slot * 12;
    float vals[12];
    if (slot == 0) {
        // M0: row0=(0,0,-1), row1=(1,0,0), row2=(0,-1,0)
        vals[0] = tx; vals[1] = ty; vals[2] = tz;
        vals[3] = 0;  vals[4] = 0;  vals[5] = -1;
        vals[6] = 1;  vals[7] = 0;  vals[8] = 0;
        vals[9] = 0;  vals[10] = -1; vals[11] = 0;
    } else {
        // Identity + translation
        vals[0] = tx; vals[1] = ty; vals[2] = tz;
        vals[3] = 1;  vals[4] = 0;  vals[5] = 0;
        vals[6] = 0;  vals[7] = 1;  vals[8] = 0;
        vals[9] = 0;  vals[10] = 0; vals[11] = 1;
    }
    for (int i = 0; i < 12; i++) r.cull_lo[p + i] = f32_to_bits(vals[i]);
}

struct VpCfg {
    int pri = 0;
    int x = 0, y = 0, w = SCREEN_W, h = SCREEN_H;
    uint32_t next = 0x01000000u;
    uint32_t child = 0;
    uint32_t mat_base = 0x1000;
    uint32_t lod_base = 0x2000;
    float sun_x = 0, sun_y = 0, sun_z = -1, sun_int = 1.0f;
    float amb_int = 0.25f;
    float fog_r = 0, fog_g = 0, fog_b = 0;
    float fog_density = 0, fog_start = 0, fog_atten = 0, fog_amb = 1.0f;
    float scroll_fog = 0, scroll_att = 0;
    int spot_col = 0, spot_fog_col = 0;
    float spot_x = 248, spot_y = 192, spot_sx = 2048, spot_sy = 2048;
    float spot_start = 1e6f, spot_extent = 0;
    int los_x = 0, los_y = 0;
    float l = -1.0f, r_ = 1.0f, b = -0.7741935f, t = 0.7741935f;
};

void write_viewport(RefRenderer& r, uint32_t cull_hi_off, const VpCfg& c) {
    uint32_t* vp = &r.cull_hi[cull_hi_off];
    vp[0x00] = (uint32_t(c.pri & 3) << 3);
    vp[0x01] = c.next;
    vp[0x02] = c.child;
    vp[0x03] = f32_to_bits(1.0f); // cota
    // sun: New3D reads (vn[5], -vn[6], -vn[4])
    vp[0x04] = f32_to_bits(-c.sun_z);
    vp[0x05] = f32_to_bits(c.sun_x);
    vp[0x06] = f32_to_bits(-c.sun_y);
    vp[0x07] = f32_to_bits(c.sun_int);

    float cv = 1.0f / (c.r_ - c.l);
    float cw = 1.0f / (c.t - c.b);
    float jo = -c.l * cv;
    float io = c.t * cw;
    vp[0x08] = f32_to_bits(cv);
    vp[0x09] = f32_to_bits(cw);
    vp[0x0A] = f32_to_bits(io);
    vp[0x0B] = f32_to_bits(jo);

    // Wide-open default frustum planes (unit normals pointing outward from z<0)
    float s = 0.70710678f;
    vp[0x0C] = f32_to_bits(s);  vp[0x0D] = f32_to_bits(-s); // left
    vp[0x0E] = f32_to_bits(s);  vp[0x0F] = f32_to_bits(s);  // top
    vp[0x10] = f32_to_bits(s);  vp[0x11] = f32_to_bits(s);  // right
    vp[0x12] = f32_to_bits(s);  vp[0x13] = f32_to_bits(-s); // bottom

    vp[0x14] = (uint32_t(c.w * 4) & 0xFFFFu) | ((uint32_t(c.h * 4) & 0xFFFFu) << 16);
    vp[0x15] = 0; // envIdx = 0
    vp[0x16] = c.mat_base;
    vp[0x17] = c.lod_base;
    vp[0x1A] = (uint32_t(c.x * 16) & 0xFFFFu) | ((uint32_t(c.y * 16) & 0xFFFFu) << 16);
    vp[0x1C] = (uint32_t(c.los_x * 16) & 0xFFFFu) | ((uint32_t(c.los_y * 16) & 0xFFFFu) << 16);

    int16_t sp_x = int16_t(c.spot_x * 8.0f);
    int16_t sp_y = int16_t(c.spot_y * 8.0f);
    vp[0x1D] = uint32_t(uint16_t(sp_y)) | (uint32_t(uint16_t(c.spot_sy)) << 16);
    vp[0x1E] = uint32_t(uint16_t(sp_x)) | (uint32_t(uint16_t(c.spot_sx)) << 16);
    vp[0x1F] = f32_to_bits(c.spot_extent);
    vp[0x20] = uint32_t(int(std::lround(clampf_local(c.scroll_fog) * 255.0f)) & 0xFF) |
               (uint32_t(c.spot_fog_col & 7) << 8) |
               (uint32_t(c.spot_col & 7) << 11);
    vp[0x21] = f32_to_bits(1.0f / c.spot_start);
    vp[0x22] = (uint32_t(int(std::lround(c.fog_r * 255.0f)) & 0xFF) << 16) |
               (uint32_t(int(std::lround(c.fog_g * 255.0f)) & 0xFF) << 8) |
               uint32_t(int(std::lround(c.fog_b * 255.0f)) & 0xFF);
    vp[0x23] = f32_to_bits(c.fog_density);
    vp[0x24] = (uint32_t(int(std::lround(c.fog_atten * 255.0f)) & 0xFF) << 16) |
               (uint32_t(int(std::lround(c.amb_int * 255.0f)) & 0xFF) << 8) |
               uint32_t(int(std::lround(c.scroll_att * 255.0f)) & 0xFF);
    int16_t fs = int16_t(std::lround(c.fog_start * 255.0f));
    vp[0x25] = uint32_t(uint16_t(fs)) | (uint32_t(int(std::lround(c.fog_amb * 255.0f)) & 0xFF) << 16);
}

void write_cull_node(RefRenderer& r, uint32_t addr, uint32_t child_ptr, uint32_t sibling_ptr = 0x01000000u,
                     bool use_translate = false, float tx = 0, float ty = 0, float tz = 0,
                     uint32_t mat_off = 0, uint32_t lod_idx = 0x7F,
                     float cull_r = 100.0f, float blend_r = 100.0f, uint32_t extra_w0 = 0,
                     uint32_t color_tbl_addr = 0, bool set_color_tbl = false) {
    uint32_t w0 = 2u | extra_w0 | (use_translate ? 0x10u : 0u) | (set_color_tbl ? 0x04u : 0u);
    uint32_t w3 = (mat_off & 0xFFFu) | ((lod_idx & 0x7Fu) << 12) | ((color_tbl_addr & 0x1FFFu) << 19);
    uint32_t w7 = (child_ptr & 0x07FFFFFFu) | (((color_tbl_addr >> 13) & 0xFu) << 28);
    uint32_t w8 = (sibling_ptr & 0x01FFFFFFu) | (((color_tbl_addr >> 17) & 0x7Fu) << 25);
    uint32_t w9 = uint32_t(f32_to_pf16(cull_r)) | (uint32_t(f32_to_pf16(blend_r)) << 16);
    r.cull_lo[addr + 0] = w0;
    r.cull_lo[addr + 1] = w3;
    r.cull_lo[addr + 2] = f32_to_bits(tx);
    r.cull_lo[addr + 3] = f32_to_bits(ty);
    r.cull_lo[addr + 4] = f32_to_bits(tz);
    r.cull_lo[addr + 5] = w7;
    r.cull_lo[addr + 6] = w8;
    r.cull_lo[addr + 7] = w9;
}

struct PolyCfg {
    bool is_quad = false;
    bool last = true;
    unsigned shared = 0;
    bool smooth = false;
    bool fixed_shade = false;
    bool double_sided = false;
    bool rgb_color = true;
    bool no_los = false;
    bool textured = false;
    bool alpha_test = false;
    bool trans_edge = false;
    bool tex_alpha = false;
    bool light_en = false;
    bool spec_en = false;
    bool high_pri = false;
    bool layered = false;
    bool trans_layer = false;
    bool inverted = false;
    bool micro = false;
    int  micro_id = 0;
    int  micro_min_lod = 0;
    int  tex_fmt = 0;
    int  tex_x = 0, tex_y = 0, tex_w_code = 0, tex_h_code = 0, tex_page = 0;
    bool mir_u = false, mir_v = false, smooth_u = true, smooth_v = true;
    uint32_t tex_np_raw = 0x1000; // 1.0 in 12.12
    int  shininess = 0;
    int  spec_val = 32;
    int  fog_mod = 16; // 1.0
    uint8_t r = 255, g = 255, b = 255;
    int  color_idx = 0;
    bool poly_alpha_en = false; // false = opaque (bit 23 = 1)
    int  alpha_32 = 32;
    float fnx = 0, fny = 0, fnz = 1;
    bool uv_scale_1 = true;
    struct V {
        float x = 0, y = 0, z = -4;
        int8_t nx = 0, ny = 0, nz = 127;
        uint8_t fx_u8 = 0;
        uint16_t u = 0, v = 0;
    } v[4];
};

uint32_t write_poly(RefRenderer& r, uint32_t addr, const PolyCfg& p) {
    uint32_t w0 = (p.shared & 15u) | (uint32_t(p.spec_val & 0x3F) << 26) |
                  (p.spec_en ? 0x80u : 0u) |
                  (p.is_quad ? 0x40u : 0u);
    uint32_t w1 = pack_fnorm_safe(p.fnx) |
                  (p.trans_edge ? 0x80u : 0u) |
                  (p.uv_scale_1 ? 0x40u : 0u) |
                  (p.fixed_shade ? 0x20u : 0u) |
                  (p.double_sided ? 0x10u : 0u) |
                  (p.smooth ? 0x08u : 0u) |
                  (p.last ? 0x04u : 0u) |
                  (p.rgb_color ? 0x02u : 0u) |
                  (p.no_los ? 0x01u : 0u);
    uint32_t w2 = pack_fnorm_safe(p.fny) |
                  (uint32_t(p.micro_id & 7) << 5) |
                  (p.micro ? 0x10u : 0u) |
                  (uint32_t(p.micro_min_lod & 3) << 2) |
                  (p.mir_u ? 0x02u : 0u) |
                  (p.mir_v ? 0x01u : 0u);
    uint32_t w3 = pack_fnorm_safe(p.fnz) |
                  (p.smooth_u ? 0x80u : 0u) |
                  (p.smooth_v ? 0x40u : 0u) |
                  (uint32_t(p.tex_w_code & 7) << 3) |
                  uint32_t(p.tex_h_code & 7);
    uint32_t tx_tile = uint32_t(p.tex_x / 32);
    uint32_t ty_tile = uint32_t(p.tex_y / 32);
    uint32_t w4 = (p.rgb_color ? ((uint32_t(p.r) << 24) | (uint32_t(p.g) << 16) | (uint32_t(p.b) << 8))
                               : (uint32_t(p.color_idx & 0xFFF) << 8)) |
                  (uint32_t(p.tex_page & 1) << 6) |
                  ((tx_tile >> 1) & 0x1Fu);
    uint32_t w5 = (p.tex_np_raw << 8) | ((tx_tile & 1u) << 7) | (ty_tile & 0x1Fu);
    uint32_t w6 = (p.alpha_test ? 0x80000000u : 0u) |
                  (p.inverted ? (2u << 24) : 0u) |
                  (p.poly_alpha_en ? (uint32_t(p.alpha_32 & 0x3F) << 18) : 0x00800000u) |
                  (p.trans_layer ? 0x00020000u : 0u) |
                  (p.light_en ? 0u : 0x00010000u) |
                  (uint32_t(p.fog_mod & 0x1F) << 11) |
                  (p.textured ? 0x400u : 0u) |
                  (uint32_t(p.tex_fmt & 7) << 7) |
                  (uint32_t(p.shininess & 3) << 5) |
                  (p.high_pri ? 0x10u : 0u) |
                  (p.layered ? 0x08u : 0u) |
                  (p.tex_alpha ? 0x01u : 0u);
    r.poly_ram[addr + 0] = w0;
    r.poly_ram[addr + 1] = w1;
    r.poly_ram[addr + 2] = w2;
    r.poly_ram[addr + 3] = w3;
    r.poly_ram[addr + 4] = w4;
    r.poly_ram[addr + 5] = w5;
    r.poly_ram[addr + 6] = w6;
    int nv = p.is_quad ? 4 : 3;
    uint32_t out = addr + 7;
    for (int i = __builtin_popcount(p.shared); i < nv; i++) {
        uint8_t bx = p.fixed_shade ? p.v[i].fx_u8 : uint8_t(p.v[i].nx);
        r.poly_ram[out + 0] = pack_vcoord(p.v[i].x) | bx;
        r.poly_ram[out + 1] = pack_vcoord_n(p.v[i].y, p.v[i].ny);
        r.poly_ram[out + 2] = pack_vcoord_n(p.v[i].z, p.v[i].nz);
        r.poly_ram[out + 3] = (uint32_t(p.v[i].u) << 16) | uint32_t(p.v[i].v);
        out += 4;
    }
    return out;
}

void setup_basic_vp(RefRenderer& r, const VpCfg& vp, uint32_t child) {
    write_base_matrix(r, vp.mat_base, 0);
    VpCfg c = vp;
    c.child = child;
    write_viewport(r, 0, c);
}

inline uint8_t pr(uint32_t p) { return uint8_t((p >> 24) & 0xFF); }
inline uint8_t pg(uint32_t p) { return uint8_t((p >> 16) & 0xFF); }
inline uint8_t pb(uint32_t p) { return uint8_t((p >> 8)  & 0xFF); }

// Shared vertices can span shading modes. The last polygon reuses all
// positions, including a fixed-shade vertex, for smooth lighting.
void build_vertex_strip(RefRenderer& r) {
    PolyCfg p;
    p.is_quad = true; p.last = false; p.smooth = true; p.light_en = true;
    p.r = 255; p.g = 128; p.b = 64;
    p.v[0] = {-3, -1, -4, 0, 0,  127};
    p.v[1] = {-1, -1, -4, 0, 0,  -80};
    p.v[2] = {-1,  1, -4, 0, 0,   64};
    p.v[3] = {-3,  1, -4, 0, 0,  127};
    auto next = write_poly(r, 0x100, p);
    p.shared = 0x6; p.smooth = false; p.fixed_shade = true; p.spec_en = true;
    p.v[2] = { 2,  1, -4, 0, 0, -128, 255};
    p.v[3] = { 2, -1, -4, 0, 0, -128,  32};
    next = write_poly(r, next, p);
    p.shared = 0xf; p.smooth = true; p.fixed_shade = false;
    p.spec_en = false; p.last = true;
    write_poly(r, next, p);
    write_cull_node(r, 0x100, 0x01000100u);
    VpCfg vp;
    vp.sun_x = 0; vp.sun_y = 0; vp.sun_z = 1; vp.sun_int = 0.8f; vp.amb_int = 0.2f;
    setup_basic_vp(r, vp, 0x100);
}

bool check_vertex_strip(const RefRenderer& r, std::string& msg) {
    if (!r.get_resolved_pixel(110, 192) || pr(r.get_resolved_pixel(270, 192)) < 240) {
        msg = "shared vertex strip or smooth lighting missing";
        return false;
    }
    return true;
}

// The visible corner of an 8192-square viewport. Its horizontal
// edges extend off the right side, and its bottom is at y=-7840.
// The two triangles share a diagonal through 352 sample centres.
void build_viewport_edges(RefRenderer& r) {
    PolyCfg p;
    p.last = false;
    p.g = p.b = 0;
    p.v[0] = {-8, 8, -8};
    p.v[1] = {-8, -8, -8};
    p.v[2] = {8, -8, -8};
    uint32_t next = write_poly(r, 0x100, p);
    p.r = 0;
    p.g = 255;
    p.last = true;
    p.v[1] = p.v[2];
    p.v[2] = {8, 8, -8};
    write_poly(r, next, p);
    write_cull_node(r, 0x100, 0x01000100u);
    VpCfg v;
    v.w = v.h = 8192;
    v.x = 48;
    v.y = 32;
    v.b = -1;
    v.t = 1;
    setup_basic_vp(r, v, 0x100);
}

bool check_viewport_edges(const RefRenderer& r, std::string& msg) {
    for (int y = 0; y < SCREEN_H; ++y) {
        for (int x = 0; x < SCREEN_W; ++x) {
            uint32_t c = r.get_resolved_pixel(x, SCREEN_H - 1 - y);
            bool inside = x >= 48 && y < 352;
            bool red = inside && x + y + 1 < 400;
            if ((pr(c) > 127) != red || (pg(c) > 127) != (inside && !red)) {
                msg = "unexpected colour on the clipped diagonal at " +
                      std::to_string(x) + "," + std::to_string(y);
                return false;
            }
        }
    }
    if (r.stats.pixels_tested != 448u * 352u) {
        msg = "overlap or hole in clipped diagonal";
        return false;
    }
    return true;
}


// Subpixel strips. A pair meets exactly on a sample column
// and another pair on a sample row. The strips crossing x=112 and
// y=112 fall strictly between centres, even across a pixel boundary.
void build_sample_grid(RefRenderer& r) {
    uint32_t addr = 0x100;
    auto strip = [&](float l, float b, float right, float t, bool last = false) {
        PolyCfg p;
        p.is_quad = true;
        p.last = last;
        // A 256-square viewport at z=-8 gives 16 pixels per unit.
        auto pos = [](float x) { return (x - 128.f) / 16.f; };
        p.v[0] = {pos(l), pos(b), -8};
        p.v[1] = {pos(right), pos(b), -8};
        p.v[2] = {pos(right), pos(t), -8};
        p.v[3] = {pos(l), pos(t), -8};
        addr = write_poly(r, addr, p);
    };
    strip(96.25f, 64, 96.5f, 128);
    strip(96.5f, 64, 96.75f, 128);
    strip(111.75f, 64, 112.25f, 128);
    strip(144, 96.25f, 208, 96.5f);
    strip(144, 96.5f, 208, 96.75f);
    strip(144, 111.75f, 208, 112.25f, true);
    write_cull_node(r, 0x100, 0x01000100u);
    VpCfg vp;
    vp.w = vp.h = 256;
    vp.y = SCREEN_H - vp.h;
    vp.b = -1;
    vp.t = 1;
    setup_basic_vp(r, vp, 0x100);
}

bool check_sample_grid(const RefRenderer& r, std::string& msg) {
    for (int y = 0; y < SCREEN_H; ++y) {
        for (int x = 0; x < SCREEN_W; ++x) {
            bool painted = (x == 96 && y >= 64 && y < 128) || (y == 96 && x >= 144 && x < 208);
            if ((pr(r.get_resolved_pixel(x, SCREEN_H - 1 - y)) > 127) != painted) {
                msg = "sample grid mismatch at " + std::to_string(x) + "," + std::to_string(y);
                return false;
            }
        }
    }
    return true;
}

// Paint a wall twice at equal depth. In one block the last pixel
// stays empty, in another it receives a much smaller depth. Only
// those two pixels and the open strip should pass the blue draw.
void build_depth_windows(RefRenderer& r) {
    uint32_t addr = 0x100;
    auto quad = [&](int x0, int y0, int x1, int y1, int z, uint32_t rgb, bool last = false) {
        auto pos = [z](int x) { return (x - 128) * z / 128.f; };
        PolyCfg p;
        p.is_quad = true;
        p.last = last;
        p.r = uint8_t(rgb >> 16);
        p.g = uint8_t(rgb >> 8);
        p.b = uint8_t(rgb);
        p.v[0] = {pos(x0), pos(y0), -float(z)};
        p.v[1] = {pos(x1), pos(y0), -float(z)};
        p.v[2] = {pos(x1), pos(y1), -float(z)};
        p.v[3] = {pos(x0), pos(y1), -float(z)};
        addr = write_poly(r, addr, p);
    };
    for (uint32_t rgb : {0xff0000u, 0x00ff00u}) {
        // Rewriting the same 128 pixels in each split block
        // must not certify any of the unpainted half.
        quad(64, 64, 120, 192, 8, rgb);
        quad(128, 64, 192, 99, 8, rgb);
        quad(128, 100, 192, 192, 8, rgb);
        quad(128, 99, 151, 100, 8, rgb);
        quad(152, 99, 168, 100, 8, rgb);
        quad(169, 99, 192, 100, 8, rgb);
    }
    quad(168, 99, 169, 100, 32, 0xff0000);
    quad(64, 64, 192, 192, 16, 0x0000ff, true);
    write_cull_node(r, 0x100, 0x01000100u);

    // Clearing depth for priority one must expose a previously full
    // column of blocks. Both priorities also read back depth for LOS.
    addr = 0x400;
    quad(80, 64, 96, 192, 64, 0xff0000, true);
    write_cull_node(r, 0x120, 0x01000400u);
    write_base_matrix(r, 0x1000, 0);
    VpCfg vp;
    vp.w = vp.h = 256;
    vp.y = SCREEN_H - vp.h;
    vp.b = -1;
    vp.t = 1;
    vp.los_x = 88;
    vp.los_y = SCREEN_H - 128;
    vp.child = 0x100;
    vp.next = 0x800040u;
    write_viewport(r, 0, vp);
    vp.pri = 1;
    vp.child = 0x120;
    vp.next = 0x01000000u;
    write_viewport(r, 0x40, vp);
}

bool check_depth_windows(const RefRenderer& r, std::string& msg) {
    for (int y = 64; y < 192; ++y) {
        for (int x = 64; x < 192; ++x) {
            uint32_t c = r.get_resolved_pixel(x, SCREEN_H - 1 - y);
            bool red = x >= 80 && x < 96;
            bool blue = (x >= 120 && x < 128) || (y == 99 && (x == 151 || x == 168));
            if ((pr(c) > 127) != red || (pg(c) > 127) != (!red && !blue) ||
                (pb(c) > 127) != blue) {
                msg = "depth window at " + std::to_string(x) + "," + std::to_string(y);
                return false;
            }
        }
    }
    if (r.los_val[0] != 1.f / 8 || r.los_val[1] != 1.f / 64) {
        msg = "depth window LOS";
        return false;
    }
    return true;
}

// Cover the same pixels at two depths. Rotate the far quad by two
// vertices so that its first triangle lies behind the one just drawn.
// There are both shorter and longer strips than the fragment queue.
constexpr int depth_pair_heights[] = {1, 4, 8, 16, 32};

void build_depth_pairs(RefRenderer& r) {
    uint32_t addr = 0x100;
    int y = 16;
    for (int h : depth_pair_heights) {
        // Two distinct depths in the same coarse bin. Both layers
        // must read exact depth, even inside fully covered blocks.
        for (float z : {7.75f, 8.f}) {
            auto pos = [z](int x) { return (x - 128) * z / 128.f; };
            PolyCfg p;
            p.is_quad = true;
            p.r = z == 7.75f ? 255 : 0;
            p.g = z == 8.f ? 255 : 0;
            p.b = 0;
            p.last = h == 32 && z == 8.f;
            p.v[0] = {pos(32), pos(y), -z};
            p.v[1] = {pos(64), pos(y), -z};
            p.v[2] = {pos(64), pos(y + h), -z};
            p.v[3] = {pos(32), pos(y + h), -z};
            if (z == 8.f) {
                std::swap(p.v[0], p.v[2]);
                std::swap(p.v[1], p.v[3]);
            }
            addr = write_poly(r, addr, p);
        }
        y += 40;
    }
    write_cull_node(r, 0x100, 0x01000100u);
    VpCfg vp;
    vp.w = vp.h = 256;
    vp.y = SCREEN_H - vp.h;
    vp.b = -1;
    vp.t = 1;
    setup_basic_vp(r, vp, 0x100);
}

bool check_depth_pairs(const RefRenderer& r, std::string& msg) {
    for (int y = 0; y < SCREEN_H; ++y) {
        bool on_strip = false;
        int start = 16;
        for (int h : depth_pair_heights) {
            if (y >= start && y < start + h) on_strip = true;
            start += 40;
        }
        for (int x = 0; x < SCREEN_W; ++x) {
            bool inside = on_strip && x >= 32 && x < 64;
            uint32_t c = r.get_resolved_pixel(x, SCREEN_H - 1 - y);
            if ((pr(c) > 127) != inside || pg(c) > 127) {
                msg = "overlapping depth mismatch at " + std::to_string(x) + "," + std::to_string(y);
                return false;
            }
        }
    }
    return true;
}

// Noncongruent triangles in a single plane must be ordered by submission.
// The blue triangle is farther away, with a different depth at each vertex.
void build_depth_tie(RefRenderer& r) {
    PolyCfg p;
    p.r = 255; p.g = p.b = 0;
    p.last = false;
    p.v[0] = {-2.25f, -2.25f, -4.5f};
    p.v[1] = { 2.25f, -2.25f, -4.5f};
    p.v[2] = { 0,      2.25f, -4.5f};
    uint32_t addr = write_poly(r, 0x100, p);

    p.r = 0; p.g = 255;
    p.v[0] = {-1.125f, -1.125f, -4.5f};
    p.v[1] = { 1.125f, -1.125f, -4.5f};
    p.v[2] = { 0,       1.125f, -4.5f};
    addr = write_poly(r, addr, p);

    p.g = 0; p.b = 255;
    p.last = true;
    p.v[0].z = -4.5078125f;
    p.v[1].z = -5;
    p.v[2].z = -6;
    write_poly(r, addr, p);
    write_cull_node(r, 0x100, 0x01000100u);
    VpCfg vp;
    setup_basic_vp(r, vp, 0x100);
}

bool check_depth_tie(const RefRenderer& r, std::string& msg) {
    if (r.stats.tris_submitted != 3) {
        msg = "depth tie geometry missing";
        return false;
    }
    // Both visible triangles have height equal to base width. No edge
    // passes through a pixel centre. Count both colours over the whole view.
    int red = 0, green = 0;
    for (int y = 0; y < SCREEN_H; ++y) {
        for (int x = 0; x < SCREEN_W; ++x) {
            uint32_t c = r.get_resolved_pixel(x, y);
            red += pr(c) == 255;
            green += pg(c) == 255;
            if (pb(c) != 0) {
                msg = "far triangle overwrote a nearer fragment";
                return false;
            }
        }
    }
    if (red == 248 * 124 - 124 * 62 && green == 124 * 62) return true;
    msg = "depth tie red=" + std::to_string(red) + " green=" + std::to_string(green);
    return false;
}

// At Z = -256 one vertex unit moves an endpoint by 1/256 pixel.
// Both side edges start on sample centres. A quarter-pixel offset
// in Y makes the first right-edge value -64, 0 or +64 in Q16.
void build_edge_units(RefRenderer& r) {
    auto pos = [](float v) { return (v - 128) * 2.f; };
    uint32_t addr = 0x100;
    for (int delta : {-1, 0, 1}) {
        int y = 16 + (delta + 1) * 40;
        float shift = delta / 256.f;
        PolyCfg p;
        p.is_quad = true;
        p.g = p.b = 0;
        p.last = delta == 1;
        p.v[0] = {pos(32.5f), pos(y + 0.25f), -256};
        p.v[1] = {pos(64.5f), pos(y + 0.25f), -256};
        p.v[2] = {pos(64.5f + shift), pos(y + 16.75f), -256};
        p.v[3] = {pos(32.5f + shift), pos(y + 16.75f), -256};
        addr = write_poly(r, addr, p);
    }
    write_cull_node(r, 0x100, 0x01000100u);
    VpCfg vp;
    vp.w = vp.h = 256;
    vp.y = SCREEN_H - vp.h;
    vp.b = -1;
    vp.t = 1;
    setup_basic_vp(r, vp, 0x100);
}

bool check_edge_units(const RefRenderer& r, std::string& msg) {
    for (int y = 0; y < SCREEN_H; ++y) {
        bool on_strip = (y >= 16 && y <= 32) || (y >= 56 && y <= 72) ||
                        (y >= 96 && y <= 112);
        int start = y >= 96 ? 33 : 32;
        for (int x = 0; x < SCREEN_W; ++x) {
            bool painted = on_strip && x >= start && x < start + 32;
            if ((pr(r.get_resolved_pixel(x, SCREEN_H - 1 - y)) > 127) != painted) {
                msg = "fractional edge mismatch at " + std::to_string(x) + "," + std::to_string(y);
                return false;
            }
        }
    }
    return true;
}

// Centre-aligned diagonal edges run in both directions. Each row has
// strips one, four and sixteen pixels wide with a gap between them.
void build_span_grid(RefRenderer& r) {
    // At Z = -256 one vertex unit (1/128) is 1/256 of a pixel.
    // Shorten the far ends along their slope by that unit so the
    // edge increments also exercise the low bits of the skip test.
    auto pos = [](float v) { return (v - 128) * 2.f; };
    // Vary green along U so that a stale plane changes the colour
    // while leaving the red channel available for the coverage check.
    std::vector<uint16_t> texels(32 * 32), packet;
    for (int i = 0; i < 32 * 32; ++i)
        texels[i] = (i & 4) ? 0x7fe0 : 0x7c00;
    swizzle_16bit_level(packet, texels.data(), 32, 32);
    upload_via_vrom(r, 0x1000, encode_tex_hdr(0, 0, 0, 0, 0, 1, true, false, false), packet);

    uint32_t addr = 0x100;
    for (int dir : {1, -1}) {
        for (int width : {1, 4, 16}) {
            int y = dir == 1 ? 16 : 128;
            int x = y + (width == 1 ? 0 : width == 4 ? 16 : 48);
            constexpr float height = 112.f - 1.f / 256.f;
            float end = x + dir * height;
            PolyCfg p;
            p.is_quad = true;
            p.textured = true;
            p.tex_np_raw = 0x200000; // NP = 512 keeps Z = -256 inside mip 0
            p.last = dir == -1 && width == 16;
            p.v[0] = {pos(x), pos(y), -256};
            p.v[1] = {pos(x + width), pos(y), -256};
            p.v[2] = {pos(end + width), pos(y + height), -256};
            p.v[3] = {pos(end), pos(y + height), -256};
            // Two texels per pixel. Sample between identical texels
            // so this tests plane alignment without filter rounding.
            p.v[0].u = p.v[3].u = 1;
            p.v[1].u = p.v[2].u = 1 + 2 * width;
            addr = write_poly(r, addr, p);
        }
    }
    write_cull_node(r, 0x100, 0x01000100u);
    VpCfg vp;
    vp.w = vp.h = 256;
    vp.y = SCREEN_H - vp.h;
    vp.b = -1;
    vp.t = 1;
    setup_basic_vp(r, vp, 0x100);
}

bool check_span_grid(const RefRenderer& r, std::string& msg) {
    for (int y = 0; y < SCREEN_H; ++y) {
        for (int x = 0; x < SCREEN_W; ++x) {
            int d = x - (y < 128 ? y : 255 - y);
            bool inside = y >= 16 && y < 240 &&
                          (d == 0 || (d >= 16 && d < 20) || (d >= 48 && d < 64));
            uint32_t colour = r.get_resolved_pixel(x, SCREEN_H - 1 - y);
            if ((pr(colour) > 127) != inside ||
                (inside && (pg(colour) > 127) != ((d & 2) != 0))) {
                msg = "diagonal sample mismatch at " + std::to_string(x) + "," + std::to_string(y);
                return false;
            }
        }
    }
    return true;
}

// --- Scene 1: flat_tri ---
void build_flat_tri(RefRenderer& r) {
    PolyCfg p;
    p.r = 255; p.g = 64; p.b = 32;
    p.v[0] = { -1.5f, -1.0f, -4.0f, 0,0,127, 0,0,0 };
    p.v[1] = {  1.5f, -1.0f, -4.0f, 0,0,127, 0,0,0 };
    p.v[2] = {  0.0f,  1.2f, -4.0f, 0,0,127, 0,0,0 };
    write_poly(r, 0x100, p);
    // Backface triangle on the right (fnz = -1 -> dot(v, n) > 0 -> culled)
    PolyCfg bf = p;
    bf.fnz = -1.0f; bf.r = 0; bf.g = 255; bf.b = 0;
    bf.v[0].x = 2.0f; bf.v[1].x = 3.5f; bf.v[2].x = 2.75f;
    write_poly(r, 0x200, bf);
    // Double-sided triangle with fnz = -1 on the left (visible!)
    PolyCfg ds = p;
    ds.fnz = -1.0f; ds.double_sided = true; ds.r = 32; ds.g = 128; ds.b = 255;
    ds.v[0].x = -3.4f; ds.v[1].x = -2.0f; ds.v[2].x = -2.7f;
    write_poly(r, 0x300, ds);

    write_cull_node(r, 0x100, 0x01000100u, 0x120);
    write_cull_node(r, 0x120, 0x01000200u, 0x140);
    write_cull_node(r, 0x140, 0x01000300u);
    VpCfg vp;
    setup_basic_vp(r, vp, 0x100);
}
bool check_flat_tri(const RefRenderer& r, std::string& msg) {
    uint32_t c = r.get_resolved_pixel(248, 192);
    uint32_t l = r.get_resolved_pixel(80, 192);
    uint32_t right = r.get_resolved_pixel(420, 192);
    if (pr(c) < 250 || pg(c) > 70) { msg = "center flat tri wrong color"; return false; }
    if (pb(l) < 250 || pr(l) > 40) { msg = "double-sided tri missing"; return false; }
    if (right != 0) { msg = "backface tri was not culled"; return false; }
    return true;
}

// Move the central triangle to video ROM. Leave an empty polygon at
// the old address to catch accidental changes of region after a wrap.
template<uint32_t Addr>
void build_vrom_tri(RefRenderer& r) {
    build_flat_tri(r);
    constexpr uint32_t words = 7 + 3 * 4;
    for (uint32_t i = 0; i < words; ++i) {
        r.vrom[(Addr + i) % VROM_WORDS] = r.poly_ram[0x100 + i];
        r.poly_ram[0x100 + i] = 0;
    }
    write_cull_node(r, 0x100, 0x01000000u | Addr, 0x120);
}

bool check_vrom_end(const RefRenderer& r, std::string& msg) {
    if (r.get_resolved_pixel(248, 192) != 0 || r.stats.polys_decoded != 2) {
        msg = "polygon extended past the 24-bit model address limit";
        return false;
    }
    return true;
}

// --- Scene 2: gouraud_quad ---
void build_gouraud_quad(RefRenderer& r) {
    PolyCfg p;
    p.is_quad = true; p.smooth = true; p.light_en = true;
    p.r = 255; p.g = 255; p.b = 255;
    p.v[0] = { -2.0f, -1.5f, -4.0f,  0,   0,  127, 0,0,0 }; // lit
    p.v[1] = {  2.0f, -1.5f, -4.0f, 127,  0,    0, 0,0,0 }; // dark
    p.v[2] = {  2.0f,  1.5f, -4.0f, 127,  0,    0, 0,0,0 }; // dark
    p.v[3] = { -2.0f,  1.5f, -4.0f,  0,   0,  127, 0,0,0 }; // lit
    write_poly(r, 0x100, p);
    write_cull_node(r, 0x100, 0x01000100u);
    VpCfg vp; vp.sun_x = 0; vp.sun_y = 0; vp.sun_z = 1; vp.sun_int = 0.8f; vp.amb_int = 0.2f;
    setup_basic_vp(r, vp, 0x100);
}
bool check_gouraud_quad(const RefRenderer& r, std::string& msg) {
    uint32_t l = r.get_resolved_pixel(150, 192);
    uint32_t ri = r.get_resolved_pixel(340, 192);
    if (pr(l) <= pr(ri) + 60) { msg = "expected strong smooth lighting gradient"; return false; }
    return true;
}

// --- Scene 3: cull_tree ---
void build_cull_tree(RefRenderer& r) {
    // Color table at poly_ram[0x500]
    r.poly_ram[0x500] = 0x0000FF40;
    PolyCfg p;
    p.rgb_color = false; p.color_idx = 0;
    p.v[0] = { -1.0f, -1.0f, 0.0f, 0,0,127, 0,0,0 };
    p.v[1] = {  1.0f, -1.0f, 0.0f, 0,0,127, 0,0,0 };
    p.v[2] = {  0.0f,  1.0f, 0.0f, 0,0,127, 0,0,0 };
    write_poly(r, 0x100, p);
    // LOD table 0: del_sz[3] = 0.05 (so distant object is culled)
    r.cull_lo[0x2000 + 6] = f32_to_bits(0.05f);
    r.cull_lo[0x2000 + 7] = f32_to_bits(1.0f);
    // Visible translated node (z=-5, lod_idx=0x7F), colour table set to 0x500 (bit 28 allows sibling on colour-table node)
    write_cull_node(r, 0x100, 0x01000100u, 0x120, true, 0, 0, -5.0f, 0, 0x7F, 10.0f, 10.0f, 0x10000000u, 0x500, true);
    // Frustum-culled node (far left x=-50, z=-5)
    write_cull_node(r, 0x120, 0x01000100u, 0x140, true, -50.0f, 0, -5.0f, 0, 0x7F, 1.0f, 1.0f);
    // LOD-culled node (z=-200, blend_r=1 -> lod_scale=0.005 < 0.05)
    write_cull_node(r, 0x140, 0x01000100u, 0x01000000u, true, 0, 0, -200.0f, 0, 0, 50.0f, 1.0f);
    VpCfg vp;
    setup_basic_vp(r, vp, 0x100);
}
bool check_cull_tree(const RefRenderer& r, std::string& msg) {
    uint32_t c = r.get_resolved_pixel(248, 192);
    if (pg(c) < 240 || pr(c) > 10) { msg = "color table node did not render green"; return false; }
    if (r.stats.nodes_culled < 2) { msg = "expected >= 2 culled nodes (frustum + LOD)"; return false; }
    return true;
}

// These scenes use one unshared polygon per model. The extra four
// fractional bits on Step 1.5 leave the packed normals and UVs intact.
void expand_positions(RefRenderer& r, unsigned model, unsigned count) {
    for (unsigned v = 0; v < count; ++v) {
        for (unsigned j = 0; j < 3; ++j) {
            uint32_t& word = r.poly_ram[model + 7 + v * 4 + j];
            word = ((word & ~255u) << 4) | (word & 255u);
        }
    }
}

void expand_node(RefRenderer& r, unsigned a, uint32_t scale, uint32_t texture) {
    for (int j = 7; j >= 1; --j) r.cull_lo[a + j + 2] = r.cull_lo[a + j];
    r.cull_lo[a + 1] = scale;
    r.cull_lo[a + 2] = texture;
}

// A shade byte of 0x80 gives -1. Mix with cyan fog after lighting.
// Test ordinary and 16x vertex colour plus fog intensity above one.
void build_signed_fog(RefRenderer& r) {
    uint32_t addr = 0x100;
    for (int j = -1; j <= 1; ++j) {
        PolyCfg p;
        p.light_en = p.fixed_shade = true;
        p.g = j == 0 ? 8 : 127;
        p.b = j == 0 ? 4 : 63;
        p.fog_mod = j == 1 ? 31 : 8;
        p.last = j == 1;
        float x = 2.5f * j;
        p.v[0] = {x - .75f, -1, -4};
        p.v[1] = {x + .75f, -1, -4};
        p.v[2] = {x,          1, -4};
        for (auto& v : p.v) v.fx_u8 = 0x80;
        uint32_t next = write_poly(r, addr, p);
        if (j == 0) r.poly_ram[addr + 4] |= 0x80; // translator map
        if (r.step15) expand_positions(r, addr, 3);
        addr = next;
    }
    write_cull_node(r, 0x100, 0x01000100u);
    if (r.step15) expand_node(r, 0x100, 0, 0);
    VpCfg vp;
    vp.amb_int = 0;
    vp.fog_start = vp.fog_g = vp.fog_b = 1;
    setup_basic_vp(r, vp, 0x100);
}

template<bool Clamp>
bool check_signed_fog(const RefRenderer& r, std::string& msg) {
    for (int j = -1; j <= 1; ++j) {
        uint32_t c = r.get_resolved_pixel(248 + 155 * j, 192);
        int red = j == 1 && !Clamp ? 239 : 0;
        int green = j == 1 ? 255 : (Clamp ? 128 : 64);
        int blue = j == 1 ? 255 : (Clamp ? 128 : 96);
        if (std::abs(int(pr(c)) - red) > 1 || std::abs(int(pg(c)) - green) > 1 ||
            std::abs(int(pb(c)) - blue) > 1) {
            msg = "signed fog colour mismatch at " + std::to_string(j);
            return false;
        }
    }
    return true;
}

// Visit the deepest child first. Each deferred sibling then draws from
// the restored parent, making every depth visible in the triangle stream.
// Exercise unchanged transforms, indexed matrices and translations both
// with and without a subsequent reset of the rotation.
void build_matrix_paths(RefRenderer& r) {
    PolyCfg p;
    p.r = 255; p.g = 128; p.b = 32;
    p.v[0] = {-0.0625f, -0.0625f, -4.125f};
    p.v[1] = { 0.0625f, -0.0625f, -4.125f};
    p.v[2] = {    0.0f,  0.0625f, -4.125f};
    write_poly(r, 0x100, p);

    constexpr uint32_t first = 0x100, model = 0x01000100;
    VpCfg vp;
    setup_basic_vp(r, vp, first);
    write_base_matrix(r, vp.mat_base, 1, 0.0f, 0.09375f, 0.0f);
    // A quarter turn ensures a reset consumes the intermediate basis.
    r.cull_lo[vp.mat_base + 12 + 3] = 0;
    r.cull_lo[vp.mat_base + 12 + 4] = f32_to_bits(-1.0f);
    r.cull_lo[vp.mat_base + 12 + 6] = f32_to_bits(1.0f);
    r.cull_lo[vp.mat_base + 12 + 7] = 0;
    if (r.step15) expand_positions(r, 0x100, 3);
    for (unsigned i = 0; i < 63; ++i) {
        const uint32_t node = first + i * 32;
        // The traversal visits node + 16 before the body of node.
        write_cull_node(r, node, model, node + 16);
        const uint32_t child = i == 62 ? model : node + 32;
        const bool translate = i % 3 == 2;
        const unsigned matrix = i % 3 == 1 ? 1 : 0;
        write_cull_node(r, node + 16, child, 0x01000000u,
                        translate, 0.125f, 0, 0, matrix);
        if (i == 9 || i == 31 || i == 62) r.cull_lo[node + 16] |= 0x80;
        if (r.step15) {
            // Expand both nodes, overriding texture and scale only on
            // the descent. Each sibling must recover its parent's values.
            expand_node(r, node, 0, 0);
            expand_node(r, node + 16, f32_to_bits(i % 2 ? 2.0f : 1.0f) | 1,
                        0x8000 | ((i & 1) << 14) | (i << 7) | (i & 31));
        }
    }
}
bool check_matrix_paths(const RefRenderer& r, std::string& msg) {
    if (r.stats.tris_submitted == 64) return true;
    msg = "missing model after returning from child";
    return false;
}

// A nonzero environment slot supplies an inverse transform. Its basis
// cancels the coordinate fix-up, leaving the negated translation. Follow
// it with alternating matrix loads, translations and basis resets.
void build_matrix_env(RefRenderer& r) {
    build_matrix_paths(r);
    r.cull_hi[0x15] = 2;
    const float env[12] = {0.0625f, -0.03125f, -0.25f, 0,1,0, 0,0,-1, -1,0,0};
    for (unsigned i = 0; i < 12; ++i)
        r.cull_lo[0x1000 + 24 + i] = f32_to_bits(env[i]);
}

// Direct and indexed detail selection share one threshold table. The
// scaled radius on Step 1.5 selects the second model instead of the third.
// Also exercise zero distance, an unseen node and a distant small object.
void build_lod_ranges(RefRenderer& r) {
    VpCfg v;
    setup_basic_vp(r, v, 0x100);
    const float limits[4] = {1.5f, 0.75f, 0.375f, 0.125f};
    for (unsigned i = 0; i < 5; ++i) {
        const unsigned model = (i + 1) * 0x100;
        PolyCfg p;
        p.is_quad = true;
        p.r = i == 0 || i == 1 ? 255 : 0;
        p.g = i == 1 || i == 4 ? 255 : 0;
        p.b = i == 2 ? 255 : 0;
        const float z = i == 4 ? -4 : 0;
        p.v[0] = {-0.75f,-0.75f,z};
        p.v[1] = { 0.75f,-0.75f,z};
        p.v[2] = { 0.75f, 0.75f,z};
        p.v[3] = {-0.75f, 0.75f,z};
        write_poly(r, model, p);
        if (r.step15) expand_positions(r, model, 4);
        if (i < 4) {
            r.cull_lo[v.lod_base + 8 + 2*i] = f32_to_bits(limits[i]);
            r.cull_lo[v.lod_base + 9 + 2*i] = f32_to_bits(16.0f);
            r.cull_lo[0x300 + i] = 0x01000000u | model;
        }
    }
    write_cull_node(r, 0x100, 0x01000100, 0x120, true, -2, 0, -4, 0, 1, 1, 2);
    write_cull_node(r, 0x120, 0x01000300, 0x140, true,  2, 0, -4, 0, 1, 1, 2, 0x08);
    write_cull_node(r, 0x140, 0x01000100, 0x160, true, 10, 0, -4, 0, 1, 1, 2);
    write_cull_node(r, 0x160, 0x01000100, 0x180, true,  0, 0, -24, 0, 1, 1, 1);
    write_cull_node(r, 0x180, 0x01000500, 0x01000000, false, 0, 0, 0, 0, 1);
    if (r.step15) {
        for (unsigned a = 0x100; a <= 0x180; a += 32)
            expand_node(r, a, f32_to_bits(2.0f) | 1, 0);
    }
}
bool check_lod_ranges(const RefRenderer& r, std::string& msg) {
    auto c = r.get_resolved_pixel(372, 192);
    if (r.stats.nodes_culled == 2 && pr(r.get_resolved_pixel(124, 192)) == 255 &&
        pg(r.get_resolved_pixel(248, 192)) == 255 &&
        (r.step15 ? pg(c) == 255 && pr(c) == 255 : pb(c) == 255)) return true;
    msg = "wrong LOD or scaled cull range";
    return false;
}

// The decal in viewport zero and the ordinary quad in viewport one
// have the same adjusted depth. The last writer must be viewport one.
void build_viewport_order(RefRenderer& r) {
    write_base_matrix(r, 0x1000);
    for (unsigned i = 0; i < 2; ++i) {
        const uint32_t model = 0x100 + i * 0x100;
        write_cull_node(r, 0x100 + i * 32, 0x01000000u | model);
        PolyCfg p;
        p.is_quad = true;
        p.layered = i == 0;
        p.r = 0; p.g = i ? 0 : 255; p.b = i ? 255 : 0;
        const float z = 2044.0f * (p.layered ? LAYER_DEPTH_BIAS : 1.0f);
        p.v[0] = {-z,-z,-z};
        p.v[1] = { z,-z,-z};
        p.v[2] = { z, z,-z};
        p.v[3] = {-z, z,-z};
        write_poly(r, model, p);
        VpCfg v;
        v.w = v.h = 64;
        v.b = -1; v.t = 1;
        v.child = 0x100 + i * 32;
        v.next = i ? 0x01000000 : 0x800040;
        write_viewport(r, i * 64, v);
    }
}
bool check_viewport_order(const RefRenderer& r, std::string& msg) {
    if (pb(r.get_resolved_pixel(32,32)) == 255) return true;
    msg = "later viewport did not cover the decal";
    return false;
}

// A decal inherits both the previous viewport's last polygon and its
// colour table. The other node overwrites both before the decal replay.
// Exercise the same ordering in the high-priority overlay.
void build_viewport_state(RefRenderer& r) {
    write_base_matrix(r, 0x1000);
    r.poly_ram[0x500] = 0x0000ff00;
    r.poly_ram[0x600] = 0x00ff0000;
    for (unsigned i = 0; i < 2; ++i) {
        PolyCfg p;
        p.is_quad = true;
        p.high_pri = true;
        p.rgb_color = false;
        float x = i ? 0.0f : -4.0f;
        p.v[0] = {x,     -4,-4};
        p.v[1] = {x + 4, -4,-4};
        p.v[2] = {x + 4,  4,-4};
        p.v[3] = {x,      4,-4};
        write_poly(r, 0x100 + i * 0x100, p);

        VpCfg v;
        v.x = i * 64;
        v.w = v.h = 64;
        v.b = -1; v.t = 1;
        v.child = 0x100 + i * 32;
        v.next = i ? 0x01000000 : 0x800040;
        write_viewport(r, i * 64, v);
        // Siblings run before the node body. Bit 28 permits the sibling
        // pointer on the node that sets the colour table.
        write_cull_node(r, v.child, 0x01000100 + i * 0x100, i ? 0x140 : 0x01000000,
                        false, 0, 0, 0, 0, 0x7f, 100, 100, 0x10000000,
                        0x500 + i * 0x100, true);
    }
    PolyCfg decal;
    decal.is_quad = true;
    decal.high_pri = true;
    decal.rgb_color = false;
    decal.shared = 0xf;
    decal.layered = true;
    write_poly(r, 0x300, decal);
    write_cull_node(r, 0x140, 0x01000300);
}
bool check_viewport_state(const RefRenderer& r, std::string& msg) {
    if (pg(r.get_resolved_pixel(80, 32)) == 255 &&
        pr(r.get_resolved_pixel(112, 32)) == 255) return true;
    msg = "shared decal or colour table was lost";
    return false;
}

// --- Scene 4: tex_formats ---
void build_tex_formats(RefRenderer& r) {
    // 16-bit T1RGB5 32x32 checker at (0,0) page 0
    std::vector<uint16_t> t16(32 * 32);
    for (int y = 0; y < 32; y++)
        for (int x = 0; x < 32; x++)
            t16[y * 32 + x] = (((x >> 3) ^ (y >> 3)) & 1) ? 0x7C00 : 0x001F; // red / blue
    std::vector<uint16_t> pkt16;
    swizzle_16bit_level(pkt16, t16.data(), 32, 32);
    upload_via_vrom(r, 0x1000, encode_tex_hdr(0, 0, 0, 0, 0, 1, true, false, false), pkt16);

    // 8-bit texture uploaded into LSB byte at (64,0) page 0 (tests odd row-swap unpack)
    std::vector<uint8_t> t8(32 * 32);
    for (int y = 0; y < 32; y++)
        for (int x = 0; x < 32; x++)
            t8[y * 32 + x] = uint8_t((y < 16) ? 0x40 : 0xC0); // top dark, bottom bright
    std::vector<uint16_t> pkt8;
    swizzle_8bit_level(pkt8, t8.data(), 32, 32);
    upload_via_vrom(r, 0x2000, encode_tex_hdr(64, 0, 0, 0, 0, 1, false, false, true), pkt8);

    // Quad 1 (left): fmt 0 (T1RGB5), NP=4.0 -> lod = 0.0 (mip 0)
    PolyCfg q1;
    q1.is_quad = true; q1.textured = true; q1.tex_fmt = 0; q1.tex_x = 0; q1.tex_y = 0;
    q1.tex_np_raw = 0x4000;
    q1.v[0] = { -2.8f, -1.2f, -4.0f, 0,0,127, 0, 0,  0 };
    q1.v[1] = { -0.3f, -1.2f, -4.0f, 0,0,127, 0, 32, 0 };
    q1.v[2] = { -0.3f,  1.2f, -4.0f, 0,0,127, 0, 32, 32 };
    q1.v[3] = { -2.8f,  1.2f, -4.0f, 0,0,127, 0, 0,  32 };
    write_poly(r, 0x100, q1);

    // Quad 2 (right): fmt 5 (8-bit LSB grayscale), NP=4.0 -> lod = 0.0 (mip 0)
    PolyCfg q2;
    q2.is_quad = true; q2.textured = true; q2.tex_fmt = 5; q2.tex_x = 64; q2.tex_y = 0;
    q2.tex_np_raw = 0x4000;
    q2.v[0] = { 0.3f, -1.2f, -4.0f, 0,0,127, 0, 0,  0 };
    q2.v[1] = { 2.8f, -1.2f, -4.0f, 0,0,127, 0, 32, 0 };
    q2.v[2] = { 2.8f,  1.2f, -4.0f, 0,0,127, 0, 32, 32 };
    q2.v[3] = { 0.3f,  1.2f, -4.0f, 0,0,127, 0, 0,  32 };
    write_poly(r, 0x200, q2);

    write_cull_node(r, 0x100, 0x01000100u, 0x120);
    write_cull_node(r, 0x120, 0x01000200u);
    VpCfg vp;
    setup_basic_vp(r, vp, 0x100);
}
bool check_tex_formats(const RefRenderer& r, std::string& msg) {
    // Check exact 16-bit and 8-bit tex_ram unpack round-trip.
    if (r.tex_ram[0] != 0x001F || r.tex_ram[8] != 0x7C00) {
        msg = "16-bit T1RGB5 swizzle unpack mismatch"; return false;
    }
    if ((r.tex_ram[64] & 0xFF) != 0x40 || (r.tex_ram[20 * 2048 + 64] & 0xFF) != 0xC0) {
        msg = "8-bit row-swapped unpack mismatch"; return false;
    }
    // v=0 (dark 0x40) maps to bottom of quad (y_top_down=260), v=32 (bright 0xC0) to top (y_top_down=120).
    uint32_t top8 = r.get_resolved_pixel(350, 120);
    uint32_t bot8 = r.get_resolved_pixel(350, 260);
    if (pr(top8) <= pr(bot8) + 40) { msg = "8-bit quad gradient missing"; return false; }
    return true;
}

// --- Scene 5: mip_micro ---
void build_mip_micro(RefRenderer& r) {
    // 32x32 base level (red), 16x16 mip 1 (green), 8x8 mip 2 (blue)
    std::vector<uint16_t> l0(32 * 32, 0x7C00), l1(16 * 16, 0x03E0), l2(8 * 8, 0x001F);
    std::vector<uint16_t> pkt;
    swizzle_16bit_level(pkt, l0.data(), 32, 32);
    swizzle_16bit_level(pkt, l1.data(), 16, 16);
    swizzle_16bit_level(pkt, l2.data(), 8, 8);
    upload_via_vrom(r, 0x1000, encode_tex_hdr(0, 0, 0, 0, 0, 0, true, false, false), pkt);
    // Microtexture 0 on page 1 (128x128 white/black checker)
    std::vector<uint16_t> micro(128 * 128);
    for (int y = 0; y < 128; y++)
        for (int x = 0; x < 128; x++)
            micro[y * 128 + x] = (((x >> 4) ^ (y >> 4)) & 1) ? 0x7FFF : 0x0000;
    std::vector<uint16_t> mpkt;
    swizzle_16bit_level(mpkt, micro.data(), 128, 128);
    upload_via_vrom(r, 0x4000, encode_tex_hdr(0, 0, 1, 2, 2, 1, true, false, false), mpkt);

    // Left quad: high NP -> lod = -log2(0.0625 * 4 * 8) = -1.0 < 0 (triggers microtexture blend onto red!)
    PolyCfg q1;
    q1.is_quad = true; q1.textured = true; q1.micro = true; q1.micro_id = 0; q1.micro_min_lod = 0;
    q1.tex_np_raw = 0x8000;
    q1.v[0] = { -2.8f, -1.2f, -4.0f, 0,0,127, 0, 0,  0 };
    q1.v[1] = { -0.2f, -1.2f, -4.0f, 0,0,127, 0, 32, 0 };
    q1.v[2] = { -0.2f,  1.2f, -4.0f, 0,0,127, 0, 32, 32 };
    q1.v[3] = { -2.8f,  1.2f, -4.0f, 0,0,127, 0, 0,  32 };
    write_poly(r, 0x100, q1);

    // Right quad: NP=2.0 -> lod = -log2(0.0625 * 4 * 2) = +1.0 (selects mip 1 green!)
    PolyCfg q2 = q1;
    q2.micro = false; q2.tex_np_raw = 0x2000;
    q2.v[0].x = 0.2f; q2.v[1].x = 2.8f; q2.v[2].x = 2.8f; q2.v[3].x = 0.2f;
    write_poly(r, 0x200, q2);

    write_cull_node(r, 0x100, 0x01000100u, 0x120);
    write_cull_node(r, 0x120, 0x01000200u);
    VpCfg vp;
    setup_basic_vp(r, vp, 0x100);
}
bool check_mip_micro(const RefRenderer& r, std::string& msg) {
    // Mip 1 (right quad) should be green-dominant.
    uint32_t mip_px = r.get_resolved_pixel(350, 192);
    if (pg(mip_px) < 200 || pr(mip_px) > 40) { msg = "mip 1 did not select green level"; return false; }
    // Left quad (microtex) must contain at least 2 distinct shades from checker blend.
    uint32_t p0 = r.get_resolved_pixel(120, 180);
    bool diff = false;
    for (int x = 120; x < 200; x++) {
        if (r.get_resolved_pixel(x, 180) != p0) { diff = true; break; }
    }
    if (!diff) { msg = "microtexture modulation not visible"; return false; }
    return true;
}

// A 32x32 alpha mask covers an array of overlapping quads. Vary the
// projection and polygon alpha independently so the product lands on
// both sides of 1/32, including at a clipped edge.
void build_alpha_boundary(RefRenderer& r) {
    std::vector<uint16_t> tex(32 * 32), packet;
    for (unsigned j = 0; j < tex.size(); ++j) {
        const unsigned k = ((j / 32) ^ j) & 31;
        tex[j] = k < 8 ? 0x7fff : (k < 21 ? 0x001f : 0xfc00);
    }
    swizzle_16bit_level(packet, tex.data(), 32, 32);
    upload_via_vrom(r, 0x1000, encode_tex_hdr(0, 0, 0, 0, 0, 1, true, false, false), packet);

    uint32_t tail = 0x100;
    for (int j = 0; j < 128; ++j) {
        PolyCfg p;
        const int word = (19 * (j + 1)) & 127;
        p.last = j == 127;
        p.is_quad = p.textured = p.trans_layer = true;
        p.tex_alpha = word & 64;
        p.tex_np_raw = 0x8000;
        p.poly_alpha_en = j % 9 != 0;
        p.alpha_32 = (word + 6) & 31;
        p.light_en = j & 2;
        p.smooth = j & 4;
        p.spec_en = word & 8;
        p.spec_val = word & 63;
        p.shininess = (j / 9) & 3;
        p.r = (3 * j + 107) & 255;
        p.g = (13 * j + 201) & 255;
        p.b = (7 * j + 131) & 255;
        const float x = float((j % 16) * 15 - 122) / 16;
        const float y = float((j / 16) * 30 - 122) / 16;
        const float z = -8.0f + (j % 7) * 0.0625f;
        const float right = x + 1.53125f;
        const float top = y + 1.5625f;
        p.v[0] = {x,     y,   z, 0, 0, 127, 0,  0,  0};
        p.v[1] = {right, y,   z, 0, 0, 127, 0, 32,  0};
        p.v[2] = {right, top, z, 0, 0, 127, 0, 32, 32};
        p.v[3] = {x,     top, z, 0, 0, 127, 0,  0, 32};
        tail = write_poly(r, tail, p);
    }
    write_cull_node(r, 0x100, 0x01000100u);
    VpCfg vp;
    vp.w = vp.h = 256;
    vp.y = SCREEN_H - vp.h;
    vp.b = -1;
    vp.t = vp.sun_z = 1;
    vp.sun_int = 0.75f;
    vp.amb_int = 0.25f;
    setup_basic_vp(r, vp, 0x100);
}

bool check_alpha_boundary(const RefRenderer& r, std::string& msg) {
    // At these two samples the reference alphas are 0.031221 and
    // 0.031629 respectively. Only the latter should write depth.
    const int below = 80 * SCREEN_W + 3;
    const int above = 172 * SCREEN_W + 161;
    if (r.raw_mark[below] || r.depth_buf[below] != 0 || !r.raw_mark[above] ||
        (r.raw_rgba[above] & 255) != 8 || r.depth_buf[above] <= 0) {
        msg = "alpha cut did not separate the two boundary samples";
        return false;
    }
    return true;
}


// Exercise all 64 gain codes, both shading modes and all four powers.
// With a quarter-strength sun even the highest highlight stays below
// saturation. Change the gain between adjacent quads.
void build_specular_gain(RefRenderer& r) {
    uint32_t tail = 0x100;
    for (unsigned i = 0; i < 512; ++i) {
        PolyCfg p;
        p.last = i == 511;
        p.is_quad = p.spec_en = p.light_en = true;
        p.smooth = i & 1;
        p.shininess = (i >> 1) & 3;
        p.spec_val = (37 * i + (i >> 3)) & 63;
        p.r = p.g = p.b = 0;
        const float x = 0.1875f * (int(i & 31) - 16);
        const float y = 0.25f * (int(i >> 5) - 8);
        p.v[0] = {x, y};
        p.v[1] = {x + 0.125f, y};
        p.v[2] = {x + 0.125f, y + 0.125f};
        p.v[3] = {x, y + 0.125f};
        tail = write_poly(r, tail, p);
    }
    write_cull_node(r, 0x100, 0x01000100u);
    VpCfg v;
    v.sun_z = 1.0f;
    v.sun_int = 0.25f;
    v.amb_int = 0.0f;
    setup_basic_vp(r, v, 0x100);
}

bool check_specular_gain(const RefRenderer& r, std::string& msg) {
    for (unsigned i = 0; i < 512; ++i) {
        const float mult[4] = {1.6f, 1.6f, 2.4f, 3.2f};
        const int x = 248 + int(62 * (0.1875f * (int(i & 31) - 16) + 0.0625f));
        const int y = 192 - int(62 * (0.25f * (int(i >> 5) - 8) + 0.0625f));
        const float strength = (i & 1) ? mult[(i >> 1) & 3] : 1.0f;
        const int gain = (37 * i + (i >> 3)) & 63;
        const int expected = int(std::lround(255 * 0.25f * strength * gain / 63));
        if (std::abs(int(pr(r.get_resolved_pixel(x, y))) - expected) > 1) {
            msg = "specular gain mismatch at quad " + std::to_string(i);
            return false;
        }
    }
    return true;
}

// --- Scene 6: lighting_spec ---
void build_lighting_spec(RefRenderer& r) {
    // Smooth quad with specular vs unlit quad
    PolyCfg q1;
    q1.is_quad = true; q1.light_en = true; q1.smooth = true; q1.spec_en = true;
    q1.shininess = 1; q1.spec_val = 63; q1.r = 128; q1.g = 64; q1.b = 64;
    q1.v[0] = { -2.5f, -1.2f, -4.0f,  0,  0, 127, 0,0,0 };
    q1.v[1] = { -0.2f, -1.2f, -4.0f, 100, 0,  78, 0,0,0 };
    q1.v[2] = { -0.2f,  1.2f, -4.0f, 100, 0,  78, 0,0,0 };
    q1.v[3] = { -2.5f,  1.2f, -4.0f,  0,  0, 127, 0,0,0 };
    write_poly(r, 0x100, q1);
    PolyCfg q2 = q1;
    q2.spec_en = false;
    q2.v[0].x = 0.2f; q2.v[1].x = 2.5f; q2.v[2].x = 2.5f; q2.v[3].x = 0.2f;
    write_poly(r, 0x200, q2);
    write_cull_node(r, 0x100, 0x01000100u, 0x120);
    write_cull_node(r, 0x120, 0x01000200u);
    VpCfg vp; vp.sun_x = 0; vp.sun_y = 0; vp.sun_z = 1; vp.sun_int = 0.8f; vp.amb_int = 0.2f;
    setup_basic_vp(r, vp, 0x100);
}
bool check_lighting_spec(const RefRenderer& r, std::string& msg) {
    uint32_t sp = r.get_resolved_pixel(110, 192);
    uint32_t df = r.get_resolved_pixel(270, 192);
    if (pr(sp) <= pr(df) + 30) { msg = "specular peak not brighter than diffuse"; return false; }
    return true;
}

// Exercise both sides of each half-pixel support threshold. Each
// viewport draws a separate white square with only a red spotlight.
// Even a single missed centre must fail the full-frame comparison.
constexpr int spot_count = 40;

void build_spot_grid(RefRenderer& r) {
    write_base_matrix(r, 0x1000, 0);
    for (int i = 0; i < spot_count; ++i) {
        const int x = 20 + 30 * (i % 8), y = 24 + 48 * (i / 8);
        PolyCfg p;
        p.is_quad = p.light_en = true;
        auto pos = [](int v) { return (v - 128.f) / 16.f; };
        p.v[0] = {pos(x - 8), pos(y - 8), -8};
        p.v[1] = {pos(x + 8), pos(y - 8), -8};
        p.v[2] = {pos(x + 8), pos(y + 8), -8};
        p.v[3] = {pos(x - 8), pos(y + 8), -8};
        write_poly(r, 0x100 + i * 0x40, p);
        write_cull_node(r, 0x100 + i * 0x10, 0x01000100u + i * 0x40);

        VpCfg v;
        v.w = v.h = 256;
        v.y = SCREEN_H - v.h;
        v.b = -1; v.t = 1;
        v.sun_int = v.amb_int = 0;
        v.spot_col = 4;
        v.spot_start = 1; v.spot_extent = 16;
        const int col = i % 8;
        v.spot_x = x + 0.5f;
        v.spot_y = SCREEN_H - (y + 0.5f);
        v.spot_sx = v.spot_sy = 0;
        if (i < 16) {
            // Centre on one axis, step the other around the nearest sample.
            const int scale[] = {2, 3, 4, 8, 2047, 8, 4, 3};
            const int size = 2047 / (scale[col] - i / 8);
            if (i % 2) {
                v.spot_y = SCREEN_H - (y + col / 8.f);
                v.spot_sy = size;
            } else {
                v.spot_x = x + col / 8.f;
                v.spot_sx = size;
            }
        } else if (i < 24) {
            // Unbounded axes, signed extremes, and nonzero terms on both axes.
            switch (col) {
                case 0: v.spot_x = -4096; v.spot_y = 4095.875f;
                        v.spot_sx = 65535; v.spot_sy = 4095; break;
                case 1: v.spot_y = -4096; v.spot_sy = 65535; break;
                case 2: v.spot_x = -4096; v.spot_sx = 4094; break;
                case 3: v.spot_y = -4096; v.spot_sy = 4094; break;
                case 4: v.spot_x -= 0.5f; v.spot_y += 0.5f;
                        v.spot_sx = v.spot_sy = 2047; break;
                case 5: v.spot_x -= 0.25f; v.spot_y -= 0.125f;
                        v.spot_sx = 682; v.spot_sy = 341; break;
                case 6: v.spot_x += 0.375f; v.spot_y += 0.375f;
                        v.spot_sx = 1023; v.spot_sy = 2047; break;
                case 7: v.spot_x = 4095.875f; v.spot_sx = 2047; break;
            }
        } else {
            // Raw sizes either side of every transition in the capped scale.
            const int edge[] = {272, 314, 372, 454, 584, 818, 1364, 4094};
            v.spot_x -= 0.125f;
            v.spot_sx = edge[col] + (i >= 32);
        }
        v.child = 0x100 + i * 0x10;
        if (i + 1 < spot_count) v.next = 0x800000u + (i + 1) * 0x40;
        write_viewport(r, i * 0x40, v);
    }
}

bool check_spot_grid(const RefRenderer& r, std::string& msg) {
    for (int i = 0; i < spot_count; ++i) {
        const int x = 20 + 30 * (i % 8), y = 24 + 48 * (i / 8);
        uint32_t c = r.get_resolved_pixel(x, SCREEN_H - 1 - y);
        const bool lit = i == 4 || (i >= 8 && i <= 17) || i == 20 || i == 22 || i >= 25;
        if (!c || (pr(c) > 0) != lit || pg(c) || pb(c)) {
            msg = "unexpected spotlight at sample " + std::to_string(i);
            return false;
        }
    }
    return true;
}

// --- Scene 7: fog_layers ---
void build_fog_layers(RefRenderer& r) {
    PolyCfg near_q;
    near_q.is_quad = true; near_q.r = 255; near_q.g = 0; near_q.b = 0;
    near_q.v[0] = { -2.0f, -1.0f, -3.0f, 0,0,127, 0,0,0 };
    near_q.v[1] = { -0.2f, -1.0f, -3.0f, 0,0,127, 0,0,0 };
    near_q.v[2] = { -0.2f,  1.0f, -3.0f, 0,0,127, 0,0,0 };
    near_q.v[3] = { -2.0f,  1.0f, -3.0f, 0,0,127, 0,0,0 };
    write_poly(r, 0x100, near_q);
    PolyCfg far_q = near_q;
    far_q.v[0] = { 0.4f, -2.0f, -10.0f, 0,0,127, 0,0,0 };
    far_q.v[1] = { 4.4f, -2.0f, -10.0f, 0,0,127, 0,0,0 };
    far_q.v[2] = { 4.4f,  2.0f, -10.0f, 0,0,127, 0,0,0 };
    far_q.v[3] = { 0.4f,  2.0f, -10.0f, 0,0,127, 0,0,0 };
    write_poly(r, 0x200, far_q);
    write_cull_node(r, 0x100, 0x01000100u, 0x120);
    write_cull_node(r, 0x120, 0x01000200u);
    VpCfg vp;
    vp.fog_r = 0.0f; vp.fog_g = 0.5f; vp.fog_b = 1.0f;
    vp.fog_density = 0.1f; vp.fog_start = 0.0f; vp.scroll_fog = 1.0f;
    setup_basic_vp(r, vp, 0x100);
}
bool check_fog_layers(const RefRenderer& r, std::string& msg) {
    uint32_t bg = r.get_resolved_pixel(20, 20);
    uint32_t nr = r.get_resolved_pixel(170, 192);
    uint32_t fr = r.get_resolved_pixel(350, 192);
    if (pb(bg) < 200) { msg = "scroll fog background missing"; return false; }
    if (pb(fr) <= pb(nr) + 80) { msg = "far quad not fogged more than near quad"; return false; }
    return true;
}

// Two checkerboard layers, a discarded strip, a specular strip
// whose alpha rises above 1 and an opaque strip in one model.
// Alternate across triangle boundaries to cover the preview walk.
void build_alpha_layers(RefRenderer& r) {
    std::vector<uint16_t> white(32 * 32, 0x7fff), packet;
    swizzle_16bit_level(packet, white.data(), 32, 32);
    upload_via_vrom(r, 0x1000, encode_tex_hdr(0, 0, 0, 0, 0, 1, true, false, false), packet);
    uint32_t addr = 0x100;
    for (int i = 0; i < 5; ++i) {
        PolyCfg p;
        p.is_quad = true;
        p.last = i == 4;
        p.poly_alpha_en = i != 4;
        // 1 encodes 7/255, below the cutoff but nonzero at decode.
        p.alpha_32 = i == 2 ? 1 : 16;
        p.trans_layer = i == 1;
        p.textured = i == 0;
        p.tex_np_raw = 0x8000;
        p.light_en = p.smooth = p.spec_en = i == 3;
        p.spec_val = 63;
        float x = float(16 + i * 48 - 128) / 16;
        p.v[0] = {x,        -4, -8, 0, 0, 127, 0,  0,  0};
        p.v[1] = {x + 2.5f, -4, -8, 0, 0, 127, 0, 32,  0};
        p.v[2] = {x + 2.5f,  4, -8, 0, 0, 127, 0, 32, 32};
        p.v[3] = {x,         4, -8, 0, 0, 127, 0,  0, 32};
        addr = write_poly(r, addr, p);
    }
    write_cull_node(r, 0x100, 0x01000100u);
    VpCfg vp;
    vp.w = vp.h = 256;
    vp.y = SCREEN_H - vp.h;
    vp.b = -1;
    vp.t = 1;
    vp.sun_z = 1;
    setup_basic_vp(r, vp, 0x100);
}

bool check_alpha_layers(const RefRenderer& r, std::string& msg) {
    for (int i = 0; i < 5; ++i) {
        for (int y = 64; y < 192; ++y) {
            for (int x = 16 + i * 48; x < 56 + i * 48; ++x) {
                const int addr = y * SCREEN_W + x;
                const bool marked = i < 2 && ((x + y) & 1) == i;
                const bool opaque = i >= 3;
                if (bool(r.raw_mark[addr]) != marked ||
                    (r.depth_buf[addr] != 0) != (marked || opaque) ||
                    (opaque && (r.raw_rgba[addr] & 255) != 255)) {
                    msg = "unexpected coverage on strip " + std::to_string(i);
                    return false;
                }
            }
        }
    }
    return true;
}

// --- Scene 8: trans_check ---
void build_trans_check(RefRenderer& r) {
    // Opaque blue background quad
    PolyCfg bg;
    bg.is_quad = true; bg.r = 0; bg.g = 0; bg.b = 255;
    bg.v[0] = { -3.0f, -2.0f, -6.0f, 0,0,127, 0,0,0 };
    bg.v[1] = {  3.0f, -2.0f, -6.0f, 0,0,127, 0,0,0 };
    bg.v[2] = {  3.0f,  2.0f, -6.0f, 0,0,127, 0,0,0 };
    bg.v[3] = { -3.0f,  2.0f, -6.0f, 0,0,127, 0,0,0 };
    write_poly(r, 0x100, bg);
    // Translucent red quad (alpha = 16/32 = 0.5) on layer 0
    PolyCfg tr;
    tr.is_quad = true; tr.poly_alpha_en = true; tr.alpha_32 = 16; tr.trans_layer = false;
    tr.r = 255; tr.g = 0; tr.b = 0;
    tr.v[0] = { -1.5f, -1.2f, -4.0f, 0,0,127, 0,0,0 };
    tr.v[1] = {  1.5f, -1.2f, -4.0f, 0,0,127, 0,0,0 };
    tr.v[2] = {  1.5f,  1.2f, -4.0f, 0,0,127, 0,0,0 };
    tr.v[3] = { -1.5f,  1.2f, -4.0f, 0,0,127, 0,0,0 };
    write_poly(r, 0x200, tr);
    write_cull_node(r, 0x100, 0x01000100u, 0x120);
    write_cull_node(r, 0x120, 0x01000200u);
    VpCfg vp;
    setup_basic_vp(r, vp, 0x100);
}
bool check_trans_check(const RefRenderer& r, std::string& msg) {
    uint32_t c0 = r.get_resolved_pixel(248, 192);
    uint32_t c1 = r.get_resolved_pixel(249, 192);
    // Resolved pixel over 50% red + opaque blue must blend smoothly to purple.
    if (pr(c0) < 100 || pb(c0) < 100 || pr(c1) < 100 || pb(c1) < 100) {
        msg = "checkerboard translucency did not resolve to blend"; return false;
    }
    return true;
}

// --- Scene 9: priority_los ---
void build_priority_los(RefRenderer& r) {
    // Priority 0: solid quad at z=-5 covering center, LOS at (248, 192) -> hits geometry (bit 0 = 0)
    PolyCfg p0;
    p0.is_quad = true; p0.r = 0; p0.g = 200; p0.b = 0;
    p0.v[0] = { -1.5f, -1.5f, -5.0f, 0,0,127, 0,0,0 };
    p0.v[1] = {  1.5f, -1.5f, -5.0f, 0,0,127, 0,0,0 };
    p0.v[2] = {  1.5f,  1.5f, -5.0f, 0,0,127, 0,0,0 };
    p0.v[3] = { -1.5f,  1.5f, -5.0f, 0,0,127, 0,0,0 };
    write_poly(r, 0x100, p0);
    // Priority 1: high-priority overlay red quad in corner, LOS aimed at empty sky (10, 10) -> bit 0 = 1
    PolyCfg p1;
    p1.is_quad = true; p1.high_pri = true; p1.r = 255; p1.g = 255; p1.b = 0;
    p1.v[0] = { -0.5f, -0.5f, -20.0f, 0,0,127, 0,0,0 };
    p1.v[1] = {  0.5f, -0.5f, -20.0f, 0,0,127, 0,0,0 };
    p1.v[2] = {  0.5f,  0.5f, -20.0f, 0,0,127, 0,0,0 };
    p1.v[3] = { -0.5f,  0.5f, -20.0f, 0,0,127, 0,0,0 };
    write_poly(r, 0x200, p1);
    write_cull_node(r, 0x100, 0x01000100u);
    write_cull_node(r, 0x120, 0x01000200u);

    write_base_matrix(r, 0x1000, 0);
    VpCfg vp0; vp0.pri = 0; vp0.los_x = 248; vp0.los_y = 192; vp0.child = 0x100; vp0.next = 0x800040u;
    VpCfg vp1; vp1.pri = 1; vp1.los_x = 10;  vp1.los_y = 10;  vp1.child = 0x120; vp1.next = 0x01000000u;
    write_viewport(r, 0x00, vp0);
    write_viewport(r, 0x40, vp1);
}
bool check_priority_los(const RefRenderer& r, std::string& msg) {
    uint32_t los0 = f32_to_bits(r.los_val[0]);
    uint32_t los1 = f32_to_bits(r.los_val[1]);
    if ((los0 & 1u) != 0) { msg = "LOS0 expected geometry hit (bit0=0)"; return false; }
    float inv_z = r.los_val[0];
    if (std::fabs(inv_z - 0.2f) > 0.01f) { msg = "LOS0 expected depth ~1/5.0 = 0.2"; return false; }
    if ((los1 & 1u) != 1) { msg = "LOS1 expected sky miss (bit0=1)"; return false; }
    uint32_t c = r.get_resolved_pixel(248, 192);
    if (pr(c) < 240 || pg(c) < 240 || pb(c) > 10) { msg = "high-priority overlay did not draw over pri 0"; return false; }
    return true;
}

// --- Scene 10: perf_bench (1,000 textured lit triangles) ---
void build_perf_bench(RefRenderer& r) {
    std::vector<uint16_t> t16(32 * 32);
    for (int y = 0; y < 32; y++)
        for (int x = 0; x < 32; x++)
            t16[y * 32 + x] = uint16_t(((x & 31) << 10) | ((y & 31) << 5) | (((x ^ y) & 31)));
    std::vector<uint16_t> pkt;
    swizzle_16bit_level(pkt, t16.data(), 32, 32);
    upload_via_vrom(r, 0x1000, encode_tex_hdr(0, 0, 0, 0, 0, 1, true, false, false), pkt);

    uint32_t paddr = 0x100;
    for (int i = 0; i < 1000; i++) {
        int gx = i % 25;
        int gy = (i / 25) % 20;
        int gz = i / 500;
        float x0 = -3.6f + gx * 0.28f;
        float y0 = -2.6f + gy * 0.25f;
        float z0 = -4.5f - gz * 0.8f;
        PolyCfg p;
        p.textured = true; p.light_en = true; p.last = (i == 999);
        p.v[0] = { x0,         y0,         z0, 0,0,127, 0, 0,  0 };
        p.v[1] = { x0 + 0.35f, y0,         z0, 0,0,127, 0, 32, 0 };
        p.v[2] = { x0 + 0.17f, y0 + 0.32f, z0, 0,0,127, 0, 16, 32 };
        paddr = write_poly(r, paddr, p);
    }
    write_cull_node(r, 0x100, 0x01000100u);
    VpCfg vp; vp.sun_x = 0.3f; vp.sun_y = 0.4f; vp.sun_z = 0.86f; vp.sun_int = 0.8f; vp.amb_int = 0.2f;
    // A nonzero red light centred between samples with inverse
    // radius 2047 cannot affect a pixel. Keep the same colour and
    // frame-time gates with the viewport light switched on.
    vp.spot_col = 4;
    vp.spot_sx = vp.spot_sy = 0;
    vp.spot_start = 1; vp.spot_extent = 16;
    setup_basic_vp(r, vp, 0x100);
}
bool check_perf_bench(const RefRenderer& r, std::string& msg) {
    if (r.stats.tris_submitted != 1000) { msg = "expected 1000 submitted tris"; return false; }
    if (r.stats.pixels_shaded < 50000) { msg = "expected substantial pixel coverage"; return false; }
    return true;
}

// --- Scene 11: frustum_clip (huge close-to-camera quad straddling near + all 4 side planes) ---
void build_frustum_clip(RefRenderer& r) {
    // Huge sloped quad extending far outside the frustum on all sides and behind the near plane.
    // Without 5-plane clipping, corners project past +/-50,000 px and overflow r3d_raster.
    // Upload full mip chain so trilinear filtering never blends with zeroed tex_ram.
    std::vector<uint16_t> t16(32 * 32), l1(16 * 16), l2(8 * 8);
    for (int y = 0; y < 32; y++)
        for (int x = 0; x < 32; x++)
            t16[y * 32 + x] = (((x >> 3) ^ (y >> 3)) & 1) ? 0x03E0 : 0x7FFF; // green / white
    for (int y = 0; y < 16; y++)
        for (int x = 0; x < 16; x++)
            l1[y * 16 + x] = (((x >> 2) ^ (y >> 2)) & 1) ? 0x03E0 : 0x7FFF;
    for (int y = 0; y < 8; y++)
        for (int x = 0; x < 8; x++)
            l2[y * 8 + x] = (((x >> 1) ^ (y >> 1)) & 1) ? 0x03E0 : 0x7FFF;
    std::vector<uint16_t> pkt;
    swizzle_16bit_level(pkt, t16.data(), 32, 32);
    swizzle_16bit_level(pkt, l1.data(), 16, 16);
    swizzle_16bit_level(pkt, l2.data(), 8, 8);
    upload_via_vrom(r, 0x1000, encode_tex_hdr(0, 0, 0, 0, 0, 0, true, false, false), pkt);

    // Keep tex_np realistic (lod <= 0 over the visible frustum) so mip 0 is sampled cleanly.
    PolyCfg q;
    q.is_quad = true; q.textured = true; q.double_sided = true; q.tex_fmt = 0;
    q.tex_x = 0; q.tex_y = 0; q.tex_np_raw = 0x40000;
    q.v[0] = { -60.0f, -40.0f,   2.0f, 0, 0, 127, 0,  0,  0 };
    q.v[1] = {  60.0f, -40.0f,   2.0f, 0, 0, 127, 0, 32,  0 };
    q.v[2] = {  60.0f,  40.0f, -12.0f, 0, 0, 127, 0, 32, 32 };
    q.v[3] = { -60.0f,  40.0f, -12.0f, 0, 0, 127, 0,  0, 32 };
    write_poly(r, 0x100, q);

    write_cull_node(r, 0x100, 0x01000100u, 0x01000000u, false, 0, 0, 0, 0, 0x7F, 200.0f, 200.0f);
    VpCfg vp;
    setup_basic_vp(r, vp, 0x100);
}
bool check_frustum_clip(const RefRenderer& r, std::string& msg) {
    uint32_t c = r.get_resolved_pixel(248, 192);
    uint32_t tl = r.get_resolved_pixel(10, 10);
    uint32_t tr = r.get_resolved_pixel(485, 10);
    if (pg(c) < 120 || pg(tl) < 120 || pg(tr) < 120) {
        msg = "huge clipped quad missing center or top corners"; return false;
    }
    if (r.stats.tris_clipped == 0) {
        msg = "expected tris_clipped > 0"; return false;
    }
    return true;
}

// Two viewports in one pass. Geometry reaches the second viewport while
// the first quad is still drawing and its second triangle is queued.
void queued_viewports(RefRenderer& r, int extra) {
    write_base_matrix(r, 0x1000, 0);
    for (int side = 0; side < 2; ++side) {
        PolyCfg p;
        p.is_quad = true;
        p.r = side ? 0 : 240;
        p.g = side ? 240 : 0;
        p.b = 0;
        p.v[0] = { -3, -3, -5, 0,0,127, 0,0,0 };
        p.v[1] = {  3, -3, -5, 0,0,127, 0,0,0 };
        p.v[2] = {  3,  3, -5, 0,0,127, 0,0,0 };
        p.v[3] = { -3,  3, -5, 0,0,127, 0,0,0 };
        const uint32_t addr = 0x100 + side * 0x10000;
        const int small = side ? 0 : extra;
        p.last = !small;
        uint32_t tail = write_poly(r, addr, p);

        // A long run of tiny triangles behind the first surface
        // lets geometry catch the rasterizer. The second viewport
        // must still start at its exact marker in the overflow.
        p.is_quad = false;
        p.r = 0;
        p.b = 255;
        for (int i = 0; i < small; ++i) {
            float x = ((i % 40) - 20) / 16.0f;
            float y = ((i / 40) - 16) / 16.0f;
            p.v[0] = { x, y, -6 };
            p.v[1] = { x + 0.03125f, y, -6 };
            p.v[2] = { x, y + 0.03125f, -6 };
            p.last = i == small - 1;
            tail = write_poly(r, tail, p);
        }

        VpCfg vp;
        vp.w = SCREEN_W / 2;
        vp.x = side * vp.w;
        vp.child = 0x100 + side * 0x20;
        if (!side) vp.next = 0x800040u;
        write_cull_node(r, vp.child, 0x01000000u | addr);
        write_viewport(r, side * 0x40, vp);
    }
}
void build_viewport_queue(RefRenderer& r) { queued_viewports(r, 0); }
void build_viewport_spill(RefRenderer& r) { queued_viewports(r, 1400); }
bool check_viewport_queue(const RefRenderer& r, std::string& msg) {
    for (int dx : {-30, 30}) {
        const auto left = r.get_resolved_pixel(SCREEN_W / 4 + dx, SCREEN_H / 2);
        const auto right = r.get_resolved_pixel(3 * SCREEN_W / 4 + dx, SCREEN_H / 2);
        if (pr(left) < 225 || pg(left) > 10 || pg(right) < 225 || pr(right) > 10) {
            msg = "quad missing or wrong viewport";
            return false;
        }
    }
    return true;
}

} // namespace

std::vector<SceneDesc> get_all_scenes() {
    return {
        { "flat_tri",      false, false, build_flat_tri,      check_flat_tri },
        { "gouraud_quad",  false, false, build_gouraud_quad,  check_gouraud_quad },
        { "matrix_paths",  false, false, build_matrix_paths,  check_matrix_paths },
        { "matrix_paths15", false, false, build_matrix_paths,  check_matrix_paths, true },
        { "matrix_env", false, false, build_matrix_env, check_matrix_paths },
        { "lod_ranges", false, false, build_lod_ranges, check_lod_ranges },
        { "lod_ranges15", false, false, build_lod_ranges, check_lod_ranges, true },
        { "viewport_order", false, false, build_viewport_order, check_viewport_order },
        { "viewport_state", false, false, build_viewport_state, check_viewport_state },
        { "cull_tree",     false, false, build_cull_tree,     check_cull_tree },
        { "tex_formats",   false, false, build_tex_formats,   check_tex_formats },
        { "mip_micro",     false, false, build_mip_micro,     check_mip_micro },
        { "alpha_boundary", false, false, build_alpha_boundary, check_alpha_boundary },
        { "specular_gain", false, false, build_specular_gain, check_specular_gain },
        { "lighting_spec", false, false, build_lighting_spec, check_lighting_spec },
        { "spot_grid", false, false, build_spot_grid, check_spot_grid },
        { "fog_layers",    false, false, build_fog_layers,    check_fog_layers },
        { "alpha_layers",  false, false, build_alpha_layers, check_alpha_layers },
        { "trans_check",   false, false, build_trans_check,   check_trans_check },
        { "priority_los",  false, false, build_priority_los,  check_priority_los },
        { "perf_bench",    false, false, build_perf_bench,    check_perf_bench },
        { "vertex_strip",  false, false, build_vertex_strip,  check_vertex_strip },
        { "frustum_clip",  false, false, build_frustum_clip,  check_frustum_clip },
        { "viewport_spill", false, false, build_viewport_spill, check_viewport_queue },
        { "viewport_queue", false, false, build_viewport_queue, check_viewport_queue },
        { "viewport_edges", false, false, build_viewport_edges, check_viewport_edges },
        { "sample_grid", false, false, build_sample_grid, check_sample_grid },
        { "signed_fog", false, false, build_signed_fog, check_signed_fog<false> },
        { "signed_fog15", false, false, build_signed_fog, check_signed_fog<false>, true },
        { "clamped_fog", true, false, build_signed_fog, check_signed_fog<true> },
        { "depth_pairs", false, false, build_depth_pairs, check_depth_pairs },
        { "depth_tie", false, false, build_depth_tie, check_depth_tie },
        { "depth_windows", false, false, build_depth_windows, check_depth_windows },
        { "edge_units", false, false, build_edge_units, check_edge_units },
        { "span_grid", false, false, build_span_grid, check_span_grid },
        { "vrom_alias",    false, false, build_vrom_tri<0x800100>, check_flat_tri },
        { "vrom_header",   false, false, build_vrom_tri<0x7FFFFD>, check_flat_tri },
        { "vrom_vertex",   false, false, build_vrom_tri<0x7FFFF8>, check_flat_tri },
        { "vrom_end",      false, false, build_vrom_tri<0xFFFFF8>, check_vrom_end },
    };
}

} // namespace r3d_ref
