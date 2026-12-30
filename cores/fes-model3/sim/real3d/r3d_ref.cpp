// SPDX-License-Identifier: GPL-3.0-or-later
// Clean-room Sega Model 3 Step 1.0 Real3D golden software reference model.
#include "r3d_ref.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <limits>

namespace r3d_ref {

namespace {

inline float byte_to_float_s8(int8_t b) {
    return (2.0f * float(b) + 1.0f) * (1.0f / 255.0f);
}

inline float clamp01(float v) {
    return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v);
}

inline float clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

inline float dot3(const float a[3], const float b[3]) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

inline int floor_to_int(float x) {
    return int(std::floor(x));
}

inline float fracf(float x) {
    return x - std::floor(x);
}

static constexpr int MIP_X_BASE[12] = { 0, 1024, 1536, 1792, 1920, 1984, 2016, 2032, 2040, 2044, 2046, 2047 };
static constexpr int MIP_Y_BASE[11] = { 0, 512, 768, 896, 960, 992, 1008, 1016, 1020, 1022, 1023 };
static constexpr int MIP_DIV[11]    = { 1, 2, 4, 8, 16, 32, 64, 128, 256, 512, 1024 };

static constexpr unsigned DECODE_8X8[64] = {
     1,  0,  5,  4,  9,  8, 13, 12,
     3,  2,  7,  6, 11, 10, 15, 14,
    17, 16, 21, 20, 25, 24, 29, 28,
    19, 18, 23, 22, 27, 26, 31, 30,
    33, 32, 37, 36, 41, 40, 45, 44,
    35, 34, 39, 38, 43, 42, 47, 46,
    49, 48, 53, 52, 57, 56, 61, 60,
    51, 50, 55, 54, 59, 58, 63, 62
};

static constexpr unsigned DECODE_8X4[32] = {
     1,  0,  5,  4,
     3,  2,  7,  6,
     9,  8, 13, 12,
    11, 10, 15, 14,
    17, 16, 21, 20,
    19, 18, 23, 22,
    25, 24, 29, 28,
    27, 26, 31, 30
};

static constexpr unsigned DECODE_8X2[16] = {
     1,  0,
     3,  2,
     5,  4,
     7,  6,
     9,  8,
    11, 10,
    13, 12,
    15, 14
};

struct Color4 {
    float r = 0, g = 0, b = 0, a = 0;
};

static Color4 extract_colour(int type, uint16_t value) {
    Color4 c;
    switch (type) {
    case 0: // T1RGB5
        c.r = float((value >> 10) & 0x1Fu) * (1.0f / 31.0f);
        c.g = float((value >> 5)  & 0x1Fu) * (1.0f / 31.0f);
        c.b = float((value)       & 0x1Fu) * (1.0f / 31.0f);
        c.a = 1.0f - float((value >> 15) & 0x1u);
        break;
    case 1: { // A4L4 low byte
        float l = float(value & 0xFu) * (1.0f / 15.0f);
        c.r = c.g = c.b = l;
        c.a = float((value >> 4) & 0xFu) * (1.0f / 15.0f);
        break;
    }
    case 2: {
        float l = float((value >> 4) & 0xFu) * (1.0f / 15.0f);
        c.r = c.g = c.b = l;
        c.a = float(value & 0xFu) * (1.0f / 15.0f);
        break;
    }
    case 3: {
        float l = float((value >> 8) & 0xFu) * (1.0f / 15.0f);
        c.r = c.g = c.b = l;
        c.a = float((value >> 12) & 0xFu) * (1.0f / 15.0f);
        break;
    }
    case 4: {
        float l = float((value >> 12) & 0xFu) * (1.0f / 15.0f);
        c.r = c.g = c.b = l;
        c.a = float((value >> 8) & 0xFu) * (1.0f / 15.0f);
        break;
    }
    case 5: {
        float v = float(value & 0xFFu) * (1.0f / 255.0f);
        c.r = c.g = c.b = v;
        c.a = (v == 1.0f) ? 0.0f : 1.0f;
        break;
    }
    case 6: {
        float v = float((value >> 8) & 0xFFu) * (1.0f / 255.0f);
        c.r = c.g = c.b = v;
        c.a = (v == 1.0f) ? 0.0f : 1.0f;
        break;
    }
    case 7: // RGBA4
        c.r = float((value >> 12) & 0xFu) * (1.0f / 15.0f);
        c.g = float((value >> 8)  & 0xFu) * (1.0f / 15.0f);
        c.b = float((value >> 4)  & 0xFu) * (1.0f / 15.0f);
        c.a = float((value >> 0)  & 0xFu) * (1.0f / 15.0f);
        break;
    case 8: {
        float v = float(value & 0xFu) * (1.0f / 15.0f);
        c.r = c.g = c.b = v;
        c.a = (v == 1.0f) ? 0.0f : 1.0f;
        break;
    }
    case 9: {
        float v = float((value >> 4) & 0xFu) * (1.0f / 15.0f);
        c.r = c.g = c.b = v;
        c.a = (v == 1.0f) ? 0.0f : 1.0f;
        break;
    }
    case 10: {
        float v = float((value >> 8) & 0xFu) * (1.0f / 15.0f);
        c.r = c.g = c.b = v;
        c.a = (v == 1.0f) ? 0.0f : 1.0f;
        break;
    }
    case 11: {
        float v = float((value >> 12) & 0xFu) * (1.0f / 15.0f);
        c.r = c.g = c.b = v;
        c.a = (v == 1.0f) ? 0.0f : 1.0f;
        break;
    }
    default:
        break;
    }
    return c;
}

static int get_tex_format(int orig_fmt, bool contour) {
    if (!contour) return orig_fmt;
    if (orig_fmt >= 1 && orig_fmt <= 4) return orig_fmt + 7;
    return orig_fmt;
}

static void micro_tex_pos(int id, int& ox, int& oy) {
    static constexpr int XS[8] = { 0, 0, 128, 128, 0, 0, 128, 128 };
    static constexpr int YS[8] = { 0, 128, 0, 128, 256, 384, 256, 384 };
    ox = XS[id & 7];
    oy = YS[id & 7];
}

static float linear_tex_locs(int wrap_mode, float size, float u, int& i0, int& i1) {
    float f = 0.0f;
    float s = u;
    if (wrap_mode == 0) { // repeat
        float tc = s * size - 0.5f;
        float fl = std::floor(tc);
        f = tc - fl;
        int sz = int(size);
        i0 = ((int(fl) % sz) + sz) % sz;
        i1 = (i0 + 1) % sz;
    } else if (wrap_mode == 1) { // repeatClamp
        s = fracf(s);
        float tc = s * size - 0.5f;
        float fl = std::floor(tc);
        f = tc - fl;
        int sz = int(size);
        i0 = std::clamp(int(fl), 0, sz - 1);
        i1 = std::clamp(int(fl) + 1, 0, sz - 1);
    } else { // mirror / mirrorClamp
        float odd = std::floor(s - 2.0f * std::floor(s * 0.5f));
        s = (odd > 0.0f) ? (1.0f - fracf(s)) : fracf(s);
        float tc = s * size - 0.5f;
        float fl = std::floor(tc);
        f = tc - fl;
        int sz = int(size);
        i0 = std::clamp(int(fl), 0, sz - 1);
        i1 = std::clamp(int(fl) + 1, 0, sz - 1);
    }
    return f;
}

static Color4 mix_col(const Color4& a, const Color4& b, float t) {
    float it = 1.0f - t;
    return {
        a.r * it + b.r * t,
        a.g * it + b.g * t,
        a.b * it + b.b * t,
        a.a * it + b.a * t
    };
}

static Color4 over_col(const Color4& f, const Color4& b) {
    float a = f.a + b.a * (1.0f - f.a);
    if (a <= 0.0f) return {0, 0, 0, 0};
    return {
        (f.r * f.a + b.r * b.a * (1.0f - f.a)) / a,
        (f.g * f.a + b.g * b.a * (1.0f - f.a)) / a,
        (f.b * f.a + b.b * b.a * (1.0f - f.a)) / a,
        a
    };
}

static inline Color4 unpack_rgba_f(uint32_t p) {
    return {
        float((p >> 24) & 0xFF) * (1.0f / 255.0f),
        float((p >> 16) & 0xFF) * (1.0f / 255.0f),
        float((p >> 8)  & 0xFF) * (1.0f / 255.0f),
        float((p)       & 0xFF) * (1.0f / 255.0f)
    };
}

static inline uint32_t pack_rgba_f(const Color4& c) {
    auto u8 = [](float x) -> uint8_t {
        int v = int(std::lround(clamp01(x) * 255.0f));
        return uint8_t(std::clamp(v, 0, 255));
    };
    return (uint32_t(u8(c.r)) << 24) |
           (uint32_t(u8(c.g)) << 16) |
           (uint32_t(u8(c.b)) << 8)  |
           uint32_t(u8(c.a));
}

static inline int shared_vert_count(uint32_t mask) {
    static constexpr int CNT[16] = { 0,1,1,2, 1,2,2,3, 1,2,2,3, 2,3,3,4 };
    return CNT[mask & 0xF];
}

static inline void mul_mat4_vec4(const Mat4& m, const float v[4], float out[4]) {
    for (int r = 0; r < 4; r++) {
        out[r] = m.m[0 + r] * v[0] + m.m[4 + r] * v[1] + m.m[8 + r] * v[2] + m.m[12 + r] * v[3];
    }
}

static inline void mul_mat3_vec3(const Mat4& m, const float v[3], float out[3]) {
    for (int r = 0; r < 3; r++) {
        out[r] = m.m[0 + r] * v[0] + m.m[4 + r] * v[1] + m.m[8 + r] * v[2];
    }
}

} // namespace

uint32_t f32_to_bits(float f) {
    uint32_t b;
    std::memcpy(&b, &f, 4);
    return b;
}

float bits_to_f32(uint32_t b) {
    float f;
    std::memcpy(&f, &b, 4);
    return f;
}

float pf32_to_f32(uint32_t a1) {
    uint32_t exp = (a1 & 0x7E000000u) >> 25;
    if (exp <= 31) exp += 127;
    else           exp += 127 - 64;
    uint32_t mant = (a1 & 0x01FFFFFFu) >> 2;
    return bits_to_f32((a1 & 0x80000000u) | (exp << 23) | mant);
}

float pf16_to_f32(uint16_t pf) {
    return pf32_to_f32(uint32_t(pf) << 15);
}

Mat4 Mat4::identity() {
    Mat4 r{};
    r.m[0] = r.m[5] = r.m[10] = r.m[15] = 1.0f;
    return r;
}

Mat4 Mat4::mul(const Mat4& a, const Mat4& b) {
    Mat4 r{};
    for (int col = 0; col < 4; col++) {
        for (int row = 0; row < 4; row++) {
            float sum = 0.0f;
            for (int k = 0; k < 4; k++) {
                sum += a.m[k * 4 + row] * b.m[col * 4 + k];
            }
            r.m[col * 4 + row] = sum;
        }
    }
    return r;
}

Mat4 Mat4::frustum_rz(float l, float r, float b, float t, float near_val) {
    Mat4 m{};
    m.m[0]  = 2.0f / (r - l);
    m.m[5]  = 2.0f / (t - b);
    m.m[8]  = (r + l) / (r - l);
    m.m[9]  = (t + b) / (t - b);
    m.m[11] = -1.0f;
    m.m[14] = near_val;
    return m;
}

RefRenderer::RefRenderer() {
    cull_lo.assign(CULL_LO_WORDS, 0);
    cull_hi.assign(CULL_HI_WORDS, 0);
    poly_ram.assign(POLY_RAM_WORDS, 0);
    vrom.assign(VROM_WORDS, 0);
    tex_ram.assign(TEX_RAM_TEXELS, 0);
    raw_rgba.assign(SCREEN_W * SCREEN_H, 0);
    raw_mark.assign(SCREEN_W * SCREEN_H, 0);
    depth_buf.assign(SCREEN_W * SCREEN_H, 0.0f);
    stencil_buf.assign(SCREEN_W * SCREEN_H, 0);
    resolved_rgba.assign(SCREEN_W * SCREEN_H, 0);
}

void RefRenderer::reset_memory() {
    std::fill(cull_lo.begin(), cull_lo.end(), 0u);
    std::fill(cull_hi.begin(), cull_hi.end(), 0u);
    std::fill(poly_ram.begin(), poly_ram.end(), 0u);
    std::fill(vrom.begin(), vrom.end(), 0u);
    std::fill(tex_ram.begin(), tex_ram.end(), uint16_t(0));
    std::fill(raw_rgba.begin(), raw_rgba.end(), 0u);
    std::fill(raw_mark.begin(), raw_mark.end(), uint8_t(0));
    std::fill(depth_buf.begin(), depth_buf.end(), 0.0f);
    std::fill(stencil_buf.begin(), stencil_buf.end(), uint8_t(0));
    std::fill(resolved_rgba.begin(), resolved_rgba.end(), 0u);
    los_val.fill(0.0f);
    stats = RefStats{};
}

void RefRenderer::store_texture(int level, int x_pos, int y_pos, int width, int height,
                                const uint16_t* data, size_t max_u16, size_t& consumed,
                                bool sixteen_bit, bool write_lsb, bool write_msb) {
    (void)level;
    const uint32_t tile_x = std::min(8u, uint32_t(width));
    const uint32_t tile_y = std::min(8u, uint32_t(height));
    const unsigned* decode = (tile_x == 8) ? DECODE_8X8 : (tile_x == 4) ? DECODE_8X4 : (tile_x == 2) ? DECODE_8X2 : nullptr;
    consumed = 0;

    if (sixteen_bit) {
        for (uint32_t y = uint32_t(y_pos); y < uint32_t(y_pos + height); y += tile_y) {
            for (uint32_t x = uint32_t(x_pos); x < uint32_t(x_pos + width); x += tile_x) {
                for (uint32_t yy = 0; yy < tile_y; yy++) {
                    for (uint32_t xx = 0; xx < tile_x; xx++) {
                        uint32_t dst = ((y + yy) % (TEX_PAGES * TEX_SHEET_H)) * TEX_SHEET_W + ((x + xx) % TEX_SHEET_W);
                        size_t sidx = decode ? decode[yy * tile_x + xx] : 0;
                        if (consumed + sidx < max_u16) {
                            tex_ram[dst] = data[sidx];
                        }
                    }
                }
                size_t step = size_t(tile_x) * tile_y;
                if (consumed + step > max_u16) return;
                data += step;
                consumed += step;
            }
        }
    } else {
        const uint8_t byte_sel = uint8_t(write_lsb) | uint8_t(write_msb << 1);
        static constexpr uint16_t BYTE_MASK[4] = { 0xFFFF, 0xFF00, 0x00FF, 0x0000 };
        const size_t step = std::max<size_t>(1, (size_t(tile_x) * tile_y) / 2);
        for (uint32_t y = uint32_t(y_pos); y < uint32_t(y_pos + height); y += tile_y) {
            for (uint32_t x = uint32_t(x_pos); x < uint32_t(x_pos + width); x += tile_x) {
                for (uint32_t yy = 0; yy < tile_y; yy++) {
                    for (uint32_t xx = 0; xx < tile_x; xx++) {
                        if (!write_lsb && !write_msb) continue;
                        uint32_t dst = ((y + yy) % (TEX_PAGES * TEX_SHEET_H)) * TEX_SHEET_W + ((x + xx) % TEX_SHEET_W);
                        tex_ram[dst] &= BYTE_MASK[byte_sel];
                        const uint8_t shift = uint8_t(8 * ((xx & 1) ^ 1));
                        const uint32_t idx = (yy ^ 1u) * tile_x + (xx ^ 1u) - (tile_x & 1u);
                        const size_t sidx = decode ? (decode[idx] / 2) : 0;
                        if (consumed + sidx < max_u16) {
                            uint16_t b = (data[sidx] >> shift) & 0xFFu;
                            uint16_t dup = uint16_t(b | (b << 8));
                            dup &= uint16_t(BYTE_MASK[byte_sel] ^ 0xFFFFu);
                            tex_ram[dst] |= dup;
                        }
                    }
                }
                if (consumed + step > max_u16) return;
                data += step;
                consumed += step;
            }
        }
    }
}

void RefRenderer::upload_texture(uint32_t header, const uint16_t* data, size_t max_u16) {
    uint32_t x = 32u * (header & 0x3Fu);
    uint32_t y = 32u * ((header >> 7) & 0x1Fu);
    uint32_t page = (header >> 20) & 1u;
    uint32_t width = 32u << ((header >> 14) & 7u);
    uint32_t height = 32u << ((header >> 17) & 7u);
    uint32_t type = (header >> 24) & 0xFFu;
    bool sixteen_bit = (header >> 23) & 1u;
    bool write_msb = (header >> 22) & 1u;
    bool write_lsb = (header >> 21) & 1u;

    size_t consumed = 0;
    size_t pos = 0;
    if (type == 0x00 || type == 0x01) {
        store_texture(0, int(x), int(y + page * 1024), int(width), int(height),
                      data + pos, max_u16 - pos, consumed, sixteen_bit, write_lsb, write_msb);
        pos += consumed;
        if (type == 0x01) return;
    } else if (type == 0x02) {
        // Mipmaps only.
    } else {
        return; // 0x80 gamma table / unknown
    }

    for (int lvl = 1; lvl < 11 && width >= 4 && height >= 4 && pos < max_u16; lvl++) {
        int mx = MIP_X_BASE[lvl] + int(x / uint32_t(MIP_DIV[lvl]));
        int my = MIP_Y_BASE[lvl] + int(y / uint32_t(MIP_DIV[lvl]));
        width /= 2;
        height /= 2;
        store_texture(lvl, mx, my + int(page * 1024), int(width), int(height),
                      data + pos, max_u16 - pos, consumed, sixteen_bit, write_lsb, write_msb);
        pos += consumed;
    }
}

void RefRenderer::write_tex_port(uint32_t vrom_word_addr) {
    uint32_t addr = vrom_word_addr & 0x00FFFFFFu;
    if (addr >= VROM_WORDS) return;
    uint32_t len_hdr = vrom[addr];
    uint32_t num_words = (2u + len_hdr / 2u) / 4u;
    if (num_words < 2 || addr + num_words > VROM_WORDS) return;
    // Step 1.0 VROM texture packet:
    //   word 0 = length field, word 1 = texture header, word 2.. = little-endian 16-bit texels.
    std::vector<uint16_t> u16_buf;
    u16_buf.reserve(size_t(num_words - 2) * 2);
    for (uint32_t i = 2; i < num_words; i++) {
        uint32_t w = vrom[(addr + i) % VROM_WORDS];
        u16_buf.push_back(uint16_t(w & 0xFFFFu));
        u16_buf.push_back(uint16_t((w >> 16) & 0xFFFFu));
    }
    stats.bytes_tex_read += uint64_t(num_words) * 4;
    upload_texture(vrom[addr + 1], u16_buf.data(), u16_buf.size());
}

const uint32_t* RefRenderer::translate_cull(uint32_t addr) {
    addr &= 0x00FFFFFFu;
    if (addr >= 0x800000u && addr < 0x840000u) {
        return &cull_hi[addr & 0x3FFFFu];
    }
    if (addr < CULL_LO_WORDS) {
        return &cull_lo[addr];
    }
    return nullptr;
}

void RefRenderer::init_matrix_stack(uint32_t matrix_base, uint32_t env_idx) {
    Mat4 fix{};
    fix.m[2] = -1.0f;  // col 0 row 2
    fix.m[4] =  1.0f;  // col 1 row 0
    fix.m[9] = -1.0f;  // col 2 row 1
    fix.m[15] = 1.0f;
    cur_mat_ = fix;
    matrix_base_ = matrix_base;

    auto save_rot = [&]() {
        std::memcpy(coord_sys_rot_, cur_mat_.m, sizeof(coord_sys_rot_));
        coord_sys_rot_[12] = coord_sys_rot_[13] = coord_sys_rot_[14] = 0.0f;
        coord_sys_rot_[15] = 1.0f;
    };

    if (env_idx == 0) {
        mult_matrix(0);
        save_rot();
    } else {
        save_rot();
        mult_inverse_matrix(env_idx);
    }
}

void RefRenderer::mult_matrix(uint32_t matrix_offset) {
    const uint32_t* p = translate_cull(matrix_base_ + matrix_offset * 12u);
    if (!p) return;
    stats.bytes_geom_read += 48;
    float s[12];
    for (int i = 0; i < 12; i++) s[i] = bits_to_f32(p[i]);
    Mat4 b{};
    b.m[0] = s[3]; b.m[4] = s[4]; b.m[8]  = s[5];  b.m[12] = s[0];
    b.m[1] = s[6]; b.m[5] = s[7]; b.m[9]  = s[8];  b.m[13] = s[1];
    b.m[2] = s[9]; b.m[6] = s[10]; b.m[10] = s[11]; b.m[14] = s[2];
    b.m[15] = 1.0f;
    cur_mat_ = Mat4::mul(cur_mat_, b);
}

void RefRenderer::mult_inverse_matrix(uint32_t matrix_offset) {
    const uint32_t* p = translate_cull(matrix_base_ + matrix_offset * 12u);
    if (!p) return;
    stats.bytes_geom_read += 48;
    float s[12];
    for (int i = 0; i < 12; i++) s[i] = bits_to_f32(p[i]);
    Mat4 inv{};
    for (int r = 0; r < 3; r++) {
        for (int c = 0; c < 3; c++) {
            inv.m[c * 4 + r] = s[3 + c * 3 + r];
        }
        inv.m[12 + r] = -(s[3 + r] * s[0] + s[6 + r] * s[1] + s[9 + r] * s[2]);
    }
    inv.m[15] = 1.0f;
    cur_mat_ = Mat4::mul(cur_mat_, inv);
}

void RefRenderer::translate_matrix(float x, float y, float z) {
    Mat4 t = Mat4::identity();
    t.m[12] = x;
    t.m[13] = y;
    t.m[14] = z;
    cur_mat_ = Mat4::mul(cur_mat_, t);
}

void RefRenderer::reset_matrix() {
    Mat4 inv{};
    std::memcpy(inv.m, cur_mat_.m, sizeof(inv.m));
    std::swap(inv.m[1], inv.m[4]);
    std::swap(inv.m[2], inv.m[8]);
    std::swap(inv.m[6], inv.m[9]);
    inv.m[12] = inv.m[13] = inv.m[14] = 0.0f;
    inv.m[15] = 1.0f;
    for (int c = 0; c < 3; c++) {
        float* col = &inv.m[c * 4];
        float len = std::sqrt(col[0] * col[0] + col[1] * col[1] + col[2] * col[2]);
        if (len > 0.0f) {
            col[0] /= len;
            col[1] /= len;
            col[2] /= len;
        }
    }
    cur_mat_ = Mat4::mul(cur_mat_, inv);
    Mat4 rot{};
    std::memcpy(rot.m, coord_sys_rot_, sizeof(rot.m));
    cur_mat_ = Mat4::mul(cur_mat_, rot);
}

void RefRenderer::render_viewport(uint32_t addr, bool sun_clamp) {
    static constexpr float SPOT_COL[8][3] = {
        {0,0,0}, {0,0,1}, {0,1,0}, {0,1,1}, {1,0,0}, {1,0,1}, {1,1,0}, {1,1,1}
    };
    if ((addr & 0x00FFFFFFu) == 0) return;
    if (vps_.size() >= 64) return;
    const uint32_t* vn = translate_cull(addr);
    if (!vn) return;
    stats.bytes_geom_read += 0x26 * 4;
    stats.viewports++;

    bool disabled = (vn[0] & 0x20u) != 0;
    ViewportState vp;
    vp.priority = int((vn[0] >> 3) & 3u);
    float raw_x = float(vn[0x1A] & 0xFFFFu) * (1.0f / 16.0f);
    float raw_y = float(vn[0x1A] >> 16) * (1.0f / 16.0f);
    float raw_w = float(vn[0x14] & 0xFFFFu) * (1.0f / 4.0f);
    float raw_h = float(vn[0x14] >> 16) * (1.0f / 4.0f);
    vp.vp_x = int(raw_x);
    vp.vp_y = int(float(SCREEN_H) - (raw_y + raw_h));
    vp.vp_w = int(raw_w);
    vp.vp_h = int(raw_h);
    vp.cota = bits_to_f32(vn[0x03]);

    float cv = bits_to_f32(vn[0x08]);
    float cw = bits_to_f32(vn[0x09]);
    float io = bits_to_f32(vn[0x0A]);
    float jo = bits_to_f32(vn[0x0B]);
    if (cv != 0.0f && cw != 0.0f) {
        float l = (0.0f - jo) / cv;
        float r = (1.0f - jo) / cv;
        float b = -(1.0f - io) / cw;
        float t = -(0.0f - io) / cw;
        vp.proj = Mat4::frustum_rz(l, r, b, t, NEAR_PLANE);
    } else {
        vp.proj = Mat4::identity();
    }

    vp.planes.bnlu = bits_to_f32(vn[0x0C]);
    vp.planes.bnlv = bits_to_f32(vn[0x0D]);
    vp.planes.bntu = bits_to_f32(vn[0x0E]);
    vp.planes.bntw = bits_to_f32(vn[0x0F]);
    vp.planes.bnru = bits_to_f32(vn[0x10]);
    vp.planes.bnrv = bits_to_f32(vn[0x11]);
    vp.planes.bnbu = bits_to_f32(vn[0x12]);
    vp.planes.bnbw = bits_to_f32(vn[0x13]);

    vp.sun_dir = { bits_to_f32(vn[0x05]), -bits_to_f32(vn[0x06]), -bits_to_f32(vn[0x04]) };
    vp.sun_int = clamp01(bits_to_f32(vn[0x07]));
    vp.ambient_int = float((vn[0x24] >> 8) & 0xFFu) * (1.0f / 255.0f);
    vp.sun_clamp = sun_clamp;
    vp.intensity_clamp = !step15;

    int spot_idx = int((vn[0x20] >> 11) & 7u);
    int spot_fog_idx = int((vn[0x20] >> 8) & 7u);
    vp.spot_cx = float(int16_t(vn[0x1E] & 0xFFFFu)) * (1.0f / 8.0f);
    vp.spot_cy = float(SCREEN_H) - float(int16_t(vn[0x1D] & 0xFFFFu)) * (1.0f / 8.0f);
    float sx_sz = std::max(1.0f, float((vn[0x1E] >> 16) & 0xFFFFu));
    float sy_sz = std::max(1.0f, float((vn[0x1D] >> 16) & 0xFFFFu));
    vp.spot_rx_inv = std::roundf(2047.0f / sx_sz);
    vp.spot_ry_inv = std::roundf(2047.0f / sy_sz);
    float st = bits_to_f32(vn[0x21]);
    vp.spot_start = (st != 0.0f) ? (1.0f / st) : 1e30f;
    vp.spot_extent = bits_to_f32(vn[0x1F]);
    vp.spot_col = { SPOT_COL[spot_idx][0], SPOT_COL[spot_idx][1], SPOT_COL[spot_idx][2] };
    vp.spot_fog_col = { SPOT_COL[spot_fog_idx][0], SPOT_COL[spot_fog_idx][1], SPOT_COL[spot_fog_idx][2] };

    vp.los_x = int(float(vn[0x1C] & 0xFFFFu) / 16.0f + 0.5f);
    vp.los_y = int(float(vn[0x1C] >> 16) / 16.0f + 0.5f);

    vp.fog_col = {
        float((vn[0x22] >> 16) & 0xFFu) * (1.0f / 255.0f),
        float((vn[0x22] >> 8)  & 0xFFu) * (1.0f / 255.0f),
        float((vn[0x22])       & 0xFFu) * (1.0f / 255.0f)
    };
    vp.fog_density = std::fabs(bits_to_f32(vn[0x23]));
    if (!(vp.fog_density < 99999.0f)) vp.fog_density = 0.0f;
    vp.fog_start = float(int16_t(vn[0x25] & 0xFFFFu)) * (1.0f / 255.0f);
    vp.fog_atten = float((vn[0x24] >> 16) & 0xFFu) * (1.0f / 255.0f);
    vp.fog_ambient = float((vn[0x25] >> 16) & 0xFFu) * (1.0f / 255.0f);
    vp.scroll_fog = float(vn[0x20] & 0xFFu) * (1.0f / 255.0f);
    vp.scroll_att = float(vn[0x24] & 0xFFu) * (1.0f / 255.0f);

    vp.matrix_base = vn[0x16] & 0xFFFFFFu;
    vp.lod_table_addr = vn[0x17] & 0xFFFFFFu;
    uint32_t env_idx = vn[0x15] & 0xFFFu;
    uint32_t child = vn[0x02];
    uint32_t next = vn[0x01];

    active_vp_idx_ = int(vps_.size());
    vps_.push_back(std::move(vp));

    cur_planes_ = vps_[active_vp_idx_].planes;
    lod_table_addr_ = vps_[active_vp_idx_].lod_table_addr;
    cur_attribs_ = NodeAttribs{};
    mat_stack_.clear();
    attrib_stack_.clear();

    init_matrix_stack(vps_[active_vp_idx_].matrix_base, env_idx);
    if (!disabled) {
        descend_node_ptr(child);
    }

    if (next != 0x01000000u && (next & 0x00FFFFFFu) != 0) {
        render_viewport(next, sun_clamp);
    }
}

void RefRenderer::descend_node_ptr(uint32_t node_addr) {
    if ((node_addr & 0x00FFFFFFu) == 0) return;
    uint32_t kind = (node_addr >> 24) & 0x5u;
    uint32_t off = node_addr & 0x00FFFFFFu;
    if (kind == 0x00u)      descend_culling_node(off);
    else if (kind == 0x01u) draw_model(off);
    else if (kind == 0x04u) descend_pointer_list(off);
}

void RefRenderer::descend_pointer_list(uint32_t addr) {
    const uint32_t* list = translate_cull(addr);
    if (!list) return;
    for (int i = 0; i < 4096; i++) {
        uint32_t entry = list[i];
        stats.bytes_geom_read += 4;
        if (!(entry & 0x01000000u)) {
            descend_culling_node(entry & 0x00FFFFFFu);
        }
        if (entry & 0x02000000u) break;
    }
}

void RefRenderer::descend_culling_node(uint32_t addr) {
    if (attrib_stack_.size() >= 64) return;
    const uint32_t* node = translate_cull(addr);
    if (!node) return;
    const uint32_t m_off = step15 ? 0u : 2u;
    stats.bytes_geom_read += (step15 ? 10 : 8) * 4;
    stats.nodes_visited++;

    uint32_t w0 = node[0];
    uint32_t node_type = w0 & 3u;
    if (node_type == 0) return; // viewport node
    if ((w0 & 0x300u) == 0x300u) {
        stats.nodes_culled++;
        return;
    }

    uint32_t w3 = node[3u - m_off];
    uint32_t w7 = node[7u - m_off];
    uint32_t w8 = node[8u - m_off];
    uint32_t w9 = node[9u - m_off];

    uint32_t matrix_offset = w3 & 0xFFFu;
    uint32_t lod_ptr_idx = (w3 >> 12) & 0x7Fu;
    uint32_t child1_ptr = w7 & 0x07FFFFFFu;
    uint32_t sibling2_ptr = w8 & 0x01FFFFFFu;
    bool reset_mat = (w0 & 0x80u) != 0;

    bool color_table_node = (w0 & 0x07u) == 0x06u;
    bool point_ref = (w0 & 0x10000000u) != 0;
    if (!color_table_node || point_ref) {
        if (!(sibling2_ptr & 0x01000000u) && sibling2_ptr != 0) {
            descend_culling_node(sibling2_ptr);
        }
    }

    if (w0 & 0x04u) {
        color_table_addr_ = (((w3 >> 19) << 0) | ((w7 >> 28) << 13) | ((w8 >> 25) << 17)) & 0x000FFFFFu;
    }

    attrib_stack_.push_back(cur_attribs_);
    if (step15) {
        if (node[1] & 1u) cur_attribs_.model_scale = bits_to_f32(node[1] & ~3u);
        if (node[1] & 2u) cur_attribs_.disable_cull = true;
        if (node[2] & 0x8000u) {
            cur_attribs_.tex_off_x = 32 * int((node[2] >> 7) & 0x3Fu);
            cur_attribs_.tex_off_y = 32 * int(node[2] & 0x1Fu);
            cur_attribs_.tex_page  = int((node[2] >> 14) & 1u);
        }
    }
    mat_stack_.push_back(cur_mat_);

    if (w0 & 0x10u) {
        translate_matrix(bits_to_f32(node[4u - m_off]), bits_to_f32(node[5u - m_off]), bits_to_f32(node[6u - m_off]));
    } else if (matrix_offset != 0) {
        mult_matrix(matrix_offset);
    }
    if (reset_mat) reset_matrix();

    float tx = cur_mat_.m[12];
    float ty = cur_mat_.m[13];
    float tz = cur_mat_.m[14];
    float cull_r = pf16_to_f32(uint16_t(w9 & 0xFFFFu)) * (step15 ? cur_attribs_.model_scale : 1.0f);
    float blend_r = pf16_to_f32(uint16_t(w9 >> 16)) * (step15 ? cur_attribs_.model_scale : 1.0f);

    bool outside =
        ((tz * cur_planes_.bnlu - tx * cur_planes_.bnlv) > cull_r) ||
        ((tz * cur_planes_.bntu + ty * cur_planes_.bntw) > cull_r) ||
        ((tz * cur_planes_.bnru - tx * cur_planes_.bnrv) > cull_r) ||
        ((tz * cur_planes_.bnbu + ty * cur_planes_.bnbw) > cull_r);

    bool no_lod_table = (lod_ptr_idx == 0x7Fu);
    float dist = std::sqrt(tx * tx + ty * ty + tz * tz);
    float lod_scale = (no_lod_table || (step15 && cur_attribs_.disable_cull)) ? std::numeric_limits<float>::max()
                                   : ((dist > 0.0f) ? (blend_r / dist) : std::numeric_limits<float>::max());
    if (lod_scale < 0.0f) lod_scale = 0.0f;

    struct LodEntry { float del_sz, blend_fac; };
    LodEntry lod[4]{};
    if (!no_lod_table) {
        const uint32_t* tbl = translate_cull(lod_table_addr_ + lod_ptr_idx * 8u);
        if (tbl) {
            stats.bytes_geom_read += 32;
            for (int i = 0; i < 4; i++) {
                lod[i].del_sz = bits_to_f32(tbl[i * 2 + 0]);
                lod[i].blend_fac = bits_to_f32(tbl[i * 2 + 1]);
            }
        }
    }

    if ((step15 && cur_attribs_.disable_cull) || (!outside && (no_lod_table || lod_scale >= lod[3].del_sz))) {
        if (w0 & 0x08u) {
            const uint32_t* lptr = translate_cull(child1_ptr);
            if (lptr) {
                stats.bytes_geom_read += 16;
                int mlod = 0;
                for (; mlod < 3; mlod++) {
                    if (lod_scale >= lod[mlod].del_sz && (lptr[mlod] & 0x01000000u)) break;
                }
                float saved_a = cur_attribs_.model_alpha;
                float na = no_lod_table ? 1.0f : clamp01(lod[mlod].blend_fac * (lod_scale - lod[mlod].del_sz));
                if (na > 31.0f / 32.0f) na = 1.0f;
                else if (na < 1.0f / 32.0f) na = 0.0f;
                cur_attribs_.model_alpha = saved_a * na;
                if (!(child1_ptr & 0x01000000u)) {
                    descend_culling_node(lptr[mlod] & 0x00FFFFFFu);
                    if (na < 1.0f && mlod != 3) {
                        cur_attribs_.model_alpha = saved_a * (1.0f - na);
                        descend_culling_node(lptr[mlod + 1] & 0x00FFFFFFu);
                    }
                } else {
                    draw_model(lptr[mlod] & 0x00FFFFFFu);
                    if (na < 1.0f && mlod != 3) {
                        cur_attribs_.model_alpha = saved_a * (1.0f - na);
                        draw_model(lptr[mlod + 1] & 0x00FFFFFFu);
                    }
                }
            }
        } else {
            float na = no_lod_table ? 1.0f : clamp01(lod[3].blend_fac * (lod_scale - lod[3].del_sz));
            cur_attribs_.model_alpha *= na;
            descend_node_ptr(child1_ptr);
        }
    } else {
        stats.nodes_culled++;
    }

    cur_mat_ = mat_stack_.back();
    mat_stack_.pop_back();
    cur_attribs_ = attrib_stack_.back();
    attrib_stack_.pop_back();
}

void RefRenderer::emit_poly(const uint32_t* hdr, const CachedVert verts[4], int num_verts,
                            const float face_norm[3], const float face_rgba[4],
                            float orig_col_a, float tex_np, bool flip_normals) {
    if (face_rgba[3] <= 0.0f) return;

    const ViewportState& vp = vps_[active_vp_idx_];
    float fn[3] = {
        flip_normals ? -face_norm[0] : face_norm[0],
        flip_normals ? -face_norm[1] : face_norm[1],
        flip_normals ? -face_norm[2] : face_norm[2]
    };

    bool textured = (hdr[6] & 0x400u) != 0;
    bool alpha_test = (hdr[6] & 0x80000000u) != 0;
    int orig_fmt = int((hdr[6] >> 7) & 7u);
    int fmt = textured ? get_tex_format(orig_fmt, alpha_test) : 0;
    if (fmt == 7) alpha_test = false;

    uint32_t tw_code = (hdr[3] >> 3) & 7u;
    uint32_t th_code = hdr[3] & 7u;
    int tex_w = 32 << (tw_code >= 6 ? 0 : tw_code);
    int tex_h = 32 << (th_code >= 6 ? 0 : th_code);
    int tex_x = (32 * int(((hdr[4] & 0x1Fu) << 1) | ((hdr[5] >> 7) & 1u)) + (step15 ? cur_attribs_.tex_off_x : 0)) & 2047;
    int tex_y = (32 * int(hdr[5] & 0x1Fu) + (step15 ? cur_attribs_.tex_off_y : 0)) & 1023;
    int page = int((hdr[4] >> 6) & 1u) ^ (step15 ? cur_attribs_.tex_page : 0);
    bool smooth_u = (hdr[3] & 0x80u) != 0;
    bool smooth_v = (hdr[3] & 0x40u) != 0;
    if (alpha_test) { smooth_u = false; smooth_v = false; }
    bool mir_u = (hdr[2] & 2u) != 0;
    bool mir_v = (hdr[2] & 1u) != 0;

    float cr = face_rgba[0], cg = face_rgba[1], cb = face_rgba[2], ca = face_rgba[3];
    bool trans_map = (hdr[4] & 0x80u) != 0;
    if (trans_map) { cr *= 16.0f; cg *= 16.0f; cb *= 16.0f; }
    ca *= cur_attribs_.model_alpha;

    auto make_vert = [&](int idx) -> MeshVert {
        MeshVert mv;
        float pos4[4] = { verts[idx].pos[0], verts[idx].pos[1], verts[idx].pos[2], 1.0f };
        float vpos[4];
        mul_mat4_vec4(cur_mat_, pos4, vpos);
        mv.view_pos = { vpos[0], vpos[1], vpos[2] };
        float cpos[4];
        mul_mat4_vec4(vp.proj, vpos, cpos);
        mv.clip = { cpos[0], cpos[1], cpos[2], cpos[3] };
        float n_in[3] = {
            flip_normals ? -verts[idx].norm[0] : verts[idx].norm[0],
            flip_normals ? -verts[idx].norm[1] : verts[idx].norm[1],
            flip_normals ? -verts[idx].norm[2] : verts[idx].norm[2]
        };
        float n_out[3];
        mul_mat3_vec3(cur_mat_, n_in, n_out);
        float inv_s = (step15 && cur_attribs_.model_scale != 0.0f) ? (1.0f / cur_attribs_.model_scale) : 1.0f;
        mv.view_norm = { n_out[0] * inv_s, n_out[1] * inv_s, n_out[2] * inv_s };
        float fn_v[3];
        mul_mat3_vec3(cur_mat_, fn, fn_v);
        mv.face_dot = vpos[0] * fn_v[0] + vpos[1] * fn_v[1] + vpos[2] * fn_v[2];
        mv.lod_base = mv.face_dot * (-vp.cota) * tex_np;
        mv.u = verts[idx].u;
        mv.v = verts[idx].v;
        mv.fixed_shade = verts[idx].fixed_shade;
        return mv;
    };

    auto push_tri = [&](int i0, int i1, int i2) {
        TriState t;
        t.textured = textured;
        t.alpha_test = alpha_test;
        t.trans_edge = (hdr[1] & 0x80u) != 0;
        t.texture_alpha = (hdr[6] & 0x7u) != 0;
        t.poly_alpha = (hdr[6] & 0x00800000u) == 0;
        t.lighting = (hdr[6] & 0x00010000u) == 0;
        t.smooth_shading = (hdr[1] & 0x8u) != 0;
        t.fixed_shading = ((hdr[1] & 0x20u) != 0) && !t.smooth_shading;
        t.high_priority = (hdr[6] & 0x10u) != 0;
        t.layered = (hdr[6] & 0x8u) != 0;
        t.trans_layer = (hdr[6] & 0x20000u) != 0;
        t.translator_map = trans_map;
        t.no_los_return = (hdr[1] & 1u) != 0;
        t.specular = (hdr[0] & 0x80u) != 0;
        t.inverted = (((hdr[6] >> 24) & 0x7Fu) == 2u);
        t.micro_tex = (hdr[2] & 0x10u) != 0;
        t.micro_id = int((hdr[2] >> 5) & 7u);
        t.micro_min_lod = int((hdr[2] >> 2) & 3u);
        t.tex_fmt = fmt;
        t.tex_x = tex_x; t.tex_y = tex_y; t.tex_w = tex_w; t.tex_h = tex_h; t.tex_page = page;
        t.wrap_u = mir_u ? 2 : (smooth_u ? 0 : 1);
        t.wrap_v = mir_v ? 2 : (smooth_v ? 0 : 1);
        t.shininess = int((hdr[6] >> 5) & 3u);
        t.spec_val = float(hdr[0] >> 26) * (1.0f / 63.0f);
        t.fog_intensity = float((hdr[6] >> 11) & 0x1Fu) * (1.0f / 16.0f);
        t.color_r = cr; t.color_g = cg; t.color_b = cb; t.color_a = ca;
        t.orig_col_a = orig_col_a;
        t.proj_3_2 = vp.proj.m[14];
        t.vp_idx = active_vp_idx_;
        t.v[0] = make_vert(i0);
        t.v[1] = make_vert(i1);
        t.v[2] = make_vert(i2);
        stats.tris_submitted++;
        vps_[active_vp_idx_].tris.push_back(t);
    };

    push_tri(0, 1, 2);
    if (num_verts == 4) push_tri(0, 2, 3);
}

void RefRenderer::draw_model(uint32_t model_addr) {
    // As in r3d_geom ST_MODEL_START, the 24-bit model address
    // selects the region once. Only the VROM word port wraps at
    // 32 MiB, even in the middle of a header or vertex.
    model_addr &= 0x00FFFFFFu;
    const bool in_vrom = model_addr >= POLY_RAM_WORDS;
    const uint32_t max_words = (in_vrom ? 0x01000000u : POLY_RAM_WORDS) - model_addr;
    if (max_words < 7) return;
    auto word = [&](uint32_t offset) {
        uint32_t addr = model_addr + offset;
        return in_vrom ? vrom[addr % VROM_WORDS] : poly_ram[addr];
    };
    stats.models_drawn++;

    uint32_t pos = 0;
    for (int guard = 0; guard < 16384; guard++) {
        if (pos + 7 > max_words) break;
        uint32_t h[7];
        for (unsigned i = 0; i < 7; ++i) h[i] = word(pos + i);
        stats.bytes_geom_read += 7 * 4;
        if (h[6] == 0) break;

        int num_verts = (h[0] & 0x40u) ? 4 : 3;
        int nshared = shared_vert_count(h[0] & 0xFu);
        int nnew = num_verts - nshared;
        if (pos + 7 + uint32_t(nnew * 4) > max_words) break;
        stats.polys_decoded++;

        float face_norm[3] = {
            float(int32_t(h[1]) >> 8) * (1.0f / 4194304.0f),
            float(int32_t(h[2]) >> 8) * (1.0f / 4194304.0f),
            float(int32_t(h[3]) >> 8) * (1.0f / 4194304.0f)
        };
        float uv_scale = (h[1] & 0x40u) ? 1.0f : (1.0f / 8.0f);
        bool smooth = (h[1] & 0x8u) != 0;
        bool fixed = (h[1] & 0x20u) != 0;
        bool spec_en = (h[0] & 0x80u) != 0;
        bool double_sided = (h[1] & 0x10u) != 0;
        bool discard1 = (h[0] & 0x200u) != 0;
        bool discard2 = (h[0] & 0x100u) != 0;
        bool discard = discard1 && discard2;
        bool textured = (h[6] & 0x400u) != 0;
        uint32_t tw_code = (h[3] >> 3) & 7u;
        uint32_t th_code = h[3] & 7u;
        float tex_w = float(32 << (tw_code >= 6 ? 0 : tw_code));
        float tex_h = float(32 << (th_code >= 6 ? 0 : th_code));

        CachedVert verts[4]{};
        int j = 0;
        for (int i = 0; i < 4; i++) {
            if (h[0] & (1u << i)) {
                verts[j] = prev_verts_[i];
                if (textured) {
                    verts[j].u = (verts[j].raw_u * uv_scale) / tex_w;
                    verts[j].v = (verts[j].raw_v * uv_scale) / tex_h;
                }
                j++;
            }
        }
        if (!smooth) {
            for (int i = 0; i < num_verts; i++) {
                verts[i].norm[0] = face_norm[0];
                verts[i].norm[1] = face_norm[1];
                verts[i].norm[2] = face_norm[2];
            }
        }

        uint8_t r8, g8, b8, a8;
        if (h[1] & 2u) {
            r8 = uint8_t(h[4] >> 24);
            g8 = uint8_t((h[4] >> 16) & 0xFFu);
            b8 = uint8_t((h[4] >> 8) & 0xFFu);
        } else {
            uint32_t cidx = (h[4] >> 8) & 0xFFFu;
            uint32_t caddr = (color_table_addr_ + cidx) & (POLY_RAM_WORDS - 1u);
            uint32_t cw = poly_ram[caddr];
            stats.bytes_geom_read += 4;
            r8 = uint8_t((cw >> 16) & 0xFFu);
            g8 = uint8_t((cw >> 8) & 0xFFu);
            b8 = uint8_t(cw & 0xFFu);
        }
        if (h[6] & 0x00800000u) a8 = 255;
        else a8 = uint8_t((((h[6] >> 18) & 0x3Fu) * 255u) / 32u);
        if (discard1 && !discard2) a8 = uint8_t(a8 / 2);

        float face_rgba[4] = {
            r8 * (1.0f / 255.0f), g8 * (1.0f / 255.0f),
            b8 * (1.0f / 255.0f), a8 * (1.0f / 255.0f)
        };
        float tex_np = float(h[5] >> 8) * (step15 ? (1.0f / 16384.0f) : (1.0f / 4096.0f));

        uint32_t vd = pos + 7;
        const float v_scale = step15 ? (1.0f / 2048.0f) : (1.0f / 128.0f);
        for (; j < num_verts; j++) {
            uint32_t ix = word(vd), iy = word(vd + 1);
            uint32_t iz = word(vd + 2), it = word(vd + 3);
            stats.bytes_geom_read += 16;
            verts[j].pos[0] = float(int32_t(ix) >> 8) * v_scale;
            verts[j].pos[1] = float(int32_t(iy) >> 8) * v_scale;
            verts[j].pos[2] = float(int32_t(iz) >> 8) * v_scale;
            if (smooth) {
                verts[j].norm[0] = byte_to_float_s8(int8_t(ix & 0xFFu));
                verts[j].norm[1] = byte_to_float_s8(int8_t(iy & 0xFFu));
                verts[j].norm[2] = byte_to_float_s8(int8_t(iz & 0xFFu));
            }
            if (fixed && !smooth) {
                if (spec_en) verts[j].fixed_shade = float(ix & 0xFFu) * (1.0f / 255.0f);
                else         verts[j].fixed_shade = byte_to_float_s8(int8_t(ix & 0xFFu));
            }
            verts[j].raw_u = uint16_t(it >> 16);
            verts[j].raw_v = uint16_t(it & 0xFFFFu);
            verts[j].u = textured ? (verts[j].raw_u * uv_scale) / tex_w : 0.0f;
            verts[j].v = textured ? (verts[j].raw_v * uv_scale) / tex_h : 0.0f;
            vd += 4;
        }

        if (!discard) {
            if (double_sided) {
                emit_poly(h, verts, num_verts, face_norm, face_rgba, face_rgba[3], tex_np, true);
            }
            emit_poly(h, verts, num_verts, face_norm, face_rgba, face_rgba[3], tex_np, false);
        }

        for (int i = 0; i < 4; i++) prev_verts_[i] = verts[i];
        if (h[1] & 4u) break; // last poly
        pos += 7u + uint32_t(nnew * 4);
    }
}

void RefRenderer::draw_fog_rect(int vp_x, int vp_y, int vp_w, int vp_h,
                                float r, float g, float b, float a,
                                float atten, float ambient,
                                const Vec3& spot_fog_col,
                                float spot_cx, float spot_cy,
                                float spot_rx_inv, float spot_ry_inv) {
    int x0 = std::max(0, vp_x), x1 = std::min(SCREEN_W, vp_x + vp_w);
    int y0 = std::max(0, vp_y), y1 = std::min(SCREEN_H, vp_y + vp_h);
    for (int y = y0; y < y1; y++) {
        for (int x = x0; x < x1; x++) {
            float dx = (float(x) + 0.5f - spot_cx) * spot_rx_inv;
            float dy = (float(y) + 0.5f - spot_cy) * spot_ry_inv;
            float ell = std::max(0.0f, 1.0f - (dx * dx + dy * dy));
            float fr = r * ambient + spot_fog_col.x * ell * r * atten;
            float fg = g * ambient + spot_fog_col.y * ell * g * atten;
            float fb = b * ambient + spot_fog_col.z * ell * b * atten;
            int idx = y * SCREEN_W + x;
            Color4 dst = unpack_rgba_f(raw_rgba[idx]);
            float ia = 1.0f - a;
            Color4 out = { fr * a + dst.r * ia, fg * a + dst.g * ia, fb * a + dst.b * ia, a + dst.a * ia };
            raw_rgba[idx] = pack_rgba_f(out);
            raw_mark[idx] = 0;
        }
    }
}

void RefRenderer::draw_ambient_fog() {
    float min_amb = 1.0f;
    const ViewportState* picked = nullptr;
    for (int pri = 0; pri < 4; pri++) {
        bool has_pri = false;
        for (const auto& vp : vps_) {
            if (vp.priority != pri) continue;
            has_pri = true;
            if (vp.scroll_fog > 0.0f) continue;
            if (vp.fog_density <= 0.0f && vp.fog_start <= 0.0f) continue;
            if (vp.fog_ambient < min_amb) {
                min_amb = vp.fog_ambient;
                picked = &vp;
            }
        }
        if (picked || has_pri) break;
    }
    if (picked) {
        draw_fog_rect(picked->vp_x, picked->vp_y, picked->vp_w, picked->vp_h,
                      0, 0, 0, 1.0f - min_amb, 0, 1.0f, {0,0,0}, 0, 0, 1, 1);
    }
}

void RefRenderer::draw_scroll_fog() {
    const ViewportState* picked = nullptr;
    for (int pri = 0; pri < 4 && !picked; pri++) {
        for (const auto& vp : vps_) {
            if (vp.priority == pri && vp.scroll_fog > 0.0f) {
                if (!picked || picked->scroll_fog < vp.scroll_fog) picked = &vp;
            }
        }
    }
    if (!picked) return;
    for (const auto& vp : vps_) {
        if (vp.fog_col.x == picked->fog_col.x &&
            vp.fog_col.y == picked->fog_col.y &&
            vp.fog_col.z == picked->fog_col.z) {
            bool spot_on = (vp.spot_fog_col.x > 0 || vp.spot_fog_col.y > 0 || vp.spot_fog_col.z > 0);
            bool fog = (vp.fog_density > 0.0f || vp.fog_start > 0.0f || vp.scroll_att > 0.0f);
            bool spot_fog = (vp.fog_atten > 0.0f && spot_on);
            if (fog || spot_fog) {
                float att = (fog && spot_fog) ? 0.0f : vp.fog_atten;
                draw_fog_rect(picked->vp_x, picked->vp_y, picked->vp_w, picked->vp_h,
                              picked->fog_col.x, picked->fog_col.y, picked->fog_col.z,
                              picked->scroll_fog, att, vp.fog_ambient,
                              vp.spot_fog_col, vp.spot_cx, vp.spot_cy,
                              vp.spot_rx_inv, vp.spot_ry_inv);
                break;
            }
        }
    }
}

void RefRenderer::shade_fragment(const TriState& tri, const ViewportState& vp,
                                 int px, int py, float inv_w, float depth,
                                 float u, float v, const Vec3& view_pos,
                                 const Vec3& view_norm, float fixed_shade,
                                 float face_dot, float lod_base) {
    if (face_dot > 0.0f) {
        stats.tris_backface_culled++;
        return;
    }

    auto sample_bilinear = [&](int page, int tex_x, int tex_y, int tex_w, int tex_h,
                               int level, float su, float sv, int wu, int wv) -> Color4 {
        int lw = std::max(1, tex_w >> level);
        int lh = std::max(1, tex_h >> level);
        int lx = MIP_X_BASE[level] + (tex_x >> level);
        int ly = MIP_Y_BASE[level] + (tex_y >> level);
        int i0 = 0, i1 = 0, j0 = 0, j1 = 0;
        float a = linear_tex_locs(wu, float(lw), su, i0, i1);
        float b = linear_tex_locs(wv, float(lh), sv, j0, j1);
        int mx = int(TEX_SHEET_W - 1);
        int my = int(TEX_SHEET_H - 1);
        auto fetch = [&](int tx, int ty) -> Color4 {
            int wx = (lx + tx) & mx;
            int wy = (ly + ty) & my;
            uint32_t addr = uint32_t(page * int(TEX_SHEET_H) + wy) * TEX_SHEET_W + uint32_t(wx);
            stats.bytes_tex_read += 2;
            return extract_colour(tri.tex_fmt, tex_ram[addr]);
        };
        Color4 p00 = fetch(i0, j0);
        Color4 p10 = fetch(i1, j0);
        Color4 p01 = fetch(i0, j1);
        Color4 p11 = fetch(i1, j1);
        if (tri.alpha_test) {
            auto dilate = [](Color4& dst, const Color4& src) {
                if (src.a > dst.a) { dst.r = src.r; dst.g = src.g; dst.b = src.b; }
            };
            dilate(p10, p00); dilate(p01, p00);
            dilate(p00, p10); dilate(p11, p10);
            dilate(p00, p01); dilate(p11, p01);
            dilate(p01, p11); dilate(p10, p11);
        }
        return mix_col(mix_col(p00, p10, a), mix_col(p01, p11, a), b);
    };

    Color4 tex_col = {1, 1, 1, 1};
    if (tri.textured) {
        float lod_arg = inv_w * inv_w * lod_base;
        float lod = (lod_arg > 0.0f) ? -std::log2(lod_arg) : 0.0f;
        float num_levels = std::max(0.0f, std::floor(std::log2(float(std::min(tri.tex_w, tri.tex_h)))) - 1.0f);
        float f_level = clampf(lod, 0.0f, num_levels);
        int i_level = int(f_level);
        float frac_lvl = f_level - float(i_level);
        tex_col = sample_bilinear(tri.tex_page, tri.tex_x, tri.tex_y, tri.tex_w, tri.tex_h,
                                  i_level, u, v, tri.wrap_u, tri.wrap_v);
        if (frac_lvl > 0.0f) {
            Color4 t2 = sample_bilinear(tri.tex_page, tri.tex_x, tri.tex_y, tri.tex_w, tri.tex_h,
                                        i_level + 1, u, v, tri.wrap_u, tri.wrap_v);
            tex_col = mix_col(tex_col, t2, frac_lvl);
        } else if (tri.micro_tex && lod < 0.0f) {
            static constexpr float SCALE_IDX[4] = { 2.0f, 4.0f, 16.0f, 256.0f };
            float sc_u = (float(tri.tex_w) / 128.0f) * SCALE_IDX[tri.micro_min_lod & 3];
            float sc_v = (float(tri.tex_h) / 128.0f) * SCALE_IDX[tri.micro_min_lod & 3];
            int mx = 0, my = 0;
            micro_tex_pos(tri.micro_id, mx, my);
            Color4 t2 = sample_bilinear((tri.tex_page + 1) & 1, mx, my, 128, 128,
                                        0, u * sc_u, v * sc_v, 0, 0);
            float bf = std::min(0.5f, -lod * std::exp2(-float(tri.micro_min_lod)) * 0.5f);
            tex_col = mix_col(tex_col, t2, bf);
        }
        if (tri.inverted) {
            tex_col.r = 1.0f - tex_col.r;
            tex_col.g = 1.0f - tex_col.g;
            tex_col.b = 1.0f - tex_col.b;
        }
        if (tri.alpha_test && !tri.trans_edge) {
            if (tex_col.a < (32.0f / 255.0f)) { stats.pixels_discarded++; return; }
            tex_col.a = 1.0f;
        }
        if (!tri.texture_alpha && !tri.alpha_test) tex_col.a = 1.0f;
    }

    Color4 col = {
        tex_col.r * tri.color_r,
        tex_col.g * tri.color_g,
        tex_col.b * tri.color_b,
        tex_col.a * tri.color_a
    };
    if (col.a < (1.0f / 32.0f)) { stats.pixels_discarded++; return; }

    // Spotlight ellipse + range
    float sdx = (float(px) + 0.5f - vp.spot_cx) * vp.spot_rx_inv;
    float sdy = (float(py) + 0.5f - vp.spot_cy) * vp.spot_ry_inv;
    float ell = std::max(0.0f, 1.0f - (sdx * sdx + sdy * sdy));
    float sp_en = (-view_pos.z >= vp.spot_start) ? 1.0f : 0.0f;
    float sp_range = 0.0f;
    if (vp.spot_extent != 0.0f) {
        float ae = std::fabs(vp.spot_extent);
        float d = std::min(0.0f, vp.spot_start + ae + view_pos.z);
        float inv_r = 1.0f / (1.0f + ae);
        float t = d * inv_r - 1.0f;
        sp_range = sp_en / (t * t);
    }
    float lobe_eff = sp_range * ell;
    float lobe_fog_eff = sp_en * ell;

    if (step15 && !tri.lighting) {
        float lum = tri.fixed_shading ? std::max(0.0f, 1.0f + fixed_shade + vp.ambient_int) : 1.5f;
        col.r *= lum; col.g *= lum; col.b *= lum;
    }

    if (tri.lighting) {
        float sun_f = tri.fixed_shading
            ? fixed_shade
            : (vp.sun_dir.x * view_norm.x + vp.sun_dir.y * view_norm.y + vp.sun_dir.z * view_norm.z);
        sun_f = clampf(sun_f, -1.0f, 1.0f);
        if (vp.sun_clamp || col.a < 0.999f) sun_f = std::max(sun_f, 0.0f);
        float base_l = sun_f * vp.sun_int + vp.ambient_int;
        float lr = base_l + vp.spot_col.x * lobe_eff;
        float lg = base_l + vp.spot_col.y * lobe_eff;
        float lb = base_l + vp.spot_col.z * lobe_eff;
        if (vp.intensity_clamp) {
            lr = std::min(lr, 1.0f);
            lg = std::min(lg, 1.0f);
            lb = std::min(lb, 1.0f);
        }
        col.r *= lr; col.g *= lg; col.b *= lb;

        if (tri.specular) {
            float sf = 0.0f;
            if (tri.smooth_shading) {
                float nl = std::max(0.0f, sun_f);
                static constexpr float EXP_T[4]  = { 8.0f, 16.0f, 32.0f, 64.0f };
                static constexpr float MULT_T[4] = { 1.6f, 1.6f, 2.4f, 3.2f };
                sf = std::pow(nl, EXP_T[tri.shininess & 3]) * MULT_T[tri.shininess & 3];
            } else {
                // R = I - 2*(N.I)*N where I = -sun_dir; R.z = -sun_dir.z + 2*(N.sun_dir)*N.z
                float ndotl = view_norm.x * vp.sun_dir.x + view_norm.y * vp.sun_dir.y + view_norm.z * vp.sun_dir.z;
                float rz = -vp.sun_dir.z + 2.0f * ndotl * view_norm.z;
                sf = std::max(0.0f, rz);
            }
            sf *= tri.spec_val * vp.sun_int;
            if (tri.orig_col_a < 1.0f) col.a = std::max(col.a, sf);
            col.r += sf; col.g += sf; col.b += sf;
        }
    }

    col.r = std::min(col.r, 1.0f);
    col.g = std::min(col.g, 1.0f);
    col.b = std::min(col.b, 1.0f);

    float fog_a = tri.fog_intensity * clamp01(vp.fog_start + (-view_pos.z) * vp.fog_density);
    float sfg_r = vp.spot_fog_col.x * vp.fog_atten * vp.fog_col.x * lobe_fog_eff;
    float sfg_g = vp.spot_fog_col.y * vp.fog_atten * vp.fog_col.y * lobe_fog_eff;
    float sfg_b = vp.spot_fog_col.z * vp.fog_atten * vp.fog_col.z * lobe_fog_eff;
    float fc_r = vp.fog_col.x * vp.fog_ambient + sfg_r;
    float fc_g = vp.fog_col.y * vp.fog_ambient + sfg_g;
    float fc_b = vp.fog_col.z * vp.fog_ambient + sfg_b;
    col.r = col.r * (1.0f - fog_a) + fc_r * fog_a;
    col.g = col.g * (1.0f - fog_a) + fc_g * fog_a;
    col.b = col.b * (1.0f - fog_a) + fc_b * fog_a;

    bool translucent = (col.a < 0.999f);
    if (translucent) {
        int slot = (px + py) & 1;
        if (slot != (tri.trans_layer ? 1 : 0)) {
            stats.pixels_discarded++;
            return;
        }
    } else {
        col.a = 1.0f;
    }

    int idx = py * SCREEN_W + px;
    depth_buf[idx] = depth;
    stencil_buf[idx] = tri.no_los_return ? 0 : 0x80;
    raw_rgba[idx] = pack_rgba_f(col);
    raw_mark[idx] = translucent ? 1 : 0;
    stats.pixels_shaded++;
    stats.bytes_fb_write += 8; // colour + depth/stencil
}

void RefRenderer::rasterize_tri(const TriState& tri, const ViewportState& vp) {
    // Near-plane clipping against clip.w >= NEAR_PLANE (Sutherland-Hodgman).
    auto lerp_v = [](const MeshVert& a, const MeshVert& b, float t) -> MeshVert {
        MeshVert r;
        auto lf = [t](float x, float y) { return x + (y - x) * t; };
        r.clip = { lf(a.clip.x, b.clip.x), lf(a.clip.y, b.clip.y), lf(a.clip.z, b.clip.z), lf(a.clip.w, b.clip.w) };
        r.view_pos = { lf(a.view_pos.x, b.view_pos.x), lf(a.view_pos.y, b.view_pos.y), lf(a.view_pos.z, b.view_pos.z) };
        r.view_norm = { lf(a.view_norm.x, b.view_norm.x), lf(a.view_norm.y, b.view_norm.y), lf(a.view_norm.z, b.view_norm.z) };
        r.u = lf(a.u, b.u);
        r.v = lf(a.v, b.v);
        r.fixed_shade = lf(a.fixed_shade, b.fixed_shade);
        r.face_dot = lf(a.face_dot, b.face_dot);
        r.lod_base = lf(a.lod_base, b.lod_base);
        return r;
    };

    // 5-plane Sutherland-Hodgman frustum clipping:
    //   0: cw >= NEAR_PLANE
    //   1: cx >= -cw
    //   2: cx <=  cw
    //   3: cy >= -cw
    //   4: cy <=  cw
    auto plane_dist = [](const MeshVert& v, int plane) -> float {
        switch (plane) {
            case 0:  return v.clip.w - NEAR_PLANE;
            case 1:  return v.clip.x + v.clip.w;
            case 2:  return v.clip.w - v.clip.x;
            case 3:  return v.clip.y + v.clip.w;
            default: return v.clip.w - v.clip.y;
        }
    };
    auto in_plane = [](const MeshVert& v, int plane) -> bool {
        switch (plane) {
            case 0:  return v.clip.w >= NEAR_PLANE;
            case 1:  return v.clip.x >= -v.clip.w;
            case 2:  return v.clip.x <=  v.clip.w;
            case 3:  return v.clip.y >= -v.clip.w;
            default: return v.clip.y <=  v.clip.w;
        }
    };

    // Trivial reject checks (matches r3d_geom.sv ST_TRI_SETUP)
    bool any_near = false;
    bool all_pos_w = true;
    for (int k = 0; k < 3; k++) {
        if (in_plane(tri.v[k], 0)) any_near = true;
        if (tri.v[k].clip.w < 0.0f) all_pos_w = false;
    }
    if (!any_near) return;
    if (all_pos_w) {
        for (int p = 1; p < 5; p++) {
            if (!in_plane(tri.v[0], p) && !in_plane(tri.v[1], p) && !in_plane(tri.v[2], p))
                return;
        }
    }

    MeshVert buf[2][8];
    int bank = 0;
    int n_in = 3;
    for (int k = 0; k < 3; k++) buf[0][k] = tri.v[k];

    bool all_in = true;
    for (int k = 0; k < 3 && all_in; k++)
        for (int p = 0; p < 5 && all_in; p++)
            if (!in_plane(tri.v[k], p)) all_in = false;

    if (!all_in) {
        for (int p = 0; p < 5; p++) {
            int nxt = 1 - bank;
            int n_out = 0;
            for (int i = 0; i < n_in; i++) {
                const MeshVert& cur = buf[bank][i];
                const MeshVert& prv = buf[bank][(i + n_in - 1) % n_in];
                bool cur_in = in_plane(cur, p);
                bool prv_in = in_plane(prv, p);
                if (cur_in != prv_in && n_out < 8) {
                    float dp = plane_dist(prv, p);
                    float dc = plane_dist(cur, p);
                    float denom = dp - dc;
                    float t = (std::fabs(denom) == 0.0f) ? 0.0f : (dp / denom);
                    if (t < 0.0f) t = 0.0f;
                    if (t > 1.0f) t = 1.0f;
                    MeshVert iv = lerp_v(prv, cur, t);
                    if (p == 0) iv.clip.w = NEAR_PLANE;
                    buf[nxt][n_out++] = iv;
                }
                if (cur_in && n_out < 8) buf[nxt][n_out++] = cur;
            }
            bank = nxt;
            n_in = n_out;
            if (n_in < 3) return;
        }
        if (n_in > 3) stats.tris_clipped++;
    }
    MeshVert* out_v = buf[bank];
    int n_out = n_in;

    auto draw_one = [&](const MeshVert& v0, const MeshVert& v1, const MeshVert& v2) {
        if (v0.face_dot > 0.0f && v1.face_dot > 0.0f && v2.face_dot > 0.0f) return;
        float iw0 = 1.0f / v0.clip.w, iw1 = 1.0f / v1.clip.w, iw2 = 1.0f / v2.clip.w;
        float sx0 = float(vp.vp_x) + (v0.clip.x * iw0 * 0.5f + 0.5f) * float(vp.vp_w);
        float sy0 = float(vp.vp_y) + (v0.clip.y * iw0 * 0.5f + 0.5f) * float(vp.vp_h);
        float sx1 = float(vp.vp_x) + (v1.clip.x * iw1 * 0.5f + 0.5f) * float(vp.vp_w);
        float sy1 = float(vp.vp_y) + (v1.clip.y * iw1 * 0.5f + 0.5f) * float(vp.vp_h);
        float sx2 = float(vp.vp_x) + (v2.clip.x * iw2 * 0.5f + 0.5f) * float(vp.vp_w);
        float sy2 = float(vp.vp_y) + (v2.clip.y * iw2 * 0.5f + 0.5f) * float(vp.vp_h);

        if (capture_clipped_tris) {
            ClippedTriRef ct{};
            const MeshVert* mv[3] = { &v0, &v1, &v2 };
            float sx[3] = { sx0, sx1, sx2 };
            float sy[3] = { sy0, sy1, sy2 };
            float iw[3] = { iw0, iw1, iw2 };
            for (int i = 0; i < 3; i++) {
                ct.v[i].sx       = sx[i];
                ct.v[i].sy       = sy[i];
                ct.v[i].inv_w    = iw[i];
                ct.v[i].u        = mv[i]->u;
                ct.v[i].v        = mv[i]->v;
                ct.v[i].view_z   = mv[i]->view_pos.z;
                ct.v[i].face_dot = mv[i]->face_dot;
                ct.v[i].lod_base = mv[i]->lod_base;
                if (tri.fixed_shading) {
                    ct.v[i].shade = mv[i]->fixed_shade;
                } else {
                    const Vec3& n = mv[i]->view_norm;
                    ct.v[i].shade = vp.sun_dir.x * n.x + vp.sun_dir.y * n.y + vp.sun_dir.z * n.z;
                }
            }
            // The geometry port carries the original bytes and the
            // translator flag separately. The rasteriser applies 16x.
            ct.translator_map = tri.translator_map;
            const float scale = tri.translator_map ? 1.0f / 16.0f : 1.0f;
            ct.r = uint8_t(std::lround(clamp01(tri.color_r * scale) * 255.0f));
            ct.g = uint8_t(std::lround(clamp01(tri.color_g * scale) * 255.0f));
            ct.b = uint8_t(std::lround(clamp01(tri.color_b * scale) * 255.0f));
            ct.col_a = tri.color_a;
            ct.high_pri = tri.high_priority;
            ct.layered = tri.layered;
            ct.textured = tri.textured;
            ct.tex_fmt = tri.tex_fmt;
            ct.tex_x = tri.tex_x;
            ct.tex_y = tri.tex_y;
            ct.tex_page = tri.tex_page;
            captured_tris.push_back(ct);
        }

        float area = (sx1 - sx0) * (sy2 - sy0) - (sx2 - sx0) * (sy1 - sy0);
        if (area == 0.0f) return;
        // Accept both windings in edge test; backface culling uses face_dot as in New3D shader.
        const MeshVert* pv0 = &v0;
        const MeshVert* pv1 = &v1;
        const MeshVert* pv2 = &v2;
        if (area < 0.0f) {
            std::swap(sx1, sx2); std::swap(sy1, sy2);
            std::swap(iw1, iw2);
            std::swap(pv1, pv2);
            area = -area;
        }
        float inv_area = 1.0f / area;

        int min_x = std::max(std::max(0, vp.vp_x), floor_to_int(std::min({sx0, sx1, sx2})));
        int max_x = std::min(std::min(SCREEN_W - 1, vp.vp_x + vp.vp_w - 1), floor_to_int(std::max({sx0, sx1, sx2})));
        int min_y = std::max(std::max(0, vp.vp_y), floor_to_int(std::min({sy0, sy1, sy2})));
        int max_y = std::min(std::min(SCREEN_H - 1, vp.vp_y + vp.vp_h - 1), floor_to_int(std::max({sy0, sy1, sy2})));
        if (min_x > max_x || min_y > max_y) return;

        auto edge_top_left = [](float ax, float ay, float bx, float by) {
            float dy = by - ay, dx = bx - ax;
            return (dy < 0.0f) || (dy == 0.0f && dx > 0.0f);
        };
        bool tl0 = edge_top_left(sx1, sy1, sx2, sy2);
        bool tl1 = edge_top_left(sx2, sy2, sx0, sy0);
        bool tl2 = edge_top_left(sx0, sy0, sx1, sy1);

        // A constant 1/w plane must give exactly the same depth in every
        // triangle. Separately rounded barycentric weights can sum to
        // slightly less than one and spuriously fail the GEQUAL test.
        const bool constant_iw = iw0 == iw1 && iw1 == iw2;
        float z_bias = tri.layered ? LAYER_DEPTH_BIAS : 1.0f;

        for (int y = min_y; y <= max_y; y++) {
            float py = float(y) + 0.5f;
            for (int x = min_x; x <= max_x; x++) {
                float px = float(x) + 0.5f;
                float e0 = (sx2 - sx1) * (py - sy1) - (sy2 - sy1) * (px - sx1);
                float e1 = (sx0 - sx2) * (py - sy2) - (sy0 - sy2) * (px - sx2);
                float e2 = (sx1 - sx0) * (py - sy0) - (sy1 - sy0) * (px - sx0);
                if ((e0 < 0.0f || (e0 == 0.0f && !tl0)) ||
                    (e1 < 0.0f || (e1 == 0.0f && !tl1)) ||
                    (e2 < 0.0f || (e2 == 0.0f && !tl2))) {
                    continue;
                }
                float b0 = e0 * inv_area;
                float b1 = e1 * inv_area;
                float b2 = e2 * inv_area;
                float iw = b0 * iw0 + b1 * iw1 + b2 * iw2;
                if (iw <= 0.0f) continue;
                float depth = tri.proj_3_2 * (constant_iw ? iw0 : iw) * z_bias;

                int idx = y * SCREEN_W + x;
                stats.pixels_tested++;
                stats.bytes_fb_read += 4;
                if (depth < depth_buf[idx]) continue; // GL_GEQUAL reverse-Z
                stats.pixels_passed_z++;

                float w = 1.0f / iw;
                auto interp = [&](float a, float b, float c) {
                    return (b0 * a * iw0 + b1 * b * iw1 + b2 * c * iw2) * w;
                };
                Vec3 vpos = {
                    interp(pv0->view_pos.x, pv1->view_pos.x, pv2->view_pos.x),
                    interp(pv0->view_pos.y, pv1->view_pos.y, pv2->view_pos.y),
                    interp(pv0->view_pos.z, pv1->view_pos.z, pv2->view_pos.z)
                };
                Vec3 vnorm = {
                    interp(pv0->view_norm.x, pv1->view_norm.x, pv2->view_norm.x),
                    interp(pv0->view_norm.y, pv1->view_norm.y, pv2->view_norm.y),
                    interp(pv0->view_norm.z, pv1->view_norm.z, pv2->view_norm.z)
                };
                float u = interp(pv0->u, pv1->u, pv2->u);
                float v = interp(pv0->v, pv1->v, pv2->v);
                float fs = interp(pv0->fixed_shade, pv1->fixed_shade, pv2->fixed_shade);
                float fd = interp(pv0->face_dot, pv1->face_dot, pv2->face_dot);
                float lb = interp(pv0->lod_base, pv1->lod_base, pv2->lod_base);
                shade_fragment(tri, vp, x, y, iw, depth, u, v, vpos, vnorm, fs, fd, lb);
            }
        }
    };

    for (int k = 0; k + 2 < n_out; k++)
        draw_one(out_v[0], out_v[k + 1], out_v[k + 2]);
}

void RefRenderer::process_los(int pri) {
    for (const auto& vp : vps_) {
        if (vp.priority == pri && (vp.los_x != 0 || vp.los_y != 0)) {
            int lx = std::clamp(vp.los_x, 0, SCREEN_W - 1);
            int ly = std::clamp(SCREEN_H - vp.los_y, 0, SCREEN_H - 1);
            int idx = ly * SCREEN_W + lx;
            float z = depth_buf[idx] / NEAR_PLANE;
            uint32_t zb = f32_to_bits(z);
            if ((stencil_buf[idx] & 0x80) == 0) zb |= 1u;  // sky
            else                                zb &= ~1u; // geometry
            los_val[pri] = bits_to_f32(zb);
            return;
        }
    }
}

void RefRenderer::render_frame(bool sun_clamp, bool block_culling) {
    stats = RefStats{};
    vps_.clear();
    captured_tris.clear();
    los_val.fill(0.0f);
    std::fill(raw_rgba.begin(), raw_rgba.end(), 0u);
    std::fill(raw_mark.begin(), raw_mark.end(), uint8_t(0));
    std::fill(depth_buf.begin(), depth_buf.end(), 0.0f);
    std::fill(stencil_buf.begin(), stencil_buf.end(), uint8_t(0));

    if (block_culling) {
        std::fill(raw_rgba.begin(), raw_rgba.end(), 0xFFFFFFFFu);
        resolve_frame();
        return;
    }

    render_viewport(0x800000u, sun_clamp);
    draw_ambient_fog();
    draw_scroll_fog();

    for (int pri = 0; pri <= 3; pri++) {
        bool has_any = false;
        for (const auto& vp : vps_) {
            if (vp.priority == pri && !vp.tris.empty()) { has_any = true; break; }
        }
        if (!has_any) continue;

        for (int overlay = 0; overlay < 2; overlay++) {
            bool is_ov = (overlay == 1);
            std::fill(depth_buf.begin(), depth_buf.end(), 0.0f);
            std::fill(stencil_buf.begin(), stencil_buf.end(), uint8_t(0));
            bool found_ov = false;

            for (const auto& vp : vps_) {
                if (vp.priority != pri || vp.tris.empty()) continue;
                for (int layered = 0; layered < 2; layered++) {
                    bool is_lay = (layered == 1);
                    for (const auto& tri : vp.tris) {
                        if (tri.high_priority) found_ov = true;
                        if (tri.layered != is_lay) continue;
                        if (tri.high_priority != is_ov) continue;
                        rasterize_tri(tri, vp);
                    }
                }
            }
            if (!is_ov) process_los(pri);
            if (!found_ov) break;
        }
    }

    resolve_frame();
}

void RefRenderer::resolve_frame() {
    static constexpr int OX[4] = { -1, 1, 0, 0 };
    static constexpr int OY[4] = { 0, 0, -1, 1 };
    for (int y = 0; y < SCREEN_H; y++) {
        for (int x = 0; x < SCREEN_W; x++) {
            int idx = y * SCREEN_W + x;
            Color4 cp = unpack_rgba_f(raw_rgba[idx]);
            bool tp = (raw_mark[idx] != 0);
            Color4 tsum{0,0,0,0}, osum{0,0,0,0};
            int nt = 0, no = 0;
            for (int k = 0; k < 4; k++) {
                int nx = x + OX[k], ny = y + OY[k];
                if (nx < 0 || nx >= SCREEN_W || ny < 0 || ny >= SCREEN_H) continue;
                int nidx = ny * SCREEN_W + nx;
                Color4 nc = unpack_rgba_f(raw_rgba[nidx]);
                if (raw_mark[nidx]) {
                    tsum.r += nc.r; tsum.g += nc.g; tsum.b += nc.b; tsum.a += nc.a;
                    nt++;
                } else {
                    osum.r += nc.r; osum.g += nc.g; osum.b += nc.b; osum.a += nc.a;
                    no++;
                }
            }
            Color4 res = cp;
            if (tp) {
                if (nt == 0) {
                    float inv = 1.0f / float(std::max(1, no));
                    Color4 bg = { osum.r * inv, osum.g * inv, osum.b * inv, osum.a * inv };
                    res = over_col(cp, bg);
                } else {
                    float inv = 1.0f / float(nt);
                    Color4 nb = { tsum.r * inv, tsum.g * inv, tsum.b * inv, tsum.a * inv };
                    bool is_l0 = (((x + y) & 1) == 0);
                    Color4 l0 = is_l0 ? cp : nb;
                    Color4 l1 = is_l0 ? nb : cp;
                    float w = (l1.a + (1.0f - l0.a)) * 0.5f;
                    res = mix_col(l0, l1, w);
                    res.a = 1.0f;
                }
            } else if (nt >= 2) {
                float inv = 1.0f / float(nt);
                Color4 fg = { tsum.r * inv, tsum.g * inv, tsum.b * inv, tsum.a * inv };
                res = over_col(fg, cp);
            }
            resolved_rgba[idx] = pack_rgba_f(res);
        }
    }
}

uint32_t RefRenderer::get_resolved_pixel(int x, int y_top_down) const {
    if (x < 0 || x >= SCREEN_W || y_top_down < 0 || y_top_down >= SCREEN_H) return 0;
    int gy = SCREEN_H - 1 - y_top_down;
    return resolved_rgba[gy * SCREEN_W + x];
}

uint32_t RefRenderer::get_raw_pixel(int x, int y_top_down) const {
    if (x < 0 || x >= SCREEN_W || y_top_down < 0 || y_top_down >= SCREEN_H) return 0;
    int gy = SCREEN_H - 1 - y_top_down;
    return raw_rgba[gy * SCREEN_W + x];
}

uint32_t RefRenderer::resolved_checksum() const {
    uint32_t h = 2166136261u;
    for (uint32_t p : resolved_rgba) {
        h ^= p;
        h *= 16777619u;
    }
    return h;
}

bool RefRenderer::write_ppm(const std::string& path, bool use_resolved) const {
    std::ofstream f(path, std::ios::binary);
    if (!f) return false;
    f << "P6\n" << SCREEN_W << " " << SCREEN_H << "\n255\n";
    const auto& buf = use_resolved ? resolved_rgba : raw_rgba;
    for (int y = SCREEN_H - 1; y >= 0; y--) {
        for (int x = 0; x < SCREEN_W; x++) {
            uint32_t p = buf[y * SCREEN_W + x];
            uint8_t rgb[3] = { uint8_t(p >> 24), uint8_t(p >> 16), uint8_t(p >> 8) };
            f.write(reinterpret_cast<const char*>(rgb), 3);
        }
    }
    return bool(f);
}

} // namespace r3d_ref
