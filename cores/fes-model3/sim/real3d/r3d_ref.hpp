// SPDX-License-Identifier: GPL-3.0-or-later
// Clean-room Sega Model 3 Step 1.0 Real3D golden software reference model.
// Implements the Step 1.0 formats and equations (8-word culling nodes, 17.7
// vertices, 12.12 texture NP, single-word VROM texture port, 12 texture
// formats, trilinear mipmaps + microtextures, lighting/specular/spotlight/fog,
// single-pass checkerboard translucency, 4-neighbour scanout resolve, and LOS).
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace r3d_ref {

constexpr int SCREEN_W = 496;
constexpr int SCREEN_H = 384;
constexpr float NEAR_PLANE = 1e-3f;
constexpr float LAYER_DEPTH_BIAS = 1.0f + 1.0f / 512.0f;

constexpr uint32_t CULL_LO_WORDS = 0x100000;   // 4 MiB
constexpr uint32_t CULL_HI_WORDS = 0x040000;   // 1 MiB
constexpr uint32_t POLY_RAM_WORDS = 0x100000;  // 4 MiB
constexpr uint32_t VROM_WORDS = 0x1000000;     // 64 MiB (Step 2.0/2.1; mirrors lower 32 MiB when cfg_vrom64=0)
constexpr uint32_t TEX_SHEET_W = 2048;
constexpr uint32_t TEX_SHEET_H = 1024;
constexpr uint32_t TEX_PAGES = 2;
constexpr uint32_t TEX_RAM_TEXELS = TEX_PAGES * TEX_SHEET_W * TEX_SHEET_H; // 8 MiB

struct RefStats {
    uint64_t viewports = 0;
    uint64_t nodes_visited = 0;
    uint64_t nodes_culled = 0;
    uint64_t models_drawn = 0;
    uint64_t polys_decoded = 0;
    uint64_t tris_submitted = 0;
    uint64_t tris_clipped = 0;
    uint64_t tris_backface_culled = 0;
    uint64_t pixels_tested = 0;
    uint64_t pixels_passed_z = 0;
    uint64_t pixels_shaded = 0;
    uint64_t pixels_discarded = 0;
    uint64_t bytes_geom_read = 0;
    uint64_t bytes_tex_read = 0;
    uint64_t bytes_fb_read = 0;
    uint64_t bytes_fb_write = 0;
};

struct Mat4 {
    // Column-major 4x4 matrix: element (row r, col c) is m[c*4 + r].
    float m[16];
    static Mat4 identity();
    static Mat4 mul(const Mat4& a, const Mat4& b);
    static Mat4 frustum_rz(float l, float r, float b, float t, float near_val);
};

float pf16_to_f32(uint16_t pf);
float pf32_to_f32(uint32_t pf);
uint32_t f32_to_bits(float f);
float bits_to_f32(uint32_t b);

class RefRenderer {
public:
    RefRenderer();

    void reset_memory();

    // Real3D memory pools (Step 1.0/1.5 sizes).
    bool step15 = false;
    std::vector<uint32_t> cull_lo;
    std::vector<uint32_t> cull_hi;
    std::vector<uint32_t> poly_ram;
    std::vector<uint32_t> vrom;
    std::vector<uint16_t> tex_ram;

    // Step 1.0 single-word VROM texture port (0x90000000).
    void write_tex_port(uint32_t vrom_word_addr);
    // Direct texture header + little-endian 16-bit word stream upload.
    void upload_texture(uint32_t header, const uint16_t* data, size_t max_u16);

    // Render one full frame from viewport root 0x800000.
    void render_frame(bool sun_clamp = false, bool block_culling = false);
    // Resolve raw checkerboard translucency into final RGB/RGBA display buffer.
    void resolve_frame();

    // Outputs (bottom-up OpenGL convention: y=0 is bottom row, y=SCREEN_H-1 is top).
    std::vector<uint32_t> raw_rgba;      // 0xRRGGBBAA packed bytes: R=[31:24] G=[23:16] B=[15:8] A=[7:0]
    std::vector<uint8_t>  raw_mark;      // bit 0: translucent pixel
    std::vector<float>    depth_buf;     // reverse-Z (0 = far, >0 = near)
    std::vector<uint8_t>  stencil_buf;   // bit 7 = geometry drawn
    std::vector<uint32_t> resolved_rgba; // final scanout RGBA8
    std::array<float, 4>  los_val{};     // 4 priority layers

    // Optional clipped-triangle capture hook for geometry RTL verification
    struct ClippedTriRef {
        struct V { float sx, sy, inv_w, u, v, shade, view_z, face_dot, lod_base; } v[3];
        uint8_t r, g, b;
        float col_a;
        bool high_pri, layered, textured, translator_map;
        int tex_fmt, tex_x, tex_y, tex_page;
    };
    bool capture_clipped_tris = false;
    std::vector<ClippedTriRef> captured_tris;

    RefStats stats;

    // Helpers for test assertions and diagnostics.
    uint32_t get_resolved_pixel(int x, int y_top_down) const;
    uint32_t get_raw_pixel(int x, int y_top_down) const;
    uint32_t resolved_checksum() const;
    bool write_ppm(const std::string& path, bool use_resolved = true) const;

    static void pack_rgba(uint32_t& dst, uint8_t r, uint8_t g, uint8_t b, uint8_t a) {
        dst = (uint32_t(r) << 24) | (uint32_t(g) << 16) | (uint32_t(b) << 8) | uint32_t(a);
    }

private:
    struct FrustumPlanes {
        float bnlu = 0, bnlv = 0;
        float bntu = 0, bntw = 0;
        float bnru = 0, bnrv = 0;
        float bnbu = 0, bnbw = 0;
    };

    struct Vec4 { float x, y, z, w; };
    struct Vec3 { float x, y, z; };

    struct MeshVert {
        Vec4 clip;
        Vec3 view_pos;
        Vec3 view_norm;
        float u = 0, v = 0;
        float fixed_shade = 0;
        float face_dot = 0;
        float lod_base = 0;
    };

    struct TriState {
        // Mesh attributes
        bool textured = false;
        bool alpha_test = false;
        bool trans_edge = false;
        bool texture_alpha = false;
        bool poly_alpha = false;
        bool lighting = false;
        bool fixed_shading = false;
        bool smooth_shading = false;
        bool high_priority = false;
        bool layered = false;
        bool trans_layer = false; // false = even (0), true = odd (1)
        bool translator_map = false;
        bool no_los_return = false;
        bool specular = false;
        bool inverted = false;
        bool micro_tex = false;
        int  micro_id = 0;
        int  micro_min_lod = 0;
        int  tex_fmt = 0;
        int  tex_x = 0, tex_y = 0, tex_w = 32, tex_h = 32, tex_page = 0;
        int  wrap_u = 0, wrap_v = 0; // 0=repeat, 1=repeatClamp, 2=mirror
        int  shininess = 0;
        float spec_val = 0;
        float fog_intensity = 1.0f;
        float color_r = 1, color_g = 1, color_b = 1, color_a = 1;
        float orig_col_a = 1;
        float proj_3_2 = NEAR_PLANE;
        int  vp_idx = 0;
        MeshVert v[3];
    };

    struct ViewportState {
        int priority = 0;
        int vp_x = 0, vp_y = 0, vp_w = SCREEN_W, vp_h = SCREEN_H; // GL bottom-up
        float cota = 1.0f;
        Vec3 sun_dir{0, 0, 1};
        float sun_int = 0.0f;
        float ambient_int = 1.0f;
        bool sun_clamp = false;
        bool intensity_clamp = true;
        int los_x = 0, los_y = 0;
        float spot_cx = 0, spot_cy = 0, spot_rx_inv = 1, spot_ry_inv = 1;
        float spot_start = 0, spot_extent = 0;
        Vec3 spot_col{0, 0, 0};
        Vec3 spot_fog_col{0, 0, 0};
        Vec3 fog_col{0, 0, 0};
        float fog_density = 0;
        float fog_start = 0;
        float fog_atten = 0;
        float fog_ambient = 1.0f;
        float scroll_fog = 0;
        float scroll_att = 0;
        Mat4 proj{};
        uint32_t matrix_base = 0;
        uint32_t lod_table_addr = 0;
        FrustumPlanes planes{};
        std::vector<TriState> tris;
    };

    struct CachedVert {
        float pos[3]{0, 0, 0};
        float norm[3]{0, 0, 0};
        uint16_t raw_u = 0, raw_v = 0;
        float u = 0, v = 0;
        float fixed_shade = 0;
    };

    struct NodeAttribs {
        float model_alpha = 1.0f;
        float model_scale = 1.0f;
        bool  disable_cull = false;
        int   tex_off_x = 0;
        int   tex_off_y = 0;
        int   tex_page = 0;
    };

    void store_texture(int level, int x_pos, int y_pos, int width, int height,
                       const uint16_t* data, size_t max_u16, size_t& consumed,
                       bool sixteen_bit, bool write_lsb, bool write_msb);

    const uint32_t* translate_cull(uint32_t addr);
    void init_matrix_stack(uint32_t matrix_base, uint32_t env_idx);
    void mult_matrix(uint32_t matrix_offset);
    void mult_inverse_matrix(uint32_t matrix_offset);
    void translate_matrix(float x, float y, float z);
    void reset_matrix();
    void render_viewport(uint32_t addr, bool sun_clamp);
    void descend_node_ptr(uint32_t node_addr);
    void descend_culling_node(uint32_t addr);
    void descend_pointer_list(uint32_t addr);
    void draw_model(uint32_t model_addr);
    void emit_poly(const uint32_t* hdr, const CachedVert verts[4], int num_verts,
                   const float face_norm[3], const float face_rgba[4], float orig_col_a,
                   float tex_np, bool flip_normals);

    void draw_fog_rect(int vp_x, int vp_y, int vp_w, int vp_h,
                       float r, float g, float b, float a,
                       float atten, float ambient,
                       const Vec3& spot_fog_col,
                       float spot_cx, float spot_cy, float spot_rx_inv, float spot_ry_inv);
    void draw_ambient_fog();
    void draw_scroll_fog();
    void rasterize_tri(const TriState& tri, const ViewportState& vp);
    void shade_fragment(const TriState& tri, const ViewportState& vp,
                        int px, int py, float inv_w, float depth,
                        float u, float v, const Vec3& view_pos,
                        const Vec3& view_norm, float fixed_shade,
                        float face_dot, float lod_base);
    void process_los(int pri);

    std::vector<ViewportState> vps_;
    int active_vp_idx_ = 0;
    Mat4 cur_mat_{};
    std::vector<Mat4> mat_stack_;
    float coord_sys_rot_[16]{};
    uint32_t matrix_base_ = 0;
    uint32_t lod_table_addr_ = 0;
    uint32_t color_table_addr_ = 0x400;
    NodeAttribs cur_attribs_{};
    std::vector<NodeAttribs> attrib_stack_;
    CachedVert prev_verts_[4]{};
    FrustumPlanes cur_planes_{};
};

} // namespace r3d_ref
