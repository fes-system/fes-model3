// SPDX-License-Identifier: GPL-3.0-or-later
// Shared types and constants for the Sega Model 3 Step 1.0 Real3D renderer.

package r3d_pkg;

    localparam int R3D_SCREEN_W = 496;
    localparam int R3D_SCREEN_H = 384;
    localparam logic [31:0] R3D_NEAR_PLANE       = 32'h3a83126f; // 1e-3f
    localparam logic [31:0] R3D_LAYER_DEPTH_BIAS = 32'h3f804000; // 1.0 + 1/512

    // Memory sizes in 32-bit words (Step 1.0)
    localparam logic [23:0] R3D_CULL_LO_BASE = 24'h000000;
    localparam logic [23:0] R3D_CULL_HI_BASE = 24'h800000;
    localparam logic [23:0] R3D_VP_ROOT      = 24'h800000;

    // Area-folded FP32 ALU opcodes
    typedef enum logic [3:0] {
        FP32_ADD   = 4'd0,
        FP32_SUB   = 4'd1,
        FP32_MUL   = 4'd2,
        FP32_RCP   = 4'd3,
        FP32_RSQRT = 4'd4,
        FP32_LOG2  = 4'd5,
        FP32_ITOF  = 4'd6,
        FP32_FTOI  = 4'd7,
        FP32_PF16  = 4'd8,
        FP32_CMP   = 4'd9
    } r3d_fp32_op_t;

    // 16-bit unsigned Real3D ProFloat -> IEEE-754 FP32 (matches Supermodel R3DFloat.cpp):
    // ConvertProFloat(uint32(pf) << 15): sign=0, exp=pf[15:10], mant={pf[9:0], 13'd0}.
    function automatic logic [31:0] r3d_pf16_to_f32(input logic [15:0] pf);
        logic [5:0] pe;
        logic [7:0] exp;
        pe = pf[15:10];
        if (pe <= 6'd31) exp = 8'd127 + {2'b00, pe};
        else             exp = 8'd63  + {2'b00, pe}; // 127 - 64 + pe
        r3d_pf16_to_f32 = {1'b0, exp, pf[9:0], 13'd0};
    endfunction

    // Viewport state exported from r3d_geom to r3d_raster
    typedef struct packed {
        logic [1:0]  priority_lvl;
        logic [15:0] vp_x;
        logic [15:0] vp_y;
        logic [15:0] vp_w;
        logic [15:0] vp_h;
        logic [31:0] cota;
        logic [31:0] sun_dir_x;
        logic [31:0] sun_dir_y;
        logic [31:0] sun_dir_z;
        logic [31:0] sun_int;
        logic [31:0] ambient_int;
        logic        sun_clamp;
        logic [15:0] los_x;
        logic [15:0] los_y;
        // Position in eighths and integer scales capped at eight.
        logic [15:0] spot_x8, spot_y8;
        logic [3:0] spot_rx, spot_ry;
        logic [31:0] spot_start;
        logic [31:0] spot_extent;
        logic [2:0]  spot_col;
        logic [2:0]  spot_fog_col;
        logic [7:0]  fog_r;
        logic [7:0]  fog_g;
        logic [7:0]  fog_b;
        logic [31:0] fog_density;
        logic [31:0] fog_start;
        logic [7:0]  fog_atten;
        logic [7:0]  fog_ambient;
        logic [7:0]  scroll_fog;
        logic [7:0]  scroll_att;
    } r3d_vp_t;

    // Clipped screen-space triangle vertex
    typedef struct packed {
        logic [31:0] sx;
        logic [31:0] sy;
        logic [31:0] inv_w;
        logic [31:0] u;
        logic [31:0] v;
        logic [31:0] shade;    // dot(sun, view_norm) (smooth), fixed_shade, or flat sun_f
        logic [31:0] view_z;
        logic [31:0] face_dot;
        logic [31:0] lod_base;
    } r3d_svert_t;

    // Clipped screen-space triangle emitted by r3d_geom to r3d_raster
    typedef struct packed {
        r3d_svert_t  v0;
        r3d_svert_t  v1;
        r3d_svert_t  v2;
        logic        textured;
        logic        alpha_test;
        logic        trans_edge;
        logic        texture_alpha;
        logic        poly_alpha;
        logic        lighting;
        logic        fixed_shading;
        logic        smooth_shading;
        logic        high_priority;
        logic        layered;
        logic        trans_layer;
        logic        translator_map;
        logic        no_los_return;
        logic        specular;
        logic        inverted;
        logic        micro_tex;
        logic [2:0]  micro_id;
        logic [1:0]  micro_min_lod;
        logic [3:0]  tex_fmt;
        // Texture origins are always aligned to 32 texels.
        logic [10:5] tex_x;
        logic [9:5]  tex_y;
        logic [2:0]  tex_w_code;
        logic [2:0]  tex_h_code;
        logic        tex_page;
        logic [1:0]  wrap_u;
        logic [1:0]  wrap_v;
        logic [1:0]  shininess;
        logic [5:0]  spec_val;
        logic [4:0]  fog_mod;
        logic [7:0]  col_r;
        logic [7:0]  col_g;
        logic [7:0]  col_b;
        logic [31:0] col_a;       // float: (face_alpha / 255) * model_alpha
        logic [7:0]  orig_col_a;  // raw face_alpha 0..255
        logic [31:0] flat_spec_rz;
    } r3d_tri_t;

endpackage
