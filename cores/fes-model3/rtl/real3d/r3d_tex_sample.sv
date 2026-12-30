// SPDX-License-Identifier: GPL-3.0-or-later
// Sega Model 3 Step 1.0 Real3D texture sampler:
//   - All 12 Step 1.0 texel formats (0..11), matching r3d_ref extract_colour
//   - Wrap modes: 0=repeat, 1=repeatClamp, 2=mirror
//   - Bilinear 4-tap fetch via r3d_tex_cache
//   - MIP_X_BASE/MIP_Y_BASE flat mipmap chain + trilinear blend
//   - Microtexture blending (page ^ 1, 128x128 blocks 0..7)
//   - Alpha-test pixel dilate, inverted, contour discard, and transEdge
// Coordinates and blends use fixed-point arithmetic.
// LOD uses log2(inv_w^2 * lod_base) = 2*log2(inv_w) + log2(lod_base) via r3d_fp32_luts.svh.

module r3d_tex_sample (
    input  logic        clk,
    input  logic        rst,

    // Sample request. Accept on req_valid && !busy. Responses are in order.
    input  logic        req_valid,
    output logic        busy,
    input  logic        tex_page,
    input  logic [10:0] tex_x,
    input  logic [9:0]  tex_y,
    input  logic [2:0]  tex_w_code,     // 0..5 -> 32..1024
    input  logic [2:0]  tex_h_code,
    input  logic [3:0]  tex_fmt,        // 0..11
    input  logic [1:0]  wrap_u,         // 0=repeat, 1=clamp, 2=mirror
    input  logic [1:0]  wrap_v,
    input  logic        alpha_test,
    input  logic        trans_edge,
    input  logic        texture_alpha,
    input  logic        inverted,
    input  logic        micro_tex,
    input  logic [2:0]  micro_id,
    input  logic [1:0]  micro_min_lod,
    input  logic [31:0] u_f32,
    input  logic [31:0] v_f32,
    input  logic [31:0] inv_w_f32,
    input  logic [31:0] lod_base_f32,

    // Cache client port (connected to r3d_tex_cache)
    output logic        tc_req_valid,
    output logic        tc_req_page,
    output logic [10:0] tc_req_x,
    output logic [9:0]  tc_req_y,
    input  logic        tc_busy,
    input  logic        tc_resp_valid,
    input  logic [15:0] tc_resp_texel,
    input  logic [15:0] tc_resp_texel1,
    input  logic [15:0] tc_resp_texel2,
    input  logic [15:0] tc_resp_texel3,

    // Sample output
    output logic        resp_valid,
    output logic [7:0]  out_r,
    output logic [7:0]  out_g,
    output logic [7:0]  out_b,
    output logic [12:0] out_a,
    output logic        out_discard
);

    `include "r3d_fp32_luts.svh"

    // -------------------------------------------------------------------------
    // Exact Step 1.0 flat mipmap bases
    // -------------------------------------------------------------------------
    function automatic logic [10:0] mip_x_base(input logic [3:0] lvl);
        case (lvl)
            4'd0:    mip_x_base = 11'd0;
            4'd1:    mip_x_base = 11'd1024;
            4'd2:    mip_x_base = 11'd1536;
            4'd3:    mip_x_base = 11'd1792;
            4'd4:    mip_x_base = 11'd1920;
            4'd5:    mip_x_base = 11'd1984;
            4'd6:    mip_x_base = 11'd2016;
            4'd7:    mip_x_base = 11'd2032;
            4'd8:    mip_x_base = 11'd2040;
            4'd9:    mip_x_base = 11'd2044;
            4'd10:   mip_x_base = 11'd2046;
            default: mip_x_base = 11'd2047;
        endcase
    endfunction

    function automatic logic [9:0] mip_y_base(input logic [3:0] lvl);
        case (lvl)
            4'd0:    mip_y_base = 10'd0;
            4'd1:    mip_y_base = 10'd512;
            4'd2:    mip_y_base = 10'd768;
            4'd3:    mip_y_base = 10'd896;
            4'd4:    mip_y_base = 10'd960;
            4'd5:    mip_y_base = 10'd992;
            4'd6:    mip_y_base = 10'd1008;
            4'd7:    mip_y_base = 10'd1016;
            4'd8:    mip_y_base = 10'd1020;
            4'd9:    mip_y_base = 10'd1022;
            default: mip_y_base = 10'd1023;
        endcase
    endfunction

    // 5-bit -> 8-bit exact rounded scale (c * 255 + 15) / 31
    function automatic logic [7:0] expand5(input logic [4:0] c);
        case (c)
            5'd0:  expand5 = 8'd0;   5'd1:  expand5 = 8'd8;   5'd2:  expand5 = 8'd16;  5'd3:  expand5 = 8'd25;
            5'd4:  expand5 = 8'd33;  5'd5:  expand5 = 8'd41;  5'd6:  expand5 = 8'd49;  5'd7:  expand5 = 8'd58;
            5'd8:  expand5 = 8'd66;  5'd9:  expand5 = 8'd74;  5'd10: expand5 = 8'd82;  5'd11: expand5 = 8'd90;
            5'd12: expand5 = 8'd99;  5'd13: expand5 = 8'd107; 5'd14: expand5 = 8'd115; 5'd15: expand5 = 8'd123;
            5'd16: expand5 = 8'd132; 5'd17: expand5 = 8'd140; 5'd18: expand5 = 8'd148; 5'd19: expand5 = 8'd156;
            5'd20: expand5 = 8'd165; 5'd21: expand5 = 8'd173; 5'd22: expand5 = 8'd181; 5'd23: expand5 = 8'd189;
            5'd24: expand5 = 8'd197; 5'd25: expand5 = 8'd206; 5'd26: expand5 = 8'd214; 5'd27: expand5 = 8'd222;
            5'd28: expand5 = 8'd230; 5'd29: expand5 = 8'd239; 5'd30: expand5 = 8'd247; default: expand5 = 8'd255;
        endcase
    endfunction

    // Decode all 12 Step 1.0 texel formats -> RGBA8
    function automatic logic [31:0] decode_texel(input logic [3:0] fmt, input logic [15:0] v);
        logic [7:0] r, g, b, a;
        logic [7:0] l8;
        logic [3:0] ln, an;
        r = 8'd0; g = 8'd0; b = 8'd0; a = 8'd0;
        case (fmt)
            4'd0: begin // T1RGB5
                r = expand5(v[14:10]);
                g = expand5(v[9:5]);
                b = expand5(v[4:0]);
                a = v[15] ? 8'd0 : 8'd255;
            end
            4'd1: begin ln = v[3:0];   an = v[7:4];   r = {ln, ln}; g = {ln, ln}; b = {ln, ln}; a = {an, an}; end
            4'd2: begin ln = v[7:4];   an = v[3:0];   r = {ln, ln}; g = {ln, ln}; b = {ln, ln}; a = {an, an}; end
            4'd3: begin ln = v[11:8];  an = v[15:12]; r = {ln, ln}; g = {ln, ln}; b = {ln, ln}; a = {an, an}; end
            4'd4: begin ln = v[15:12]; an = v[11:8];  r = {ln, ln}; g = {ln, ln}; b = {ln, ln}; a = {an, an}; end
            4'd5: begin l8 = v[7:0];   r = l8; g = l8; b = l8; a = (l8 == 8'hFF) ? 8'd0 : 8'd255; end
            4'd6: begin l8 = v[15:8];  r = l8; g = l8; b = l8; a = (l8 == 8'hFF) ? 8'd0 : 8'd255; end
            4'd7: begin // RGBA4
                r = {v[15:12], v[15:12]};
                g = {v[11:8],  v[11:8]};
                b = {v[7:4],   v[7:4]};
                a = {v[3:0],   v[3:0]};
            end
            4'd8:  begin ln = v[3:0];   r = {ln, ln}; g = {ln, ln}; b = {ln, ln}; a = (ln == 4'hF) ? 8'd0 : 8'd255; end
            4'd9:  begin ln = v[7:4];   r = {ln, ln}; g = {ln, ln}; b = {ln, ln}; a = (ln == 4'hF) ? 8'd0 : 8'd255; end
            4'd10: begin ln = v[11:8];  r = {ln, ln}; g = {ln, ln}; b = {ln, ln}; a = (ln == 4'hF) ? 8'd0 : 8'd255; end
            4'd11: begin ln = v[15:12]; r = {ln, ln}; g = {ln, ln}; b = {ln, ln}; a = (ln == 4'hF) ? 8'd0 : 8'd255; end
            default: ;
        endcase
        decode_texel = {r, g, b, a};
    endfunction

    // Wrap coordinates modulo two. Repeat only consumes the
    // fractional bits. Mirror and a detail texture at half scale
    // also use the parity bit. No other integer bits reach the taps.
    // A 1024-wide base needs 10 index bits and 12 filter bits, plus a guard bit.
    // Micro scale can reach 256, requiring eight more bits before
    // selecting the detail coordinates.
    function automatic logic [31:0] f32_to_q31(input logic [31:0] x);
        (* multstyle = "dsp" *) logic [38:0] fine;
        logic [15:0] factor;
        logic [31:0] mag;
        logic [7:0] dist_r;
        dist_r = 8'd150 - x[30:23];
        // A one-hot multiplier shifts within each 16-bit group.
        // Bit 38 holds the hidden one when the fine shift is zero.
        factor = 16'h8000 >> dist_r[3:0];
        fine = {1'b1, x[22:0]} * factor;
        case (dist_r[5:4])
            2'd0: mag = {fine[15:0], 16'd0};
            2'd1: mag = fine[31:0];
            2'd2: mag = {9'd0, fine[38:16]};
            2'd3: mag = {25'd0, fine[38:32]};
        endcase
        if (|dist_r[7:6]) mag = '0;
        f32_to_q31 = x[31] ? -mag : mag;
    endfunction

    // The main table gives log2(1+i/256). For each group of 16 indices
    // and each subinterval j, take the rounded midpoint of the extreme
    // Q12 residuals log2(1+(i+r)/256) - table[i] at r=j/16,(j+1)/16.
    // Preserve the first entry. Cap the rest at the smallest table step
    // in the group so the approximation never goes backwards.
    function automatic logic signed [21:0] f32_log2_q12(input logic [31:0] x);
        localparam logic [4:0] RESIDUAL [0:15][0:15] = '{
            '{5'd0, 5'd2, 5'd3, 5'd5, 5'd6, 5'd8, 5'd9, 5'd10, 5'd12, 5'd13, 5'd15, 5'd16, 5'd17, 5'd19, 5'd20, 5'd21},
            '{5'd0, 5'd2, 5'd3, 5'd5, 5'd6, 5'd7, 5'd9, 5'd10, 5'd11, 5'd13, 5'd14, 5'd15, 5'd17, 5'd18, 5'd19, 5'd20},
            '{5'd0, 5'd2, 5'd3, 5'd4, 5'd6, 5'd7, 5'd8, 5'd9, 5'd11, 5'd12, 5'd13, 5'd14, 5'd16, 5'd17, 5'd18, 5'd19},
            '{5'd0, 5'd2, 5'd3, 5'd4, 5'd5, 5'd6, 5'd8, 5'd9, 5'd10, 5'd11, 5'd12, 5'd14, 5'd15, 5'd16, 5'd17, 5'd18},
            '{5'd0, 5'd2, 5'd3, 5'd4, 5'd5, 5'd6, 5'd7, 5'd8, 5'd10, 5'd11, 5'd12, 5'd13, 5'd14, 5'd15, 5'd16, 5'd17},
            '{5'd0, 5'd2, 5'd3, 5'd4, 5'd5, 5'd6, 5'd7, 5'd8, 5'd9, 5'd10, 5'd11, 5'd13, 5'd14, 5'd15, 5'd16, 5'd17},
            '{5'd0, 5'd2, 5'd3, 5'd4, 5'd5, 5'd6, 5'd7, 5'd8, 5'd9, 5'd10, 5'd11, 5'd12, 5'd13, 5'd14, 5'd15, 5'd16},
            '{5'd0, 5'd1, 5'd2, 5'd3, 5'd4, 5'd5, 5'd6, 5'd7, 5'd8, 5'd9, 5'd10, 5'd11, 5'd12, 5'd13, 5'd14, 5'd15},
            '{5'd0, 5'd1, 5'd2, 5'd3, 5'd4, 5'd5, 5'd6, 5'd7, 5'd8, 5'd9, 5'd10, 5'd11, 5'd12, 5'd13, 5'd14, 5'd14},
            '{5'd0, 5'd1, 5'd2, 5'd3, 5'd4, 5'd5, 5'd6, 5'd7, 5'd8, 5'd9, 5'd9, 5'd10, 5'd11, 5'd12, 5'd13, 5'd14},
            '{5'd0, 5'd1, 5'd2, 5'd3, 5'd4, 5'd5, 5'd6, 5'd7, 5'd7, 5'd8, 5'd9, 5'd10, 5'd11, 5'd12, 5'd13, 5'd13},
            '{5'd0, 5'd1, 5'd2, 5'd3, 5'd4, 5'd5, 5'd5, 5'd6, 5'd7, 5'd8, 5'd9, 5'd10, 5'd11, 5'd11, 5'd12, 5'd13},
            '{5'd0, 5'd1, 5'd2, 5'd3, 5'd4, 5'd4, 5'd5, 5'd6, 5'd7, 5'd8, 5'd8, 5'd9, 5'd10, 5'd11, 5'd12, 5'd12},
            '{5'd0, 5'd1, 5'd2, 5'd3, 5'd3, 5'd4, 5'd5, 5'd6, 5'd7, 5'd7, 5'd8, 5'd9, 5'd10, 5'd11, 5'd11, 5'd12},
            '{5'd0, 5'd1, 5'd2, 5'd3, 5'd3, 5'd4, 5'd5, 5'd6, 5'd6, 5'd7, 5'd8, 5'd9, 5'd9, 5'd10, 5'd11, 5'd11},
            '{5'd0, 5'd1, 5'd2, 5'd3, 5'd3, 5'd4, 5'd5, 5'd6, 5'd6, 5'd7, 5'd8, 5'd8, 5'd9, 5'd10, 5'd11, 5'd11}
        };
        logic signed [9:0] e_unb;
        logic [23:0] lut_v;
        logic [4:0] delta;
        e_unb = {2'b00, x[30:23]} - 10'sd127;
        lut_v = log2_lut(x[22:15]);
        delta = RESIDUAL[x[22:19]][x[14:11]];
        f32_log2_q12 = {e_unb, lut_v[23:12]} + {17'd0, delta} + {21'd0, lut_v[11]};
    endfunction

    // The Q12 weight ranges from zero to one inclusive. Use one
    // signed product per channel and round once at each blend.
    function automatic logic [7:0] lerp8(input logic [7:0] a, input logic [7:0] b, input logic [12:0] t);
        logic signed [9:0]  diff;
        (* multstyle = "dsp" *) logic signed [23:0] prod;
        logic signed [23:0] res;
        diff = $signed({2'b00, b}) - $signed({2'b00, a});
        prod = diff * $signed({1'b0, t}) + 24'sd2048;
        res  = $signed({16'd0, a}) + (prod >>> 12);
        // A convex combination of two bytes stays in the byte range.
        lerp8 = res[7:0];
    endfunction

    function automatic logic [23:0] lerp_rgb(input logic [31:8] a, b, input logic [12:0] t);
        return {lerp8(a[31:24], b[31:24], t),
                lerp8(a[23:16], b[23:16], t),
                lerp8(a[15:8], b[15:8], t)};
    endfunction

    // Keep Q12 alpha across both bilinear steps and the level blend.
    // Quantising to a byte at each step can turn a discarded tap into
    // a depth-writing pixel near the 1/32 coverage threshold.
    function automatic logic [12:0] expand_a(input logic [7:0] a);
        // Exact round(a * 4096 / 255) over the byte range.
        return {1'b0, a, a[7:4]} + 13'(a[3]);
    endfunction
    function automatic logic [12:0] lerp_a(input logic [12:0] a, b, input logic [12:0] t);
        logic signed [13:0] diff;
        (* multstyle = "dsp" *) logic signed [27:0] prod;
        diff = $signed({1'b0, b}) - $signed({1'b0, a});
        prod = diff * $signed({1'b0, t}) + 28'sd2048;
        return a + prod[24:12];
    endfunction

    // Scale into texel space with 13 fractional bits. The normal
    // level multiplies by 2^log_sz. Detail multiplies by 128 and
    // 2^(scale-2). Both use the same right shift from Q31.
    task automatic calc_tex_loc(
        input  logic [1:0]  wmode,
        input  logic [3:0]  log_sz,
        input  logic [31:0] uv,
        input  logic        detail,
        input  logic [3:0]  scale,
        output logic [10:0] i0,
        output logic [10:0] i1,
        output logic [12:0] frac_q12
    );
        logic [31:0] phase;
        logic [4:0] shift;
        logic [23:0] scaled;
        logic [15:0] weight;
        (* multstyle = "dsp" *) logic [30:0] hi, lo;
        logic [11:0] fl;
        logic [10:0] sz_mask;
        sz_mask = (11'd1 << log_sz) - 11'd1;

        // Detail repeats with the interval parity bit at half scale.
        // Mirroring operates on the original Q1.23 base coordinate.
        phase = {detail && uv[31], uv[30:0]};
        if (wmode == 2'd2 && uv[31])
            phase[31:8] = 24'h800000 - {1'b0, uv[30:8]};
        shift = detail ? 5'd13 - {1'b0, scale} : 5'd18 - {1'b0, log_sz};
        // Both halfwords move by the same amount. A one-hot weight
        // leaves their contributions disjoint, including at a seam.
        weight = 16'h8000 >> shift[3:0];
        hi = phase[31:16] * weight;
        lo = phase[15:0] * weight;
        scaled = shift[4] ? {8'd0, hi[30:15]} :
                            {hi[22:0], 1'b0} | {8'd0, lo[30:15]};

        // Subtract half a texel by toggling the top fractional bit
        // and borrowing one from the index if that bit was clear.
        fl = {1'b0, scaled[23:13]} - {11'd0, !scaled[12]};
        frac_q12 = {1'b0, !scaled[12], scaled[11:1]} + {12'd0, scaled[0]};

        if (wmode == 2'd0) begin
            // Repeat (modulo power-of-2 size)
            i0 = fl[10:0] & sz_mask;
            i1 = (fl[10:0] + 11'd1) & sz_mask;
        end else begin
            // The wrapped coordinate is in [0,1]. After the half
            // texel offset, floor is in [-1, size-1].
            i0 = fl[11] ? 11'd0 : fl[10:0];
            i1 = fl[10:0] == sz_mask ? sz_mask : fl[10:0] + 11'd1;
        end
    endtask

    // -------------------------------------------------------------------------
    // First stage converts one axis per clock. Hold the unconsumed V
    // and LOD inputs until the coordinate stage has accepted the pair.
    typedef struct packed {
        logic page;
        logic [10:0] tx;
        logic [9:0] ty;
        logic [2:0] twc, thc;
        logic [3:0] fmt;
        logic [1:0] wu, wv;
        logic at, te, ta, inv, micro;
        logic [2:0] mid;
        logic [1:0] mml;
    } settings_t;

    settings_t prep, cfg;
    logic prep_valid, prep_bad;
    logic [31:0] prep_uq, r_uq, r_vq;
    logic signed [21:0] prep_log;
    logic signed [15:0] r_lod_q8;
    logic [31:0] prep_v, prep_lb;
    wire [31:0] q31_res = f32_to_q31(prep_valid ? prep_v : u_f32);
    wire signed [21:0] log2_res = f32_log2_q12(prep_valid ? prep_lb : inv_w_f32);
    assign busy = prep_valid;

    // One bilinear group per level. The second group is either the
    // adjacent mip level or the detail texture, never both.
    logic setup_valid, pass, second_is_micro;
    logic [3:0] i_level;
    logic [8:0] blend_t;
    logic [12:0] fx, fy;
    logic [10:0] lx, i0, i1;
    logic [9:0] ly, j0, j1;
    logic page;

    // Calculate U and V in parallel, once per level.
    logic [3:0]         st_num_lvls, st_min_dim_log, st_lvl_i, st_level;
    logic signed [15:0] st_max_lod_q8, st_f_lvl;
    logic [8:0]         st_frac_l;
    logic [1:0]         loc_wu, loc_wv;
    logic [3:0]         loc_lu, loc_lv;
    logic [10:0]        loc_o0, loc_o1, loc_p0, loc_p1;
    logic [12:0]        loc_f, loc_g;
    logic [10:0]        st_cur_lx;
    logic [9:0]         st_cur_ly;
    logic               st_cur_page;

    always_comb begin
        logic [3:0] sc_sh_u, sc_sh_v, msh;
        st_min_dim_log = {1'b0, (cfg.twc < cfg.thc) ? cfg.twc : cfg.thc} + 4'd5;
        st_num_lvls    = (st_min_dim_log >= 4'd1) ? (st_min_dim_log - 4'd1) : 4'd0;
        st_max_lod_q8  = {4'd0, st_num_lvls, 8'd0};
        if (r_lod_q8 <= 16'sd0)             st_f_lvl = 16'sd0;
        else if (r_lod_q8 >= st_max_lod_q8) st_f_lvl = st_max_lod_q8;
        else                                st_f_lvl = r_lod_q8;
        st_lvl_i  = st_f_lvl[11:8];
        st_frac_l = {1'b0, st_f_lvl[7:0]};
        st_level  = pass ? i_level + 4'd1 : st_lvl_i;

        case (cfg.mml)
            2'd0:    msh = 4'd1;
            2'd1:    msh = 4'd2;
            2'd2:    msh = 4'd4;
            default: msh = 4'd8;
        endcase
        sc_sh_u = {1'b0, cfg.twc} + msh;
        sc_sh_v = {1'b0, cfg.thc} + msh;

        if (!pass || !second_is_micro) begin
            loc_wu      = cfg.wu;
            loc_wv      = cfg.wv;
            loc_lu      = (({1'b0, cfg.twc} + 4'd5) > st_level) ? (({1'b0, cfg.twc} + 4'd5) - st_level) : 4'd0;
            loc_lv      = (({1'b0, cfg.thc} + 4'd5) > st_level) ? (({1'b0, cfg.thc} + 4'd5) - st_level) : 4'd0;
            st_cur_page = cfg.page;
            st_cur_lx   = mip_x_base(st_level) + (cfg.tx >> st_level);
            st_cur_ly   = mip_y_base(st_level) + (cfg.ty >> st_level);
        end else begin
            loc_wu      = 2'd0;
            loc_wv      = 2'd0;
            loc_lu      = 4'd7;
            loc_lv      = 4'd7;
            st_cur_page = ~cfg.page;
            st_cur_lx   = cfg.mid[1] ? 11'd128 : 11'd0;
            st_cur_ly   = {1'b0, cfg.mid[2], cfg.mid[0], 7'd0};
        end

        calc_tex_loc(loc_wu, loc_lu, r_uq, pass && second_is_micro, sc_sh_u,
                     loc_o0, loc_o1, loc_f);
        calc_tex_loc(loc_wv, loc_lv, r_vq, pass && second_is_micro, sc_sh_v,
                     loc_p0, loc_p1, loc_g);
    end

    function automatic logic [31:0] dilate_rgb(input logic [31:0] dst, input logic [31:0] src);
        dilate_rgb = (src[7:0] > dst[7:0]) ? {src[31:8], dst[7:0]} : dst;
    endfunction

    typedef struct packed {
        logic at, te, ta, inv, pass, second;
        logic [12:0] fx, fy;
        logic [8:0] blend;
    } filter_t;
    typedef struct packed {
        filter_t filt;
        logic [3:0] fmt;
        logic [1:0] tap;
        logic pair_ok, column_ok;
    } tap_t;

    // Fetch the whole footprint at once inside a tile. At tile
    // boundaries and wrap seams, use either axis that still fits.
    // The address and filter metadata advance on the same acceptance.
    logic level_valid, level_pass, level_second;
    logic [3:0] level_fmt;
    logic [3:0] level_flags;
    logic issue_valid, issue_page;
    logic [1:0] issue_idx;
    logic [10:0] x0, x1;
    logic [9:0] y0, y1;
    logic [3:0] issue_fmt;
    filter_t issue_filter;
    wire pair_ok = (x1 == x0 + 11'd1) && !(&x0[3:0]);
    wire column_ok = (y1 == y0 + 10'd1) && !(&y0[3:0]);
    assign tc_req_valid = issue_valid;
    assign tc_req_page = issue_page;
    assign tc_req_x = issue_idx[0] ? x1 : x0;
    assign tc_req_y = issue_idx[1] ? y1 : y0;
    wire advance_tap = issue_valid && !tc_busy;
    wire last_tap = advance_tap && (column_ok || issue_idx[1]) &&
                                     (pair_ok || issue_idx[0]);
    wire advance_level = level_valid && (!issue_valid || last_tap);
    wire advance_setup = setup_valid && (!level_valid || advance_level);
    // A sub-step blend contributes nothing. Only request a detail map
    // when its quantised weight is nonzero.
    wire [15:0] detail_weight = (16'd0 - r_lod_q8) >> ({2'd0, cfg.mml} + 4'd1);
    wire use_detail = cfg.micro && r_lod_q8[15] && detail_weight != 0;
    wire do_second = st_frac_l != 0 || use_detail;
    wire last_level = advance_setup && (pass || !do_second);
    wire accept_pair = prep_valid && (!setup_valid || last_level);

    always_ff @(posedge clk) begin
        if (rst) begin
            prep_valid <= 1'b0;
            level_valid <= 1'b0;
            setup_valid <= 1'b0;
            issue_valid <= 1'b0;
            issue_idx <= 0;
        end else begin
            if (req_valid && !busy) begin
                prep <= {tex_page, tex_x, tex_y,
                         tex_w_code >= 6 ? 3'd0 : tex_w_code,
                         tex_h_code >= 6 ? 3'd0 : tex_h_code,
                         tex_fmt, wrap_u, wrap_v, alpha_test, trans_edge,
                         texture_alpha, inverted, micro_tex, micro_id, micro_min_lod};
                prep_uq <= q31_res;
                prep_v <= v_f32;
                prep_lb <= lod_base_f32;
                prep_log <= log2_res;
                prep_bad <= inv_w_f32[31] || inv_w_f32[30:23] == 0 ||
                            lod_base_f32[31] || lod_base_f32[30:23] == 0;
                prep_valid <= 1'b1;
            end
            if (accept_pair) begin
                logic signed [21:0] l_sum;
                // Keep the full exponent through the sum, round once
                // to Q8 and saturate outside the useful mip/detail range.
                l_sum = 22'sd8 - (prep_log <<< 1) - log2_res;
                cfg <= prep;
                r_uq <= prep_uq;
                r_vq <= q31_res;
                if (prep_bad) r_lod_q8 <= 16'sd0;
                else if (l_sum > 22'sd131072) r_lod_q8 <= 16'sd8192;
                else if (l_sum < -22'sd131072) r_lod_q8 <= -16'sd8192;
                else r_lod_q8 <= l_sum[19:4];
                prep_valid <= 1'b0;
                pass <= 1'b0;
                setup_valid <= 1'b1;
            end else if (advance_setup) begin
                pass <= 1'b1;
                setup_valid <= !last_level;
            end
            if (advance_setup) begin
                level_valid <= 1'b1;
                level_pass <= pass;
                level_second <= do_second;
                level_flags <= {cfg.at, cfg.te, cfg.ta, cfg.inv};
                level_fmt <= cfg.fmt;
                if (!pass) begin
                    i_level <= st_lvl_i;
                    if (st_frac_l != 0) begin
                        second_is_micro <= 1'b0;
                        blend_t <= st_frac_l;
                    end else if (use_detail) begin
                        second_is_micro <= 1'b1;
                        blend_t <= detail_weight > 128 ? 9'd128 : detail_weight[8:0];
                    end else begin
                        second_is_micro <= 1'b0;
                        blend_t <= 0;
                    end
                end
                page <= st_cur_page;
                lx <= st_cur_lx;
                ly <= st_cur_ly;
                i0 <= loc_o0;
                i1 <= loc_o1;
                fx <= loc_f;
                j0 <= loc_p0[9:0];
                j1 <= loc_p1[9:0];
                fy <= loc_g;
            end else if (advance_level) begin
                level_valid <= 1'b0;
            end

            if (advance_level) begin
                issue_valid <= 1'b1;
                issue_idx <= 0;
                issue_page <= page;
                issue_fmt <= level_fmt;
                issue_filter <= {level_flags, level_pass, level_second, fx, fy, blend_t};
                x0 <= lx + i0;
                x1 <= lx + i1;
                y0 <= ly + j0;
                y1 <= ly + j1;
            end else if (advance_tap) begin
                issue_valid <= !last_tap;
                issue_idx <= issue_idx + (pair_ok ? 2'd2 : 2'd1);
            end
        end
    end

    // The cache can queue 31 lookups plus its lookup and response
    // stages. Keep the matching filter metadata in request order.
    (* ramstyle = "MLAB, no_rw_check" *) tap_t filters [0:63];
    logic [5:0] filter_put, filter_get;
    wire tap_t reply = filters[filter_get];
    always_ff @(posedge clk) begin
        if (rst) begin
            filter_put <= '0;
            filter_get <= '0;
        end else begin
            if (advance_tap) begin
                filters[filter_put] <= {issue_filter, issue_fmt, issue_idx, pair_ok, column_ok};
                filter_put <= filter_put + 1'b1;
            end
            if (tc_resp_valid) filter_get <= filter_get + 1'b1;
        end
    end
    logic [31:0] taps [0:3];
    logic group_valid;
    filter_t group_filter;
    always_ff @(posedge clk) begin
        group_valid <= !rst && tc_resp_valid &&
                       (reply.column_ok || reply.tap[1]) && (reply.pair_ok || reply.tap[0]);
        if (tc_resp_valid) begin
            taps[reply.tap] <= decode_texel(reply.fmt, tc_resp_texel);
            if (reply.pair_ok)
                taps[{reply.tap[1], 1'b1}] <= decode_texel(reply.fmt, tc_resp_texel1);
            if (reply.column_ok)
                taps[{1'b1, reply.tap[0]}] <= decode_texel(reply.fmt, tc_resp_texel2);
            if (reply.pair_ok && reply.column_ok)
                taps[3] <= decode_texel(reply.fmt, tc_resp_texel3);
            group_filter <= reply.filt;
        end
    end

    // Preserve the ordered alpha dilations, including ties. Round both
    // horizontal interpolations before the vertical and level blends.
    logic [31:0] dilated [0:3];
    logic [31:8] h0, h1, level_colour, base_colour, colour;
    logic [12:0] a0, a1, level_a, base_a, alpha;
    filter_t d_tag, h_tag, v_tag, out_tag;
    logic d_valid, h_valid, v_valid, out_valid;
    always_ff @(posedge clk) begin
        logic [31:0] p00, p10, p01, p11;
        d_valid <= !rst && group_valid;
        h_valid <= !rst && d_valid;
        v_valid <= !rst && h_valid;
        out_valid <= !rst && v_valid && (v_tag.pass || !v_tag.second);
        d_tag <= group_filter;
        h_tag <= d_tag;
        v_tag <= h_tag;
        out_tag <= v_tag;

        p00 = taps[0]; p10 = taps[1]; p01 = taps[2]; p11 = taps[3];
        if (group_filter.at) begin
            p10 = dilate_rgb(p10, p00); p01 = dilate_rgb(p01, p00);
            p00 = dilate_rgb(p00, p10); p11 = dilate_rgb(p11, p10);
            p00 = dilate_rgb(p00, p01); p11 = dilate_rgb(p11, p01);
            p01 = dilate_rgb(p01, p11); p10 = dilate_rgb(p10, p11);
        end
        dilated[0] <= p00; dilated[1] <= p10;
        dilated[2] <= p01; dilated[3] <= p11;
        h0 <= lerp_rgb(dilated[0][31:8], dilated[1][31:8], d_tag.fx);
        h1 <= lerp_rgb(dilated[2][31:8], dilated[3][31:8], d_tag.fx);
        level_colour <= lerp_rgb(h0, h1, h_tag.fy);
        a0 <= lerp_a(expand_a(dilated[0][7:0]), expand_a(dilated[1][7:0]), d_tag.fx);
        a1 <= lerp_a(expand_a(dilated[2][7:0]), expand_a(dilated[3][7:0]), d_tag.fx);
        level_a <= lerp_a(a0, a1, h_tag.fy);
        if (v_valid && !v_tag.pass) begin
            base_colour <= level_colour;
            base_a <= level_a;
        end
        colour <= v_tag.pass ? lerp_rgb(base_colour, level_colour, {v_tag.blend, 4'd0}) : level_colour;
        alpha <= v_tag.pass ? lerp_a(base_a, level_a, {v_tag.blend, 4'd0}) : level_a;
    end

    always_ff @(posedge clk) begin
        resp_valid <= !rst && out_valid;
        out_r <= out_tag.inv ? ~colour[31:24] : colour[31:24];
        out_g <= out_tag.inv ? ~colour[23:16] : colour[23:16];
        out_b <= out_tag.inv ? ~colour[15:8] : colour[15:8];
        out_a <= ((out_tag.at && !out_tag.te && alpha >= expand_a(8'd32)) ||
                  (!out_tag.ta && !out_tag.at)) ? 13'd4096 : alpha;
        out_discard <= out_tag.at && !out_tag.te && alpha < expand_a(8'd32);
    end
endmodule
