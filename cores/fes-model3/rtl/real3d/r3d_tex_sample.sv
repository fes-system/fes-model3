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
    output logic [7:0]  out_a,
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

    // Approximate FP32 -> Q15.16 signed fixed-point (wraps integer modulo 2^15 for repeat/mirror)
    function automatic logic signed [31:0] f32_to_q16(input logic [31:0] x);
        logic        sgn;
        logic [7:0]  exp;
        logic [23:0] mant;
        logic signed [9:0] sh;
        logic [31:0] mag;
        sgn  = x[31];
        exp  = x[30:23];
        mant = {1'b1, x[22:0]};
        if (exp == 8'd0) begin
            f32_to_q16 = 32'sd0;
        end else begin
            // Value = mant * 2^(exp - 127 - 23); Q16 = mant * 2^(exp - 134)
            sh = {2'b00, exp} - 10'sd134;
            if (sh >= 10'sd32) begin
                mag = 32'd0; // huge multiple of 2^16 -> wraps to 0 mod 2^16
            end else if (sh >= 10'sd0) begin
                mag = {8'd0, mant} << sh[4:0];
            end else if (sh > -10'sd24) begin
                logic [9:0] rsh;
                rsh = -sh;
                mag = {8'd0, mant} >> rsh[4:0];
            end else begin
                mag = 32'd0;
            end
            f32_to_q16 = sgn ? (32'sd0 - $signed(mag)) : $signed(mag);
        end
    endfunction

    // Compute approximate signed Q8.8 log2(x) for positive normal FP32 x
    function automatic logic signed [15:0] f32_log2_q8(input logic [31:0] x);
        logic signed [9:0] e_unb;
        logic [7:0] frac;
        logic [23:0] lut_v;
        e_unb = {2'b00, x[30:23]} - 10'sd127;
        lut_v = log2_lut(x[22:15]);
        // Round Q0.24 to Q0.8 (with simple rounding)
        frac  = lut_v[23:16];
        f32_log2_q8 = {e_unb[7:0], 8'd0} + {8'd0, frac};
    endfunction

    // Linear blend of two 8-bit channels with 8-bit weight t (0..255; 256 -> exact b)
    // Uses 1 signed 9x9 multiply instead of 2 unsigned 9x9 multiplies.
    function automatic logic [7:0] lerp8(input logic [7:0] a, input logic [7:0] b, input logic [8:0] t);
        logic signed [9:0]  diff;
        (* multstyle = "dsp" *) logic signed [19:0] prod;
        logic signed [19:0] res;
        diff = $signed({2'b00, b}) - $signed({2'b00, a});
        prod = diff * $signed({1'b0, t}) + 20'sd128;
        res  = $signed({12'd0, a}) + (prod >>> 8);
        // A convex combination of two bytes stays in the byte range.
        lerp8 = res[7:0];
    endfunction

    function automatic logic [31:0] lerp_rgba(input logic [31:0] c0, input logic [31:0] c1, input logic [8:0] t);
        lerp_rgba = {
            lerp8(c0[31:24], c1[31:24], t),
            lerp8(c0[23:16], c1[23:16], t),
            lerp8(c0[15:8],  c1[15:8],  t),
            lerp8(c0[7:0],   c1[7:0],   t)
        };
    endfunction

    // Compute bilinear tap indices i0, i1 and Q0.8 frac from Q15.16 coord and log2(size)
    task automatic calc_tex_loc(
        input  logic [1:0]         wmode,
        input  logic [3:0]         log_sz,  // 0..10 (size = 1 << log_sz)
        input  logic signed [31:0] q_coord,
        output logic [10:0]        i0,
        output logic [10:0]        i1,
        output logic [8:0]         frac_q8
    );
        logic [16:0] s_q16;    // [0, 1.0] in Q1.16
        logic [26:0] tc_full;  // s * size - 0.5 in signed Q11.16
        logic signed [27:0] tc_s;
        logic signed [11:0] fl;
        logic [10:0] sz_mask;
        sz_mask = (11'd1 << log_sz) - 11'd1;

        if (wmode == 2'd2) begin
            // Mirror: odd integer flips frac
            if (q_coord[16]) begin
                s_q16 = (q_coord[15:0] == 16'd0) ? 17'h10000 : (17'h10000 - {1'b0, q_coord[15:0]});
            end else begin
                s_q16 = {1'b0, q_coord[15:0]};
            end
        end else begin
            s_q16 = {1'b0, q_coord[15:0]};
        end

        tc_full = {10'd0, s_q16} << log_sz;
        tc_s    = $signed({1'b0, tc_full}) - 28'sd32768; // subtract 0.5 in Q16
        fl      = tc_s[27:16];
        frac_q8 = {1'b0, tc_s[15:8]};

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
    logic signed [31:0] prep_uq, r_uq, r_vq;
    logic signed [15:0] prep_log, r_lod_q8;
    logic [31:0] prep_v, prep_lb;
    wire signed [31:0] q16_res = f32_to_q16(prep_valid ? prep_v : u_f32);
    wire signed [15:0] log2_res = f32_log2_q8(prep_valid ? prep_lb : inv_w_f32);
    assign busy = prep_valid;

    // One bilinear group per level. The second group is either the
    // adjacent mip level or the detail texture, never both.
    logic setup_valid, pass, second_is_micro;
    logic [3:0] i_level;
    logic [8:0] blend_t, fx, fy;
    logic [10:0] lx, i0, i1;
    logic [9:0] ly, j0, j1;
    logic page;

    // Calculate U and V in parallel, once per level.
    logic [3:0]         st_num_lvls, st_min_dim_log, st_lvl_i, st_lvl2;
    logic signed [15:0] st_max_lod_q8, st_f_lvl;
    logic [8:0]         st_frac_l;
    logic [1:0]         loc_wu, loc_wv;
    logic [3:0]         loc_lu, loc_lv;
    logic signed [31:0] loc_qu, loc_qv;
    logic [10:0]        loc_o0, loc_o1, loc_p0, loc_p1;
    logic [8:0]         loc_f, loc_g;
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
        st_lvl2   = i_level + 4'd1;

        case (cfg.mml)
            2'd0:    msh = 4'd1;
            2'd1:    msh = 4'd2;
            2'd2:    msh = 4'd4;
            default: msh = 4'd8;
        endcase
        sc_sh_u = {1'b0, cfg.twc} + msh;
        sc_sh_v = {1'b0, cfg.thc} + msh;

        if (!pass) begin
            loc_wu      = cfg.wu;
            loc_wv      = cfg.wv;
            loc_lu      = (({1'b0, cfg.twc} + 4'd5) > st_lvl_i) ? (({1'b0, cfg.twc} + 4'd5) - st_lvl_i) : 4'd0;
            loc_lv      = (({1'b0, cfg.thc} + 4'd5) > st_lvl_i) ? (({1'b0, cfg.thc} + 4'd5) - st_lvl_i) : 4'd0;
            loc_qu      = r_uq;
            loc_qv      = r_vq;
            st_cur_page = cfg.page;
            st_cur_lx   = mip_x_base(st_lvl_i) + (cfg.tx >> st_lvl_i);
            st_cur_ly   = mip_y_base(st_lvl_i) + (cfg.ty >> st_lvl_i);
        end else if (!second_is_micro) begin
            loc_wu      = cfg.wu;
            loc_wv      = cfg.wv;
            loc_lu      = (({1'b0, cfg.twc} + 4'd5) > st_lvl2) ? (({1'b0, cfg.twc} + 4'd5) - st_lvl2) : 4'd0;
            loc_lv      = (({1'b0, cfg.thc} + 4'd5) > st_lvl2) ? (({1'b0, cfg.thc} + 4'd5) - st_lvl2) : 4'd0;
            loc_qu      = r_uq;
            loc_qv      = r_vq;
            st_cur_page = cfg.page;
            st_cur_lx   = mip_x_base(st_lvl2) + (cfg.tx >> st_lvl2);
            st_cur_ly   = mip_y_base(st_lvl2) + (cfg.ty >> st_lvl2);
        end else begin
            loc_wu      = 2'd0;
            loc_wv      = 2'd0;
            loc_lu      = 4'd7;
            loc_lv      = 4'd7;
            loc_qu      = (sc_sh_u >= 4'd2) ? (r_uq <<< (sc_sh_u - 4'd2)) : (r_uq >>> (4'd2 - sc_sh_u));
            loc_qv      = (sc_sh_v >= 4'd2) ? (r_vq <<< (sc_sh_v - 4'd2)) : (r_vq >>> (4'd2 - sc_sh_v));
            st_cur_page = ~cfg.page;
            st_cur_lx   = cfg.mid[1] ? 11'd128 : 11'd0;
            st_cur_ly   = {1'b0, cfg.mid[2], cfg.mid[0], 7'd0};
        end

        calc_tex_loc(loc_wu, loc_lu, loc_qu, loc_o0, loc_o1, loc_f);
        calc_tex_loc(loc_wv, loc_lv, loc_qv, loc_p0, loc_p1, loc_g);
    end

    function automatic logic [31:0] dilate_rgb(input logic [31:0] dst, input logic [31:0] src);
        dilate_rgb = (src[7:0] > dst[7:0]) ? {src[31:8], dst[7:0]} : dst;
    endfunction

    typedef struct packed {
        logic at, te, ta, inv, pass, second;
        logic [8:0] fx, fy, blend;
    } filter_t;
    typedef struct packed {
        filter_t filt;
        logic [3:0] fmt;
        logic [1:0] tap;
        logic pair_ok, quad_ok;
    } tap_t;

    // Fetch the whole footprint at once inside a tile. At tile
    // boundaries and wrap seams, split into rows or individual taps.
    // A miss stalls subsequent lookups at the same tap.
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
    wire quad_ok = pair_ok && (y1 == y0 + 10'd1) && !(&y0[3:0]);
    assign tc_req_valid = issue_valid;
    assign tc_req_page = issue_page;
    assign tc_req_x = issue_idx[0] ? x1 : x0;
    assign tc_req_y = issue_idx[1] ? y1 : y0;
    wire advance_tap = issue_valid && !tc_busy;
    wire last_tap = advance_tap && (quad_ok || (issue_idx[1] && (pair_ok || issue_idx[0])));
    wire advance_level = level_valid && (!issue_valid || last_tap);
    wire advance_setup = setup_valid && (!level_valid || advance_level);
    wire do_second = st_frac_l != 0 || (cfg.micro && r_lod_q8[15]);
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
                prep_uq <= q16_res;
                prep_v <= v_f32;
                prep_lb <= lod_base_f32;
                prep_log <= log2_res;
                prep_bad <= inv_w_f32[31] || inv_w_f32[30:23] == 0 ||
                            lod_base_f32[31] || lod_base_f32[30:23] == 0;
                prep_valid <= 1'b1;
            end
            if (accept_pair) begin
                logic signed [15:0] l_sum;
                l_sum = (prep_log <<< 1) + log2_res;
                cfg <= prep;
                r_uq <= prep_uq;
                r_vq <= q16_res;
                r_lod_q8 <= prep_bad ? 16'sd0 : -l_sum;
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
                    end else if (cfg.micro && r_lod_q8[15]) begin
                        logic [15:0] neg_lod, scaled;
                        neg_lod = 16'd0 - r_lod_q8;
                        scaled = neg_lod >> ({2'd0, cfg.mml} + 4'd1);
                        second_is_micro <= 1'b1;
                        blend_t <= scaled > 128 ? 9'd128 : scaled[8:0];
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

    // Cache has one lookup register and a registered result. Metadata
    // stays in lookup during a refill and advances with the replay hit.
    tap_t lookup, reply;
    logic [31:0] taps [0:3];
    logic group_valid;
    filter_t group_filter;
    always_ff @(posedge clk) begin
        if (advance_tap) lookup <= {issue_filter, issue_fmt, issue_idx, pair_ok, quad_ok};
        reply <= lookup;
        group_valid <= !rst && tc_resp_valid &&
                       (reply.quad_ok || (reply.tap[1] && (reply.pair_ok || reply.tap[0])));
        if (tc_resp_valid) begin
            taps[reply.tap] <= decode_texel(reply.fmt, tc_resp_texel);
            if (reply.pair_ok)
                taps[{reply.tap[1], 1'b1}] <= decode_texel(reply.fmt, tc_resp_texel1);
            if (reply.quad_ok) begin
                taps[2] <= decode_texel(reply.fmt, tc_resp_texel2);
                taps[3] <= decode_texel(reply.fmt, tc_resp_texel3);
            end
            group_filter <= reply.filt;
        end
    end

    // Preserve the ordered alpha dilations, including ties. Round both
    // horizontal interpolations before the vertical and level blends.
    logic [31:0] dilated [0:3];
    logic [31:0] h0, h1, level_colour, base_colour, colour;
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
        h0 <= lerp_rgba(dilated[0], dilated[1], d_tag.fx);
        h1 <= lerp_rgba(dilated[2], dilated[3], d_tag.fx);
        level_colour <= lerp_rgba(h0, h1, h_tag.fy);
        if (v_valid && !v_tag.pass) base_colour <= level_colour;
        colour <= v_tag.pass ? lerp_rgba(base_colour, level_colour, v_tag.blend) : level_colour;
    end

    always_ff @(posedge clk) begin
        resp_valid <= !rst && out_valid;
        out_r <= out_tag.inv ? ~colour[31:24] : colour[31:24];
        out_g <= out_tag.inv ? ~colour[23:16] : colour[23:16];
        out_b <= out_tag.inv ? ~colour[15:8] : colour[15:8];
        out_a <= ((out_tag.at && !out_tag.te && colour[7:0] >= 32) ||
                  (!out_tag.ta && !out_tag.at)) ? 8'd255 : colour[7:0];
        out_discard <= out_tag.at && !out_tag.te && colour[7:0] < 32;
    end
endmodule
