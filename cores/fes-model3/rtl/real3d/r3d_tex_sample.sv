// SPDX-License-Identifier: GPL-3.0-or-later
// Sega Model 3 Step 1.0 Real3D texture sampler:
//   - All 12 Step 1.0 texel formats (0..11), matching r3d_ref extract_colour
//   - Wrap modes: 0=repeat, 1=repeatClamp, 2=mirror
//   - Bilinear 4-tap fetch via r3d_tex_cache
//   - MIP_X_BASE/MIP_Y_BASE flat mipmap chain + trilinear blend
//   - Microtexture blending (page ^ 1, 128x128 blocks 0..7)
//   - Alpha-test pixel dilate, inverted, contour discard, and transEdge
// Uses 0 DSPs: all coordinates and blends run in fixed-point integers;
// LOD uses log2(inv_w^2 * lod_base) = 2*log2(inv_w) + log2(lod_base) via r3d_fp32_luts.svh.

module r3d_tex_sample (
    input  logic        clk,
    input  logic        rst,

    // Sample request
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
    input  logic        tc_resp_valid,
    input  logic [15:0] tc_resp_texel,
    input  logic [15:0] tc_resp_texel1,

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
        logic signed [19:0] prod;
        logic signed [19:0] res;
        diff = $signed({2'b00, b}) - $signed({2'b00, a});
        prod = diff * $signed({1'b0, t}) + 20'sd128;
        res  = $signed({12'd0, a}) + (prod >>> 8);
        if (res < 20'sd0)        lerp8 = 8'd0;
        else if (res > 20'sd255) lerp8 = 8'd255;
        else                     lerp8 = res[7:0];
    endfunction

    (* multstyle = "logic" *) function automatic logic [31:0] lerp_rgba(input logic [31:0] c0, input logic [31:0] c1, input logic [8:0] t);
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
        logic signed [11:0] sz_m1;
        logic signed [11:0] c0, c1;

        sz_mask = (11'd1 << log_sz) - 11'd1;
        sz_m1   = {1'b0, sz_mask};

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
            // Clamp to [0, size-1]
            c0 = (fl < 12'sd0) ? 12'sd0 : ((fl > sz_m1) ? sz_m1 : fl);
            c1 = ((fl + 12'sd1) < 12'sd0) ? 12'sd0 : (((fl + 12'sd1) > sz_m1) ? sz_m1 : (fl + 12'sd1));
            i0 = c0[10:0];
            i1 = c1[10:0];
        end
    endtask

    // -------------------------------------------------------------------------
    // FSM
    // -------------------------------------------------------------------------
    typedef enum logic [2:0] {
        ST_IDLE     = 3'd0,
        ST_SETUP    = 3'd1,
        ST_REQ_TAP  = 3'd2,
        ST_WAIT_TAP = 3'd3,
        ST_BILIN    = 3'd4,
        ST_FINISH   = 3'd5,
        ST_PREP     = 3'd6,
        ST_SETUP_V  = 3'd7
    } state_t;

    state_t state;
    assign busy = (state != ST_IDLE);

    // Latched request config
    logic        r_page;
    logic [10:0] r_tx;
    logic [9:0]  r_ty;
    logic [2:0]  r_twc, r_thc;
    logic [3:0]  r_fmt;
    logic [1:0]  r_wu, r_wv;
    logic        r_at, r_te, r_ta, r_inv, r_micro;
    logic [2:0]  r_mid;
    logic [1:0]  r_mml;
    logic signed [31:0] r_uq, r_vq;
    logic signed [15:0] r_lod_q8, r_liw_q8;
    logic [31:0]        r_v_f32, r_lb_f32;
    logic               r_lod_bad;

    // Pass state (pass 0 = base mip level, pass 1 = mip+1 or microtexture)
    logic        pass;
    logic [2:0]  bilin_step;
    logic [31:0] bilin_top, bilin_bot;
    logic        do_second;
    logic        second_is_micro;
    logic [3:0]  i_level;
    logic [8:0]  blend_t;    // trilinear frac or microtex blend factor (0..256)
    logic [1:0]  tap_idx;    // 0..3 -> p00, p10, p01, p11
    logic [31:0] taps [0:3];
    logic [31:0] col_pass0;
    logic [10:0] cur_lx, cur_i0, cur_i1;
    logic [9:0]  cur_ly;
    logic [10:0] cur_j0, cur_j1;
    logic        cur_page;
    logic [8:0]  cur_fx, cur_fy;

    wire [10:0] tap_x0      = cur_lx + cur_i0;
    wire [10:0] tap_x1      = cur_lx + cur_i1;
    wire        cur_pair_ok = (tap_x1 == (tap_x0 + 11'd1)) && (tap_x0[2:0] != 3'd7);
    wire [31:0] dec_t0      = decode_texel(r_fmt, tc_resp_texel);
    wire [31:0] dec_t1      = decode_texel(r_fmt, tc_resp_texel1);

    // Single shared f32_to_q16 and f32_log2_q8 across ST_IDLE (U, inv_w) & ST_PREP (V, lod_base)
    wire signed [31:0] q16_res  = f32_to_q16((state == ST_PREP) ? r_v_f32 : u_f32);
    wire signed [15:0] log2_res = f32_log2_q8((state == ST_PREP) ? r_lb_f32 : inv_w_f32);

    // Single shared calc_tex_loc across all 3 ST_SETUP branches and U/V axes (was 6x)
    logic [3:0]         st_num_lvls, st_min_dim_log, st_lvl_i, st_lvl2;
    logic signed [15:0] st_max_lod_q8, st_f_lvl;
    logic [8:0]         st_frac_l;
    logic [1:0]         loc_wu, loc_wv, loc_w;
    logic [3:0]         loc_lu, loc_lv, loc_l;
    logic signed [31:0] loc_qu, loc_qv, loc_q;
    logic [10:0]        loc_o0, loc_o1;
    logic [8:0]         loc_f;
    logic [10:0]        st_cur_lx;
    logic [9:0]         st_cur_ly;
    logic               st_cur_page;

    always_comb begin
        logic [3:0] sc_sh_u, sc_sh_v, msh;
        st_min_dim_log = {1'b0, (r_twc < r_thc) ? r_twc : r_thc} + 4'd5;
        st_num_lvls    = (st_min_dim_log >= 4'd1) ? (st_min_dim_log - 4'd1) : 4'd0;
        st_max_lod_q8  = {4'd0, st_num_lvls, 8'd0};
        if (r_lod_q8 <= 16'sd0)             st_f_lvl = 16'sd0;
        else if (r_lod_q8 >= st_max_lod_q8) st_f_lvl = st_max_lod_q8;
        else                                st_f_lvl = r_lod_q8;
        st_lvl_i  = st_f_lvl[11:8];
        st_frac_l = {1'b0, st_f_lvl[7:0]};
        st_lvl2   = i_level + 4'd1;

        case (r_mml)
            2'd0:    msh = 4'd1;
            2'd1:    msh = 4'd2;
            2'd2:    msh = 4'd4;
            default: msh = 4'd8;
        endcase
        sc_sh_u = {1'b0, r_twc} + msh;
        sc_sh_v = {1'b0, r_thc} + msh;

        if (!pass) begin
            loc_wu      = r_wu;
            loc_wv      = r_wv;
            loc_lu      = (({1'b0, r_twc} + 4'd5) > st_lvl_i) ? (({1'b0, r_twc} + 4'd5) - st_lvl_i) : 4'd0;
            loc_lv      = (({1'b0, r_thc} + 4'd5) > st_lvl_i) ? (({1'b0, r_thc} + 4'd5) - st_lvl_i) : 4'd0;
            loc_qu      = r_uq;
            loc_qv      = r_vq;
            st_cur_page = r_page;
            st_cur_lx   = mip_x_base(st_lvl_i) + (r_tx >> st_lvl_i);
            st_cur_ly   = mip_y_base(st_lvl_i) + (r_ty >> st_lvl_i);
        end else if (!second_is_micro) begin
            loc_wu      = r_wu;
            loc_wv      = r_wv;
            loc_lu      = (({1'b0, r_twc} + 4'd5) > st_lvl2) ? (({1'b0, r_twc} + 4'd5) - st_lvl2) : 4'd0;
            loc_lv      = (({1'b0, r_thc} + 4'd5) > st_lvl2) ? (({1'b0, r_thc} + 4'd5) - st_lvl2) : 4'd0;
            loc_qu      = r_uq;
            loc_qv      = r_vq;
            st_cur_page = r_page;
            st_cur_lx   = mip_x_base(st_lvl2) + (r_tx >> st_lvl2);
            st_cur_ly   = mip_y_base(st_lvl2) + (r_ty >> st_lvl2);
        end else begin
            loc_wu      = 2'd0;
            loc_wv      = 2'd0;
            loc_lu      = 4'd7;
            loc_lv      = 4'd7;
            loc_qu      = (sc_sh_u >= 4'd2) ? (r_uq <<< (sc_sh_u - 4'd2)) : (r_uq >>> (4'd2 - sc_sh_u));
            loc_qv      = (sc_sh_v >= 4'd2) ? (r_vq <<< (sc_sh_v - 4'd2)) : (r_vq >>> (4'd2 - sc_sh_v));
            st_cur_page = ~r_page;
            st_cur_lx   = r_mid[1] ? 11'd128 : 11'd0;
            st_cur_ly   = {1'b0, r_mid[2], r_mid[0], 7'd0};
        end

        loc_w = (state == ST_SETUP_V) ? loc_wv : loc_wu;
        loc_l = (state == ST_SETUP_V) ? loc_lv : loc_lu;
        loc_q = (state == ST_SETUP_V) ? loc_qv : loc_qu;
        calc_tex_loc(loc_w, loc_l, loc_q, loc_o0, loc_o1, loc_f);
    end

    // Single shared RGBA linear interpolator across all ST_BILIN steps
    logic [31:0] lerp_c0, lerp_c1;
    logic [8:0]  lerp_t;
    always_comb begin
        unique case (bilin_step)
            3'd1:    begin lerp_c0 = taps[0];   lerp_c1 = taps[1];   lerp_t = cur_fx;  end
            3'd2:    begin lerp_c0 = taps[2];   lerp_c1 = taps[3];   lerp_t = cur_fx;  end
            3'd3:    begin lerp_c0 = bilin_top; lerp_c1 = bilin_bot; lerp_t = cur_fy;  end
            default: begin lerp_c0 = col_pass0; lerp_c1 = bilin_top; lerp_t = blend_t; end
        endcase
    end
    wire [31:0] lerp_res = lerp_rgba(lerp_c0, lerp_c1, lerp_t);

    // Compute pixel dilate + bilinear for taps[0..3]
    function automatic logic [31:0] dilate_rgb(input logic [31:0] dst, input logic [31:0] src);
        dilate_rgb = (src[7:0] > dst[7:0]) ? {src[31:8], dst[7:0]} : dst;
    endfunction

    always_ff @(posedge clk) begin
        if (rst) begin
            state        <= ST_IDLE;
            tc_req_valid <= 1'b0;
            tc_req_page  <= 1'b0;
            tc_req_x     <= 11'd0;
            tc_req_y     <= 10'd0;
            resp_valid   <= 1'b0;
            out_r        <= 8'd0;
            out_g        <= 8'd0;
            out_b        <= 8'd0;
            out_a        <= 8'd0;
            out_discard  <= 1'b0;
            r_page       <= 1'b0;
            r_tx         <= 11'd0;
            r_ty         <= 10'd0;
            r_twc        <= 3'd0;
            r_thc        <= 3'd0;
            r_fmt        <= 4'd0;
            r_wu         <= 2'd0;
            r_wv         <= 2'd0;
            r_at         <= 1'b0;
            r_te         <= 1'b0;
            r_ta         <= 1'b0;
            r_inv        <= 1'b0;
            r_micro      <= 1'b0;
            r_mid        <= 3'd0;
            r_mml        <= 2'd0;
            r_uq         <= 32'sd0;
            r_vq         <= 32'sd0;
            r_lod_q8     <= 16'sd0;
            r_liw_q8     <= 16'sd0;
            r_v_f32      <= 32'd0;
            r_lb_f32     <= 32'd0;
            r_lod_bad    <= 1'b0;
            pass         <= 1'b0;
            bilin_step   <= 3'd0;
            bilin_top    <= 32'd0;
            bilin_bot    <= 32'd0;
            do_second    <= 1'b0;
            second_is_micro <= 1'b0;
            i_level      <= 4'd0;
            blend_t      <= 9'd0;
            tap_idx      <= 2'd0;
            col_pass0    <= 32'd0;
            cur_lx       <= 11'd0;
            cur_ly       <= 10'd0;
            cur_i0       <= 11'd0;
            cur_i1       <= 11'd0;
            cur_j0       <= 11'd0;
            cur_j1       <= 11'd0;
            cur_page     <= 1'b0;
            cur_fx       <= 9'd0;
            cur_fy       <= 9'd0;
            for (int i = 0; i < 4; i++) taps[i] <= 32'd0;
        end else begin
            tc_req_valid <= 1'b0;
            resp_valid   <= 1'b0;

            unique case (state)
                ST_IDLE: begin
                    if (req_valid) begin
                        r_page    <= tex_page;
                        r_tx      <= tex_x;
                        r_ty      <= tex_y;
                        r_twc     <= (tex_w_code >= 3'd6) ? 3'd0 : tex_w_code;
                        r_thc     <= (tex_h_code >= 3'd6) ? 3'd0 : tex_h_code;
                        r_fmt     <= tex_fmt;
                        r_wu      <= wrap_u;
                        r_wv      <= wrap_v;
                        r_at      <= alpha_test;
                        r_te      <= trans_edge;
                        r_ta      <= texture_alpha;
                        r_inv     <= inverted;
                        r_micro   <= micro_tex;
                        r_mid     <= micro_id;
                        r_mml     <= micro_min_lod;
                        r_uq      <= q16_res;
                        r_v_f32   <= v_f32;
                        r_lb_f32  <= lod_base_f32;
                        r_liw_q8  <= log2_res;
                        r_lod_bad <= (inv_w_f32[31] || inv_w_f32[30:23] == 8'd0 ||
                                      lod_base_f32[31] || lod_base_f32[30:23] == 8'd0);
                        state     <= ST_PREP;
                    end
                end

                ST_PREP: begin
                    logic signed [15:0] l_sum;
                    r_vq     <= q16_res;
                    l_sum    = (r_liw_q8 <<< 1) + log2_res;
                    r_lod_q8 <= r_lod_bad ? 16'sd0 : -l_sum;
                    pass     <= 1'b0;
                    state    <= ST_SETUP;
                end

                ST_SETUP: begin
                    if (!pass) begin
                        i_level <= st_lvl_i;
                        if (st_frac_l != 9'd0) begin
                            do_second       <= 1'b1;
                            second_is_micro <= 1'b0;
                            blend_t         <= st_frac_l;
                        end else if (r_micro && r_lod_q8[15]) begin
                            logic [15:0] neg_lod, scaled;
                            neg_lod = 16'd0 - r_lod_q8;
                            // bf = min(0.5, -lod * 2^-micro_min_lod * 0.5) in Q0.8
                            scaled = neg_lod >> ({2'd0, r_mml} + 4'd1);
                            do_second       <= 1'b1;
                            second_is_micro <= 1'b1;
                            blend_t         <= (scaled > 16'd128) ? 9'd128 : scaled[8:0];
                        end else begin
                            do_second       <= 1'b0;
                            second_is_micro <= 1'b0;
                            blend_t         <= 9'd0;
                        end
                    end
                    cur_page <= st_cur_page;
                    cur_lx   <= st_cur_lx;
                    cur_ly   <= st_cur_ly;
                    cur_i0   <= loc_o0;
                    cur_i1   <= loc_o1;
                    cur_fx   <= loc_f;
                    state    <= ST_SETUP_V;
                end

                ST_SETUP_V: begin
                    cur_j0  <= loc_o0;
                    cur_j1  <= loc_o1;
                    cur_fy  <= loc_f;
                    tap_idx <= 2'd0;
                    state   <= ST_REQ_TAP;
                end

                ST_REQ_TAP: begin
                    logic [10:0] sx, sy;
                    sx = cur_lx + (tap_idx[0] ? cur_i1 : cur_i0);
                    sy = {1'b0, cur_ly} + (tap_idx[1] ? cur_j1 : cur_j0);
                    tc_req_valid <= 1'b1;
                    tc_req_page  <= cur_page;
                    tc_req_x     <= sx[10:0];
                    tc_req_y     <= sy[9:0];
                    state        <= ST_WAIT_TAP;
                end

                ST_WAIT_TAP: begin
                    if (tc_resp_valid) begin
                        taps[tap_idx] <= dec_t0;
                        if (tap_idx == 2'd0 && cur_pair_ok) begin
                            // Capture horizontal pair (t0, t1) in one lookup and issue row 1 immediately
                            taps[2'd1]   <= dec_t1;
                            tap_idx      <= 2'd2;
                            tc_req_valid <= 1'b1;
                            tc_req_page  <= cur_page;
                            tc_req_x     <= tap_x0;
                            tc_req_y     <= cur_ly + cur_j1[9:0];
                        end else if ((tap_idx == 2'd2 && cur_pair_ok) || (tap_idx == 2'd3)) begin
                            if (tap_idx == 2'd2 && cur_pair_ok)
                                taps[2'd3] <= dec_t1;
                            bilin_step <= r_at ? 3'd0 : 3'd1;
                            state      <= ST_BILIN;
                        end else begin
                            logic [1:0]  next_idx;
                            logic [10:0] nsx, nsy;
                            next_idx     = tap_idx + 2'd1;
                            nsx          = cur_lx + (next_idx[0] ? cur_i1 : cur_i0);
                            nsy          = {1'b0, cur_ly} + (next_idx[1] ? cur_j1 : cur_j0);
                            tap_idx      <= next_idx;
                            tc_req_valid <= 1'b1;
                            tc_req_page  <= cur_page;
                            tc_req_x     <= nsx[10:0];
                            tc_req_y     <= nsy[9:0];
                        end
                    end
                end

                // Single shared lerp_rgba across H0, H1, V, and trilinear/micro blend
                ST_BILIN: begin
                    case (bilin_step)
                        3'd0: begin
                            logic [31:0] p00, p10, p01, p11;
                            p00 = taps[0]; p10 = taps[1]; p01 = taps[2]; p11 = taps[3];
                            p10 = dilate_rgb(p10, p00); p01 = dilate_rgb(p01, p00);
                            p00 = dilate_rgb(p00, p10); p11 = dilate_rgb(p11, p10);
                            p00 = dilate_rgb(p00, p01); p11 = dilate_rgb(p11, p01);
                            p01 = dilate_rgb(p01, p11); p10 = dilate_rgb(p10, p11);
                            taps[0] <= p00; taps[1] <= p10; taps[2] <= p01; taps[3] <= p11;
                            bilin_step <= 3'd1;
                        end
                        3'd1: begin
                            bilin_top  <= lerp_res;
                            bilin_step <= 3'd2;
                        end
                        3'd2: begin
                            bilin_bot  <= lerp_res;
                            bilin_step <= 3'd3;
                        end
                        3'd3: begin
                            bilin_step <= 3'd0;
                            if (!pass && do_second) begin
                                col_pass0 <= lerp_res;
                                pass      <= 1'b1;
                                state     <= ST_SETUP;
                            end else if (!pass) begin
                                col_pass0 <= lerp_res;
                                state     <= ST_FINISH;
                            end else begin
                                bilin_top  <= lerp_res;
                                bilin_step <= 3'd4;
                            end
                        end
                        default: begin
                            bilin_step <= 3'd0;
                            col_pass0  <= lerp_res;
                            state      <= ST_FINISH;
                        end
                    endcase
                end

                ST_FINISH: begin
                    logic [7:0] fr, fg, fb, fa;
                    logic disc;
                    fr = r_inv ? ~col_pass0[31:24] : col_pass0[31:24];
                    fg = r_inv ? ~col_pass0[23:16] : col_pass0[23:16];
                    fb = r_inv ? ~col_pass0[15:8]  : col_pass0[15:8];
                    fa = col_pass0[7:0];
                    disc = 1'b0;
                    if (r_at && !r_te) begin
                        if (fa < 8'd32) disc = 1'b1;
                        else            fa   = 8'd255;
                    end
                    if (!r_ta && !r_at) fa = 8'd255;
                    out_r       <= fr;
                    out_g       <= fg;
                    out_b       <= fb;
                    out_a       <= fa;
                    out_discard <= disc;
                    resp_valid  <= 1'b1;
                    state       <= ST_IDLE;
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
