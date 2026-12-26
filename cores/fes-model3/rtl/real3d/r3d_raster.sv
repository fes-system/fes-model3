// SPDX-License-Identifier: GPL-3.0-or-later
// Sega Model 3 Step 1.0 Real3D fast rasteriser, shader, fog, LOS, and
// 3-row M20K 4-neighbour checkerboard scanout resolver.
//
// M4c-2 fast inner loop:
//   - Per-triangle setup on the shared r3d_fp32 (EXT_FPU=1) converts plane
//     attributes (1/w, u/w, v/w, lod/w, shade/w, view_z/w, face_dot/w) into
//     48-bit signed Block-FP (Q4.44) incremental steppers (1-cycle/px, 0 DSPs).
//   - Dedicated 3-cycle r3d_fast_rcp (2 DSPs, 2 M20Ks) + 3x r3d_fp32_mul_pipe
//     (3 DSPs) execute perspective correction & depth overlapped with fb_rd.
//   - Fixed-point Q5.12 combiner/lighting/fog/specular runs in 0 u_fpu cycles
//     (optional spotlight falls back to shared u_fpu only when active).
//   - 3-row M20K ring buffer reduces translucent resolve DDR reads by 5x.

module r3d_raster
    import r3d_pkg::*;
#(
    parameter bit EXT_FPU             = 1'b0,
    parameter bit FAST_CLEAR          = 1'b0,
    parameter bit SKIP_OPAQUE_RESOLVE = 1'b0
) (
    input  logic         clk,
    input  logic         rst,

    // Optional external shared FP32 ALU client port (active when EXT_FPU=1)
    output logic         ext_fpu_req,
    output r3d_fp32_op_t ext_fpu_op,
    output logic [31:0]  ext_fpu_a,
    output logic [31:0]  ext_fpu_b,
    input  logic         ext_fpu_gnt,
    input  logic         ext_fpu_done,
    input  logic [31:0]  ext_fpu_res,
    input  logic [3:0]   ext_fpu_cmp,

    // Active viewport config (latched before triangles of that viewport)
    input  logic        vp_load,
    input  r3d_vp_t     vp_in,

    // Triangle stream input (from r3d_geom)
    input  logic        tri_valid,
    output logic        tri_ready,
    input  r3d_tri_t    tri_in,

    // Utility commands (from r3d_top sequencer)
    input  logic        cmd_clear_ds,
    input  logic        cmd_clear_fb,
    input  logic        cmd_fog_rect,
    input  logic [7:0]  fog_rect_r,
    input  logic [7:0]  fog_rect_g,
    input  logic [7:0]  fog_rect_b,
    input  logic [7:0]  fog_rect_a,
    input  logic [7:0]  fog_rect_atten,
    input  logic [7:0]  fog_rect_amb,
    input  logic        cmd_los,
    input  logic [1:0]  cmd_los_pri,
    input  logic        cmd_resolve,
    output logic        busy,
    output logic        cmd_done,

    // LOS capture outputs (4 priority layers)
    output logic [31:0] los_val [0:3],

    // Texture sampler client port (to r3d_tex_sample)
    output logic        ts_req_valid,
    output logic        ts_tex_page,
    output logic [10:0] ts_tex_x,
    output logic [9:0]  ts_tex_y,
    output logic [2:0]  ts_tex_w_code,
    output logic [2:0]  ts_tex_h_code,
    output logic [3:0]  ts_tex_fmt,
    output logic [1:0]  ts_wrap_u,
    output logic [1:0]  ts_wrap_v,
    output logic        ts_alpha_test,
    output logic        ts_trans_edge,
    output logic        ts_texture_alpha,
    output logic        ts_inverted,
    output logic        ts_micro_tex,
    output logic [2:0]  ts_micro_id,
    output logic [1:0]  ts_micro_min_lod,
    output logic [31:0] ts_u_f32,
    output logic [31:0] ts_v_f32,
    output logic [31:0] ts_inv_w_f32,
    output logic [31:0] ts_lod_base_f32,
    input  logic        ts_resp_valid,
    input  logic [7:0]  ts_out_r,
    input  logic [7:0]  ts_out_g,
    input  logic [7:0]  ts_out_b,
    input  logic [7:0]  ts_out_a,
    input  logic        ts_out_discard,

    // Framebuffer read port (496x384 = 190,464 pixels)
    output logic        fb_rd_req,
    output logic        fb_rd_need_rgba,
    output logic [17:0] fb_rd_addr,
    input  logic        fb_rd_ack,
    input  logic [31:0] fb_rd_rgba,
    input  logic        fb_rd_mark,
    input  logic [31:0] fb_rd_depth,
    input  logic [7:0]  fb_rd_stencil,

    // Optional bulk clear command port (used when FAST_CLEAR=1)
    output logic        fb_clr_req,
    output logic        fb_clr_is_fb,
    input  logic        fb_clr_ack,
    output logic        frame_has_trans_o,

    // Framebuffer write port
    output logic        fb_wr_req,
    output logic [17:0] fb_wr_addr,
    output logic        fb_wr_rgba_we,
    output logic [31:0] fb_wr_rgba,
    output logic        fb_wr_mark,
    output logic        fb_wr_ds_we,
    output logic [31:0] fb_wr_depth,
    output logic [7:0]  fb_wr_stencil,
    output logic        fb_wr_res_we,
    output logic [31:0] fb_wr_res_rgba,
    input  logic        fb_wr_ack,

    // Telemetry
    output logic [31:0] dbg_px_tested,
    output logic [31:0] dbg_px_passed_z,
    output logic [31:0] dbg_px_shaded
);

    localparam logic [31:0] F32_ZERO  = 32'h0000_0000;
    localparam logic [31:0] F32_ONE   = 32'h3f80_0000;
    localparam logic [31:0] F32_HALF  = 32'h3f00_0000;
    localparam logic [31:0] F32_INV63 = 32'h3c82_0821; // 1/63
    localparam logic [31:0] F32_1P6   = 32'h3fcc_cccd; // 1.6
    localparam logic [31:0] F32_2P4   = 32'h4019_999a; // 2.4
    localparam logic [31:0] F32_3P2   = 32'h404c_cccd; // 3.2

    // -------------------------------------------------------------------------
    // Shared FP32 ALU (triangle setup, LOS, optional spotlight)
    // -------------------------------------------------------------------------
    logic         fpu_start, fpu_done, fpu_fin, fpu_gnt;
    r3d_fp32_op_t fpu_op;
    logic [31:0]  fpu_a, fpu_b, fpu_res;
    logic [3:0]   fpu_cmp;

    assign ext_fpu_req = EXT_FPU ? (state == ST_FPU_WAIT && fpu_start) : 1'b0;
    assign ext_fpu_op  = fpu_op;
    assign ext_fpu_a   = fpu_a;
    assign ext_fpu_b   = fpu_b;

    generate
        if (!EXT_FPU) begin : g_int_fpu
            logic int_busy, int_done_next;
            r3d_fp32 u_fpu (
                .clk       (clk),
                .rst       (rst),
                .start     (fpu_start),
                .op        (fpu_op),
                .a         (fpu_a),
                .b         (fpu_b),
                .busy      (int_busy),
                .done      (fpu_done),
                .done_next (int_done_next),
                .res       (fpu_res),
                .cmp_flags (fpu_cmp)
            );
            assign fpu_gnt = 1'b1;
            assign fpu_fin = fpu_done || int_done_next;
        end else begin : g_ext_fpu
            assign fpu_gnt  = ext_fpu_gnt;
            assign fpu_done = ext_fpu_done;
            assign fpu_fin  = ext_fpu_done;
            assign fpu_res  = ext_fpu_res;
            assign fpu_cmp  = ext_fpu_cmp;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Dedicated fast per-pixel DSP engines (5 DSPs, 2 M20Ks)
    // -------------------------------------------------------------------------
    logic        rcp_start, rcp_done;
    logic [31:0] rcp_in, rcp_res;
    r3d_fast_rcp u_rcp (
        .clk   (clk),
        .rst   (rst),
        .start (rcp_start),
        .a     (rcp_in),
        .done  (rcp_done),
        .res   (rcp_res)
    );

    logic        m0_v, m1_v, m2_v, m0_ov, m1_ov, m2_ov;
    logic [31:0] m0_a, m0_b, m0_res;
    logic [31:0] m1_a, m1_b, m1_res;
    logic [31:0] m2_a, m2_b, m2_res;

    r3d_fp32_mul_pipe u_mul0 (
        .clk(clk), .rst(rst), .in_valid(m0_v), .a(m0_a), .b(m0_b), .out_valid(m0_ov), .res(m0_res)
    );
    r3d_fp32_mul_pipe u_mul1 (
        .clk(clk), .rst(rst), .in_valid(m1_v), .a(m1_a), .b(m1_b), .out_valid(m1_ov), .res(m1_res)
    );
    r3d_fp32_mul_pipe u_mul2 (
        .clk(clk), .rst(rst), .in_valid(m2_v), .a(m2_a), .b(m2_b), .out_valid(m2_ov), .res(m2_res)
    );

    // -------------------------------------------------------------------------
    // 3-row M20K ring buffer for 4-neighbour resolve (3 M20Ks, 33b x 512)
    // -------------------------------------------------------------------------
    logic [2:0]  rb_we, rb_re;
    logic [8:0]  rb_waddr, rb_raddr [0:2];
    logic [32:0] rb_wdata;
    logic [32:0] rb_rdata [0:2];

    generate
        for (genvar rbi = 0; rbi < 3; rbi++) begin : g_res_rb
            r3d_sdpram #(.WIDTH(33), .DEPTH(512)) u_res_rb (
                .clk   (clk),
                .we    (rb_we[rbi]),
                .waddr (rb_waddr),
                .wdata (rb_wdata),
                .re    (rb_re[rbi]),
                .raddr (rb_raddr[rbi]),
                .rdata (rb_rdata[rbi])
            );
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Fixed-point & Block-FP conversion helpers
    // -------------------------------------------------------------------------
    // Unsigned 8-bit [0..255] -> signed 20-bit Q7.12 [0..4096]
    // Exact round(u * 4096 / 255) ~= (u * 4112 + 128) >> 8 (shift-add, 0 DSPs)
    function automatic logic signed [19:0] u8_to_q12(input logic [7:0] u);
        logic [21:0] prod;
        if (u == 8'd0)        u8_to_q12 = 20'sd0;
        else if (u == 8'd255) u8_to_q12 = 20'sd4096;
        else begin
            prod = ({14'd0, u} << 12) + ({14'd0, u} << 4) + 22'd128;
            u8_to_q12 = $signed({6'd0, prod[21:8]});
        end
    endfunction

    function automatic logic signed [19:0] clamp01_q12(input logic signed [19:0] x);
        if (x < 20'sd0)         clamp01_q12 = 20'sd0;
        else if (x > 20'sd4096) clamp01_q12 = 20'sd4096;
        else                    clamp01_q12 = x;
    endfunction

    function automatic logic [7:0] q12_to_u8(input logic signed [19:0] x);
        logic signed [19:0] c;
        logic [21:0] p;
        c = clamp01_q12(x);
        if (c == 20'sd0)         q12_to_u8 = 8'd0;
        else if (c == 20'sd4096) q12_to_u8 = 8'd255;
        else begin
            p = ({2'd0, c[19:0]} << 8) - {2'd0, c[19:0]} + 22'd2048;
            q12_to_u8 = (p[21:12] > 10'd255) ? 8'd255 : p[19:12];
        end
    endfunction

    function automatic logic signed [19:0] mul_q12(
        input logic signed [19:0] a_q,
        input logic signed [19:0] b_q
    );
        logic signed [39:0] p;
        p = (a_q * b_q) + 40'sd2048;
        mul_q12 = p[31:12];
    endfunction

    // Effective biased exponent with additive headroom pad (0 if x==0)
    function automatic logic [9:0] f32_eff_exp(input logic [31:0] x, input logic [9:0] pad);
        logic [10:0] s;
        if (x[30:23] == 8'd0) f32_eff_exp = 10'd0;
        else begin
            s = {3'd0, x[30:23]} + {1'b0, pad};
            f32_eff_exp = (s > 11'd254) ? 10'd254 : s[9:0];
        end
    endfunction

    // Convert FP32 -> 40-bit signed Block-FP Q4.36 relative to shared biased exponent e_max
    function automatic logic signed [39:0] f32_to_blk(
        input logic [31:0] x,
        input logic [9:0]  e_max
    );
        logic        sgn;
        logic [7:0]  ex;
        logic [23:0] mant;
        logic signed [10:0] sh;
        logic [39:0] mag;
        sgn  = x[31];
        ex   = x[30:23];
        mant = {1'b1, x[22:0]};
        if (ex == 8'd0) begin
            f32_to_blk = 40'sd0;
        end else begin
            // bit 36 = 2^(e_max - 127); mant bit 23 = 2^(ex - 127) -> sh = ex - e_max + 13
            sh = $signed({3'd0, ex}) - $signed({1'b0, e_max}) + 11'sd13;
            if (sh >= 11'sd15)       mag = 40'h7F_FFFF_FFFF;
            else if (sh >= 11'sd0)   mag = {16'd0, mant} << sh[3:0];
            else if (sh > -11'sd24) begin
                logic [10:0] rsh;
                rsh = -sh;
                mag = {16'd0, mant} >> rsh[4:0];
            end else                 mag = 40'd0;
            f32_to_blk = sgn ? (40'sd0 - $signed(mag)) : $signed(mag);
        end
    endfunction

    function automatic logic [5:0] clz40(input logic [39:0] v);
        logic [5:0] c;
        c = 6'd40;
        for (int i = 0; i < 40; i++) begin
            if (v[i]) c = 6'(39 - i);
        end
        clz40 = c;
    endfunction

    // Convert 40-bit signed Block-FP Q4.36 (with biased exponent e_max) -> IEEE-754 FP32
    function automatic logic [31:0] blk_to_f32(
        input logic signed [39:0] b,
        input logic [9:0]         e_max
    );
        logic        sgn;
        logic [39:0] mag, norm;
        logic [5:0]  lz;
        logic signed [10:0] e_out;
        logic        rnd_inc;
        logic [24:0] mant_inc;
        if (b == 40'sd0) begin
            blk_to_f32 = 32'd0;
        end else begin
            sgn  = b[39];
            mag  = sgn ? (40'd0 - b) : b;
            lz   = clz40(mag);
            norm = mag << lz;
            // bit 36 (lz=3) corresponds to e_max
            e_out    = $signed({1'b0, e_max}) + 11'sd3 - $signed({5'd0, lz});
            rnd_inc  = norm[15] && (|norm[14:0] || norm[16]);
            mant_inc = {1'b0, norm[39:16]} + {24'd0, rnd_inc};
            if (mant_inc[24]) begin
                e_out    = e_out + 11'sd1;
                mant_inc = mant_inc >> 1;
            end
            if (e_out >= 11'sd255)    blk_to_f32 = {sgn, 8'hFF, 23'd0};
            else if (e_out <= 11'sd0) blk_to_f32 = {sgn, 31'd0};
            else                      blk_to_f32 = {sgn, e_out[7:0], mant_inc[22:0]};
        end
    endfunction

    function automatic logic [31:0] f32_exp_sub(input logic [31:0] x, input logic [4:0] sh);
        if (x[30:23] <= {3'd0, sh}) f32_exp_sub = {x[31], 31'd0};
        else                        f32_exp_sub = {x[31], x[30:23] - {3'd0, sh}, x[22:0]};
    endfunction

    // Linear row-major pixel address y*496 + x (496 = 512 - 16)
    function automatic logic [17:0] fb_idx(input logic [9:0] x, input logic [9:0] y);
        logic [18:0] prod;
        prod = ({9'd0, y} << 9) - ({9'd0, y} << 4) + {9'd0, x};
        fb_idx = prod[17:0];
    endfunction

    function automatic logic signed [11:0] f32_floor_px(input logic signed [31:0] q8);
        if (q8 >= 32'sd524032)       f32_floor_px = 12'sd2047;
        else if (q8 <= -32'sd524288) f32_floor_px = -12'sd2048;
        else                         f32_floor_px = q8[19:8];
    endfunction

    function automatic logic [7:0] div255_16(input logic [16:0] x);
        logic [17:0] t;
        t = {1'b0, x} + 18'd128;
        t = t + {8'd0, t[17:8]};
        div255_16 = (t[17:8] > 10'd255) ? 8'd255 : t[15:8];
    endfunction

    function automatic logic [7:0] div_n4(input logic [10:0] x, input logic [2:0] n);
        logic [19:0] xv, p3;
        xv = {9'd0, x};
        p3 = (xv << 7) + (xv << 5) + (xv << 3) + (xv << 1) + xv + 20'd256;
        case (n)
            3'd1:    div_n4 = x[7:0];
            3'd2:    div_n4 = x[8:1];
            3'd3:    div_n4 = p3[16:9];
            3'd4:    div_n4 = x[9:2];
            default: div_n4 = 8'd0;
        endcase
    endfunction

    function automatic logic [16:0] rcp_u8_q16(input logic [7:0] a);
        case (a)
            8'd  0: rcp_u8_q16=17'd    0; 8'd  1: rcp_u8_q16=17'd65536; 8'd  2: rcp_u8_q16=17'd32768; 8'd  3: rcp_u8_q16=17'd21845; 8'd  4: rcp_u8_q16=17'd16384; 8'd  5: rcp_u8_q16=17'd13107; 8'd  6: rcp_u8_q16=17'd10923; 8'd  7: rcp_u8_q16=17'd 9362;
            8'd  8: rcp_u8_q16=17'd 8192; 8'd  9: rcp_u8_q16=17'd 7282; 8'd 10: rcp_u8_q16=17'd 6554; 8'd 11: rcp_u8_q16=17'd 5958; 8'd 12: rcp_u8_q16=17'd 5461; 8'd 13: rcp_u8_q16=17'd 5041; 8'd 14: rcp_u8_q16=17'd 4681; 8'd 15: rcp_u8_q16=17'd 4369;
            8'd 16: rcp_u8_q16=17'd 4096; 8'd 17: rcp_u8_q16=17'd 3855; 8'd 18: rcp_u8_q16=17'd 3641; 8'd 19: rcp_u8_q16=17'd 3449; 8'd 20: rcp_u8_q16=17'd 3277; 8'd 21: rcp_u8_q16=17'd 3121; 8'd 22: rcp_u8_q16=17'd 2979; 8'd 23: rcp_u8_q16=17'd 2849;
            8'd 24: rcp_u8_q16=17'd 2731; 8'd 25: rcp_u8_q16=17'd 2621; 8'd 26: rcp_u8_q16=17'd 2521; 8'd 27: rcp_u8_q16=17'd 2427; 8'd 28: rcp_u8_q16=17'd 2341; 8'd 29: rcp_u8_q16=17'd 2260; 8'd 30: rcp_u8_q16=17'd 2185; 8'd 31: rcp_u8_q16=17'd 2114;
            8'd 32: rcp_u8_q16=17'd 2048; 8'd 33: rcp_u8_q16=17'd 1986; 8'd 34: rcp_u8_q16=17'd 1928; 8'd 35: rcp_u8_q16=17'd 1872; 8'd 36: rcp_u8_q16=17'd 1820; 8'd 37: rcp_u8_q16=17'd 1771; 8'd 38: rcp_u8_q16=17'd 1725; 8'd 39: rcp_u8_q16=17'd 1680;
            8'd 40: rcp_u8_q16=17'd 1638; 8'd 41: rcp_u8_q16=17'd 1598; 8'd 42: rcp_u8_q16=17'd 1560; 8'd 43: rcp_u8_q16=17'd 1524; 8'd 44: rcp_u8_q16=17'd 1489; 8'd 45: rcp_u8_q16=17'd 1456; 8'd 46: rcp_u8_q16=17'd 1425; 8'd 47: rcp_u8_q16=17'd 1394;
            8'd 48: rcp_u8_q16=17'd 1365; 8'd 49: rcp_u8_q16=17'd 1337; 8'd 50: rcp_u8_q16=17'd 1311; 8'd 51: rcp_u8_q16=17'd 1285; 8'd 52: rcp_u8_q16=17'd 1260; 8'd 53: rcp_u8_q16=17'd 1237; 8'd 54: rcp_u8_q16=17'd 1214; 8'd 55: rcp_u8_q16=17'd 1192;
            8'd 56: rcp_u8_q16=17'd 1170; 8'd 57: rcp_u8_q16=17'd 1150; 8'd 58: rcp_u8_q16=17'd 1130; 8'd 59: rcp_u8_q16=17'd 1111; 8'd 60: rcp_u8_q16=17'd 1092; 8'd 61: rcp_u8_q16=17'd 1074; 8'd 62: rcp_u8_q16=17'd 1057; 8'd 63: rcp_u8_q16=17'd 1040;
            8'd 64: rcp_u8_q16=17'd 1024; 8'd 65: rcp_u8_q16=17'd 1008; 8'd 66: rcp_u8_q16=17'd  993; 8'd 67: rcp_u8_q16=17'd  978; 8'd 68: rcp_u8_q16=17'd  964; 8'd 69: rcp_u8_q16=17'd  950; 8'd 70: rcp_u8_q16=17'd  936; 8'd 71: rcp_u8_q16=17'd  923;
            8'd 72: rcp_u8_q16=17'd  910; 8'd 73: rcp_u8_q16=17'd  898; 8'd 74: rcp_u8_q16=17'd  886; 8'd 75: rcp_u8_q16=17'd  874; 8'd 76: rcp_u8_q16=17'd  862; 8'd 77: rcp_u8_q16=17'd  851; 8'd 78: rcp_u8_q16=17'd  840; 8'd 79: rcp_u8_q16=17'd  830;
            8'd 80: rcp_u8_q16=17'd  819; 8'd 81: rcp_u8_q16=17'd  809; 8'd 82: rcp_u8_q16=17'd  799; 8'd 83: rcp_u8_q16=17'd  790; 8'd 84: rcp_u8_q16=17'd  780; 8'd 85: rcp_u8_q16=17'd  771; 8'd 86: rcp_u8_q16=17'd  762; 8'd 87: rcp_u8_q16=17'd  753;
            8'd 88: rcp_u8_q16=17'd  745; 8'd 89: rcp_u8_q16=17'd  736; 8'd 90: rcp_u8_q16=17'd  728; 8'd 91: rcp_u8_q16=17'd  720; 8'd 92: rcp_u8_q16=17'd  712; 8'd 93: rcp_u8_q16=17'd  705; 8'd 94: rcp_u8_q16=17'd  697; 8'd 95: rcp_u8_q16=17'd  690;
            8'd 96: rcp_u8_q16=17'd  683; 8'd 97: rcp_u8_q16=17'd  676; 8'd 98: rcp_u8_q16=17'd  669; 8'd 99: rcp_u8_q16=17'd  662; 8'd100: rcp_u8_q16=17'd  655; 8'd101: rcp_u8_q16=17'd  649; 8'd102: rcp_u8_q16=17'd  643; 8'd103: rcp_u8_q16=17'd  636;
            8'd104: rcp_u8_q16=17'd  630; 8'd105: rcp_u8_q16=17'd  624; 8'd106: rcp_u8_q16=17'd  618; 8'd107: rcp_u8_q16=17'd  612; 8'd108: rcp_u8_q16=17'd  607; 8'd109: rcp_u8_q16=17'd  601; 8'd110: rcp_u8_q16=17'd  596; 8'd111: rcp_u8_q16=17'd  590;
            8'd112: rcp_u8_q16=17'd  585; 8'd113: rcp_u8_q16=17'd  580; 8'd114: rcp_u8_q16=17'd  575; 8'd115: rcp_u8_q16=17'd  570; 8'd116: rcp_u8_q16=17'd  565; 8'd117: rcp_u8_q16=17'd  560; 8'd118: rcp_u8_q16=17'd  555; 8'd119: rcp_u8_q16=17'd  551;
            8'd120: rcp_u8_q16=17'd  546; 8'd121: rcp_u8_q16=17'd  542; 8'd122: rcp_u8_q16=17'd  537; 8'd123: rcp_u8_q16=17'd  533; 8'd124: rcp_u8_q16=17'd  529; 8'd125: rcp_u8_q16=17'd  524; 8'd126: rcp_u8_q16=17'd  520; 8'd127: rcp_u8_q16=17'd  516;
            8'd128: rcp_u8_q16=17'd  512; 8'd129: rcp_u8_q16=17'd  508; 8'd130: rcp_u8_q16=17'd  504; 8'd131: rcp_u8_q16=17'd  500; 8'd132: rcp_u8_q16=17'd  496; 8'd133: rcp_u8_q16=17'd  493; 8'd134: rcp_u8_q16=17'd  489; 8'd135: rcp_u8_q16=17'd  485;
            8'd136: rcp_u8_q16=17'd  482; 8'd137: rcp_u8_q16=17'd  478; 8'd138: rcp_u8_q16=17'd  475; 8'd139: rcp_u8_q16=17'd  471; 8'd140: rcp_u8_q16=17'd  468; 8'd141: rcp_u8_q16=17'd  465; 8'd142: rcp_u8_q16=17'd  462; 8'd143: rcp_u8_q16=17'd  458;
            8'd144: rcp_u8_q16=17'd  455; 8'd145: rcp_u8_q16=17'd  452; 8'd146: rcp_u8_q16=17'd  449; 8'd147: rcp_u8_q16=17'd  446; 8'd148: rcp_u8_q16=17'd  443; 8'd149: rcp_u8_q16=17'd  440; 8'd150: rcp_u8_q16=17'd  437; 8'd151: rcp_u8_q16=17'd  434;
            8'd152: rcp_u8_q16=17'd  431; 8'd153: rcp_u8_q16=17'd  428; 8'd154: rcp_u8_q16=17'd  426; 8'd155: rcp_u8_q16=17'd  423; 8'd156: rcp_u8_q16=17'd  420; 8'd157: rcp_u8_q16=17'd  417; 8'd158: rcp_u8_q16=17'd  415; 8'd159: rcp_u8_q16=17'd  412;
            8'd160: rcp_u8_q16=17'd  410; 8'd161: rcp_u8_q16=17'd  407; 8'd162: rcp_u8_q16=17'd  405; 8'd163: rcp_u8_q16=17'd  402; 8'd164: rcp_u8_q16=17'd  400; 8'd165: rcp_u8_q16=17'd  397; 8'd166: rcp_u8_q16=17'd  395; 8'd167: rcp_u8_q16=17'd  392;
            8'd168: rcp_u8_q16=17'd  390; 8'd169: rcp_u8_q16=17'd  388; 8'd170: rcp_u8_q16=17'd  386; 8'd171: rcp_u8_q16=17'd  383; 8'd172: rcp_u8_q16=17'd  381; 8'd173: rcp_u8_q16=17'd  379; 8'd174: rcp_u8_q16=17'd  377; 8'd175: rcp_u8_q16=17'd  374;
            8'd176: rcp_u8_q16=17'd  372; 8'd177: rcp_u8_q16=17'd  370; 8'd178: rcp_u8_q16=17'd  368; 8'd179: rcp_u8_q16=17'd  366; 8'd180: rcp_u8_q16=17'd  364; 8'd181: rcp_u8_q16=17'd  362; 8'd182: rcp_u8_q16=17'd  360; 8'd183: rcp_u8_q16=17'd  358;
            8'd184: rcp_u8_q16=17'd  356; 8'd185: rcp_u8_q16=17'd  354; 8'd186: rcp_u8_q16=17'd  352; 8'd187: rcp_u8_q16=17'd  350; 8'd188: rcp_u8_q16=17'd  349; 8'd189: rcp_u8_q16=17'd  347; 8'd190: rcp_u8_q16=17'd  345; 8'd191: rcp_u8_q16=17'd  343;
            8'd192: rcp_u8_q16=17'd  341; 8'd193: rcp_u8_q16=17'd  340; 8'd194: rcp_u8_q16=17'd  338; 8'd195: rcp_u8_q16=17'd  336; 8'd196: rcp_u8_q16=17'd  334; 8'd197: rcp_u8_q16=17'd  333; 8'd198: rcp_u8_q16=17'd  331; 8'd199: rcp_u8_q16=17'd  329;
            8'd200: rcp_u8_q16=17'd  328; 8'd201: rcp_u8_q16=17'd  326; 8'd202: rcp_u8_q16=17'd  324; 8'd203: rcp_u8_q16=17'd  323; 8'd204: rcp_u8_q16=17'd  321; 8'd205: rcp_u8_q16=17'd  320; 8'd206: rcp_u8_q16=17'd  318; 8'd207: rcp_u8_q16=17'd  317;
            8'd208: rcp_u8_q16=17'd  315; 8'd209: rcp_u8_q16=17'd  314; 8'd210: rcp_u8_q16=17'd  312; 8'd211: rcp_u8_q16=17'd  311; 8'd212: rcp_u8_q16=17'd  309; 8'd213: rcp_u8_q16=17'd  308; 8'd214: rcp_u8_q16=17'd  306; 8'd215: rcp_u8_q16=17'd  305;
            8'd216: rcp_u8_q16=17'd  303; 8'd217: rcp_u8_q16=17'd  302; 8'd218: rcp_u8_q16=17'd  301; 8'd219: rcp_u8_q16=17'd  299; 8'd220: rcp_u8_q16=17'd  298; 8'd221: rcp_u8_q16=17'd  297; 8'd222: rcp_u8_q16=17'd  295; 8'd223: rcp_u8_q16=17'd  294;
            8'd224: rcp_u8_q16=17'd  293; 8'd225: rcp_u8_q16=17'd  291; 8'd226: rcp_u8_q16=17'd  290; 8'd227: rcp_u8_q16=17'd  289; 8'd228: rcp_u8_q16=17'd  287; 8'd229: rcp_u8_q16=17'd  286; 8'd230: rcp_u8_q16=17'd  285; 8'd231: rcp_u8_q16=17'd  284;
            8'd232: rcp_u8_q16=17'd  282; 8'd233: rcp_u8_q16=17'd  281; 8'd234: rcp_u8_q16=17'd  280; 8'd235: rcp_u8_q16=17'd  279; 8'd236: rcp_u8_q16=17'd  278; 8'd237: rcp_u8_q16=17'd  277; 8'd238: rcp_u8_q16=17'd  275; 8'd239: rcp_u8_q16=17'd  274;
            8'd240: rcp_u8_q16=17'd  273; 8'd241: rcp_u8_q16=17'd  272; 8'd242: rcp_u8_q16=17'd  271; 8'd243: rcp_u8_q16=17'd  270; 8'd244: rcp_u8_q16=17'd  269; 8'd245: rcp_u8_q16=17'd  267; 8'd246: rcp_u8_q16=17'd  266; 8'd247: rcp_u8_q16=17'd  265;
            8'd248: rcp_u8_q16=17'd  264; 8'd249: rcp_u8_q16=17'd  263; 8'd250: rcp_u8_q16=17'd  262; 8'd251: rcp_u8_q16=17'd  261; 8'd252: rcp_u8_q16=17'd  260; 8'd253: rcp_u8_q16=17'd  259; 8'd254: rcp_u8_q16=17'd  258; 8'd255: rcp_u8_q16=17'd  257;
            default: rcp_u8_q16 = 17'd0;
        endcase
    endfunction

    // -------------------------------------------------------------------------
    // FSM states
    // -------------------------------------------------------------------------
    typedef enum logic [4:0] {
        ST_IDLE       = 5'd0,
        ST_FPU_WAIT   = 5'd1,
        ST_FB_RD_WAIT = 5'd2,
        ST_FB_WR_WAIT = 5'd3,
        ST_TRI_SETUP  = 5'd4,
        ST_TRI_PX     = 5'd5,
        ST_PX_ZPRE    = 5'd6,
        ST_PX_ZCHK    = 5'd7,
        ST_PX_RCPWT   = 5'd8,
        ST_PX_MULW    = 5'd9,
        ST_PX_TEX_WT  = 5'd10,
        ST_PX_SPOT    = 5'd11,
        ST_PX_COMB1   = 5'd12,
        ST_PX_COMB2   = 5'd13,
        ST_PX_COMB3   = 5'd14,
        ST_PX_OUT     = 5'd15,
        ST_PX_ADV     = 5'd16,
        ST_CLEAR_LOOP = 5'd17,
        ST_CLEAR_BULK = 5'd18,
        ST_FOG_CALC   = 5'd19,
        ST_FOG_LOOP   = 5'd20,
        ST_LOS_RD     = 5'd21,
        ST_LOS_CALC   = 5'd22,
        ST_RES_PREF   = 5'd23,
        ST_RES_LOAD   = 5'd24,
        ST_RES_WAIT   = 5'd25,
        ST_RES_LATCH  = 5'd26,
        ST_RES_AVG    = 5'd27,
        ST_RES_OVER1  = 5'd28,
        ST_RES_OVER2  = 5'd29,
        ST_RES_OVER3  = 5'd30,
        ST_RES_DONE   = 5'd31
    } state_t;

    state_t state, fpu_ret, rd_ret, wr_ret;
    logic [5:0] step;

    task automatic call_fpu(
        input r3d_fp32_op_t op_i,
        input logic [31:0]  a_i,
        input logic [31:0]  b_i,
        input state_t       ret_i
    );
        fpu_start <= 1'b1;
        fpu_op    <= op_i;
        fpu_a     <= a_i;
        fpu_b     <= b_i;
        fpu_ret   <= ret_i;
        state     <= ST_FPU_WAIT;
    endtask

    task automatic call_fb_rd(
        input logic [17:0] addr_i,
        input state_t      ret_i,
        input logic        need_rgba_i
    );
        fb_rd_req       <= 1'b1;
        fb_rd_addr      <= addr_i;
        fb_rd_need_rgba <= need_rgba_i;
        rd_ret          <= ret_i;
        state           <= ST_FB_RD_WAIT;
    endtask

    // -------------------------------------------------------------------------
    // Latched viewport, triangle & Block-FP incremental steppers
    // -------------------------------------------------------------------------
    // Attr indices: 0=iw, 1=u_iw, 2=v_iw, 3=lb_iw, 4=sh_iw, 5=vz_iw, 6=fd_iw
    r3d_vp_t  vp;
    r3d_tri_t tri_r;
    logic [31:0] cur_a0, cur_a1, cur_a2;
    logic signed [31:0] sx_q[0:2], sy_q[0:2];
    logic signed [39:0] e_row[0:2], e_cur[0:2], e_dx[0:2], e_dy[0:2];
    logic signed [39:0] blk_row[0:6], blk_cur[0:6], blk_dx[0:6], blk_dy[0:6];
    logic [9:0]  blk_exp[0:6];
    logic signed [23:0] sm_a0, sm_b0, sm_a1, sm_b1;
    logic signed [47:0] sm_p0, sm_p1;
    logic [1:0]  sm_idx;
    logic        tl[0:2];
    logic [31:0] inv_area_f, z_bias_f, dz_scale_f;
    logic [31:0] fx1_f, fx2_f, fy1_f, fy2_f, b1_start_f, b2_start_f;
    logic [31:0] ps_d1, ps_d2, ps_s_f, ps_dx_f, ps_dy_f;
    logic [2:0]  ps_idx;
    logic        tri_need_fd, tri_fog_en, tri_spot_en, tri_need_vz, tri_orig_a_lt1;

    // Precomputed Q7.12 triangle/viewport constants
    logic signed [19:0] tri_cr_q, tri_cg_q, tri_cb_q, tri_ca_q;
    logic signed [19:0] sun_int_q, amb_int_q;
    logic signed [19:0] fog_cr_q, fog_cg_q, fog_cb_q, fog_start_q, fog_int_q;
    logic signed [19:0] spec_gain_q, flat_spec_q;

    // Bounding box & scan position
    logic [9:0]  min_x, max_x, min_y, max_y, cur_x, cur_y;
    logic [17:0] clr_addr, clr_end;
    logic        clr_is_fb;

    // Per-pixel working registers
    logic        z_rd_done, z_mul_done, rcp_got, fog_conv_pend;
    logic [1:0]  z_conv_cyc;
    logic [31:0] conv_f_r;
    logic [9:0]  conv_eref_r;
    logic [31:0] px_iw_f, px_w_f, px_depth;
    logic [31:0] px_uiw_f, px_viw_f, px_lbiw_f, px_shiw_f, px_vziw_f;
    logic [31:0] px_u_f, px_v_f, px_lb_f, px_sh_f, px_vz_f;
    logic [1:0]  rcp_cyc;
    logic        tex_done, spot_done, fog_done, fog_launched, spec_done;
    logic [2:0]  mulw_cyc;
    logic [2:0]  spec_cnt;
    logic [12:0] spec_sq_q;
    logic signed [19:0] sp_lobe_q, fog_a_q, spec_q, sh_raw_q;
    logic signed [19:0] col_r_q, col_g_q, col_b_q, col_a_q;
    logic signed [19:0] lr_q, lg_q, lb_q;
    logic [31:0] sp_ell, sp_en, acc, reg_a;
    logic [1:0]  los_pri_r;

    // Fog rect scratch (8-bit integer only)
    logic [7:0]  fog_amb_r, fog_amb_g, fog_amb_b, fog_a_r, fog_inva;
    wire _unused_ok = &{1'b0, fog_rect_atten};

    // Resolve scratch (3-row M20K ring buffer)
    logic [1:0]  pf_row_sel, res_cur_rb, res_up_rb, res_dn_rb;
    logic [9:0]  pf_x, pf_y, res_x, res_y;
    logic        res_row_init, res_is_mix;
    logic [32:0] res_px_l, res_px_c, res_px_r, res_px_u, res_px_d;
    logic [7:0]  ov_fr, ov_fg, ov_fb, ov_fa, ov_br, ov_bg, ov_bb, ov_ba;
    logic [7:0]  ov_b_wt, ov_a8;
    logic [16:0] ov_r_num, ov_g_num, ov_b_num, ov_inv_a8;

    assign busy      = (state != ST_IDLE);
    assign tri_ready = (state == ST_IDLE);

    logic frame_has_trans;
    assign frame_has_trans_o = frame_has_trans;

    // -------------------------------------------------------------------------
    // Shared combinational conversion & Q7.12 multiply engines (ALM/DSP trim)
    // -------------------------------------------------------------------------
    // 1x shared blk_to_f32 (was 4x)
    logic signed [39:0] blk_conv_val;
    logic [9:0]         blk_conv_exp;
    always_comb begin
        blk_conv_val = 40'sd0;
        blk_conv_exp = 10'd0;
        case (state)
            ST_TRI_PX: begin
                blk_conv_val = blk_cur[0];
                blk_conv_exp = blk_exp[0];
            end
            ST_PX_ZPRE: begin
                blk_conv_val = blk_cur[1];
                blk_conv_exp = blk_exp[1];
            end
            ST_PX_ZCHK: begin
                if (z_conv_cyc == 2'd0) begin
                    blk_conv_val = blk_cur[2];
                    blk_conv_exp = blk_exp[2];
                end else begin
                    blk_conv_val = blk_cur[3];
                    blk_conv_exp = blk_exp[3];
                end
            end
            ST_PX_RCPWT: begin
                if (rcp_cyc == 2'd0) begin
                    blk_conv_val = blk_cur[4];
                    blk_conv_exp = blk_exp[4];
                end else begin
                    blk_conv_val = blk_cur[5];
                    blk_conv_exp = blk_exp[5];
                end
            end
            default: ;
        endcase
    end
    wire [31:0] blk_conv_res = blk_to_f32(blk_conv_val, blk_conv_exp);

    // Unified 1x shared f32_to_blk driven strictly by registered (conv_f_r, conv_eref_r)
    // e_ref=155 puts 2^0 at bit 8 (Q8); e_ref=151 puts 2^0 at bit 12 (Q12)
    wire signed [39:0] blk_in_res = f32_to_blk(conv_f_r, conv_eref_r);
    wire signed [31:0] q8_conv_res =
        (!blk_in_res[39] && (|blk_in_res[38:30])) ?  32'sd1073741823 :
        ( blk_in_res[39] && (!(&blk_in_res[38:30]) || (blk_in_res[29:0] == 30'd0))) ? -32'sd1073741823 :
        blk_in_res[31:0];
    wire signed [19:0] q12_conv_res =
        (!blk_in_res[39] && (|blk_in_res[38:19])) ?  20'sd524287 :
        ( blk_in_res[39] && (!(&blk_in_res[38:19]) || (blk_in_res[18:0] == 19'd0))) ? -20'sd524287 :
        blk_in_res[19:0];

    // 1x shared fb_idx (was 10x)
    logic [9:0] fb_x_sel, fb_y_sel;
    always_comb begin
        r3d_vp_t ve_fb;
        ve_fb    = vp_load ? vp_in : vp;
        fb_x_sel = cur_x;
        fb_y_sel = cur_y;
        case (state)
            ST_IDLE: begin
                fb_x_sel = (ve_fb.los_x >= 16'd496) ? 10'd495 : ve_fb.los_x[9:0];
                fb_y_sel = (ve_fb.los_y == 16'd0)   ? 10'd383 :
                           (ve_fb.los_y >= 16'd384) ? 10'd0   : (10'd384 - ve_fb.los_y[9:0]);
            end
            ST_RES_PREF: begin
                fb_x_sel = fb_rd_req ? (pf_x + 10'd1) : pf_x;
                fb_y_sel = pf_y;
            end
            ST_RES_AVG,
            ST_RES_OVER3: begin
                fb_x_sel = res_x;
                fb_y_sel = res_y;
            end
            default: ;
        endcase
    end
    wire [17:0] fb_idx_w = fb_idx(fb_x_sel, fb_y_sel);

    // 4x shared div255_16 lanes (was 14x)
    logic [16:0] d255_in0, d255_in1, d255_in2, d255_in3;
    always_comb begin
        r3d_vp_t ve_d;
        ve_d     = vp_load ? vp_in : vp;
        d255_in0 = 17'd0; d255_in1 = 17'd0; d255_in2 = 17'd0; d255_in3 = 17'd0;
        case (state)
            ST_IDLE: begin
                d255_in0 = {1'b0, {8'd0, ve_d.fog_r} * {8'd0, ve_d.fog_ambient}};
                d255_in1 = {1'b0, {8'd0, ve_d.fog_g} * {8'd0, ve_d.fog_ambient}};
                d255_in2 = {1'b0, {8'd0, ve_d.fog_b} * {8'd0, ve_d.fog_ambient}};
            end
            ST_FOG_CALC: begin
                d255_in0 = {1'b0, {8'd0, fog_rect_r} * {8'd0, fog_rect_amb}};
                d255_in1 = {1'b0, {8'd0, fog_rect_g} * {8'd0, fog_rect_amb}};
                d255_in2 = {1'b0, {8'd0, fog_rect_b} * {8'd0, fog_rect_amb}};
            end
            ST_FOG_LOOP: begin
                d255_in0 = {1'b0, {8'd0, fog_amb_r} * {8'd0, fog_a_r}} + {1'b0, {8'd0, fb_rd_rgba[31:24]} * {8'd0, fog_inva}};
                d255_in1 = {1'b0, {8'd0, fog_amb_g} * {8'd0, fog_a_r}} + {1'b0, {8'd0, fb_rd_rgba[23:16]} * {8'd0, fog_inva}};
                d255_in2 = {1'b0, {8'd0, fog_amb_b} * {8'd0, fog_a_r}} + {1'b0, {8'd0, fb_rd_rgba[15:8]}  * {8'd0, fog_inva}};
                d255_in3 = {1'b0, {8'd0, fog_a_r}   * 16'd255}          + {1'b0, {8'd0, fb_rd_rgba[7:0]}   * {8'd0, fog_inva}};
            end
            ST_RES_OVER1: begin
                d255_in0 = {1'b0, {8'd0, ov_ba} * {8'd0, 8'd255 - ov_fa}};
            end
            ST_RES_OVER3: begin
                d255_in0 = ov_r_num;
                d255_in1 = ov_g_num;
                d255_in2 = ov_b_num;
            end
            default: ;
        endcase
    end
    wire [7:0] d255_res0 = div255_16(d255_in0);
    wire [7:0] d255_res1 = div255_16(d255_in1);
    wire [7:0] d255_res2 = div255_16(d255_in2);
    wire [7:0] d255_res3 = div255_16(d255_in3);

    // 4x shared u8_to_q12 lanes (was 10x)
    logic [7:0] u8q_in0, u8q_in1, u8q_in2, u8q_in3;
    always_comb begin
        u8q_in0 = 8'd0; u8q_in1 = 8'd0; u8q_in2 = 8'd0; u8q_in3 = 8'd0;
        case (state)
            ST_IDLE: begin
                u8q_in0 = tri_in.col_r;
                u8q_in1 = tri_in.col_g;
                u8q_in2 = tri_in.col_b;
            end
            ST_TRI_SETUP: begin
                u8q_in0 = fog_amb_r;
                u8q_in1 = fog_amb_g;
                u8q_in2 = fog_amb_b;
            end
            ST_PX_COMB1: begin
                u8q_in0 = ts_out_r;
                u8q_in1 = ts_out_g;
                u8q_in2 = ts_out_b;
                u8q_in3 = ts_out_a;
            end
            default: ;
        endcase
    end
    wire signed [19:0] u8q_res0 = u8_to_q12(u8q_in0);
    wire signed [19:0] u8q_res1 = u8_to_q12(u8q_in1);
    wire signed [19:0] u8q_res2 = u8_to_q12(u8q_in2);
    wire signed [19:0] u8q_res3 = u8_to_q12(u8q_in3);

    // Specular squaring next term (shared with mq1_a on final squaring cycle)
    wire [25:0] spec_sq_prod = (26'(spec_sq_q) * 26'(spec_sq_q)) + 26'd2048;
    wire [12:0] spec_sq_next = spec_sq_prod[24:12];

    // 5x shared mul_q12 lanes (was 14x) — scalar wires keep Verilator dependency graph acyclic
    logic signed [19:0] mq0_a, mq0_b, mq1_a, mq1_b, mq2_a, mq2_b, mq3_a, mq3_b, mq4_a, mq4_b;
    wire signed [19:0] mq0_res = mul_q12(mq0_a, mq0_b);
    wire signed [19:0] mq1_res = mul_q12(mq1_a, mq1_b);
    wire signed [19:0] mq2_res = mul_q12(mq2_a, mq2_b);
    wire signed [19:0] mq3_res = mul_q12(mq3_a, mq3_b);
    wire signed [19:0] mq4_res = mul_q12(mq4_a, mq4_b);

    // Widen fog sum to signed 21-bit before clamping so positive fog_start + saturating density never wraps
    wire signed [20:0] fog_sum_w = {fog_start_q[19], fog_start_q} + {q12_conv_res[19], q12_conv_res};
    wire signed [19:0] fog_sum_clamped =
        fog_sum_w[20] ? 20'sd0 : (fog_sum_w > 21'sd4096) ? 20'sd4096 : fog_sum_w[19:0];

    always_comb begin
        mq0_a = 20'sd0; mq0_b = 20'sd0;
        mq1_a = 20'sd0; mq1_b = 20'sd0;
        mq2_a = 20'sd0; mq2_b = 20'sd0;
        mq3_a = 20'sd0; mq3_b = 20'sd0;
        case (state)
            ST_PX_MULW: begin
                mq0_a = flat_spec_q; mq0_b = spec_gain_q;
            end
            ST_PX_TEX_WT: begin
                mq0_a = fog_int_q; mq0_b = fog_sum_clamped;
                mq1_a = $signed({7'd0, spec_sq_next}); mq1_b = spec_gain_q;
            end
            ST_PX_COMB1: begin
                mq0_a = u8q_res0; mq0_b = tri_cr_q;
                mq1_a = u8q_res1; mq1_b = tri_cg_q;
                mq2_a = u8q_res2; mq2_b = tri_cb_q;
                mq3_a = u8q_res3; mq3_b = tri_ca_q;
            end
            ST_PX_COMB2: begin
                mq0_a = col_r_q; mq0_b = lr_eff;
                mq1_a = col_g_q; mq1_b = lg_eff;
                mq2_a = col_b_q; mq2_b = lb_eff;
            end
            ST_PX_COMB3: begin
                mq0_a = fog_cr_q - col_r_q; mq0_b = fog_a_q;
                mq1_a = fog_cg_q - col_g_q; mq1_b = fog_a_q;
                mq2_a = fog_cb_q - col_b_q; mq2_b = fog_a_q;
            end
            default: ;
        endcase
    end

    // Decouple mq4_a from mq3_res (breaks cascaded mq3->mq4 DSP chain in ST_PX_COMB1)
    wire signed [19:0] comb1_sf_w = (sh_raw_q[19] && vp.sun_clamp) ? 20'sd0 : sh_raw_q;
    always_comb begin
        mq4_a = comb1_sf_w;
        mq4_b = sun_int_q;
    end

    // Apply translucent negative-shade clamp in ST_PX_COMB2 on registered col_a_q
    wire comb2_clamp_neg = sh_raw_q[19] && !vp.sun_clamp && (col_a_q < 20'sd4092);
    wire signed [19:0] lr_eff = comb2_clamp_neg ? clamp01_q12(amb_int_q + (vp.spot_col[2] ? sp_lobe_q : 20'sd0)) : lr_q;
    wire signed [19:0] lg_eff = comb2_clamp_neg ? clamp01_q12(amb_int_q + (vp.spot_col[1] ? sp_lobe_q : 20'sd0)) : lg_q;
    wire signed [19:0] lb_eff = comb2_clamp_neg ? clamp01_q12(amb_int_q + (vp.spot_col[0] ? sp_lobe_q : 20'sd0)) : lb_q;

    // Helper: advance ring buffer index modulo 3
    function automatic logic [1:0] rb_inc(input logic [1:0] r);
        rb_inc = (r == 2'd2) ? 2'd0 : (r + 2'd1);
    endfunction

    function automatic logic [1:0] rb_dec(input logic [1:0] r);
        rb_dec = (r == 2'd0) ? 2'd2 : (r - 2'd1);
    endfunction

    // Combinational helpers for active attribute skip in ST_TRI_SETUP
    function automatic logic attr_needed(
        input logic [2:0] idx,
        input logic       textured,
        input logic       lighting,
        input logic       need_vz,
        input logic       need_fd
    );
        case (idx)
            3'd0:    attr_needed = 1'b1;
            3'd1,
            3'd2,
            3'd3:    attr_needed = textured;
            3'd4:    attr_needed = lighting;
            3'd5:    attr_needed = need_vz;
            3'd6:    attr_needed = need_fd;
            default: attr_needed = 1'b0;
        endcase
    endfunction

    // Single shared pixel-advance adder bank (was duplicated 7x via advance_pixel task)
    wire adv_x_lt = (cur_x < max_x);
    wire adv_y_lt = (cur_y < max_y);
    wire signed [39:0] e_next[0:2];
    wire signed [39:0] blk_next[0:6];
    generate
        for (genvar ej = 0; ej < 3; ej++) begin : g_e_add
            assign e_next[ej] = (adv_x_lt ? e_cur[ej] : e_row[ej]) + (adv_x_lt ? e_dx[ej] : e_dy[ej]);
        end
        for (genvar bk = 0; bk < 7; bk++) begin : g_blk_add
            assign blk_next[bk] = (adv_x_lt ? blk_cur[bk] : blk_row[bk]) + (adv_x_lt ? blk_dx[bk] : blk_dy[bk]);
        end
    endgenerate

    always_ff @(posedge clk) begin
        if (rst) begin
            state           <= ST_IDLE;
            fpu_start       <= 1'b0;
            fpu_op          <= FP32_ADD;
            fpu_a           <= 32'd0;
            fpu_b           <= 32'd0;
            fpu_ret         <= ST_IDLE;
            rd_ret          <= ST_IDLE;
            wr_ret          <= ST_IDLE;
            rcp_start       <= 1'b0;
            rcp_in          <= 32'd0;
            m0_v <= 1'b0; m1_v <= 1'b0; m2_v <= 1'b0;
            m0_a <= 32'd0; m0_b <= 32'd0;
            m1_a <= 32'd0; m1_b <= 32'd0;
            m2_a <= 32'd0; m2_b <= 32'd0;
            rb_we           <= 3'b000;
            rb_re           <= 3'b000;
            rb_waddr        <= 9'd0;
            rb_wdata        <= 33'd0;
            for (int i = 0; i < 3; i++) rb_raddr[i] <= 9'd0;
            cmd_done        <= 1'b0;
            ts_req_valid    <= 1'b0;
            fb_rd_req       <= 1'b0;
            fb_rd_need_rgba <= 1'b0;
            fb_rd_addr      <= 18'd0;
            fb_clr_req      <= 1'b0;
            fb_clr_is_fb    <= 1'b0;
            fb_wr_req       <= 1'b0;
            fb_wr_addr      <= 18'd0;
            fb_wr_rgba_we   <= 1'b0;
            fb_wr_rgba      <= 32'd0;
            fb_wr_mark      <= 1'b0;
            fb_wr_ds_we     <= 1'b0;
            fb_wr_depth     <= 32'd0;
            fb_wr_stencil   <= 8'd0;
            fb_wr_res_we    <= 1'b0;
            fb_wr_res_rgba  <= 32'd0;
            step            <= 6'd0;
            ps_idx          <= 3'd0;
            dbg_px_tested   <= 32'd0;
            dbg_px_passed_z <= 32'd0;
            dbg_px_shaded   <= 32'd0;
            for (int i = 0; i < 4; i++) los_val[i] <= 32'd0;
            vp    <= '0;
            tri_r <= '0;
            cur_a0 <= 32'd0; cur_a1 <= 32'd0; cur_a2 <= 32'd0;
            for (int i = 0; i < 7; i++) begin
                blk_row[i] <= 40'sd0; blk_cur[i] <= 40'sd0;
                blk_dx[i]  <= 40'sd0; blk_dy[i]  <= 40'sd0;
                blk_exp[i] <= 10'd0;
            end
            for (int i = 0; i < 3; i++) begin
                sx_q[i] <= 32'sd0; sy_q[i] <= 32'sd0;
                e_row[i] <= 40'sd0; e_cur[i] <= 40'sd0; e_dx[i] <= 40'sd0; e_dy[i] <= 40'sd0;
                tl[i] <= 1'b0;
            end
            min_x <= 10'd0; max_x <= 10'd0; min_y <= 10'd0; max_y <= 10'd0;
            cur_x <= 10'd0; cur_y <= 10'd0;
            clr_addr <= 18'd0; clr_end <= 18'd0; clr_is_fb <= 1'b0;
            z_rd_done <= 1'b0; z_mul_done <= 1'b0; rcp_got <= 1'b0; z_conv_cyc <= 2'd0;
            fog_conv_pend <= 1'b0; conv_f_r <= 32'd0; conv_eref_r <= 10'd151;
            tex_done <= 1'b0; spot_done <= 1'b0; fog_done <= 1'b0; fog_launched <= 1'b0; spec_done <= 1'b0;
            rcp_cyc <= 2'd0; mulw_cyc <= 3'd0; spec_cnt <= 3'd0; spec_sq_q <= 13'd0;
            los_pri_r <= 2'd0;
            frame_has_trans <= 1'b0;
            tri_need_fd <= 1'b0; tri_fog_en <= 1'b0; tri_spot_en <= 1'b0; tri_need_vz <= 1'b0; tri_orig_a_lt1 <= 1'b0;
            px_iw_f <= 32'd0; px_w_f <= 32'd0; px_depth <= 32'd0;
            px_uiw_f <= 32'd0; px_viw_f <= 32'd0; px_lbiw_f <= 32'd0; px_shiw_f <= 32'd0; px_vziw_f <= 32'd0;
            px_u_f <= 32'd0; px_v_f <= 32'd0; px_lb_f <= 32'd0; px_sh_f <= 32'd0; px_vz_f <= 32'd0;
            sp_lobe_q <= 20'sd0; fog_a_q <= 20'sd0; spec_q <= 20'sd0; sh_raw_q <= 20'sd0;
            col_r_q <= 20'sd0; col_g_q <= 20'sd0; col_b_q <= 20'sd0; col_a_q <= 20'sd0;
            lr_q <= 20'sd0; lg_q <= 20'sd0; lb_q <= 20'sd0;
            pf_row_sel <= 2'd0; res_cur_rb <= 2'd0; res_up_rb <= 2'd2; res_dn_rb <= 2'd1;
            pf_x <= 10'd0; pf_y <= 10'd0; res_x <= 10'd0; res_y <= 10'd0;
            res_row_init <= 1'b0;
            res_px_l <= 33'd0; res_px_c <= 33'd0; res_px_r <= 33'd0; res_px_u <= 33'd0; res_px_d <= 33'd0;
            res_is_mix <= 1'b0;
            ov_fr <= 8'd0; ov_fg <= 8'd0; ov_fb <= 8'd0; ov_fa <= 8'd0;
            ov_br <= 8'd0; ov_bg <= 8'd0; ov_bb <= 8'd0; ov_ba <= 8'd0;
            ov_b_wt <= 8'd0; ov_a8 <= 8'd0;
            ov_r_num <= 17'd0; ov_g_num <= 17'd0; ov_b_num <= 17'd0; ov_inv_a8 <= 17'd0;
        end else begin
            logic do_advance;
            do_advance   = 1'b0;
            cmd_done     <= 1'b0;
            ts_req_valid <= 1'b0;
            rcp_start    <= 1'b0;
            m0_v         <= 1'b0;
            m1_v         <= 1'b0;
            m2_v         <= 1'b0;
            rb_we        <= 3'b000;
            rb_re        <= 3'b000;
            if (!EXT_FPU || state != ST_FPU_WAIT || fpu_gnt) fpu_start <= 1'b0;
            if (vp_load) vp <= vp_in;
            if (fb_wr_req && fb_wr_rgba_we && fb_wr_mark) frame_has_trans <= 1'b1;

            unique case (state)
                ST_IDLE: begin
                    fb_rd_req     <= 1'b0;
                    fb_wr_req     <= 1'b0;
                    fb_wr_rgba_we <= 1'b0;
                    fb_wr_ds_we   <= 1'b0;
                    fb_wr_res_we  <= 1'b0;
                    if (cmd_clear_ds || cmd_clear_fb) begin
                        if (cmd_clear_fb) begin
                            frame_has_trans <= 1'b0;
                            for (int i = 0; i < 4; i++) los_val[i] <= 32'd0;
                        end
                        if (FAST_CLEAR) begin
                            fb_clr_req   <= 1'b1;
                            fb_clr_is_fb <= cmd_clear_fb;
                            state        <= ST_CLEAR_BULK;
                        end else begin
                            clr_addr  <= 18'd0;
                            clr_end   <= 18'd190464;
                            clr_is_fb <= cmd_clear_fb;
                            state     <= ST_CLEAR_LOOP;
                        end
                    end else if (cmd_fog_rect) begin
                        r3d_vp_t ve;
                        ve = vp_load ? vp_in : vp;
                        cur_x <= ve.vp_x[9:0];
                        cur_y <= ve.vp_y[9:0];
                        max_x <= (ve.vp_x + ve.vp_w > 16'd496) ? 10'd495 : (ve.vp_x[9:0] + ve.vp_w[9:0] - 10'd1);
                        max_y <= (ve.vp_y + ve.vp_h > 16'd384) ? 10'd383 : (ve.vp_y[9:0] + ve.vp_h[9:0] - 10'd1);
                        min_x <= ve.vp_x[9:0];
                        step  <= 6'd0;
                        state <= ST_FOG_CALC;
                    end else if (cmd_los) begin
                        r3d_vp_t ve;
                        ve = vp_load ? vp_in : vp;
                        los_pri_r <= cmd_los_pri;
                        if (ve.los_x != 16'd0 || ve.los_y != 16'd0) begin
                            call_fb_rd(fb_idx_w, ST_LOS_RD, 1'b0);
                        end else begin
                            cmd_done <= 1'b1;
                        end
                    end else if (cmd_resolve) begin
                        if (SKIP_OPAQUE_RESOLVE && !frame_has_trans) begin
                            cmd_done <= 1'b1;
                        end else begin
                            // Prefetch row 0 into ring buffer slot 0
                            pf_row_sel  <= 2'd0;
                            res_cur_rb  <= 2'd0;
                            res_up_rb   <= 2'd2;
                            res_dn_rb   <= 2'd1;
                            pf_x        <= 10'd0;
                            pf_y        <= 10'd0;
                            res_x       <= 10'd0;
                            res_y       <= 10'd0;
                            state       <= ST_RES_PREF;
                        end
                    end else if (tri_valid) begin
                        logic fd0_pos, fd1_pos, fd2_pos;
                        logic fd0_negz, fd1_negz, fd2_negz;
                        fd0_pos  = !tri_in.v0.face_dot[31] && (tri_in.v0.face_dot[30:23] != 8'd0);
                        fd1_pos  = !tri_in.v1.face_dot[31] && (tri_in.v1.face_dot[30:23] != 8'd0);
                        fd2_pos  = !tri_in.v2.face_dot[31] && (tri_in.v2.face_dot[30:23] != 8'd0);
                        fd0_negz = !fd0_pos;
                        fd1_negz = !fd1_pos;
                        fd2_negz = !fd2_pos;
                        if (fd0_pos && fd1_pos && fd2_pos) begin
                            // Entire triangle is backfacing; drop immediately
                            state <= ST_IDLE;
                        end else begin
                            r3d_vp_t ve;
                            logic f_en, s_en;
                            logic signed [19:0] cr_t, cg_t, cb_t;
                            ve   = vp_load ? vp_in : vp;
                            f_en = (ve.fog_density[30:23] != 8'd0) || (ve.fog_start[30:23] != 8'd0);
                            s_en = (ve.spot_extent[30:23] != 8'd0) && (ve.spot_col != 3'b000);
                            tri_r          <= tri_in;
                            tri_need_fd    <= !(fd0_negz && fd1_negz && fd2_negz);
                            tri_fog_en     <= f_en;
                            tri_spot_en    <= s_en;
                            tri_need_vz    <= f_en || s_en;
                            tri_orig_a_lt1 <= (tri_in.orig_col_a < 8'd255);
                            tri_cr_q       <= tri_in.translator_map ? (u8q_res0 <<< 4) : u8q_res0;
                            tri_cg_q       <= tri_in.translator_map ? (u8q_res1 <<< 4) : u8q_res1;
                            tri_cb_q       <= tri_in.translator_map ? (u8q_res2 <<< 4) : u8q_res2;
                            fog_amb_r      <= d255_res0;
                            fog_amb_g      <= d255_res1;
                            fog_amb_b      <= d255_res2;
                            fog_int_q      <= $signed({7'd0, tri_in.fog_mod, 8'd0});
                            spec_gain_q    <= 20'sd0;
                            z_bias_f    <= tri_in.layered ? R3D_LAYER_DEPTH_BIAS : F32_ONE;
                            conv_f_r    <= tri_in.v0.sx;
                            conv_eref_r <= 10'd155;
                            step        <= 6'd53;
                            state       <= ST_TRI_SETUP;
                        end
                    end
                end

                ST_FPU_WAIT: begin
                    if (fpu_fin) state <= fpu_ret;
                end

                ST_FB_RD_WAIT: begin
                    if (fb_rd_ack) begin
                        fb_rd_req <= 1'b0;
                        state     <= rd_ret;
                    end
                end

                ST_FB_WR_WAIT: begin
                    if (fb_wr_ack) begin
                        fb_wr_req     <= 1'b0;
                        fb_wr_rgba_we <= 1'b0;
                        fb_wr_ds_we   <= 1'b0;
                        fb_wr_res_we  <= 1'b0;
                        state         <= wr_ret;
                    end
                end

                ST_CLEAR_BULK: begin
                    if (fb_clr_ack) begin
                        fb_clr_req <= 1'b0;
                        cmd_done   <= 1'b1;
                        state      <= ST_IDLE;
                    end
                end

                ST_CLEAR_LOOP: begin
                    if (clr_addr >= clr_end) begin
                        cmd_done <= 1'b1;
                        state    <= ST_IDLE;
                    end else begin
                        fb_wr_req     <= 1'b1;
                        fb_wr_addr    <= clr_addr;
                        fb_wr_ds_we   <= !clr_is_fb;
                        fb_wr_depth   <= F32_ZERO;
                        fb_wr_stencil <= 8'd0;
                        fb_wr_rgba_we <= clr_is_fb;
                        fb_wr_rgba    <= 32'd0;
                        fb_wr_mark    <= 1'b0;
                        fb_wr_res_we  <= 1'b0;
                        clr_addr      <= clr_addr + 18'd1;
                        wr_ret        <= ST_CLEAR_LOOP;
                        state         <= ST_FB_WR_WAIT;
                    end
                end

                // =============================================================
                // Triangle setup: Q12.8 edges + Block-FP Q4.44 plane steppers
                // =============================================================
                ST_TRI_SETUP: begin
                    case (step)
                        6'd0: begin
                            logic signed [31:0] dx1, dy1, dx2, dy2;
                            dx1 = sx_q[1] - sx_q[0]; dy1 = sy_q[1] - sy_q[0];
                            dx2 = sx_q[2] - sx_q[0]; dy2 = sy_q[2] - sy_q[0];
                            sm_a0 <= dx1[23:0]; sm_b0 <= dy2[23:0];
                            sm_a1 <= dx2[23:0]; sm_b1 <= dy1[23:0];
                            step  <= 6'd1;
                        end
                        6'd1: begin
                            sm_p0 <= $signed(sm_a0) * $signed(sm_b0);
                            sm_p1 <= $signed(sm_a1) * $signed(sm_b1);
                            step  <= 6'd2;
                        end
                        6'd2: begin
                            logic signed [47:0] area_q16;
                            area_q16 = sm_p0 - sm_p1;
                            if (area_q16 == 48'sd0) begin
                                state <= ST_IDLE;
                            end else begin
                                if (area_q16 < 48'sd0) begin
                                    sx_q[1] <= sx_q[2]; sx_q[2] <= sx_q[1];
                                    sy_q[1] <= sy_q[2]; sy_q[2] <= sy_q[1];
                                    tri_r.v1 <= tri_r.v2;
                                    tri_r.v2 <= tri_r.v1;
                                end
                                step <= 6'd3;
                            end
                        end
                        6'd3: begin
                            logic signed [11:0] fx0, fx1, fx2, fy0, fy1, fy2;
                            logic signed [11:0] bmnx, bmxx, bmny, bmxy, vmnx, vmxx, vmny, vmxy;
                            fx0 = f32_floor_px(sx_q[0]); fx1 = f32_floor_px(sx_q[1]); fx2 = f32_floor_px(sx_q[2]);
                            fy0 = f32_floor_px(sy_q[0]); fy1 = f32_floor_px(sy_q[1]); fy2 = f32_floor_px(sy_q[2]);
                            bmnx = (fx0 < fx1) ? ((fx0 < fx2) ? fx0 : fx2) : ((fx1 < fx2) ? fx1 : fx2);
                            bmxx = (fx0 > fx1) ? ((fx0 > fx2) ? fx0 : fx2) : ((fx1 > fx2) ? fx1 : fx2);
                            bmny = (fy0 < fy1) ? ((fy0 < fy2) ? fy0 : fy2) : ((fy1 < fy2) ? fy1 : fy2);
                            bmxy = (fy0 > fy1) ? ((fy0 > fy2) ? fy0 : fy2) : ((fy1 > fy2) ? fy1 : fy2);
                            vmnx = $signed(vp.vp_x[11:0]);
                            vmxx = $signed(vp.vp_x[11:0]) + $signed({1'b0, vp.vp_w[10:0]}) - 12'sd1;
                            vmny = $signed(vp.vp_y[11:0]);
                            vmxy = $signed(vp.vp_y[11:0]) + $signed({1'b0, vp.vp_h[10:0]}) - 12'sd1;
                            if (vmnx < 12'sd0) vmnx = 12'sd0;
                            if (vmxx > 12'sd495) vmxx = 12'sd495;
                            if (vmny < 12'sd0) vmny = 12'sd0;
                            if (vmxy > 12'sd383) vmxy = 12'sd383;
                            if (bmnx < vmnx) bmnx = vmnx;
                            if (bmxx > vmxx) bmxx = vmxx;
                            if (bmny < vmny) bmny = vmny;
                            if (bmxy > vmxy) bmxy = vmxy;
                            if (bmnx > bmxx || bmny > bmxy) begin
                                state <= ST_IDLE;
                            end else begin
                                logic signed [31:0] dx0, dy0, rx0, ry0;
                                min_x <= bmnx[9:0]; max_x <= bmxx[9:0];
                                min_y <= bmny[9:0]; max_y <= bmxy[9:0];
                                cur_x <= bmnx[9:0]; cur_y <= bmny[9:0];
                                for (int e = 0; e < 3; e++) begin
                                    logic [1:0] ia, ib;
                                    logic signed [31:0] dx, dy;
                                    ia = (e == 0) ? 2'd1 : ((e == 1) ? 2'd2 : 2'd0);
                                    ib = (e == 0) ? 2'd2 : ((e == 1) ? 2'd0 : 2'd1);
                                    dx = sx_q[ib] - sx_q[ia];
                                    dy = sy_q[ib] - sy_q[ia];
                                    tl[e]   <= (dy < 32'sd0) || (dy == 32'sd0 && dx > 32'sd0);
                                    e_dx[e] <= -(40'(dy) <<< 8);
                                    e_dy[e] <=  (40'(dx) <<< 8);
                                end
                                dx0 = sx_q[2] - sx_q[1]; dy0 = sy_q[2] - sy_q[1];
                                rx0 = ({14'd0, bmnx[9:0], 8'h80}) - sx_q[1];
                                ry0 = ({14'd0, bmny[9:0], 8'h80}) - sy_q[1];
                                sm_a0  <= dx0[23:0]; sm_b0 <= ry0[23:0];
                                sm_a1  <= dy0[23:0]; sm_b1 <= rx0[23:0];
                                sm_idx <= 2'd0;
                                step   <= 6'd4;
                            end
                        end
                        6'd4: begin
                            sm_p0 <= $signed(sm_a0) * $signed(sm_b0);
                            sm_p1 <= $signed(sm_a1) * $signed(sm_b1);
                            step  <= 6'd5;
                        end
                        6'd5: begin
                            logic signed [47:0] diff_e;
                            diff_e = sm_p0 - sm_p1;
                            e_row[sm_idx] <= diff_e[39:0];
                            if (sm_idx < 2'd2) begin
                                logic [1:0] ia, ib;
                                logic signed [31:0] dxe, dye, rxe, rye;
                                ia = (sm_idx == 2'd0) ? 2'd2 : 2'd0;
                                ib = (sm_idx == 2'd0) ? 2'd0 : 2'd1;
                                dxe = sx_q[ib] - sx_q[ia]; dye = sy_q[ib] - sy_q[ia];
                                rxe = ({14'd0, min_x, 8'h80}) - sx_q[ia];
                                rye = ({14'd0, min_y, 8'h80}) - sy_q[ia];
                                sm_a0  <= dxe[23:0]; sm_b0 <= rye[23:0];
                                sm_a1  <= dye[23:0]; sm_b1 <= rxe[23:0];
                                sm_idx <= sm_idx + 2'd1;
                                step   <= 6'd4;
                            end else begin
                                step <= 6'd6;
                                call_fpu(FP32_SUB, tri_r.v1.sx, tri_r.v0.sx, ST_TRI_SETUP);
                            end
                        end
                        // Compute inv_area, dz_scale, b1/b2 start, fx/fy derivatives
                        6'd6:  begin acc <= fpu_res; step <= 6'd7; call_fpu(FP32_SUB, tri_r.v2.sy, tri_r.v0.sy, ST_TRI_SETUP); end
                        6'd7:  begin fy1_f <= fpu_res; step <= 6'd8; call_fpu(FP32_MUL, acc, fpu_res, ST_TRI_SETUP); end
                        6'd8:  begin reg_a <= fpu_res; step <= 6'd9; call_fpu(FP32_SUB, tri_r.v2.sx, tri_r.v0.sx, ST_TRI_SETUP); end
                        6'd9:  begin acc <= fpu_res; step <= 6'd10; call_fpu(FP32_SUB, tri_r.v1.sy, tri_r.v0.sy, ST_TRI_SETUP); end
                        6'd10: begin fy2_f <= fpu_res; step <= 6'd11; call_fpu(FP32_MUL, acc, fpu_res, ST_TRI_SETUP); end
                        6'd11: begin step <= 6'd12; call_fpu(FP32_SUB, reg_a, fpu_res, ST_TRI_SETUP); end
                        6'd12: begin step <= 6'd13; call_fpu(FP32_RCP, fpu_res, 32'd0, ST_TRI_SETUP); end
                        6'd13: begin
                            inv_area_f <= fpu_res;
                            e_cur[0]   <= e_row[0];
                            e_cur[1]   <= e_row[1];
                            e_cur[2]   <= e_row[2];
                            // fx1 = (sy2 - sy0) * inv_area
                            step <= 6'd14; call_fpu(FP32_MUL, fy1_f, fpu_res, ST_TRI_SETUP);
                        end
                        6'd14: begin
                            fx1_f <= fpu_res;
                            // fx2 = (sy0 - sy1) * inv_area = -(sy1 - sy0) * inv_area
                            step <= 6'd15; call_fpu(FP32_MUL, {~fy2_f[31], fy2_f[30:0]}, inv_area_f, ST_TRI_SETUP);
                        end
                        6'd15: begin
                            fx2_f <= fpu_res;
                            step <= 6'd16; call_fpu(FP32_SUB, tri_r.v0.sx, tri_r.v2.sx, ST_TRI_SETUP);
                        end
                        6'd16: begin
                            step <= 6'd17; call_fpu(FP32_MUL, fpu_res, inv_area_f, ST_TRI_SETUP);
                        end
                        6'd17: begin
                            fy1_f <= fpu_res;
                            step <= 6'd18; call_fpu(FP32_SUB, tri_r.v1.sx, tri_r.v0.sx, ST_TRI_SETUP);
                        end
                        6'd18: begin
                            step <= 6'd19; call_fpu(FP32_MUL, fpu_res, inv_area_f, ST_TRI_SETUP);
                        end
                        6'd19: begin
                            fy2_f <= fpu_res;
                            step <= 6'd20; call_fpu(FP32_ITOF, e_row[1][39:8], 32'd0, ST_TRI_SETUP);
                        end
                        6'd20: begin
                            step <= 6'd21; call_fpu(FP32_MUL, f32_exp_sub(fpu_res, 5'd8), inv_area_f, ST_TRI_SETUP);
                        end
                        6'd21: begin
                            b1_start_f <= fpu_res;
                            step <= 6'd22; call_fpu(FP32_ITOF, e_row[2][39:8], 32'd0, ST_TRI_SETUP);
                        end
                        6'd22: begin
                            step <= 6'd23; call_fpu(FP32_MUL, f32_exp_sub(fpu_res, 5'd8), inv_area_f, ST_TRI_SETUP);
                        end
                        6'd23: begin
                            b2_start_f <= fpu_res;
                            step <= 6'd24; call_fpu(FP32_MUL, tri_r.proj_3_2, z_bias_f, ST_TRI_SETUP);
                        end
                        6'd24: begin
                            dz_scale_f <= fpu_res;
                            if (tri_r.lighting && tri_r.specular) begin
                                step <= 6'd25;
                                call_fpu(FP32_ITOF, {26'd0, tri_r.spec_val}, 32'd0, ST_TRI_SETUP);
                            end else begin
                                ps_idx <= 3'd0;
                                step   <= 6'd40;
                            end
                        end
                        6'd25: begin step <= 6'd26; call_fpu(FP32_MUL, fpu_res, F32_INV63, ST_TRI_SETUP); end
                        6'd26: begin step <= 6'd27; call_fpu(FP32_MUL, fpu_res, vp.sun_int, ST_TRI_SETUP); end
                        6'd27: begin
                            if (tri_r.smooth_shading) begin
                                logic [31:0] sm;
                                case (tri_r.shininess)
                                    2'd2:    sm = F32_2P4;
                                    2'd3:    sm = F32_3P2;
                                    default: sm = F32_1P6;
                                endcase
                                step <= 6'd28; call_fpu(FP32_MUL, fpu_res, sm, ST_TRI_SETUP);
                            end else begin
                                conv_f_r    <= fpu_res;
                                conv_eref_r <= 10'd151;
                                step        <= 6'd29;
                            end
                        end
                        6'd28: begin
                            conv_f_r    <= fpu_res;
                            conv_eref_r <= 10'd151;
                            step        <= 6'd29;
                        end
                        6'd29: begin
                            spec_gain_q <= q12_conv_res;
                            ps_idx      <= 3'd0;
                            step        <= 6'd40;
                        end

                        // On-demand attribute pre-multiply result capture (saves 672 FFs + 3x 7:1 muxes)
                        6'd38: begin
                            if (m0_ov) begin
                                cur_a0 <= m0_res;
                                cur_a1 <= m1_res;
                                cur_a2 <= m2_res;
                                step   <= 6'd41;
                                call_fpu(FP32_SUB, m1_res, m0_res, ST_TRI_SETUP);
                            end
                        end

                        // Plane stepper loop for ps_idx = 0..6 (only active attributes)
                        6'd40: begin
                            if (!attr_needed(ps_idx, tri_r.textured, tri_r.lighting, tri_need_vz, tri_need_fd)) begin
                                blk_row[ps_idx] <= 40'sd0; blk_cur[ps_idx] <= 40'sd0;
                                blk_dx[ps_idx]  <= 40'sd0; blk_dy[ps_idx]  <= 40'sd0;
                                blk_exp[ps_idx] <= 10'd0;
                                if (ps_idx == 3'd6) state <= ST_TRI_PX;
                                else ps_idx <= ps_idx + 3'd1;
                            end else if (ps_idx == 3'd0) begin
                                cur_a0 <= tri_r.v0.inv_w;
                                cur_a1 <= tri_r.v1.inv_w;
                                cur_a2 <= tri_r.v2.inv_w;
                                step   <= 6'd41;
                                call_fpu(FP32_SUB, tri_r.v1.inv_w, tri_r.v0.inv_w, ST_TRI_SETUP);
                            end else begin
                                logic [31:0] v0a, v1a, v2a;
                                case (ps_idx)
                                    3'd1: begin v0a = tri_r.v0.u;        v1a = tri_r.v1.u;        v2a = tri_r.v2.u;        end
                                    3'd2: begin v0a = tri_r.v0.v;        v1a = tri_r.v1.v;        v2a = tri_r.v2.v;        end
                                    3'd3: begin v0a = tri_r.v0.lod_base; v1a = tri_r.v1.lod_base; v2a = tri_r.v2.lod_base; end
                                    3'd4: begin v0a = tri_r.v0.shade;    v1a = tri_r.v1.shade;    v2a = tri_r.v2.shade;    end
                                    3'd5: begin v0a = tri_r.v0.view_z;   v1a = tri_r.v1.view_z;   v2a = tri_r.v2.view_z;   end
                                    default: begin v0a = tri_r.v0.face_dot; v1a = tri_r.v1.face_dot; v2a = tri_r.v2.face_dot; end
                                endcase
                                m0_v <= 1'b1; m0_a <= v0a; m0_b <= tri_r.v0.inv_w;
                                m1_v <= 1'b1; m1_a <= v1a; m1_b <= tri_r.v1.inv_w;
                                m2_v <= 1'b1; m2_a <= v2a; m2_b <= tri_r.v2.inv_w;
                                step <= 6'd38;
                            end
                        end
                        6'd41: begin
                            ps_d1 <= fpu_res;
                            step  <= 6'd42;
                            call_fpu(FP32_SUB, cur_a2, cur_a0, ST_TRI_SETUP);
                        end
                        6'd42: begin
                            ps_d2 <= fpu_res;
                            // Launch 3 pipelined multiplies in parallel!
                            // m0: b1_start*d1, m1: fx1*d1, m2: fy1*d1
                            m0_v <= 1'b1; m0_a <= b1_start_f; m0_b <= ps_d1;
                            m1_v <= 1'b1; m1_a <= fx1_f;      m1_b <= ps_d1;
                            m2_v <= 1'b1; m2_a <= fy1_f;      m2_b <= ps_d1;
                            step <= 6'd43;
                        end
                        6'd43: begin
                            // m0: b2_start*d2, m1: fx2*d2, m2: fy2*d2
                            m0_v <= 1'b1; m0_a <= b2_start_f; m0_b <= ps_d2;
                            m1_v <= 1'b1; m1_a <= fx2_f;      m1_b <= ps_d2;
                            m2_v <= 1'b1; m2_a <= fy2_f;      m2_b <= ps_d2;
                            step <= 6'd44;
                        end
                        6'd44: begin
                            if (m0_ov) begin
                                ps_s_f  <= m0_res;
                                ps_dx_f <= m1_res;
                                ps_dy_f <= m2_res;
                                step    <= 6'd45;
                            end
                        end
                        6'd45: begin
                            if (m0_ov) begin
                                // Store second products in d1, d2, reg_a
                                ps_d1 <= m0_res;
                                ps_d2 <= m1_res;
                                reg_a <= m2_res;
                                step  <= 6'd46;
                                call_fpu(FP32_ADD, ps_s_f, m0_res, ST_TRI_SETUP);
                            end
                        end
                        6'd46: begin
                            step <= 6'd47;
                            call_fpu(FP32_ADD, cur_a0, fpu_res, ST_TRI_SETUP);
                        end
                        6'd47: begin
                            ps_s_f <= fpu_res;
                            step   <= 6'd48;
                            call_fpu(FP32_ADD, ps_dx_f, ps_d2, ST_TRI_SETUP);
                        end
                        6'd48: begin
                            ps_dx_f <= fpu_res;
                            step    <= 6'd49;
                            call_fpu(FP32_ADD, ps_dy_f, reg_a, ST_TRI_SETUP);
                        end
                        6'd49: begin
                            logic [9:0] e0, e1, e2, em;
                            ps_dy_f <= fpu_res;
                            e0 = f32_eff_exp(ps_s_f,  10'd0);
                            e1 = f32_eff_exp(ps_dx_f, 10'd9);
                            e2 = f32_eff_exp(fpu_res, 10'd9);
                            em = (e0 > e1) ? ((e0 > e2) ? e0 : e2) : ((e1 > e2) ? e1 : e2);
                            blk_exp[ps_idx] <= em;
                            conv_f_r        <= ps_s_f;
                            conv_eref_r     <= em;
                            step            <= 6'd50;
                        end
                        6'd50: begin
                            blk_row[ps_idx] <= blk_in_res;
                            blk_cur[ps_idx] <= blk_in_res;
                            conv_f_r        <= ps_dx_f;
                            step            <= 6'd51;
                        end
                        6'd51: begin
                            blk_dx[ps_idx] <= blk_in_res;
                            conv_f_r       <= ps_dy_f;
                            step           <= 6'd52;
                        end
                        6'd52: begin
                            blk_dy[ps_idx] <= blk_in_res;
                            if (ps_idx == 3'd6) begin
                                state <= ST_TRI_PX;
                            end else begin
                                ps_idx <= ps_idx + 3'd1;
                                step   <= 6'd40;
                            end
                        end
                        // Shared sequential registered f32_to_blk (Q8 coords + Q12 constants) & u8_to_q12 fog color
                        6'd53: begin sx_q[0] <= q8_conv_res; conv_f_r <= tri_r.v0.sy; step <= 6'd54; end
                        6'd54: begin sy_q[0] <= q8_conv_res; conv_f_r <= tri_r.v1.sx; step <= 6'd55; end
                        6'd55: begin sx_q[1] <= q8_conv_res; conv_f_r <= tri_r.v1.sy; step <= 6'd56; end
                        6'd56: begin sy_q[1] <= q8_conv_res; conv_f_r <= tri_r.v2.sx; step <= 6'd57; end
                        6'd57: begin sx_q[2] <= q8_conv_res; conv_f_r <= tri_r.v2.sy; step <= 6'd58; end
                        6'd58: begin
                            sy_q[2]     <= q8_conv_res;
                            conv_f_r    <= tri_r.col_a;
                            conv_eref_r <= 10'd151;
                            step        <= 6'd59;
                        end
                        6'd59: begin
                            tri_ca_q <= q12_conv_res;
                            fog_cr_q <= u8q_res0;
                            fog_cg_q <= u8q_res1;
                            fog_cb_q <= u8q_res2;
                            conv_f_r <= vp.sun_int;
                            step     <= 6'd60;
                        end
                        6'd60: begin sun_int_q   <= q12_conv_res; conv_f_r <= vp.ambient_int;     step <= 6'd61; end
                        6'd61: begin amb_int_q   <= q12_conv_res; conv_f_r <= vp.fog_start;       step <= 6'd62; end
                        6'd62: begin fog_start_q <= q12_conv_res; conv_f_r <= tri_r.flat_spec_rz; step <= 6'd63; end
                        6'd63: begin flat_spec_q <= q12_conv_res; step <= 6'd0;  end
                        default: state <= ST_IDLE;
                    endcase
                end

                // =============================================================
                // Fast 1-cycle/px edge + Block-FP scan loop
                // =============================================================
                ST_TRI_PX: begin
                    logic in0, in1, in2;
                    in0 = (e_cur[0] > 40'sd0) || ((e_cur[0] == 40'sd0) && tl[0]);
                    in1 = (e_cur[1] > 40'sd0) || ((e_cur[1] == 40'sd0) && tl[1]);
                    in2 = (e_cur[2] > 40'sd0) || ((e_cur[2] == 40'sd0) && tl[2]);
                    if (in0 && in1 && in2) begin
                        dbg_px_tested <= dbg_px_tested + 32'd1;
                        if (blk_cur[0][39] || (blk_cur[0] == 40'sd0)) begin
                            do_advance = 1'b1;
                        end else begin
                            // Convert inv_w to FP32 and launch fb_rd(need_rgba=0) simultaneously
                            px_iw_f         <= blk_conv_res;
                            fb_rd_req       <= 1'b1;
                            fb_rd_addr      <= fb_idx_w;
                            fb_rd_need_rgba <= 1'b0;
                            z_rd_done       <= 1'b0;
                            z_mul_done      <= 1'b0;
                            state           <= ST_PX_ZPRE;
                        end
                    end else begin
                        do_advance = 1'b1;
                    end
                end

                // Launch depth multiply overlapped with fb_rd_ack and shared blk_to_f32(u/w)
                ST_PX_ZPRE: begin
                    px_uiw_f   <= blk_conv_res;
                    z_conv_cyc <= 2'd0;
                    m0_v <= 1'b1;
                    m0_a <= px_iw_f;
                    m0_b <= dz_scale_f;
                    if (fb_rd_ack) begin
                        fb_rd_req <= 1'b0;
                        z_rd_done <= 1'b1;
                    end
                    state <= ST_PX_ZCHK;
                end

                ST_PX_ZCHK: begin
                    logic rd_ok, mul_ok;
                    rd_ok  = z_rd_done;
                    mul_ok = z_mul_done;
                    if (z_conv_cyc == 2'd0) begin
                        px_viw_f   <= blk_conv_res;
                        z_conv_cyc <= 2'd1;
                    end else if (z_conv_cyc == 2'd1) begin
                        px_lbiw_f  <= blk_conv_res;
                        z_conv_cyc <= 2'd2;
                    end
                    if (fb_rd_ack) begin
                        fb_rd_req <= 1'b0;
                        z_rd_done <= 1'b1;
                        rd_ok      = 1'b1;
                    end
                    if (m0_ov) begin
                        px_depth   <= m0_res;
                        z_mul_done <= 1'b1;
                        mul_ok      = 1'b1;
                    end
                    if (rd_ok && mul_ok && (z_conv_cyc == 2'd2)) begin
                        logic [31:0] d_cur, d_norm;
                        logic        bf_rej;
                        d_cur  = m0_ov ? m0_res : px_depth;
                        d_norm = (d_cur[30:0] == 31'd0) ? 32'd0 : d_cur;
                        bf_rej = tri_need_fd && !blk_cur[6][39] && (blk_cur[6] != 40'sd0);
                        if (d_norm[31] || (d_norm < fb_rd_depth) || bf_rej) begin
                            do_advance = 1'b1;
                        end else begin
                            dbg_px_passed_z <= dbg_px_passed_z + 32'd1;
                            // Launch 3-cycle fast RCP AND convert remaining attributes during its latency
                            rcp_start <= 1'b1;
                            rcp_in    <= px_iw_f;
                            rcp_cyc   <= 2'd0;
                            rcp_got   <= 1'b0;
                            state     <= ST_PX_RCPWT;
                        end
                    end
                end

                // Convert remaining Block-FP attributes in parallel with 3-cycle r3d_fast_rcp
                ST_PX_RCPWT: begin
                    if (rcp_done) begin
                        px_w_f  <= rcp_res;
                        rcp_got <= 1'b1;
                    end
                    case (rcp_cyc)
                        2'd0: begin
                            px_shiw_f <= blk_conv_res;
                            rcp_cyc   <= 2'd1;
                        end
                        2'd1: begin
                            px_vziw_f <= blk_conv_res;
                            rcp_cyc   <= 2'd2;
                        end
                        default: begin
                            if (rcp_got || rcp_done) begin
                                mulw_cyc <= 3'd0;
                                state    <= ST_PX_MULW;
                            end
                        end
                    endcase
                end

                // Perspective-correct multiplies on 3 parallel DSP pipes
                ST_PX_MULW: begin
                    case (mulw_cyc)
                        3'd0: begin
                            m0_v <= 1'b1; m0_a <= px_uiw_f;  m0_b <= px_w_f;
                            m1_v <= 1'b1; m1_a <= px_viw_f;  m1_b <= px_w_f;
                            m2_v <= 1'b1; m2_a <= px_lbiw_f; m2_b <= px_w_f;
                            mulw_cyc <= 3'd1;
                        end
                        3'd1: begin
                            m0_v <= 1'b1; m0_a <= px_shiw_f; m0_b <= px_w_f;
                            m1_v <= 1'b1; m1_a <= px_vziw_f; m1_b <= px_w_f;
                            mulw_cyc <= 3'd2;
                        end
                        3'd2: begin
                            if (m0_ov) begin
                                px_u_f  <= m0_res;
                                px_v_f  <= m1_res;
                                px_lb_f <= m2_res;
                                if (tri_r.textured) begin
                                    ts_req_valid     <= 1'b1;
                                    ts_tex_page      <= tri_r.tex_page;
                                    ts_tex_x         <= tri_r.tex_x;
                                    ts_tex_y         <= tri_r.tex_y;
                                    ts_tex_w_code    <= tri_r.tex_w_code;
                                    ts_tex_h_code    <= tri_r.tex_h_code;
                                    ts_tex_fmt       <= tri_r.tex_fmt;
                                    ts_wrap_u        <= tri_r.wrap_u;
                                    ts_wrap_v        <= tri_r.wrap_v;
                                    ts_alpha_test    <= tri_r.alpha_test;
                                    ts_trans_edge    <= tri_r.trans_edge;
                                    ts_texture_alpha <= tri_r.texture_alpha;
                                    ts_inverted      <= tri_r.inverted;
                                    ts_micro_tex     <= tri_r.micro_tex;
                                    ts_micro_id      <= tri_r.micro_id;
                                    ts_micro_min_lod <= tri_r.micro_min_lod;
                                    ts_u_f32         <= m0_res;
                                    ts_v_f32         <= m1_res;
                                    ts_inv_w_f32     <= px_iw_f;
                                    ts_lod_base_f32  <= m2_res;
                                    tex_done         <= 1'b0;
                                end else begin
                                    tex_done <= 1'b1;
                                end
                                mulw_cyc <= 3'd3;
                            end
                        end
                        3'd3: begin
                            if (m0_ov) begin
                                px_sh_f     <= m0_res;
                                px_vz_f     <= m1_res;
                                conv_f_r    <= m0_res;
                                conv_eref_r <= 10'd151;
                                fog_conv_pend <= 1'b0;
                                // Launch fog density multiply overlapped with tex_sample / specular
                                if (tri_fog_en) begin
                                    m0_v         <= 1'b1;
                                    m0_a         <= {~m1_res[31], m1_res[30:0]};
                                    m0_b         <= vp.fog_density;
                                    fog_launched <= 1'b1;
                                    fog_done     <= 1'b0;
                                end else begin
                                    fog_launched <= 1'b0;
                                    fog_done     <= 1'b1;
                                    fog_a_q      <= 20'sd0;
                                end
                                mulw_cyc <= 3'd4;
                            end
                        end
                        3'd4: begin
                            logic signed [19:0] sh_q;
                            logic signed [19:0] sf_p;
                            sh_q = q12_conv_res;
                            if (sh_q > 20'sd4096)       sh_q = 20'sd4096;
                            else if (sh_q < -20'sd4096) sh_q = -20'sd4096;
                            sh_raw_q <= sh_q;
                            sf_p = sh_q[19] ? 20'sd0 : sh_q;
                            // Setup fixed-point specular squarings
                            if (tri_r.lighting && tri_r.specular) begin
                                if (tri_r.smooth_shading) begin
                                    spec_sq_q <= sf_p[12:0];
                                    spec_cnt  <= 3'd3 + {1'b0, tri_r.shininess};
                                    spec_done <= 1'b0;
                                end else begin
                                    spec_q    <= mq0_res;
                                    spec_done <= 1'b1;
                                end
                            end else begin
                                spec_q    <= 20'sd0;
                                spec_done <= 1'b1;
                            end
                            sp_lobe_q <= 20'sd0;
                            spot_done <= !(tri_r.lighting && tri_spot_en);
                            step      <= 6'd2;
                            state     <= ST_PX_TEX_WT;
                        end
                        default: state <= ST_PX_TEX_WT;
                    endcase
                end

                // Overlap texture sampling, fog multiply, and fixed-point specular squarings
                ST_PX_TEX_WT: begin
                    logic t_ok, f_ok, s_ok, sp_ok;
                    logic t_disc;
                    t_ok   = tex_done;
                    f_ok   = fog_done;
                    s_ok   = spec_done;
                    sp_ok  = spot_done;
                    t_disc = 1'b0;

                    if (!tex_done && ts_resp_valid) begin
                        tex_done <= 1'b1;
                        t_ok      = 1'b1;
                        if (ts_out_discard) t_disc = 1'b1;
                    end
                    if (!fog_done && fog_launched && m0_ov) begin
                        conv_f_r      <= m0_res;
                        conv_eref_r   <= 10'd151;
                        fog_conv_pend <= 1'b1;
                        fog_launched  <= 1'b0;
                    end else if (fog_conv_pend) begin
                        fog_a_q       <= mq0_res;
                        fog_conv_pend <= 1'b0;
                        fog_done      <= 1'b1;
                        f_ok           = 1'b1;
                    end
                    if (!spec_done) begin
                        if (spec_cnt <= 3'd1) begin
                            spec_q    <= mq1_res;
                            spec_done <= 1'b1;
                            s_ok       = 1'b1;
                        end else begin
                            spec_sq_q <= spec_sq_next;
                            spec_cnt  <= spec_cnt - 3'd1;
                        end
                    end

                    if (t_disc) begin
                        fog_conv_pend <= 1'b0;
                        do_advance     = 1'b1;
                    end else if (t_ok && f_ok && s_ok) begin
                        if (!sp_ok) begin
                            step  <= 6'd2;
                            state <= ST_PX_SPOT;
                        end else begin
                            state <= ST_PX_COMB1;
                        end
                    end
                end

                // Rare spotlight fallback (runs on shared u_fpu only when spot_en == 1)
                ST_PX_SPOT: begin
                    case (step)
                        6'd2:  begin step <= 6'd3;  call_fpu(FP32_ITOF, {22'd0, cur_x}, 32'd0, ST_PX_SPOT); end
                        6'd3:  begin step <= 6'd4;  call_fpu(FP32_ADD, fpu_res, F32_HALF, ST_PX_SPOT); end
                        6'd4:  begin step <= 6'd5;  call_fpu(FP32_SUB, fpu_res, vp.spot_cx, ST_PX_SPOT); end
                        6'd5:  begin step <= 6'd6;  call_fpu(FP32_MUL, fpu_res, vp.spot_rx_inv, ST_PX_SPOT); end
                        6'd6:  begin step <= 6'd7;  call_fpu(FP32_MUL, fpu_res, fpu_res, ST_PX_SPOT); end
                        6'd7:  begin acc <= fpu_res; step <= 6'd8; call_fpu(FP32_ITOF, {22'd0, cur_y}, 32'd0, ST_PX_SPOT); end
                        6'd8:  begin step <= 6'd9;  call_fpu(FP32_ADD, fpu_res, F32_HALF, ST_PX_SPOT); end
                        6'd9:  begin step <= 6'd10; call_fpu(FP32_SUB, fpu_res, vp.spot_cy, ST_PX_SPOT); end
                        6'd10: begin step <= 6'd11; call_fpu(FP32_MUL, fpu_res, vp.spot_ry_inv, ST_PX_SPOT); end
                        6'd11: begin step <= 6'd12; call_fpu(FP32_MUL, fpu_res, fpu_res, ST_PX_SPOT); end
                        6'd12: begin step <= 6'd13; call_fpu(FP32_ADD, acc, fpu_res, ST_PX_SPOT); end
                        6'd13: begin step <= 6'd14; call_fpu(FP32_SUB, F32_ONE, fpu_res, ST_PX_SPOT); end
                        6'd14: begin
                            sp_ell <= fpu_res[31] ? F32_ZERO : fpu_res;
                            step <= 6'd15; call_fpu(FP32_CMP, {~px_vz_f[31], px_vz_f[30:0]}, vp.spot_start, ST_PX_SPOT);
                        end
                        6'd15: begin
                            sp_en <= fpu_cmp[0] ? F32_ZERO : F32_ONE;
                            if (vp.spot_extent[30:23] == 8'd0 || fpu_cmp[0]) begin
                                sp_lobe_q <= 20'sd0;
                                spot_done <= 1'b1;
                                state     <= ST_PX_COMB1;
                            end else begin
                                step <= 6'd16; call_fpu(FP32_ADD, vp.spot_start, {1'b0, vp.spot_extent[30:0]}, ST_PX_SPOT);
                            end
                        end
                        6'd16: begin step <= 6'd17; call_fpu(FP32_ADD, fpu_res, px_vz_f, ST_PX_SPOT); end
                        6'd17: begin
                            reg_a <= fpu_res[31] ? fpu_res : F32_ZERO;
                            step <= 6'd18; call_fpu(FP32_ADD, F32_ONE, {1'b0, vp.spot_extent[30:0]}, ST_PX_SPOT);
                        end
                        6'd18: begin step <= 6'd19; call_fpu(FP32_RCP, fpu_res, 32'd0, ST_PX_SPOT); end
                        6'd19: begin step <= 6'd20; call_fpu(FP32_MUL, reg_a, fpu_res, ST_PX_SPOT); end
                        6'd20: begin step <= 6'd21; call_fpu(FP32_SUB, fpu_res, F32_ONE, ST_PX_SPOT); end
                        6'd21: begin step <= 6'd22; call_fpu(FP32_MUL, fpu_res, fpu_res, ST_PX_SPOT); end
                        6'd22: begin step <= 6'd23; call_fpu(FP32_RCP, fpu_res, 32'd0, ST_PX_SPOT); end
                        6'd23: begin
                            if (sp_en != F32_ZERO) begin
                                step <= 6'd24; call_fpu(FP32_MUL, fpu_res, sp_ell, ST_PX_SPOT);
                            end else begin
                                sp_lobe_q <= 20'sd0;
                                spot_done <= 1'b1;
                                state     <= ST_PX_COMB1;
                            end
                        end
                        6'd24: begin
                            conv_f_r    <= fpu_res;
                            conv_eref_r <= 10'd151;
                            step        <= 6'd25;
                        end
                        default: begin
                            sp_lobe_q <= q12_conv_res;
                            spot_done <= 1'b1;
                            state     <= ST_PX_COMB1;
                        end
                    endcase
                end

                // =============================================================
                // 4-cycle fixed-point Q7.12 combiner + lighting + fog + write
                // =============================================================
                ST_PX_COMB1: begin
                    logic signed [19:0] cr, cg, cb, ca, base_l;
                    if (tri_r.textured) begin
                        cr = mq0_res;
                        cg = mq1_res;
                        cb = mq2_res;
                        ca = mq3_res;
                    end else begin
                        cr = tri_cr_q;
                        cg = tri_cg_q;
                        cb = tri_cb_q;
                        ca = tri_ca_q;
                    end
                    col_r_q <= cr; col_g_q <= cg; col_b_q <= cb; col_a_q <= ca;
                    base_l = mq4_res + amb_int_q;
                    lr_q <= clamp01_q12(base_l + (vp.spot_col[2] ? sp_lobe_q : 20'sd0));
                    lg_q <= clamp01_q12(base_l + (vp.spot_col[1] ? sp_lobe_q : 20'sd0));
                    lb_q <= clamp01_q12(base_l + (vp.spot_col[0] ? sp_lobe_q : 20'sd0));
                    state <= ST_PX_COMB2;
                end

                ST_PX_COMB2: begin
                    if (col_a_q < 20'sd128) begin // alpha < 1/32 (on registered col_a_q)
                        do_advance = 1'b1;
                    end else begin
                        if (tri_r.lighting) begin
                            logic signed [19:0] dr, dg, db;
                            dr = mq0_res + spec_q;
                            dg = mq1_res + spec_q;
                            db = mq2_res + spec_q;
                            col_r_q <= clamp01_q12(dr);
                            col_g_q <= clamp01_q12(dg);
                            col_b_q <= clamp01_q12(db);
                            if (tri_orig_a_lt1 && !spec_q[19] && (spec_q > col_a_q))
                                col_a_q <= spec_q;
                        end else begin
                            col_r_q <= clamp01_q12(col_r_q);
                            col_g_q <= clamp01_q12(col_g_q);
                            col_b_q <= clamp01_q12(col_b_q);
                        end
                        state <= tri_fog_en ? ST_PX_COMB3 : ST_PX_OUT;
                    end
                end

                ST_PX_COMB3: begin
                    col_r_q <= col_r_q + mq0_res;
                    col_g_q <= col_g_q + mq1_res;
                    col_b_q <= col_b_q + mq2_res;
                    state   <= ST_PX_OUT;
                end

                ST_PX_OUT: begin
                    logic transl;
                    transl = !col_a_q[19] && (col_a_q < 20'sd4092);
                    if (transl && ((cur_x[0] ^ cur_y[0]) != tri_r.trans_layer)) begin
                        do_advance = 1'b1;
                    end else begin
                        logic [7:0] ur, ug, ub, ua;
                        ur = q12_to_u8(col_r_q);
                        ug = q12_to_u8(col_g_q);
                        ub = q12_to_u8(col_b_q);
                        ua = transl ? q12_to_u8(col_a_q) : 8'd255;
                        dbg_px_shaded <= dbg_px_shaded + 32'd1;
                        fb_wr_req     <= 1'b1;
                        fb_wr_addr    <= fb_idx_w;
                        fb_wr_rgba_we <= 1'b1;
                        fb_wr_rgba    <= {ur, ug, ub, ua};
                        fb_wr_mark    <= transl;
                        fb_wr_ds_we   <= 1'b1;
                        fb_wr_depth   <= px_depth;
                        fb_wr_stencil <= tri_r.no_los_return ? 8'd0 : 8'h80;
                        fb_wr_res_we  <= 1'b0;
                        wr_ret        <= ST_PX_ADV;
                        state         <= ST_FB_WR_WAIT;
                    end
                end

                ST_PX_ADV: begin
                    do_advance = 1'b1;
                end

                // =============================================================
                // Fog rect pass (ambient / scroll fog background fill)
                // =============================================================
                ST_FOG_CALC: begin
                    fog_amb_r <= d255_res0;
                    fog_amb_g <= d255_res1;
                    fog_amb_b <= d255_res2;
                    fog_a_r   <= fog_rect_a;
                    fog_inva  <= 8'd255 - fog_rect_a;
                    step      <= 6'd0;
                    state     <= ST_FOG_LOOP;
                end

                ST_FOG_LOOP: begin
                    if (step == 6'd0) begin
                        call_fb_rd(fb_idx_w, ST_FOG_LOOP, 1'b1);
                        step <= 6'd1;
                    end else if (step == 6'd1) begin
                        fb_wr_req     <= 1'b1;
                        fb_wr_addr    <= fb_idx_w;
                        fb_wr_rgba_we <= 1'b1;
                        fb_wr_rgba    <= {d255_res0, d255_res1, d255_res2, d255_res3};
                        fb_wr_mark    <= 1'b0;
                        fb_wr_ds_we   <= 1'b0;
                        fb_wr_res_we  <= 1'b0;
                        step          <= 6'd2;
                        wr_ret        <= ST_FOG_LOOP;
                        state         <= ST_FB_WR_WAIT;
                    end else begin
                        step <= 6'd0;
                        if (cur_x < max_x) cur_x <= cur_x + 10'd1;
                        else if (cur_y < max_y) begin cur_x <= min_x; cur_y <= cur_y + 10'd1; end
                        else begin cmd_done <= 1'b1; state <= ST_IDLE; end
                    end
                end

                // =============================================================
                // Line-of-sight capture for priority layer
                // =============================================================
                ST_LOS_RD: begin
                    reg_a <= {24'd0, fb_rd_stencil};
                    call_fpu(FP32_RCP, R3D_NEAR_PLANE, 32'd0, ST_LOS_CALC);
                    step <= 6'd0;
                end

                ST_LOS_CALC: begin
                    if (step == 6'd0) begin
                        step <= 6'd1;
                        call_fpu(FP32_MUL, fb_rd_depth, fpu_res, ST_LOS_CALC);
                    end else begin
                        logic [31:0] zb;
                        zb    = fpu_res;
                        zb[0] = !reg_a[7];
                        los_val[los_pri_r] <= zb;
                        cmd_done <= 1'b1;
                        state    <= ST_IDLE;
                    end
                end

                // =============================================================
                // 3-row M20K 4-neighbour checkerboard translucency resolve
                // (each FB pixel is read from DDR exactly ONCE instead of 5x!)
                // =============================================================
                ST_RES_PREF: begin
                    if (!fb_rd_req) begin
                        fb_rd_req       <= 1'b1;
                        fb_rd_addr      <= fb_idx_w;
                        fb_rd_need_rgba <= 1'b1;
                    end else if (fb_rd_ack) begin
                        rb_we[pf_row_sel] <= 1'b1;
                        rb_waddr          <= pf_x[8:0];
                        rb_wdata          <= {fb_rd_mark, fb_rd_rgba};
                        if (pf_x == 10'd495) begin
                            fb_rd_req <= 1'b0;
                            pf_x      <= 10'd0;
                            if (pf_y == 10'd0) begin
                                // Row 0 loaded; prefetch row 1 into slot 1 before processing row 0
                                pf_y       <= 10'd1;
                                pf_row_sel <= 2'd1;
                                state      <= ST_RES_PREF;
                            end else begin
                                res_x        <= 10'd0;
                                res_row_init <= 1'b1;
                                state        <= ST_RES_LOAD;
                            end
                        end else begin
                            pf_x       <= pf_x + 10'd1;
                            fb_rd_addr <= fb_idx_w;
                        end
                    end
                end

                ST_RES_LOAD: begin
                    if (res_row_init) begin
                        // Prime x=0 across cur, up, down rows
                        rb_re[res_cur_rb]    <= 1'b1;
                        rb_raddr[res_cur_rb] <= 9'd0;
                        rb_re[res_up_rb]     <= (res_y > 10'd0);
                        rb_raddr[res_up_rb]  <= 9'd0;
                        rb_re[res_dn_rb]     <= (res_y < 10'd383);
                        rb_raddr[res_dn_rb]  <= 9'd0;
                    end else begin
                        // Read right neighbor (x+1) on cur row and (x) on up/down rows
                        rb_re[res_cur_rb]    <= (res_x < 10'd495);
                        rb_raddr[res_cur_rb] <= res_x[8:0] + 9'd1;
                        rb_re[res_up_rb]     <= (res_y > 10'd0);
                        rb_raddr[res_up_rb]  <= res_x[8:0];
                        rb_re[res_dn_rb]     <= (res_y < 10'd383);
                        rb_raddr[res_dn_rb]  <= res_x[8:0];
                    end
                    // Wait 1 cycle for registered r3d_sdpram outputs to settle.
                    state <= ST_RES_WAIT;
                end

                ST_RES_WAIT: begin
                    state <= ST_RES_LATCH;
                end

                ST_RES_LATCH: begin
                    if (res_row_init) begin
                        res_px_l     <= 33'd0;
                        res_px_c     <= rb_rdata[res_cur_rb];
                        res_px_u     <= (res_y > 10'd0)   ? rb_rdata[res_up_rb] : 33'd0;
                        res_px_d     <= (res_y < 10'd383) ? rb_rdata[res_dn_rb] : 33'd0;
                        res_row_init <= 1'b0;
                        // Now fetch right neighbor (x=1) and wait 1 cycle for registered read.
                        rb_re[res_cur_rb]    <= 1'b1;
                        rb_raddr[res_cur_rb] <= 9'd1;
                        state <= ST_RES_WAIT;
                    end else begin
                        res_px_u <= (res_y > 10'd0)   ? rb_rdata[res_up_rb] : 33'd0;
                        res_px_d <= (res_y < 10'd383) ? rb_rdata[res_dn_rb] : 33'd0;
                        res_px_r <= (res_x < 10'd495) ? rb_rdata[res_cur_rb] : 33'd0;
                        state    <= ST_RES_AVG;
                    end
                end

                ST_RES_AVG: begin
                    logic [32:0] pc, pl, pr, pu, pd;
                    logic [10:0] tr_s, tg_s, tb_s, ta_s, or_s, og_s, ob_s, oa_s;
                    logic [2:0]  nt_s, no_s, av_n;
                    logic        use_o;
                    logic [7:0]  av_r, av_g, av_b, av_a;
                    pc = res_px_c;
                    pl = res_px_l;
                    pr = res_px_r;
                    pu = res_px_u;
                    pd = res_px_d;

                    // Accumulate 4 valid neighbours
                    tr_s = 11'd0; tg_s = 11'd0; tb_s = 11'd0; ta_s = 11'd0; nt_s = 3'd0;
                    or_s = 11'd0; og_s = 11'd0; ob_s = 11'd0; oa_s = 11'd0; no_s = 3'd0;
                    for (int k = 0; k < 4; k++) begin
                        logic        vld;
                        logic [32:0] nb;
                        case (k)
                            0: begin vld = (res_x > 10'd0);   nb = pl; end
                            1: begin vld = (res_x < 10'd495); nb = pr; end
                            2: begin vld = (res_y > 10'd0);   nb = pu; end
                            default: begin vld = (res_y < 10'd383); nb = pd; end
                        endcase
                        if (vld) begin
                            if (nb[32]) begin
                                tr_s = tr_s + {3'd0, nb[31:24]};
                                tg_s = tg_s + {3'd0, nb[23:16]};
                                tb_s = tb_s + {3'd0, nb[15:8]};
                                ta_s = ta_s + {3'd0, nb[7:0]};
                                nt_s = nt_s + 3'd1;
                            end else begin
                                or_s = or_s + {3'd0, nb[31:24]};
                                og_s = og_s + {3'd0, nb[23:16]};
                                ob_s = ob_s + {3'd0, nb[15:8]};
                                oa_s = oa_s + {3'd0, nb[7:0]};
                                no_s = no_s + 3'd1;
                            end
                        end
                    end

                    // Shift horizontal window for next pixel
                    res_px_l <= pc;
                    res_px_c <= pr;

                    // Only 1 branch ever needs opaque avg (pc[32] && nt_s == 0); share 4x div_n4!
                    use_o = pc[32] && (nt_s == 3'd0);
                    av_n  = use_o ? no_s : nt_s;
                    av_r  = div_n4(use_o ? or_s : tr_s, av_n);
                    av_g  = div_n4(use_o ? og_s : tg_s, av_n);
                    av_b  = div_n4(use_o ? ob_s : tb_s, av_n);
                    av_a  = div_n4(use_o ? oa_s : ta_s, av_n);

                    if (!pc[32] && nt_s < 3'd2) begin
                        fb_wr_req      <= 1'b1;
                        fb_wr_addr     <= fb_idx_w;
                        fb_wr_rgba_we  <= 1'b0;
                        fb_wr_ds_we    <= 1'b0;
                        fb_wr_res_we   <= 1'b1;
                        fb_wr_res_rgba <= pc[31:0];
                        state          <= ST_FB_WR_WAIT;
                        if (res_x < 10'd495) begin
                            res_x  <= res_x + 10'd1;
                            wr_ret <= ST_RES_LOAD;
                        end else if (res_y < 10'd383) begin
                            res_y      <= res_y + 10'd1;
                            res_cur_rb <= rb_inc(res_cur_rb);
                            res_up_rb  <= rb_inc(res_up_rb);
                            res_dn_rb  <= rb_inc(res_dn_rb);
                            if (res_y < 10'd382) begin
                                pf_x       <= 10'd0;
                                pf_y       <= res_y + 10'd2;
                                pf_row_sel <= rb_inc(res_dn_rb);
                                wr_ret     <= ST_RES_PREF;
                            end else begin
                                res_x        <= 10'd0;
                                res_row_init <= 1'b1;
                                wr_ret       <= ST_RES_LOAD;
                            end
                        end else begin
                            wr_ret <= ST_RES_DONE;
                        end
                    end else if (pc[32] && nt_s != 3'd0) begin
                        logic is_l0;
                        logic [7:0] l0r, l0g, l0b, l0a, l1r, l1g, l1b, l1a;
                        logic [9:0] w10;
                        logic [8:0] w, iw;
                        is_l0 = !(res_x[0] ^ res_y[0]);
                        l0r = is_l0 ? pc[31:24] : av_r; l0g = is_l0 ? pc[23:16] : av_g; l0b = is_l0 ? pc[15:8] : av_b; l0a = is_l0 ? pc[7:0] : av_a;
                        l1r = is_l0 ? av_r : pc[31:24]; l1g = is_l0 ? av_g : pc[23:16]; l1b = is_l0 ? av_b : pc[15:8]; l1a = is_l0 ? av_a : pc[7:0];
                        w10 = ({2'd0, l1a} + (10'd255 - {2'd0, l0a})) >> 1;
                        w   = w10[8:0];
                        iw  = 9'd255 - w;
                        ov_fr      <= l0r;     ov_fg <= l0g; ov_fb <= l0b;
                        ov_br      <= l1r;     ov_bg <= l1g; ov_bb <= l1b;
                        ov_fa      <= iw[7:0];
                        ov_b_wt    <= w[7:0];
                        res_is_mix <= 1'b1;
                        state      <= ST_RES_OVER2;
                    end else begin
                        if (pc[32]) begin
                            ov_fr <= pc[31:24]; ov_fg <= pc[23:16]; ov_fb <= pc[15:8]; ov_fa <= pc[7:0];
                            ov_br <= av_r;      ov_bg <= av_g;      ov_bb <= av_b;     ov_ba <= av_a;
                        end else begin
                            ov_fr <= av_r;      ov_fg <= av_g;      ov_fb <= av_b;     ov_fa <= av_a;
                            ov_br <= pc[31:24]; ov_bg <= pc[23:16]; ov_bb <= pc[15:8]; ov_ba <= pc[7:0];
                        end
                        res_is_mix <= 1'b0;
                        state      <= ST_RES_OVER1;
                    end
                end

                ST_RES_OVER1: begin
                    logic [8:0] a_num;
                    a_num   = {1'b0, ov_fa} + {1'b0, d255_res0};
                    ov_b_wt <= d255_res0;
                    ov_a8   <= a_num[8] ? 8'd255 : a_num[7:0];
                    state   <= ST_RES_OVER2;
                end

                ST_RES_OVER2: begin
                    ov_r_num  <= {1'b0, {8'd0, ov_fr} * {8'd0, ov_fa}} + {1'b0, {8'd0, ov_br} * {8'd0, ov_b_wt}};
                    ov_g_num  <= {1'b0, {8'd0, ov_fg} * {8'd0, ov_fa}} + {1'b0, {8'd0, ov_bg} * {8'd0, ov_b_wt}};
                    ov_b_num  <= {1'b0, {8'd0, ov_fb} * {8'd0, ov_fa}} + {1'b0, {8'd0, ov_bb} * {8'd0, ov_b_wt}};
                    ov_inv_a8 <= rcp_u8_q16(ov_a8);
                    state     <= ST_RES_OVER3;
                end

                ST_RES_OVER3: begin
                    logic [31:0] out_p;
                    if (res_is_mix) begin
                        out_p = {d255_res0, d255_res1, d255_res2, 8'd255};
                    end else if (ov_a8 == 8'd0) begin
                        out_p = 32'd0;
                    end else begin
                        logic [33:0] r_p, g_p, b_p;
                        r_p = {17'd0, ov_r_num} * {17'd0, ov_inv_a8} + 34'd32768;
                        g_p = {17'd0, ov_g_num} * {17'd0, ov_inv_a8} + 34'd32768;
                        b_p = {17'd0, ov_b_num} * {17'd0, ov_inv_a8} + 34'd32768;
                        out_p = {
                            (r_p[33:16] > 18'd255) ? 8'd255 : r_p[23:16],
                            (g_p[33:16] > 18'd255) ? 8'd255 : g_p[23:16],
                            (b_p[33:16] > 18'd255) ? 8'd255 : b_p[23:16],
                            ov_a8
                        };
                    end

                    fb_wr_req      <= 1'b1;
                    fb_wr_addr     <= fb_idx_w;
                    fb_wr_rgba_we  <= 1'b0;
                    fb_wr_ds_we    <= 1'b0;
                    fb_wr_res_we   <= 1'b1;
                    fb_wr_res_rgba <= out_p;
                    state          <= ST_FB_WR_WAIT;
                    if (res_x < 10'd495) begin
                        res_x  <= res_x + 10'd1;
                        wr_ret <= ST_RES_LOAD;
                    end else if (res_y < 10'd383) begin
                        res_y      <= res_y + 10'd1;
                        res_cur_rb <= rb_inc(res_cur_rb);
                        res_up_rb  <= rb_inc(res_up_rb);
                        res_dn_rb  <= rb_inc(res_dn_rb);
                        if (res_y < 10'd382) begin
                            pf_x       <= 10'd0;
                            pf_y       <= res_y + 10'd2;
                            pf_row_sel <= rb_inc(res_dn_rb);
                            wr_ret     <= ST_RES_PREF;
                        end else begin
                            res_x        <= 10'd0;
                            res_row_init <= 1'b1;
                            wr_ret       <= ST_RES_LOAD;
                        end
                    end else begin
                        wr_ret <= ST_RES_DONE;
                    end
                end

                ST_RES_DONE: begin
                    cmd_done <= 1'b1;
                    state    <= ST_IDLE;
                end

                default: state <= ST_IDLE;
            endcase

            if (do_advance) begin
                if (adv_x_lt) begin
                    cur_x <= cur_x + 10'd1;
                    for (int ej = 0; ej < 3; ej++) e_cur[ej]   <= e_next[ej];
                    for (int bk = 0; bk < 7; bk++) blk_cur[bk] <= blk_next[bk];
                    state <= ST_TRI_PX;
                end else if (adv_y_lt) begin
                    cur_x <= min_x;
                    cur_y <= cur_y + 10'd1;
                    for (int ej = 0; ej < 3; ej++) begin
                        e_row[ej] <= e_next[ej];
                        e_cur[ej] <= e_next[ej];
                    end
                    for (int bk = 0; bk < 7; bk++) begin
                        blk_row[bk] <= blk_next[bk];
                        blk_cur[bk] <= blk_next[bk];
                    end
                    state <= ST_TRI_PX;
                end else begin
                    state <= ST_IDLE;
                end
            end
        end
    end

endmodule
