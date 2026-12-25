// SPDX-License-Identifier: GPL-3.0-or-later
// Sega Model 3 Step 1.0 Real3D immediate-mode rasteriser, shader, fog, LOS, and
// 4-neighbour checkerboard scanout resolver.
// Uses ONE shared r3d_fp32 (1 DSP) and Q12.8 fixed-point incremental edge functions
// (0 DSPs per rejected pixel) matching r3d_ref Step 1.0 equations.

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

    localparam logic [31:0] F32_ZERO    = 32'h0000_0000;
    localparam logic [31:0] F32_ONE     = 32'h3f80_0000;
    localparam logic [31:0] F32_HALF    = 32'h3f00_0000;
    localparam logic [31:0] F32_INV255  = 32'h3b80_8081; // 1/255
    localparam logic [31:0] F32_255     = 32'h437f_0000; // 255.0
    localparam logic [31:0] F32_INV63   = 32'h3c82_0821; // 1/63
    localparam logic [31:0] F32_INV32   = 32'h3d00_0000; // 1/32
    localparam logic [31:0] F32_0999    = 32'h3f7f_be77; // 0.999
    localparam logic [31:0] F32_1P6     = 32'h3fcc_cccd; // 1.6
    localparam logic [31:0] F32_2P4     = 32'h4019_999a; // 2.4
    localparam logic [31:0] F32_3P2     = 32'h404c_cccd; // 3.2
    localparam logic [31:0] F32_INV65536= 32'h3780_0000; // 1/65536

    // Single-DSP FP32 ALU (internal when EXT_FPU=0, shared external when EXT_FPU=1)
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

    // Helper: FP32 -> Q23.8 signed fixed point (1/256 px precision)
    function automatic logic signed [31:0] f32_to_q8(input logic [31:0] x);
        logic        sgn;
        logic [7:0]  exp;
        logic [23:0] mant;
        logic signed [9:0] sh;
        logic [31:0] mag;
        sgn  = x[31];
        exp  = x[30:23];
        mant = {1'b1, x[22:0]};
        if (exp == 8'd0) begin
            f32_to_q8 = 32'sd0;
        end else begin
            // Value = mant * 2^(exp - 150); Q8 = mant * 2^(exp - 142)
            sh = {2'b00, exp} - 10'sd142;
            if (sh >= 10'sd8) begin
                mag = 32'h3FFF_FFFF;
            end else if (sh >= 10'sd0) begin
                mag = {8'd0, mant} << sh[4:0];
            end else if (sh > -10'sd24) begin
                logic [9:0] rsh;
                rsh = -sh;
                mag = {8'd0, mant} >> rsh[4:0];
            end else begin
                mag = 32'd0;
            end
            f32_to_q8 = sgn ? (32'sd0 - $signed(mag)) : $signed(mag);
        end
    endfunction

    function automatic logic [31:0] clamp01_f32(input logic [31:0] x);
        if (x[31] || x[30:23] == 8'd0) clamp01_f32 = F32_ZERO;
        else if (x[30:0] > F32_ONE[30:0]) clamp01_f32 = F32_ONE;
        else clamp01_f32 = x;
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

    // Integer floor of FP32 screen coordinate (saturated to signed 12-bit [-2048, +2047])
    function automatic logic signed [11:0] f32_floor_px(input logic signed [31:0] q8);
        if (q8 >= 32'sd524032)       f32_floor_px = 12'sd2047;
        else if (q8 <= -32'sd524288) f32_floor_px = -12'sd2048;
        else                         f32_floor_px = q8[19:8];
    endfunction

    // Fixed-point 8-bit channel conversion from FP32 [0..1]
    function automatic logic [7:0] f32_to_u8(input logic [31:0] x);
        logic [31:0] c;
        logic [15:0] q8;
        logic [7:0]  exp;
        logic [23:0] mant;
        logic signed [9:0] sh;
        c = clamp01_f32(x);
        if (c == F32_ZERO) return 8'd0;
        if (c == F32_ONE)  return 8'd255;
        exp  = c[30:23];
        mant = {1'b1, c[22:0]};
        // round(c * 255): compute (c * 255) in Q8 -> shift by (exp - 127 - 23 + 8)
        sh = {2'b00, exp} - 10'sd142;
        if (sh >= 10'sd0)       q8 = 16'({8'd0, mant} << sh[4:0]);
        else if (sh > -10'sd24) q8 = 16'({8'd0, mant} >> (-sh[4:0]));
        else                    q8 = 16'd0;
        begin
            logic [16:0] prod;
            prod = ({9'd0, q8[7:0]} * 17'd255) + 17'd128;
            f32_to_u8 = prod[15:8];
        end
    endfunction

    typedef enum logic [4:0] {
        ST_IDLE       = 5'd0,
        ST_FPU_WAIT   = 5'd1,
        ST_FB_RD_WAIT = 5'd2,
        ST_FB_WR_WAIT = 5'd3,
        ST_TRI_SETUP  = 5'd4,
        ST_TRI_PX     = 5'd5,
        ST_PX_BARY    = 5'd6,
        ST_PX_ZCHK    = 5'd7,
        ST_PX_INTERP  = 5'd8,
        ST_PX_TEX_REQ = 5'd9,
        ST_PX_TEX_WT  = 5'd10,
        ST_PX_SHADE   = 5'd11,
        ST_PX_FOG     = 5'd12,
        ST_PX_WRITE   = 5'd13,
        ST_CLEAR_LOOP = 5'd14,
        ST_FOG_LOOP   = 5'd15,
        ST_FOG_CALC   = 5'd16,
        ST_LOS_RD     = 5'd17,
        ST_LOS_CALC   = 5'd18,
        ST_RES_LOOP   = 5'd19,
        ST_RES_RD     = 5'd20,
        ST_RES_AVG    = 5'd21,
        ST_RES_DONE   = 5'd22,
        ST_RES_OVER1  = 5'd23,
        ST_RES_OVER2  = 5'd24,
        ST_RES_OVER3  = 5'd25,
        ST_CLEAR_BULK = 5'd26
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

    // Latched viewport & triangle
    r3d_vp_t  vp;
    r3d_tri_t tri_r;
    logic [31:0] sx_f[0:2], sy_f[0:2], iw_f[0:2];
    logic [31:0] u_iw[0:2], v_iw[0:2], sh_iw[0:2], vz_iw[0:2], fd_iw[0:2], lb_iw[0:2];
    logic signed [31:0] sx_q[0:2], sy_q[0:2];
    logic signed [47:0] e_row[0:2], e_cur[0:2], e_dx[0:2], e_dy[0:2];
    logic signed [23:0] sm_a0, sm_b0, sm_a1, sm_b1;
    logic signed [47:0] sm_p0, sm_p1;
    logic [1:0]  sm_idx;
    logic        tl[0:2];
    logic [31:0] inv_area_f, z_bias_f;
    logic [31:0] tri_cr, tri_cg, tri_cb, tri_orig_a_f;
    logic [31:0] fog_int_f, spec_val_f;

    // Bounding box and scan position
    logic [9:0] min_x, max_x, min_y, max_y, cur_x, cur_y;
    logic [17:0] clr_addr, clr_end;
    logic        clr_is_fb;

    // Current pixel scratch
    logic [31:0] px_b0, px_b1, px_b2, px_iw, px_w, px_depth;
    logic [31:0] px_u, px_v, px_sh, px_vz, px_fd, px_lb;
    logic [31:0] col_r, col_g, col_b, col_a;
    logic [31:0] sp_ell, sp_lobe, sp_en;
    logic [31:0] lr, lg, lb, spec_f, fog_a;
    logic [31:0] acc, reg_a, reg_b;
    logic [2:0]  spec_cnt;
    logic        px_translucent;
    logic [1:0]  los_pri_r;

    // Fog rect scratch (8-bit integer only)
    logic [7:0]  fog_amb_r, fog_amb_g, fog_amb_b, fog_a_r, fog_inva;
    wire _unused_ok = &{1'b0, fog_rect_atten};

    // Resolve scratch
    logic [2:0]  res_nbr;
    logic [10:0] res_tr, res_tg, res_tb, res_ta;
    logic [10:0] res_or, res_og, res_ob, res_oa;
    logic [2:0]  res_nt, res_no;
    logic [7:0]  res_cr, res_cg, res_cb, res_ca;
    logic        res_tp;
    logic        res_is_mix;
    logic [7:0]  ov_fr, ov_fg, ov_fb, ov_fa, ov_br, ov_bg, ov_bb, ov_ba;
    logic [7:0]  ov_b_wt, ov_a8;
    logic [16:0] ov_r_num, ov_g_num, ov_b_num, ov_inv_a8;

    assign busy      = (state != ST_IDLE);
    assign tri_ready = (state == ST_IDLE);

    // Exact division by 255 for x in 0..65025 (zero combinational divider)
    function automatic logic [7:0] div255_16(input logic [16:0] x);
        logic [17:0] t;
        t = {1'b0, x} + 18'd128;
        t = t + {8'd0, t[17:8]};
        div255_16 = (t[17:8] > 10'd255) ? 8'd255 : t[15:8];
    endfunction

    // Fast division by n in 0..4 for 4-neighbour resolve (shift-add, 0 DSPs)
    function automatic logic [7:0] div_n4(input logic [10:0] x, input logic [2:0] n);
        logic [19:0] xv, p3;
        xv = {9'd0, x};
        p3 = (xv << 7) + (xv << 5) + (xv << 3) + (xv << 1) + xv + 20'd256; // x * 171 + 256
        case (n)
            3'd1:    div_n4 = x[7:0];
            3'd2:    div_n4 = x[8:1];
            3'd3:    div_n4 = p3[16:9];
            3'd4:    div_n4 = x[9:2];
            default: div_n4 = 8'd0;
        endcase
    endfunction

    // Q16 reciprocal LUT for a in 0..255 (max error <= 1 LSB, zero divider)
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

    logic frame_has_trans;
    assign frame_has_trans_o = frame_has_trans;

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
            dbg_px_tested   <= 32'd0;
            dbg_px_passed_z <= 32'd0;
            dbg_px_shaded   <= 32'd0;
            for (int i = 0; i < 4; i++) los_val[i] <= 32'd0;
            vp    <= '0;
            tri_r <= '0;
            min_x <= 10'd0; max_x <= 10'd0; min_y <= 10'd0; max_y <= 10'd0;
            cur_x <= 10'd0; cur_y <= 10'd0;
            clr_addr <= 18'd0; clr_end <= 18'd0; clr_is_fb <= 1'b0;
            px_translucent <= 1'b0;
            spec_cnt <= 3'd0;
            los_pri_r <= 2'd0;
            fog_amb_r <= 8'd0; fog_amb_g <= 8'd0; fog_amb_b <= 8'd0;
            fog_a_r <= 8'd0; fog_inva <= 8'd0;
            res_is_mix <= 1'b0;
            frame_has_trans <= 1'b0;
            ov_fr <= 8'd0; ov_fg <= 8'd0; ov_fb <= 8'd0; ov_fa <= 8'd0;
            ov_br <= 8'd0; ov_bg <= 8'd0; ov_bb <= 8'd0; ov_ba <= 8'd0;
            ov_b_wt <= 8'd0; ov_a8 <= 8'd0;
            ov_r_num <= 17'd0; ov_g_num <= 17'd0; ov_b_num <= 17'd0; ov_inv_a8 <= 17'd0;
        end else begin
            cmd_done     <= 1'b0;
            ts_req_valid <= 1'b0;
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
                            logic [9:0] lx, ly;
                            lx = (ve.los_x >= 16'd496) ? 10'd495 : ve.los_x[9:0];
                            ly = (ve.los_y == 16'd0)   ? 10'd383 :
                                 (ve.los_y >= 16'd384) ? 10'd0   : (10'd384 - ve.los_y[9:0]);
                            call_fb_rd(fb_idx(lx, ly), ST_LOS_RD, 1'b0);
                        end else begin
                            cmd_done <= 1'b1;
                        end
                    end else if (cmd_resolve) begin
                        if (SKIP_OPAQUE_RESOLVE && !frame_has_trans) begin
                            cmd_done <= 1'b1;
                        end else begin
                            cur_x   <= 10'd0;
                            cur_y   <= 10'd0;
                            res_nbr <= 3'd0;
                            state   <= ST_RES_LOOP;
                        end
                    end else if (tri_valid) begin
                        tri_r    <= tri_in;
                        sx_f[0]  <= tri_in.v0.sx;    sy_f[0] <= tri_in.v0.sy;    iw_f[0] <= tri_in.v0.inv_w;
                        sx_f[1]  <= tri_in.v1.sx;    sy_f[1] <= tri_in.v1.sy;    iw_f[1] <= tri_in.v1.inv_w;
                        sx_f[2]  <= tri_in.v2.sx;    sy_f[2] <= tri_in.v2.sy;    iw_f[2] <= tri_in.v2.inv_w;
                        sx_q[0]  <= f32_to_q8(tri_in.v0.sx); sy_q[0] <= f32_to_q8(tri_in.v0.sy);
                        sx_q[1]  <= f32_to_q8(tri_in.v1.sx); sy_q[1] <= f32_to_q8(tri_in.v1.sy);
                        sx_q[2]  <= f32_to_q8(tri_in.v2.sx); sy_q[2] <= f32_to_q8(tri_in.v2.sy);
                        z_bias_f <= tri_in.layered ? R3D_LAYER_DEPTH_BIAS : F32_ONE;
                        step     <= 6'd0;
                        state    <= ST_TRI_SETUP;
                    end
                end

                ST_FPU_WAIT: begin
                    if (fpu_fin)
                        state <= fpu_ret;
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

                // =============================================================
                // Clear depth/stencil (or raw framebuffer)
                // =============================================================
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
                // Triangle setup (area sign check, bounding box, Q12.8 edges)
                // =============================================================
                ST_TRI_SETUP: begin
                    case (step)
                        6'd0: begin
                            logic signed [31:0] dx1, dy1, dx2, dy2;
                            dx1 = sx_q[1] - sx_q[0];
                            dy1 = sy_q[1] - sy_q[0];
                            dx2 = sx_q[2] - sx_q[0];
                            dy2 = sy_q[2] - sy_q[0];
                            sm_a0 <= dx1[23:0]; sm_b0 <= dy2[23:0];
                            sm_a1 <= dx2[23:0]; sm_b1 <= dy1[23:0];
                            step  <= 6'd40;
                        end
                        6'd40: begin
                            sm_p0 <= $signed(sm_a0) * $signed(sm_b0);
                            sm_p1 <= $signed(sm_a1) * $signed(sm_b1);
                            step  <= 6'd41;
                        end
                        6'd41: begin
                            logic signed [47:0] area_q16;
                            area_q16 = sm_p0 - sm_p1;
                            if (area_q16 == 48'sd0) begin
                                state <= ST_IDLE;
                            end else begin
                                if (area_q16 < 48'sd0) begin
                                    // Swap v1 <-> v2 so area > 0
                                    sx_q[1] <= sx_q[2]; sx_q[2] <= sx_q[1];
                                    sy_q[1] <= sy_q[2]; sy_q[2] <= sy_q[1];
                                    sx_f[1] <= sx_f[2]; sx_f[2] <= sx_f[1];
                                    sy_f[1] <= sy_f[2]; sy_f[2] <= sy_f[1];
                                    iw_f[1] <= iw_f[2]; iw_f[2] <= iw_f[1];
                                    tri_r.v1 <= tri_r.v2;
                                    tri_r.v2 <= tri_r.v1;
                                    area_q16 = -area_q16;
                                end
                                reg_a <= area_q16[31:0];
                                step  <= 6'd1;
                            end
                        end
                        6'd1: begin
                            // Bounding box clamped to viewport & screen
                            logic signed [11:0] fx0, fx1, fx2, fy0, fy1, fy2;
                            logic signed [11:0] bmnx, bmxx, bmny, bmxy;
                            logic signed [11:0] vmnx, vmxx, vmny, vmxy;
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
                                    e_dx[e] <= -(48'(dy) <<< 8);
                                    e_dy[e] <=  (48'(dx) <<< 8);
                                end
                                // Launch shared 24x24 multiply for edge 0..2 sequentially
                                dx0 = sx_q[2] - sx_q[1];
                                dy0 = sy_q[2] - sy_q[1];
                                rx0 = ({14'd0, bmnx[9:0], 8'h80}) - sx_q[1];
                                ry0 = ({14'd0, bmny[9:0], 8'h80}) - sy_q[1];
                                sm_a0  <= dx0[23:0]; sm_b0 <= ry0[23:0];
                                sm_a1  <= dy0[23:0]; sm_b1 <= rx0[23:0];
                                sm_idx <= 2'd0;
                                step   <= 6'd42;
                            end
                        end
                        6'd42: begin
                            sm_p0 <= $signed(sm_a0) * $signed(sm_b0);
                            sm_p1 <= $signed(sm_a1) * $signed(sm_b1);
                            step  <= 6'd43;
                        end
                        6'd43: begin
                            e_row[sm_idx] <= sm_p0 - sm_p1;
                            if (sm_idx < 2'd2) begin
                                logic [1:0] ia, ib;
                                logic signed [31:0] dxe, dye, rxe, rye;
                                ia = (sm_idx == 2'd0) ? 2'd2 : 2'd0;
                                ib = (sm_idx == 2'd0) ? 2'd0 : 2'd1;
                                dxe = sx_q[ib] - sx_q[ia];
                                dye = sy_q[ib] - sy_q[ia];
                                rxe = ({14'd0, min_x, 8'h80}) - sx_q[ia];
                                rye = ({14'd0, min_y, 8'h80}) - sy_q[ia];
                                sm_a0  <= dxe[23:0]; sm_b0 <= rye[23:0];
                                sm_a1  <= dye[23:0]; sm_b1 <= rxe[23:0];
                                sm_idx <= sm_idx + 2'd1;
                                step   <= 6'd42;
                            end else begin
                                step <= 6'd2;
                                call_fpu(FP32_SUB, sx_f[1], sx_f[0], ST_TRI_SETUP);
                            end
                        end
                        // Compute FP32 inv_area = 1 / ((sx1-sx0)*(sy2-sy0) - (sx2-sx0)*(sy1-sy0))
                        6'd2: begin acc <= fpu_res; step <= 6'd3; call_fpu(FP32_SUB, sy_f[2], sy_f[0], ST_TRI_SETUP); end
                        6'd3: begin step <= 6'd4; call_fpu(FP32_MUL, acc, fpu_res, ST_TRI_SETUP); end
                        6'd4: begin reg_a <= fpu_res; step <= 6'd5; call_fpu(FP32_SUB, sx_f[2], sx_f[0], ST_TRI_SETUP); end
                        6'd5: begin acc <= fpu_res; step <= 6'd6; call_fpu(FP32_SUB, sy_f[1], sy_f[0], ST_TRI_SETUP); end
                        6'd6: begin step <= 6'd7; call_fpu(FP32_MUL, acc, fpu_res, ST_TRI_SETUP); end
                        6'd7: begin step <= 6'd8; call_fpu(FP32_SUB, reg_a, fpu_res, ST_TRI_SETUP); end
                        6'd8: begin step <= 6'd9; call_fpu(FP32_RCP, fpu_res, 32'd0, ST_TRI_SETUP); end
                        6'd9: begin
                            inv_area_f <= fpu_res;
                            e_cur[0]   <= e_row[0];
                            e_cur[1]   <= e_row[1];
                            e_cur[2]   <= e_row[2];
                            step <= 6'd10;
                            call_fpu(FP32_ITOF, {24'd0, tri_r.col_r}, 32'd0, ST_TRI_SETUP);
                        end
                        6'd10: begin step <= 6'd11; call_fpu(FP32_MUL, fpu_res, F32_INV255, ST_TRI_SETUP); end
                        6'd11: begin
                            tri_cr <= tri_r.translator_map ? {fpu_res[31], fpu_res[30:23] + 8'd4, fpu_res[22:0]} : fpu_res;
                            step <= 6'd12; call_fpu(FP32_ITOF, {24'd0, tri_r.col_g}, 32'd0, ST_TRI_SETUP);
                        end
                        6'd12: begin step <= 6'd13; call_fpu(FP32_MUL, fpu_res, F32_INV255, ST_TRI_SETUP); end
                        6'd13: begin
                            tri_cg <= tri_r.translator_map ? {fpu_res[31], fpu_res[30:23] + 8'd4, fpu_res[22:0]} : fpu_res;
                            step <= 6'd14; call_fpu(FP32_ITOF, {24'd0, tri_r.col_b}, 32'd0, ST_TRI_SETUP);
                        end
                        6'd14: begin step <= 6'd15; call_fpu(FP32_MUL, fpu_res, F32_INV255, ST_TRI_SETUP); end
                        6'd15: begin
                            tri_cb <= tri_r.translator_map ? {fpu_res[31], fpu_res[30:23] + 8'd4, fpu_res[22:0]} : fpu_res;
                            step <= 6'd16; call_fpu(FP32_ITOF, {24'd0, tri_r.orig_col_a}, 32'd0, ST_TRI_SETUP);
                        end
                        6'd16: begin step <= 6'd17; call_fpu(FP32_MUL, fpu_res, F32_INV255, ST_TRI_SETUP); end
                        6'd17: begin tri_orig_a_f <= fpu_res; step <= 6'd18; call_fpu(FP32_ITOF, {27'd0, tri_r.fog_mod}, 32'd0, ST_TRI_SETUP); end
                        6'd18: begin fog_int_f <= f32_exp_sub(fpu_res, 5'd4); step <= 6'd19; call_fpu(FP32_ITOF, {26'd0, tri_r.spec_val}, 32'd0, ST_TRI_SETUP); end
                        6'd19: begin step <= 6'd20; call_fpu(FP32_MUL, fpu_res, F32_INV63, ST_TRI_SETUP); end
                        // Pre-multiply vertex attributes by inv_w (steps 20..37)
                        6'd20: begin spec_val_f <= fpu_res; step <= 6'd21; call_fpu(FP32_MUL, tri_r.v0.u, iw_f[0], ST_TRI_SETUP); end
                        6'd21: begin u_iw[0]  <= fpu_res; step <= 6'd22; call_fpu(FP32_MUL, tri_r.v1.u, iw_f[1], ST_TRI_SETUP); end
                        6'd22: begin u_iw[1]  <= fpu_res; step <= 6'd23; call_fpu(FP32_MUL, tri_r.v2.u, iw_f[2], ST_TRI_SETUP); end
                        6'd23: begin u_iw[2]  <= fpu_res; step <= 6'd24; call_fpu(FP32_MUL, tri_r.v0.v, iw_f[0], ST_TRI_SETUP); end
                        6'd24: begin v_iw[0]  <= fpu_res; step <= 6'd25; call_fpu(FP32_MUL, tri_r.v1.v, iw_f[1], ST_TRI_SETUP); end
                        6'd25: begin v_iw[1]  <= fpu_res; step <= 6'd26; call_fpu(FP32_MUL, tri_r.v2.v, iw_f[2], ST_TRI_SETUP); end
                        6'd26: begin v_iw[2]  <= fpu_res; step <= 6'd27; call_fpu(FP32_MUL, tri_r.v0.shade, iw_f[0], ST_TRI_SETUP); end
                        6'd27: begin sh_iw[0] <= fpu_res; step <= 6'd28; call_fpu(FP32_MUL, tri_r.v1.shade, iw_f[1], ST_TRI_SETUP); end
                        6'd28: begin sh_iw[1] <= fpu_res; step <= 6'd29; call_fpu(FP32_MUL, tri_r.v2.shade, iw_f[2], ST_TRI_SETUP); end
                        6'd29: begin sh_iw[2] <= fpu_res; step <= 6'd30; call_fpu(FP32_MUL, tri_r.v0.view_z, iw_f[0], ST_TRI_SETUP); end
                        6'd30: begin vz_iw[0] <= fpu_res; step <= 6'd31; call_fpu(FP32_MUL, tri_r.v1.view_z, iw_f[1], ST_TRI_SETUP); end
                        6'd31: begin vz_iw[1] <= fpu_res; step <= 6'd32; call_fpu(FP32_MUL, tri_r.v2.view_z, iw_f[2], ST_TRI_SETUP); end
                        6'd32: begin vz_iw[2] <= fpu_res; step <= 6'd33; call_fpu(FP32_MUL, tri_r.v0.face_dot, iw_f[0], ST_TRI_SETUP); end
                        6'd33: begin fd_iw[0] <= fpu_res; step <= 6'd34; call_fpu(FP32_MUL, tri_r.v1.face_dot, iw_f[1], ST_TRI_SETUP); end
                        6'd34: begin fd_iw[1] <= fpu_res; step <= 6'd35; call_fpu(FP32_MUL, tri_r.v2.face_dot, iw_f[2], ST_TRI_SETUP); end
                        6'd35: begin fd_iw[2] <= fpu_res; step <= 6'd36; call_fpu(FP32_MUL, tri_r.v0.lod_base, iw_f[0], ST_TRI_SETUP); end
                        6'd36: begin lb_iw[0] <= fpu_res; step <= 6'd37; call_fpu(FP32_MUL, tri_r.v1.lod_base, iw_f[1], ST_TRI_SETUP); end
                        6'd37: begin lb_iw[1] <= fpu_res; step <= 6'd38; call_fpu(FP32_MUL, tri_r.v2.lod_base, iw_f[2], ST_TRI_SETUP); end
                        6'd38: begin lb_iw[2] <= fpu_res; state <= ST_TRI_PX; end
                        default: state <= ST_IDLE;
                    endcase
                end

                // =============================================================
                // Fast 1-cycle-per-pixel top-left edge test scan loop
                // =============================================================
                ST_TRI_PX: begin
                    logic in0, in1, in2;
                    in0 = (e_cur[0] > 48'sd0) || ((e_cur[0] == 48'sd0) && tl[0]);
                    in1 = (e_cur[1] > 48'sd0) || ((e_cur[1] == 48'sd0) && tl[1]);
                    in2 = (e_cur[2] > 48'sd0) || ((e_cur[2] == 48'sd0) && tl[2]);
                    if (in0 && in1 && in2) begin
                        dbg_px_tested <= dbg_px_tested + 32'd1;
                        step <= 6'd0;
                        call_fpu(FP32_ITOF, e_cur[0][39:8], 32'd0, ST_PX_BARY);
                    end else if (cur_x < max_x) begin
                        cur_x    <= cur_x + 10'd1;
                        e_cur[0] <= e_cur[0] + e_dx[0];
                        e_cur[1] <= e_cur[1] + e_dx[1];
                        e_cur[2] <= e_cur[2] + e_dx[2];
                    end else if (cur_y < max_y) begin
                        cur_x    <= min_x;
                        cur_y    <= cur_y + 10'd1;
                        e_row[0] <= e_row[0] + e_dy[0];
                        e_row[1] <= e_row[1] + e_dy[1];
                        e_row[2] <= e_row[2] + e_dy[2];
                        e_cur[0] <= e_row[0] + e_dy[0];
                        e_cur[1] <= e_row[1] + e_dy[1];
                        e_cur[2] <= e_row[2] + e_dy[2];
                    end else begin
                        state <= ST_IDLE;
                    end
                end

                // Advance to next pixel helper is replicated in state transitions via step=6'd63
                ST_PX_BARY: begin
                    case (step)
                        6'd0: begin step <= 6'd1; call_fpu(FP32_MUL, f32_exp_sub(fpu_res, 5'd8), inv_area_f, ST_PX_BARY); end
                        6'd1: begin px_b0 <= fpu_res; step <= 6'd2; call_fpu(FP32_ITOF, e_cur[1][39:8], 32'd0, ST_PX_BARY); end
                        6'd2: begin step <= 6'd3; call_fpu(FP32_MUL, f32_exp_sub(fpu_res, 5'd8), inv_area_f, ST_PX_BARY); end
                        6'd3: begin px_b1 <= fpu_res; step <= 6'd4; call_fpu(FP32_ITOF, e_cur[2][39:8], 32'd0, ST_PX_BARY); end
                        6'd4: begin step <= 6'd5; call_fpu(FP32_MUL, f32_exp_sub(fpu_res, 5'd8), inv_area_f, ST_PX_BARY); end
                        6'd5: begin px_b2 <= fpu_res; step <= 6'd6; call_fpu(FP32_MUL, px_b0, iw_f[0], ST_PX_BARY); end
                        6'd6: begin acc <= fpu_res; step <= 6'd7; call_fpu(FP32_MUL, px_b1, iw_f[1], ST_PX_BARY); end
                        6'd7: begin step <= 6'd8; call_fpu(FP32_ADD, acc, fpu_res, ST_PX_BARY); end
                        6'd8: begin acc <= fpu_res; step <= 6'd9; call_fpu(FP32_MUL, px_b2, iw_f[2], ST_PX_BARY); end
                        6'd9: begin step <= 6'd10; call_fpu(FP32_ADD, acc, fpu_res, ST_PX_BARY); end
                        6'd10: begin
                            px_iw <= fpu_res;
                            if (fpu_res[31] || fpu_res[30:23] == 8'd0) begin
                                step <= 6'd63; state <= ST_PX_WRITE;
                            end else begin
                                step <= 6'd11; call_fpu(FP32_MUL, tri_r.proj_3_2, fpu_res, ST_PX_BARY);
                            end
                        end
                        6'd11: begin step <= 6'd12; call_fpu(FP32_MUL, fpu_res, z_bias_f, ST_PX_BARY); end
                        6'd12: begin
                            px_depth <= fpu_res;
                            call_fb_rd(fb_idx(cur_x, cur_y), ST_PX_ZCHK, 1'b0);
                        end
                        default: state <= ST_TRI_PX;
                    endcase
                end

                ST_PX_ZCHK: begin
                    // Both px_depth and fb_rd_depth are non-negative IEEE-754 floats;
                    // normalize -0.0 to +0.0 so unsigned compare matches FP32_CMP.
                    logic [31:0] px_depth_norm;
                    px_depth_norm = (px_depth[30:0] == 31'd0) ? 32'd0 : px_depth;
                    if (px_depth_norm[31] || (px_depth_norm < fb_rd_depth)) begin
                        step  <= 6'd63;
                        state <= ST_PX_WRITE;
                    end else begin
                        dbg_px_passed_z <= dbg_px_passed_z + 32'd1;
                        step <= 6'd0;
                        call_fpu(FP32_RCP, px_iw, 32'd0, ST_PX_INTERP);
                    end
                end

                ST_PX_INTERP: begin
                    case (step)
                        6'd0:  begin px_w <= fpu_res; step <= 6'd1; call_fpu(FP32_MUL, px_b0, fd_iw[0], ST_PX_INTERP); end
                        // face_dot
                        6'd1:  begin acc <= fpu_res; step <= 6'd2; call_fpu(FP32_MUL, px_b1, fd_iw[1], ST_PX_INTERP); end
                        6'd2:  begin step <= 6'd3; call_fpu(FP32_ADD, acc, fpu_res, ST_PX_INTERP); end
                        6'd3:  begin acc <= fpu_res; step <= 6'd4; call_fpu(FP32_MUL, px_b2, fd_iw[2], ST_PX_INTERP); end
                        6'd4:  begin step <= 6'd5; call_fpu(FP32_ADD, acc, fpu_res, ST_PX_INTERP); end
                        6'd5:  begin step <= 6'd6; call_fpu(FP32_MUL, fpu_res, px_w, ST_PX_INTERP); end
                        6'd6: begin
                            px_fd <= fpu_res;
                            if (!fpu_res[31] && fpu_res[30:23] != 8'd0) begin
                                // face_dot > 0: backface cull
                                step <= 6'd63; state <= ST_PX_WRITE;
                            end else begin
                                step <= 6'd7; call_fpu(FP32_MUL, px_b0, vz_iw[0], ST_PX_INTERP);
                            end
                        end
                        // view_z
                        6'd7:  begin acc <= fpu_res; step <= 6'd8; call_fpu(FP32_MUL, px_b1, vz_iw[1], ST_PX_INTERP); end
                        6'd8:  begin step <= 6'd9; call_fpu(FP32_ADD, acc, fpu_res, ST_PX_INTERP); end
                        6'd9:  begin acc <= fpu_res; step <= 6'd10; call_fpu(FP32_MUL, px_b2, vz_iw[2], ST_PX_INTERP); end
                        6'd10: begin step <= 6'd11; call_fpu(FP32_ADD, acc, fpu_res, ST_PX_INTERP); end
                        6'd11: begin step <= 6'd12; call_fpu(FP32_MUL, fpu_res, px_w, ST_PX_INTERP); end
                        // shade
                        6'd12: begin px_vz <= fpu_res; step <= 6'd13; call_fpu(FP32_MUL, px_b0, sh_iw[0], ST_PX_INTERP); end
                        6'd13: begin acc <= fpu_res; step <= 6'd14; call_fpu(FP32_MUL, px_b1, sh_iw[1], ST_PX_INTERP); end
                        6'd14: begin step <= 6'd15; call_fpu(FP32_ADD, acc, fpu_res, ST_PX_INTERP); end
                        6'd15: begin acc <= fpu_res; step <= 6'd16; call_fpu(FP32_MUL, px_b2, sh_iw[2], ST_PX_INTERP); end
                        6'd16: begin step <= 6'd17; call_fpu(FP32_ADD, acc, fpu_res, ST_PX_INTERP); end
                        6'd17: begin step <= 6'd18; call_fpu(FP32_MUL, fpu_res, px_w, ST_PX_INTERP); end
                        6'd18: begin
                            px_sh <= fpu_res;
                            if (tri_r.textured) begin
                                step <= 6'd19; call_fpu(FP32_MUL, px_b0, u_iw[0], ST_PX_INTERP);
                            end else begin
                                px_u <= F32_ZERO; px_v <= F32_ZERO; px_lb <= F32_ZERO;
                                col_r <= tri_cr; col_g <= tri_cg; col_b <= tri_cb; col_a <= tri_r.col_a;
                                step  <= 6'd0; state <= ST_PX_SHADE;
                            end
                        end
                        // u, v, lod_base (textured only)
                        6'd19: begin acc <= fpu_res; step <= 6'd20; call_fpu(FP32_MUL, px_b1, u_iw[1], ST_PX_INTERP); end
                        6'd20: begin step <= 6'd21; call_fpu(FP32_ADD, acc, fpu_res, ST_PX_INTERP); end
                        6'd21: begin acc <= fpu_res; step <= 6'd22; call_fpu(FP32_MUL, px_b2, u_iw[2], ST_PX_INTERP); end
                        6'd22: begin step <= 6'd23; call_fpu(FP32_ADD, acc, fpu_res, ST_PX_INTERP); end
                        6'd23: begin step <= 6'd24; call_fpu(FP32_MUL, fpu_res, px_w, ST_PX_INTERP); end
                        6'd24: begin px_u <= fpu_res; step <= 6'd25; call_fpu(FP32_MUL, px_b0, v_iw[0], ST_PX_INTERP); end
                        6'd25: begin acc <= fpu_res; step <= 6'd26; call_fpu(FP32_MUL, px_b1, v_iw[1], ST_PX_INTERP); end
                        6'd26: begin step <= 6'd27; call_fpu(FP32_ADD, acc, fpu_res, ST_PX_INTERP); end
                        6'd27: begin acc <= fpu_res; step <= 6'd28; call_fpu(FP32_MUL, px_b2, v_iw[2], ST_PX_INTERP); end
                        6'd28: begin step <= 6'd29; call_fpu(FP32_ADD, acc, fpu_res, ST_PX_INTERP); end
                        6'd29: begin step <= 6'd30; call_fpu(FP32_MUL, fpu_res, px_w, ST_PX_INTERP); end
                        6'd30: begin px_v <= fpu_res; step <= 6'd31; call_fpu(FP32_MUL, px_b0, lb_iw[0], ST_PX_INTERP); end
                        6'd31: begin acc <= fpu_res; step <= 6'd32; call_fpu(FP32_MUL, px_b1, lb_iw[1], ST_PX_INTERP); end
                        6'd32: begin step <= 6'd33; call_fpu(FP32_ADD, acc, fpu_res, ST_PX_INTERP); end
                        6'd33: begin acc <= fpu_res; step <= 6'd34; call_fpu(FP32_MUL, px_b2, lb_iw[2], ST_PX_INTERP); end
                        6'd34: begin step <= 6'd35; call_fpu(FP32_ADD, acc, fpu_res, ST_PX_INTERP); end
                        6'd35: begin step <= 6'd36; call_fpu(FP32_MUL, fpu_res, px_w, ST_PX_INTERP); end
                        6'd36: begin px_lb <= fpu_res; state <= ST_PX_TEX_REQ; end
                        default: state <= ST_PX_TEX_REQ;
                    endcase
                end

                ST_PX_TEX_REQ: begin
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
                    ts_u_f32         <= px_u;
                    ts_v_f32         <= px_v;
                    ts_inv_w_f32     <= px_iw;
                    ts_lod_base_f32  <= px_lb;
                    state            <= ST_PX_TEX_WT;
                end

                ST_PX_TEX_WT: begin
                    if (ts_resp_valid) begin
                        if (ts_out_discard) begin
                            step  <= 6'd63;
                            state <= ST_PX_WRITE;
                        end else begin
                            step <= 6'd50;
                            call_fpu(FP32_ITOF, {24'd0, ts_out_r}, 32'd0, ST_PX_SHADE);
                        end
                    end
                end

                // Color combine + spotlight + lighting + specular
                ST_PX_SHADE: begin
                    case (step)
                        6'd50: begin step <= 6'd51; call_fpu(FP32_MUL, fpu_res, F32_INV255, ST_PX_SHADE); end
                        6'd51: begin step <= 6'd52; call_fpu(FP32_MUL, fpu_res, tri_cr, ST_PX_SHADE); end
                        6'd52: begin col_r <= fpu_res; step <= 6'd53; call_fpu(FP32_ITOF, {24'd0, ts_out_g}, 32'd0, ST_PX_SHADE); end
                        6'd53: begin step <= 6'd54; call_fpu(FP32_MUL, fpu_res, F32_INV255, ST_PX_SHADE); end
                        6'd54: begin step <= 6'd55; call_fpu(FP32_MUL, fpu_res, tri_cg, ST_PX_SHADE); end
                        6'd55: begin col_g <= fpu_res; step <= 6'd56; call_fpu(FP32_ITOF, {24'd0, ts_out_b}, 32'd0, ST_PX_SHADE); end
                        6'd56: begin step <= 6'd57; call_fpu(FP32_MUL, fpu_res, F32_INV255, ST_PX_SHADE); end
                        6'd57: begin step <= 6'd58; call_fpu(FP32_MUL, fpu_res, tri_cb, ST_PX_SHADE); end
                        6'd58: begin col_b <= fpu_res; step <= 6'd59; call_fpu(FP32_ITOF, {24'd0, ts_out_a}, 32'd0, ST_PX_SHADE); end
                        6'd59: begin step <= 6'd60; call_fpu(FP32_MUL, fpu_res, F32_INV255, ST_PX_SHADE); end
                        6'd60: begin step <= 6'd61; call_fpu(FP32_MUL, fpu_res, tri_r.col_a, ST_PX_SHADE); end
                        6'd61: begin col_a <= fpu_res; step <= 6'd0; end

                        // Check col.a < 1/32
                        6'd0: begin step <= 6'd1; call_fpu(FP32_CMP, col_a, F32_INV32, ST_PX_SHADE); end
                        6'd1: begin
                            if (fpu_cmp[0]) begin
                                step <= 6'd63; state <= ST_PX_WRITE;
                            end else if (vp.spot_extent[30:23] == 8'd0 || vp.spot_col == 3'b000) begin
                                sp_lobe <= F32_ZERO;
                                step    <= 6'd24;
                            end else begin
                                // Spotlight ellipse dx, dy
                                step <= 6'd2; call_fpu(FP32_ITOF, {22'd0, cur_x}, 32'd0, ST_PX_SHADE);
                            end
                        end
                        6'd2: begin step <= 6'd3; call_fpu(FP32_ADD, fpu_res, F32_HALF, ST_PX_SHADE); end
                        6'd3: begin step <= 6'd4; call_fpu(FP32_SUB, fpu_res, vp.spot_cx, ST_PX_SHADE); end
                        6'd4: begin step <= 6'd5; call_fpu(FP32_MUL, fpu_res, vp.spot_rx_inv, ST_PX_SHADE); end
                        6'd5: begin step <= 6'd6; call_fpu(FP32_MUL, fpu_res, fpu_res, ST_PX_SHADE); end
                        6'd6: begin acc <= fpu_res; step <= 6'd7; call_fpu(FP32_ITOF, {22'd0, cur_y}, 32'd0, ST_PX_SHADE); end
                        6'd7: begin step <= 6'd8; call_fpu(FP32_ADD, fpu_res, F32_HALF, ST_PX_SHADE); end
                        6'd8: begin step <= 6'd9; call_fpu(FP32_SUB, fpu_res, vp.spot_cy, ST_PX_SHADE); end
                        6'd9: begin step <= 6'd10; call_fpu(FP32_MUL, fpu_res, vp.spot_ry_inv, ST_PX_SHADE); end
                        6'd10: begin step <= 6'd11; call_fpu(FP32_MUL, fpu_res, fpu_res, ST_PX_SHADE); end
                        6'd11: begin step <= 6'd12; call_fpu(FP32_ADD, acc, fpu_res, ST_PX_SHADE); end
                        6'd12: begin step <= 6'd13; call_fpu(FP32_SUB, F32_ONE, fpu_res, ST_PX_SHADE); end
                        6'd13: begin
                            sp_ell <= fpu_res[31] ? F32_ZERO : fpu_res;
                            step <= 6'd14; call_fpu(FP32_CMP, {~px_vz[31], px_vz[30:0]}, vp.spot_start, ST_PX_SHADE);
                        end
                        6'd14: begin
                            sp_en <= fpu_cmp[0] ? F32_ZERO : F32_ONE;
                            if (vp.spot_extent[30:23] == 8'd0 || fpu_cmp[0]) begin
                                sp_lobe <= F32_ZERO;
                                step <= 6'd22;
                            end else begin
                                step <= 6'd15; call_fpu(FP32_ADD, vp.spot_start, {1'b0, vp.spot_extent[30:0]}, ST_PX_SHADE);
                            end
                        end
                        6'd15: begin step <= 6'd16; call_fpu(FP32_ADD, fpu_res, px_vz, ST_PX_SHADE); end
                        6'd16: begin
                            reg_a <= fpu_res[31] ? fpu_res : F32_ZERO;
                            step <= 6'd17; call_fpu(FP32_ADD, F32_ONE, {1'b0, vp.spot_extent[30:0]}, ST_PX_SHADE);
                        end
                        6'd17: begin step <= 6'd18; call_fpu(FP32_RCP, fpu_res, 32'd0, ST_PX_SHADE); end
                        6'd18: begin step <= 6'd19; call_fpu(FP32_MUL, reg_a, fpu_res, ST_PX_SHADE); end
                        6'd19: begin step <= 6'd20; call_fpu(FP32_SUB, fpu_res, F32_ONE, ST_PX_SHADE); end
                        6'd20: begin step <= 6'd21; call_fpu(FP32_MUL, fpu_res, fpu_res, ST_PX_SHADE); end
                        6'd21: begin step <= 6'd22; call_fpu(FP32_RCP, fpu_res, 32'd0, ST_PX_SHADE); end
                        6'd22: begin
                            logic [31:0] rng_v;
                            rng_v = (vp.spot_extent[30:23] == 8'd0 || sp_en == F32_ZERO) ? F32_ZERO : fpu_res;
                            if (vp.spot_extent[30:23] != 8'd0 && sp_en != F32_ZERO) begin
                                step <= 6'd23; call_fpu(FP32_MUL, rng_v, sp_ell, ST_PX_SHADE);
                            end else begin
                                step <= 6'd24;
                            end
                        end
                        6'd23: begin sp_lobe <= fpu_res; step <= 6'd24; end
                        // Lighting
                        6'd24: begin
                            if (!tri_r.lighting) begin
                                col_r <= clamp01_f32(col_r);
                                col_g <= clamp01_f32(col_g);
                                col_b <= clamp01_f32(col_b);
                                step  <= 6'd0;
                                state <= ST_PX_FOG;
                            end else begin
                                logic [31:0] sf;
                                sf = px_sh;
                                if (!sf[31] && sf[30:0] > F32_ONE[30:0]) sf = F32_ONE;
                                else if (sf[31] && sf[30:0] > F32_ONE[30:0]) sf = 32'hbf80_0000;
                                if (sf[31] && (vp.sun_clamp || ({1'b0, col_a[30:0]} < F32_0999[30:0]))) sf = F32_ZERO;
                                reg_a <= sf;
                                step <= 6'd25; call_fpu(FP32_MUL, sf, vp.sun_int, ST_PX_SHADE);
                            end
                        end
                        6'd25: begin step <= 6'd26; call_fpu(FP32_ADD, fpu_res, vp.ambient_int, ST_PX_SHADE); end
                        6'd26: begin
                            acc <= fpu_res;
                            step <= 6'd27; call_fpu(FP32_ADD, fpu_res, vp.spot_col[2] ? sp_lobe : F32_ZERO, ST_PX_SHADE);
                        end
                        6'd27: begin lr <= clamp01_f32(fpu_res); step <= 6'd28; call_fpu(FP32_ADD, acc, vp.spot_col[1] ? sp_lobe : F32_ZERO, ST_PX_SHADE); end
                        6'd28: begin lg <= clamp01_f32(fpu_res); step <= 6'd29; call_fpu(FP32_ADD, acc, vp.spot_col[0] ? sp_lobe : F32_ZERO, ST_PX_SHADE); end
                        6'd29: begin lb <= clamp01_f32(fpu_res); step <= 6'd30; call_fpu(FP32_MUL, col_r, lr, ST_PX_SHADE); end
                        6'd30: begin col_r <= fpu_res; step <= 6'd31; call_fpu(FP32_MUL, col_g, lg, ST_PX_SHADE); end
                        6'd31: begin col_g <= fpu_res; step <= 6'd32; call_fpu(FP32_MUL, col_b, lb, ST_PX_SHADE); end
                        6'd32: begin
                            col_b <= fpu_res;
                            if (!tri_r.specular) begin
                                col_r <= clamp01_f32(col_r);
                                col_g <= clamp01_f32(col_g);
                                step  <= 6'd40;
                            end else if (tri_r.smooth_shading) begin
                                // nl^exp with exp = 8 << shininess (3..6 squarings)
                                reg_b    <= reg_a[31] ? F32_ZERO : reg_a;
                                spec_cnt <= 3'd3 + {1'b0, tri_r.shininess};
                                step     <= 6'd33;
                                call_fpu(FP32_MUL, reg_a[31] ? F32_ZERO : reg_a, reg_a[31] ? F32_ZERO : reg_a, ST_PX_SHADE);
                            end else begin
                                spec_f <= tri_r.flat_spec_rz;
                                step   <= 6'd35;
                            end
                        end
                        6'd33: begin
                            if (spec_cnt <= 3'd1) begin
                                logic [31:0] sm;
                                case (tri_r.shininess)
                                    2'd2: sm = F32_2P4;
                                    2'd3: sm = F32_3P2;
                                    default: sm = F32_1P6;
                                endcase
                                step <= 6'd34; call_fpu(FP32_MUL, fpu_res, sm, ST_PX_SHADE);
                            end else begin
                                spec_cnt <= spec_cnt - 3'd1;
                                call_fpu(FP32_MUL, fpu_res, fpu_res, ST_PX_SHADE);
                            end
                        end
                        6'd34: begin spec_f <= fpu_res; step <= 6'd35; end
                        6'd35: begin step <= 6'd36; call_fpu(FP32_MUL, spec_f, spec_val_f, ST_PX_SHADE); end
                        6'd36: begin step <= 6'd37; call_fpu(FP32_MUL, fpu_res, vp.sun_int, ST_PX_SHADE); end
                        6'd37: begin
                            spec_f <= fpu_res;
                            if (tri_orig_a_f[30:0] < F32_ONE[30:0] && !fpu_res[31] && fpu_res[30:0] > col_a[30:0])
                                col_a <= fpu_res;
                            step <= 6'd38; call_fpu(FP32_ADD, col_r, fpu_res, ST_PX_SHADE);
                        end
                        6'd38: begin col_r <= clamp01_f32(fpu_res); step <= 6'd39; call_fpu(FP32_ADD, col_g, spec_f, ST_PX_SHADE); end
                        6'd39: begin col_g <= clamp01_f32(fpu_res); step <= 6'd40; call_fpu(FP32_ADD, col_b, spec_f, ST_PX_SHADE); end
                        6'd40: begin
                            col_b <= tri_r.specular ? clamp01_f32(fpu_res) : clamp01_f32(col_b);
                            step  <= 6'd0;
                            state <= ST_PX_FOG;
                        end
                        default: begin step <= 6'd0; state <= ST_PX_FOG; end
                    endcase
                end

                // Per-pixel fog + checkerboard translucency test
                ST_PX_FOG: begin
                    case (step)
                        6'd0: begin
                            if (vp.fog_density[30:23] == 8'd0 && vp.fog_start[30:23] == 8'd0) begin
                                step <= 6'd16; // no fog
                            end else begin
                                step <= 6'd1; call_fpu(FP32_MUL, {~px_vz[31], px_vz[30:0]}, vp.fog_density, ST_PX_FOG);
                            end
                        end
                        6'd1: begin step <= 6'd2; call_fpu(FP32_ADD, vp.fog_start, fpu_res, ST_PX_FOG); end
                        6'd2: begin step <= 6'd3; call_fpu(FP32_MUL, fog_int_f, clamp01_f32(fpu_res), ST_PX_FOG); end
                        6'd3: begin fog_a <= fpu_res; step <= 6'd4; call_fpu(FP32_ITOF, {24'd0, vp.fog_r}, 32'd0, ST_PX_FOG); end
                        6'd4: begin step <= 6'd5; call_fpu(FP32_MUL, fpu_res, F32_INV255, ST_PX_FOG); end
                        6'd5: begin lr <= fpu_res; step <= 6'd6; call_fpu(FP32_ITOF, {24'd0, vp.fog_g}, 32'd0, ST_PX_FOG); end
                        6'd6: begin step <= 6'd7; call_fpu(FP32_MUL, fpu_res, F32_INV255, ST_PX_FOG); end
                        6'd7: begin lg <= fpu_res; step <= 6'd8; call_fpu(FP32_ITOF, {24'd0, vp.fog_b}, 32'd0, ST_PX_FOG); end
                        6'd8: begin step <= 6'd9; call_fpu(FP32_MUL, fpu_res, F32_INV255, ST_PX_FOG); end
                        6'd9: begin lb <= fpu_res; step <= 6'd10; call_fpu(FP32_ITOF, {24'd0, vp.fog_ambient}, 32'd0, ST_PX_FOG); end
                        6'd10: begin step <= 6'd11; call_fpu(FP32_MUL, fpu_res, F32_INV255, ST_PX_FOG); end
                        6'd11: begin
                            // Blend col_r: col_r*(1-fog_a) + lr*fog_amb*fog_a
                            reg_a <= fpu_res;
                            step <= 6'd12; call_fpu(FP32_MUL, lr, fpu_res, ST_PX_FOG);
                        end
                        6'd12: begin acc <= fpu_res; step <= 6'd13; call_fpu(FP32_SUB, fpu_res, col_r, ST_PX_FOG); end
                        6'd13: begin step <= 6'd14; call_fpu(FP32_MUL, fpu_res, fog_a, ST_PX_FOG); end
                        6'd14: begin step <= 6'd15; call_fpu(FP32_ADD, col_r, fpu_res, ST_PX_FOG); end
                        6'd15: begin col_r <= fpu_res; step <= 6'd20; call_fpu(FP32_MUL, lg, reg_a, ST_PX_FOG); end
                        6'd20: begin step <= 6'd21; call_fpu(FP32_SUB, fpu_res, col_g, ST_PX_FOG); end
                        6'd21: begin step <= 6'd22; call_fpu(FP32_MUL, fpu_res, fog_a, ST_PX_FOG); end
                        6'd22: begin step <= 6'd23; call_fpu(FP32_ADD, col_g, fpu_res, ST_PX_FOG); end
                        6'd23: begin col_g <= fpu_res; step <= 6'd24; call_fpu(FP32_MUL, lb, reg_a, ST_PX_FOG); end
                        6'd24: begin step <= 6'd25; call_fpu(FP32_SUB, fpu_res, col_b, ST_PX_FOG); end
                        6'd25: begin step <= 6'd26; call_fpu(FP32_MUL, fpu_res, fog_a, ST_PX_FOG); end
                        6'd26: begin step <= 6'd27; call_fpu(FP32_ADD, col_b, fpu_res, ST_PX_FOG); end
                        6'd27: begin col_b <= fpu_res; step <= 6'd16; end

                        6'd16: begin
                            logic transl;
                            transl = !col_a[31] && (col_a[30:0] < F32_0999[30:0]);
                            px_translucent <= transl;
                            if (transl && ((cur_x[0] ^ cur_y[0]) != tri_r.trans_layer)) begin
                                step  <= 6'd63;
                                state <= ST_PX_WRITE;
                            end else begin
                                logic [7:0] ur, ug, ub, ua;
                                ur = f32_to_u8(col_r);
                                ug = f32_to_u8(col_g);
                                ub = f32_to_u8(col_b);
                                ua = transl ? f32_to_u8(col_a) : 8'd255;
                                dbg_px_shaded <= dbg_px_shaded + 32'd1;
                                fb_wr_req     <= 1'b1;
                                fb_wr_addr    <= fb_idx(cur_x, cur_y);
                                fb_wr_rgba_we <= 1'b1;
                                fb_wr_rgba    <= {ur, ug, ub, ua};
                                fb_wr_mark    <= transl;
                                fb_wr_ds_we   <= 1'b1;
                                fb_wr_depth   <= px_depth;
                                fb_wr_stencil <= tri_r.no_los_return ? 8'd0 : 8'h80;
                                fb_wr_res_we  <= 1'b0;
                                step          <= 6'd63;
                                wr_ret        <= ST_PX_WRITE;
                                state         <= ST_FB_WR_WAIT;
                            end
                        end
                        default: begin step <= 6'd63; state <= ST_PX_WRITE; end
                    endcase
                end

                // Advance scan position after pixel finish or discard
                ST_PX_WRITE: begin
                    if (cur_x < max_x) begin
                        cur_x    <= cur_x + 10'd1;
                        e_cur[0] <= e_cur[0] + e_dx[0];
                        e_cur[1] <= e_cur[1] + e_dx[1];
                        e_cur[2] <= e_cur[2] + e_dx[2];
                        state    <= ST_TRI_PX;
                    end else if (cur_y < max_y) begin
                        cur_x    <= min_x;
                        cur_y    <= cur_y + 10'd1;
                        e_row[0] <= e_row[0] + e_dy[0];
                        e_row[1] <= e_row[1] + e_dy[1];
                        e_row[2] <= e_row[2] + e_dy[2];
                        e_cur[0] <= e_row[0] + e_dy[0];
                        e_cur[1] <= e_row[1] + e_dy[1];
                        e_cur[2] <= e_row[2] + e_dy[2];
                        state    <= ST_TRI_PX;
                    end else begin
                        state <= ST_IDLE;
                    end
                end

                // =============================================================
                // Fog rect pass (ambient / scroll fog background fill)
                // =============================================================
                ST_FOG_CALC: begin
                    fog_amb_r <= div255_16({1'b0, {8'd0, fog_rect_r} * {8'd0, fog_rect_amb}});
                    fog_amb_g <= div255_16({1'b0, {8'd0, fog_rect_g} * {8'd0, fog_rect_amb}});
                    fog_amb_b <= div255_16({1'b0, {8'd0, fog_rect_b} * {8'd0, fog_rect_amb}});
                    fog_a_r   <= fog_rect_a;
                    fog_inva  <= 8'd255 - fog_rect_a;
                    step      <= 6'd0;
                    state     <= ST_FOG_LOOP;
                end

                ST_FOG_LOOP: begin
                    if (step == 6'd0) begin
                        call_fb_rd(fb_idx(cur_x, cur_y), ST_FOG_LOOP, 1'b1);
                        step <= 6'd1;
                    end else if (step == 6'd1) begin
                        logic [7:0] out_r8, out_g8, out_b8, out_a8;
                        // Ambient-weighted fog rect blend over existing raw pixel (zero dividers)
                        out_r8 = div255_16({1'b0, {8'd0, fog_amb_r} * {8'd0, fog_a_r}} + {1'b0, {8'd0, fb_rd_rgba[31:24]} * {8'd0, fog_inva}});
                        out_g8 = div255_16({1'b0, {8'd0, fog_amb_g} * {8'd0, fog_a_r}} + {1'b0, {8'd0, fb_rd_rgba[23:16]} * {8'd0, fog_inva}});
                        out_b8 = div255_16({1'b0, {8'd0, fog_amb_b} * {8'd0, fog_a_r}} + {1'b0, {8'd0, fb_rd_rgba[15:8]}  * {8'd0, fog_inva}});
                        out_a8 = div255_16({1'b0, {8'd0, fog_a_r}   * 16'd255}          + {1'b0, {8'd0, fb_rd_rgba[7:0]}   * {8'd0, fog_inva}});
                        fb_wr_req     <= 1'b1;
                        fb_wr_addr    <= fb_idx(cur_x, cur_y);
                        fb_wr_rgba_we <= 1'b1;
                        fb_wr_rgba    <= {out_r8, out_g8, out_b8, out_a8};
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
                        zb = fpu_res;
                        if (!reg_a[7]) zb[0] = 1'b1; // sky miss
                        else           zb[0] = 1'b0; // geometry hit
                        los_val[los_pri_r] <= zb;
                        cmd_done <= 1'b1;
                        state    <= ST_IDLE;
                    end
                end

                // =============================================================
                // 4-neighbour checkerboard translucency scanout resolve
                // =============================================================
                ST_RES_LOOP: begin
                    call_fb_rd(fb_idx(cur_x, cur_y), ST_RES_RD, 1'b1);
                    res_nbr <= 3'd0;
                    res_tr  <= 11'd0; res_tg <= 11'd0; res_tb <= 11'd0; res_ta <= 11'd0;
                    res_or  <= 11'd0; res_og <= 11'd0; res_ob <= 11'd0; res_oa <= 11'd0;
                    res_nt  <= 3'd0;  res_no <= 3'd0;
                end

                ST_RES_RD: begin
                    if (res_nbr == 3'd0) begin
                        res_cr <= fb_rd_rgba[31:24];
                        res_cg <= fb_rd_rgba[23:16];
                        res_cb <= fb_rd_rgba[15:8];
                        res_ca <= fb_rd_rgba[7:0];
                        res_tp <= fb_rd_mark;
                        if (!frame_has_trans) begin
                            // Skip 4-neighbour reads across fully opaque frames (saves ~762k AXI reads).
                            state <= ST_RES_AVG;
                        end else begin
                            res_nbr <= 3'd1;
                            if (cur_x > 10'd0) call_fb_rd(fb_idx(cur_x - 10'd1, cur_y), ST_RES_RD, 1'b1);
                            else state <= ST_RES_RD;
                        end
                    end else begin
                        logic valid_n;
                        logic [1:0] k;
                        k = res_nbr[1:0] - 2'd1;
                        case (k)
                            2'd0: valid_n = (cur_x > 10'd0);
                            2'd1: valid_n = (cur_x < 10'd495);
                            2'd2: valid_n = (cur_y > 10'd0);
                            default: valid_n = (cur_y < 10'd383);
                        endcase
                        if (valid_n) begin
                            if (fb_rd_mark) begin
                                res_tr <= res_tr + {3'd0, fb_rd_rgba[31:24]};
                                res_tg <= res_tg + {3'd0, fb_rd_rgba[23:16]};
                                res_tb <= res_tb + {3'd0, fb_rd_rgba[15:8]};
                                res_ta <= res_ta + {3'd0, fb_rd_rgba[7:0]};
                                res_nt <= res_nt + 3'd1;
                            end else begin
                                res_or <= res_or + {3'd0, fb_rd_rgba[31:24]};
                                res_og <= res_og + {3'd0, fb_rd_rgba[23:16]};
                                res_ob <= res_ob + {3'd0, fb_rd_rgba[15:8]};
                                res_oa <= res_oa + {3'd0, fb_rd_rgba[7:0]};
                                res_no <= res_no + 3'd1;
                            end
                        end
                        if (res_nbr == 3'd4) begin
                            state <= ST_RES_AVG;
                        end else begin
                            logic [1:0] nk;
                            nk = res_nbr[1:0];
                            res_nbr <= res_nbr + 3'd1;
                            case (nk)
                                2'd1: if (cur_x < 10'd495) call_fb_rd(fb_idx(cur_x + 10'd1, cur_y), ST_RES_RD, 1'b1);
                                2'd2: if (cur_y > 10'd0)   call_fb_rd(fb_idx(cur_x, cur_y - 10'd1), ST_RES_RD, 1'b1);
                                2'd3: if (cur_y < 10'd383) call_fb_rd(fb_idx(cur_x, cur_y + 10'd1), ST_RES_RD, 1'b1);
                                default: ;
                            endcase
                        end
                    end
                end

                ST_RES_AVG: begin
                    logic [7:0] tr, tg, tb, ta, or_, og, ob, oa;
                    tr  = div_n4(res_tr, res_nt);
                    tg  = div_n4(res_tg, res_nt);
                    tb  = div_n4(res_tb, res_nt);
                    ta  = div_n4(res_ta, res_nt);
                    or_ = div_n4(res_or, res_no);
                    og  = div_n4(res_og, res_no);
                    ob  = div_n4(res_ob, res_no);
                    oa  = div_n4(res_oa, res_no);

                    if (!res_tp && res_nt < 3'd2) begin
                        fb_wr_req      <= 1'b1;
                        fb_wr_addr     <= fb_idx(cur_x, cur_y);
                        fb_wr_rgba_we  <= 1'b0;
                        fb_wr_ds_we    <= 1'b0;
                        fb_wr_res_we   <= 1'b1;
                        fb_wr_res_rgba <= {res_cr, res_cg, res_cb, res_ca};
                        state          <= ST_FB_WR_WAIT;
                        if (cur_x < 10'd495) begin
                            cur_x  <= cur_x + 10'd1;
                            wr_ret <= ST_RES_LOOP;
                        end else if (cur_y < 10'd383) begin
                            cur_x  <= 10'd0;
                            cur_y  <= cur_y + 10'd1;
                            wr_ret <= ST_RES_LOOP;
                        end else begin
                            wr_ret <= ST_RES_DONE;
                        end
                    end else if (res_tp && res_nt != 3'd0) begin
                        logic is_l0;
                        logic [7:0] l0r, l0g, l0b, l0a, l1r, l1g, l1b, l1a;
                        logic [9:0] w10;
                        logic [8:0] w, iw;
                        is_l0 = !(cur_x[0] ^ cur_y[0]);
                        l0r = is_l0 ? res_cr : tr; l0g = is_l0 ? res_cg : tg; l0b = is_l0 ? res_cb : tb; l0a = is_l0 ? res_ca : ta;
                        l1r = is_l0 ? tr : res_cr; l1g = is_l0 ? tg : res_cg; l1b = is_l0 ? tb : res_cb; l1a = is_l0 ? ta : res_ca;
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
                        if (res_tp) begin
                            ov_fr <= res_cr; ov_fg <= res_cg; ov_fb <= res_cb; ov_fa <= res_ca;
                            ov_br <= or_;    ov_bg <= og;     ov_bb <= ob;     ov_ba <= oa;
                        end else begin
                            ov_fr <= tr;     ov_fg <= tg;     ov_fb <= tb;     ov_fa <= ta;
                            ov_br <= res_cr; ov_bg <= res_cg; ov_bb <= res_cb; ov_ba <= res_ca;
                        end
                        res_is_mix <= 1'b0;
                        state      <= ST_RES_OVER1;
                    end
                end

                ST_RES_OVER1: begin
                    logic [7:0] inv_fa, b_wt;
                    logic [8:0] a_num;
                    inv_fa  = 8'd255 - ov_fa;
                    b_wt    = div255_16({1'b0, {8'd0, ov_ba} * {8'd0, inv_fa}});
                    a_num   = {1'b0, ov_fa} + {1'b0, b_wt};
                    ov_b_wt <= b_wt;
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
                        out_p = {div255_16(ov_r_num), div255_16(ov_g_num), div255_16(ov_b_num), 8'd255};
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
                    fb_wr_addr     <= fb_idx(cur_x, cur_y);
                    fb_wr_rgba_we  <= 1'b0;
                    fb_wr_ds_we    <= 1'b0;
                    fb_wr_res_we   <= 1'b1;
                    fb_wr_res_rgba <= out_p;
                    state          <= ST_FB_WR_WAIT;
                    if (cur_x < 10'd495) begin
                        cur_x  <= cur_x + 10'd1;
                        wr_ret <= ST_RES_LOOP;
                    end else if (cur_y < 10'd383) begin
                        cur_x  <= 10'd0;
                        cur_y  <= cur_y + 10'd1;
                        wr_ret <= ST_RES_LOOP;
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
        end
    end

endmodule
