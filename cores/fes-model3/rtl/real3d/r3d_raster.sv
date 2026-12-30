// SPDX-License-Identifier: GPL-3.0-or-later
// Sega Model 3 Step 1.0 Real3D rasteriser, shader, fog and LOS.
//
//   - Pipelined triangle setup converts the seven perspective-correct
//     attributes to 40-bit signed block floating-point planes (Q4.36).
//   - A 128-entry queue joins independent depth reads with pipelined
//     perspective correction. Texture and combiner work can overlap.
//   - Fixed-point Q5.12 combiner/lighting/fog/specular runs in 0 u_fpu cycles
//     (optional spotlight falls back to shared u_fpu only when active).

module r3d_raster
    import r3d_pkg::*;
#(
    parameter bit EXT_FPU             = 1'b0,
    parameter bit FAST_CLEAR = 1'b0
) (
    input  logic         clk,
    input  logic         rst,
    input  logic         step15,
    input  logic         step20 = 1'b0,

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
    input  logic        cmd_clear_white,
    input  logic        cmd_fog_rect,
    input  logic [15:0] fog_rect_x,
    input  logic [15:0] fog_rect_y,
    input  logic [15:0] fog_rect_w,
    input  logic [15:0] fog_rect_h,
    input  logic [7:0]  fog_rect_r,
    input  logic [7:0]  fog_rect_g,
    input  logic [7:0]  fog_rect_b,
    input  logic [7:0]  fog_rect_a,
    input  logic [7:0]  fog_rect_atten,
    input  logic [7:0]  fog_rect_amb,
    input  logic        cmd_los,
    input  logic [1:0]  cmd_los_pri,
    input  logic [15:0] cmd_los_x,
    input  logic [15:0] cmd_los_y,
    output logic        busy,
    output logic        cmd_done,

    // LOS capture outputs (4 priority layers)
    output logic [31:0] los_val [0:3],

    // Texture sampler client port (to r3d_tex_sample)
    output logic        ts_req_valid,
    input  logic        ts_busy,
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
    input  logic [12:0] ts_out_a,
    input  logic        ts_out_discard,

    // Framebuffer read port (496x384 = 190,464 pixels)
    output logic        fb_rd_req,
    output logic        fb_rd_need_rgba,
    output logic [17:0] fb_rd_addr,
    input  logic        fb_rd_ack,
    input  logic [31:0] fb_rd_rgba,
    input  logic [31:0] fb_rd_depth,
    input  logic [7:0]  fb_rd_stencil,

    // Optional bulk clear command port (used when FAST_CLEAR=1)
    output logic        fb_clr_req,
    output logic        fb_clr_is_fb,
    output logic [8:0]  fb_clr_left,
    output logic [8:0]  fb_clr_right,
    output logic [8:0]  fb_clr_top,
    output logic [8:0]  fb_clr_bottom,
    output logic [31:0] fb_clr_rgba,
    input  logic        fb_clr_ack,

    // Framebuffer write port
    output logic        fb_wr_req,
    output logic [17:0] fb_wr_addr,
    output logic        fb_wr_rgba_we,
    output logic [31:0] fb_wr_rgba,
    output logic        fb_wr_mark,
    output logic        fb_wr_ds_we,
    output logic [31:0] fb_wr_depth,
    output logic [7:0]  fb_wr_stencil,
    input  logic        fb_wr_ack,

    // Telemetry
    output logic [31:0] dbg_px_tested,
    output logic [31:0] dbg_px_passed_z,
    output logic [31:0] dbg_px_shaded
);

    localparam logic [31:0] F32_ZERO  = 32'h0000_0000;
    localparam logic [31:0] F32_ONE   = 32'h3f80_0000;
    localparam logic [31:0] F32_HALF  = 32'h3f00_0000;
    localparam logic [31:0] F32_64_63 = 32'h3f82_0821; // 64/63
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
    // Fixed-point & Block-FP conversion helpers
    // -------------------------------------------------------------------------
    // Unsigned 8-bit [0..255] -> signed 20-bit Q7.12 [0..4096]
    // (u * 4112 + 128) >> 8 is the concatenation of the byte
    // and its high nibble, rounded up if bit 3 is set. Both endpoints
    // are exact, including 255 -> 4096.
    function automatic logic signed [19:0] u8_to_q12(input logic [7:0] u);
        u8_to_q12 = $signed({8'd0, u, u[7:4]}) + $signed({19'd0, u[3]});
    endfunction

    // Preserve negative lighting through specular and fog. Only the
    // upper limit applies before mixing. See Supermodel New3D
    // R3DShaderTriangles.h main(). q12_to_u8 applies the final clamp.
    function automatic logic signed [19:0] cap_q12(input logic signed [19:0] x);
        cap_q12 = !x[19] && |x[18:12] ? 20'sd4096 : x;
    endfunction

    function automatic logic [7:0] q12_to_u8(input logic signed [19:0] x);
        // The high byte of (256*x + 2048 - x) is x[11:4]
        // plus the carry from adding 2048, minus the borrow
        // from the low twelve bits. The bias toggles bit 11.
        logic borrow;
        borrow = x[11:0] > {~x[3], x[2:0], 8'd0};
        if (x[19])          q12_to_u8 = 8'd0;
        else if (|x[18:12]) q12_to_u8 = 8'd255;
        else                q12_to_u8 = x[11:4] + {8{borrow}} + {7'd0, x[3]};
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
        logic signed [10:0] shift;
        logic [39:0] mag;
        // Put the leading one at bit 38 and shift in one direction.
        // Bit 36 represents 2^(e_max - 127), so the binary point
        // moves by (e_max - exponent + 2). Saturate at either end.
        shift = $signed({1'b0, e_max}) - $signed({3'd0, x[30:23]}) + 11'sd2;
        if (x[30:23] == 0 || shift > 38) mag = 40'd0;
        else if (shift <= 0) mag = 40'h7F_FFFF_FFFF;
        else mag = {2'b01, x[22:0], 15'd0} >> shift[5:0];
        f32_to_blk = x[31] ? -$signed(mag) : $signed(mag);
    endfunction

    // Linear row-major pixel address y*496 + x (496 = 512 - 16)
    function automatic logic [17:0] fb_idx(input logic [9:0] x, input logic [9:0] y);
        logic [18:0] prod;
        prod = ({9'd0, y} << 9) - ({9'd0, y} << 4) + {9'd0, x};
        fb_idx = prod[17:0];
    endfunction

    // Saturate outside the screen before taking the bounding box.
    // The two sentinels must remain outside every visible pixel.
    function automatic logic signed [9:0] floor_px(input logic signed [31:0] q12);
        if (q12[31])           floor_px = -10'sd1;
        else if (|q12[30:21]) floor_px = 10'sd511;
        else                   floor_px = $signed({1'b0, q12[20:12]});
    endfunction

    function automatic logic [7:0] div255_16(input logic [16:0] x);
        logic [17:0] t;
        t = {1'b0, x} + 18'd128;
        t = t + {8'd0, t[17:8]};
        div255_16 = (t[17:8] > 10'd255) ? 8'd255 : t[15:8];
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
        ST_PX_SPOT    = 5'd11,
        ST_PX_COMB1   = 5'd12,
        ST_PX_COMB2   = 5'd13,
        ST_CLEAR_LOOP = 5'd17,
        ST_CLEAR_BULK = 5'd18,
        ST_FOG_CALC   = 5'd19,
        ST_FOG_LOOP   = 5'd20,
        ST_LOS_RD     = 5'd21,
        ST_LOS_CALC   = 5'd22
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

    logic [17:0] direct_addr;
    logic read_pending;
    task automatic call_fb_rd(
        input logic [17:0] addr_i,
        input state_t      ret_i,
        input logic        need_rgba_i
    );
        read_pending       <= 1'b1;
        direct_addr     <= addr_i;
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

    // Prepare the next triangle while the current one is in flight.
    // The FIFO keeps tri_in stable through handoff. The viewport cannot
    // change until the FIFO and shader have both drained.
    localparam logic [5:0] PREP_IDLE = 6'd50, PREP_READY = 6'd51, PREP_SKIP = 6'd52;
    logic [5:0] prep_step;
    logic signed [41:0] prep_e_row[0:2], prep_e_dx[0:2], prep_e_dy[0:2];
    logic edge_tl, sm_tl;
    logic [9:0] prep_min_x, prep_max_x, prep_min_y, prep_max_y;
    logic prep_need_fd, prep_need_vz;
    logic signed [19:0] prep_ca_q, prep_sun_int_q, prep_amb_int_q, prep_fog_start_q, prep_flat_spec_q;
    logic [31:0] prep_conv_f_r;
    logic [9:0] prep_conv_eref_r;

    logic signed [31:0] sx_q[0:2], sy_q[0:2];
    // Each edge starts at a Q24 determinant. Subtract one unit for
    // an exclusive edge, then take the signed upper 42 bits. Whole
    // pixel steps only change these bits, so the sign also tests ties.
    logic signed [41:0] e_row[0:2], e_cur[0:2], e_dx[0:2], e_dy[0:2];
    logic signed [39:0] blk_row[0:6], blk_cur[0:6], blk_dx[0:6], blk_dy[0:6];
    logic [9:0]  blk_exp[0:6];
    logic signed [26:0] sm_a0, sm_b0, sm_a1, sm_b1;
    logic signed [53:0] sm_p0, sm_p1;
    logic signed [31:0] sm_dy;
    wire signed [53:0] edge_value = sm_p0 + ~sm_p1 + 54'(sm_tl);
    logic [31:0] z_bias_f, dz_scale_f;
    logic [2:0]  ps_idx;
    logic        tri_need_fd, tri_fog_en, tri_spot_en, tri_orig_a_lt1;

    // Precomputed Q7.12 triangle/viewport constants
    logic signed [19:0] tri_ca_q;
    // Register the exact Q12 colours first. Shifting them for the
    // translator map here keeps that data bit off reset controls.
    logic [12:0] tri_red, tri_green, tri_blue;
    wire signed [19:0] tri_cr_q = tri_r.translator_map ? $signed({3'd0, tri_red, 4'd0}) : $signed({7'd0, tri_red});
    wire signed [19:0] tri_cg_q = tri_r.translator_map ? $signed({3'd0, tri_green, 4'd0}) : $signed({7'd0, tri_green});
    wire signed [19:0] tri_cb_q = tri_r.translator_map ? $signed({3'd0, tri_blue, 4'd0}) : $signed({7'd0, tri_blue});
    logic signed [19:0] sun_int_q, amb_int_q;
    logic signed [19:0] fog_cr_q, fog_cg_q, fog_cb_q, fog_start_q, fog_int_q;
    logic signed [19:0] spec_gain_q, prep_gain_q, flat_spec_q;

    // Bounding box & scan position
    logic [9:0]  min_x, max_x, min_y, max_y, cur_x, cur_y;
    logic [17:0] clr_addr, clr_end;
    logic        clr_is_fb;

    // Per-pixel working registers
    logic [31:0] conv_f_r, px_depth, px_vz_f;
    logic [31:8] tex_colour;
    logic [12:0] tex_alpha;
    logic [9:0]  px_x, px_y;
    logic signed [19:0] spec_lobe_q;
    logic signed [19:0] sp_lobe_q, fog_a_q, sh_raw_q;
    logic signed [19:0] col_r_q, col_g_q, col_b_q, col_a_q;
    logic signed [19:0] diffuse_q, spot_q;
    logic [2:0] spot_mask_q;
    logic [31:0] reg_a;
    logic [6:0] spot_weight;
    logic sample_spot;
    logic [1:0]  los_pri_r;

    // Fog rect scratch (8-bit integer only)
    logic [7:0]  fog_amb_r, fog_amb_g, fog_amb_b, fog_a_r, fog_inva;
    // Half-open bounds of the last uniform colour fill. A contained
    // fog rectangle sees that same colour and no checkerboard marks.
    // Neither a depth clear nor an overlapping second fog pass may
    // expand the region we know to be uniform.
    logic bg_uniform;
    logic fog_uniform;
    wire [31:0] fog_dst = fog_uniform ? fb_clr_rgba : fb_rd_rgba;

    wire _unused_ok = &{1'b0, fog_rect_atten};

    assign busy      = (state != ST_IDLE);
    assign tri_ready = state == ST_IDLE && (prep_step == PREP_READY || prep_step == PREP_SKIP);


    // -------------------------------------------------------------------------
    // Shared combinational conversion & Q7.12 multiply engines (ALM/DSP trim)
    // -------------------------------------------------------------------------
    // Independent conversions for triangle setup and shading.
    // e_ref=151 puts 2^0 at bit 12 for coordinates and colour.
    wire signed [39:0] prep_blk_in_res = f32_to_blk(prep_conv_f_r, prep_conv_eref_r);
    wire signed [31:0] coord_q12 =
        (!prep_blk_in_res[39] && (|prep_blk_in_res[38:30])) ?  32'sd1073741823 :
        ( prep_blk_in_res[39] && (!(&prep_blk_in_res[38:30]) || (prep_blk_in_res[29:0] == 30'd0))) ? -32'sd1073741823 :
        prep_blk_in_res[31:0];
    wire signed [19:0] prep_q12_conv_res =
        (!prep_blk_in_res[39] && (|prep_blk_in_res[38:19])) ?  20'sd524287 :
        ( prep_blk_in_res[39] && (!(&prep_blk_in_res[38:19]) || (prep_blk_in_res[18:0] == 19'd0))) ? -20'sd524287 :
        prep_blk_in_res[19:0];

    // The sample lattice is (i+1/2, j+1/2) in the same Q12 used by
    // the edge tests. A triangle strictly between two adjacent rows
    // or columns cannot cover a sample. Leave ties to the top-left
    // rule. In [0,512) all vertex and sample differences fit in
    // 22 signed bits. The seed retains both 27 by 27 products.
    logic signed [31:0] coord;
    logic [9:0] band_x, band_y;
    logic narrow_x, narrow_y, bounded;
    wire [9:0] band = {1'b0, coord[20:12]} + {9'd0, coord[11]};
    wire between_centers = coord[11:0] != 12'h800;
    always_ff @(posedge clk) begin
        coord <= coord_q12;
        if (prep_step == 6'd54) bounded <= !(|coord[31:21]);
        else if (prep_step >= 6'd55 && prep_step <= 6'd59)
            bounded <= bounded && !(|coord[31:21]);
        case (prep_step)
            6'd54: begin band_x <= band; narrow_x <= between_centers; end
            6'd55: begin band_y <= band; narrow_y <= between_centers; end
            6'd56, 6'd58: narrow_x <= narrow_x && between_centers && band == band_x;
            6'd57, 6'd59: narrow_y <= narrow_y && between_centers && band == band_y;
            default: ;
        endcase
    end

    // Density and spotlight strength use a fixed Q12 scale. Exponents
    // below 115 truncate to zero. At 134 even the implicit one exceeds
    // the symmetric limit. Only 19 bits of the significand can survive.
    function automatic logic signed [19:0] light_q12(input logic [31:0] x);
        logic [18:0] mag;
        if (x[30:23] >= 8'd134) mag = 19'h7FFFF;
        else if (x[30:23] < 8'd115) mag = 0;
        else mag = {1'b1, x[22:5]} >> (8'd133 - x[30:23]);
        light_q12 = x[31] ? -$signed({1'b0, mag}) : $signed({1'b0, mag});
    endfunction
    wire signed [19:0] q12_conv_res = light_q12(conv_f_r);

    // Form the exclusive ends with the original 14-bit extents.
    // X is unsigned. The Y origin is 384 - (raw_y + height).
    // Only the clipped viewport can be narrowed to screen coordinates.
    // A fog fill supplies its own rectangle. Clipping a triangle
    // uses the viewport latched before its first preparation cycle.
    wire [15:0] view_x = cmd_fog_rect ? fog_rect_x : vp.vp_x;
    wire [15:0] view_y = cmd_fog_rect ? fog_rect_y : vp.vp_y;
    wire [15:0] view_w = cmd_fog_rect ? fog_rect_w : vp.vp_w;
    wire [15:0] view_h = cmd_fog_rect ? fog_rect_h : vp.vp_h;
    wire [15:0] right_x = view_x + view_w;
    wire [15:0] end_y = view_y + view_h;
    wire [9:0] view_x0 = view_x >= 496 ? 10'd496 : view_x[9:0];
    wire [9:0] view_x1 = right_x >= 496 ? 10'd496 : right_x[9:0];
    wire [9:0] view_y0 = view_y[15] ? 10'd0 :
                         view_y >= 384 ? 10'd384 : view_y[9:0];
    wire [9:0] view_y1 = end_y[15] ? 10'd0 : end_y >= 384 ? 10'd384 : end_y[9:0];

    // 1x shared fb_idx (was 10x)
    logic [9:0] fb_x_sel, fb_y_sel;
    always_comb begin
        fb_x_sel = cur_x;
        fb_y_sel = cur_y;
        case (state)
            ST_IDLE: begin
                fb_x_sel = (cmd_los_x >= 16'd496) ? 10'd495 : cmd_los_x[9:0];
                fb_y_sel = (cmd_los_y == 16'd0)   ? 10'd383 :
                           (cmd_los_y >= 16'd384) ? 10'd0   : (10'd384 - cmd_los_y[9:0]);
            end
            default: ;
        endcase
    end
    wire [17:0] fb_idx_w = fb_idx(fb_x_sel, fb_y_sel);

    // Fog setup and compositing are mutually exclusive. Share the
    // foreground colour multipliers, setting the background weight to
    // zero during setup. Keep the sum at 17 bits until the division.
    logic [16:0] d255_in0, d255_in1, d255_in2, d255_in3;
    always_comb begin
        logic [7:0] r, g, b, fg, bg;
        bg = 8'd0;
        case (state)
            ST_FOG_CALC: {r, g, b, fg} = {fog_rect_r, fog_rect_g, fog_rect_b, fog_rect_amb};
            ST_FOG_LOOP: begin
                {r, g, b, fg} = {fog_amb_r, fog_amb_g, fog_amb_b, fog_a_r};
                bg = fog_inva;
            end
            default: {r, g, b, fg} = {vp.fog_r, vp.fog_g, vp.fog_b, vp.fog_ambient};
        endcase
        d255_in0 = 17'(r) * 17'(fg) + 17'(fog_dst[31:24]) * 17'(bg);
        d255_in1 = 17'(g) * 17'(fg) + 17'(fog_dst[23:16]) * 17'(bg);
        d255_in2 = 17'(b) * 17'(fg) + 17'(fog_dst[15:8])  * 17'(bg);
        d255_in3 = 17'(fog_a_r) * 17'd255 + 17'(fog_dst[7:0]) * 17'(fog_inva);
    end
    wire [7:0] d255_res0 = div255_16(d255_in0);
    wire [7:0] d255_res1 = div255_16(d255_in1);
    wire [7:0] d255_res2 = div255_16(d255_in2);
    wire [7:0] d255_res3 = div255_16(d255_in3);

    // Three shared u8_to_q12 lanes. Alpha is already Q12.
    logic [7:0] u8q_in0, u8q_in1, u8q_in2;
    always_comb begin
        u8q_in0 = 8'd0; u8q_in1 = 8'd0; u8q_in2 = 8'd0;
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
                u8q_in0 = tex_colour[31:24];
                u8q_in1 = tex_colour[23:16];
                u8q_in2 = tex_colour[15:8];
            end
            default: ;
        endcase
    end
    wire signed [19:0] u8q_res0 = u8_to_q12(u8q_in0);
    wire signed [19:0] u8q_res1 = u8_to_q12(u8q_in1);
    wire signed [19:0] u8q_res2 = u8_to_q12(u8q_in2);

    // 5x shared mul_q12 lanes (was 14x) — scalar wires keep Verilator dependency graph acyclic
    logic signed [19:0] mq0_a, mq0_b, mq1_a, mq1_b, mq2_a, mq2_b, mq3_a, mq3_b, mq4_a, mq4_b;
    wire signed [19:0] mq0_res = mul_q12(mq0_a, mq0_b);
    wire signed [19:0] mq1_res = mul_q12(mq1_a, mq1_b);
    wire signed [19:0] mq2_res = mul_q12(mq2_a, mq2_b);
    // Coverage uses the product before it rounds to the stored alpha.
    // 1/32 in Q24 is exactly 2^19. Keep the same rounding for colour,
    // the specular comparison and the independent fog calculation.
    wire signed [39:0] mq3_product = mq3_a * mq3_b;
    wire signed [19:0] mq3_res = mq3_product[31:12] + 20'(mq3_product[11]);
    logic alpha_pass;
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
            ST_PX_SPOT: begin
                mq3_a = fog_int_q; mq3_b = fog_sum_clamped;
            end
            ST_PX_COMB1: begin
                mq0_a = u8q_res0; mq0_b = tri_cr_q;
                mq1_a = u8q_res1; mq1_b = tri_cg_q;
                mq2_a = u8q_res2; mq2_b = tri_cb_q;
                mq3_a = $signed({7'd0, tex_alpha}); mq3_b = tri_ca_q;
            end
            ST_PX_COMB2: begin
                mq0_a = col_r_q; mq0_b = lr_eff;
                mq1_a = col_g_q; mq1_b = lg_eff;
                mq2_a = col_b_q; mq2_b = lb_eff;
                // The alpha product was registered in COMB1.
                mq3_a = fog_int_q; mq3_b = fog_sum_clamped;
            end
            default: ;
        endcase
    end

    // Both constant and interpolated samples came through
    // shade_q12, which already clamps to [-4096,4096].
    wire signed [19:0] sh_sun_q = sh_raw_q;
    wire signed [19:0] comb1_sf_w = (sh_sun_q[19] && vp.sun_clamp) ? 20'sd0 : sh_sun_q;
    always_comb begin
        // The second colour stage no longer needs the sunlight product.
        mq4_a = (state == ST_PX_COMB2) ? spec_lobe_q : comb1_sf_w;
        mq4_b = (state == ST_PX_COMB2) ? spec_gain_q : sun_int_q;
    end

    // Apply translucent negative-shade clamp in ST_PX_COMB2 on registered col_a_q.
    // On Step 1.5, intensityClamp is disabled so lightIntensity can exceed 1.0 before final RGB clamp.
    // For Step 1.5 luminous (!lighting) polys (R3DShaderCommon.h:276):
    //   fixed_shading -> colour.rgb *= (1.0 + fsFixedShade + ambient)
    //   otherwise     -> colour.rgb *= 1.5
    wire comb2_clamp_neg = sh_sun_q[19] && !vp.sun_clamp && (col_a_q < 20'sd4092);
    function automatic logic signed [19:0] light_level(input logic signed [19:0] base,
                                                       input logic use_spot);
        logic signed [19:0] lit;
        lit = base + (use_spot ? sp_lobe_q : 20'sd0);
        light_level = step15 ? lit : cap_q12(lit);
    endfunction
    wire step15_lum_en = step15 && !step20;
    wire signed [19:0] step15_lum_raw   = 20'sd4096 + sh_raw_q + amb_int_q;
    wire signed [19:0] step15_lum_f     = tri_r.fixed_shading
                                          ? (step15_lum_raw[19] ? 20'sd0 : step15_lum_raw)
                                          : 20'sd6144;
    // The three mask bits select from just two intensity levels.
    // The translucent negative-shade path uses the ambient level
    // and current mask. The usual path uses the first stage's mask.
    // Outside Step 1.5, unlit colour times exactly one is unchanged.
    wire signed [19:0] unlit = step15_lum_en ? step15_lum_f : 20'sd4096;
    wire signed [19:0] diffuse = !tri_r.lighting ? unlit :
        comb2_clamp_neg ? light_level(amb_int_q, 1'b0) : diffuse_q;
    wire signed [19:0] plus_spot = !tri_r.lighting ? unlit :
        comb2_clamp_neg ? light_level(amb_int_q, 1'b1) : spot_q;
    wire [2:0] spot_mask = comb2_clamp_neg ? vp.spot_col : spot_mask_q;
    wire signed [19:0] lr_eff = spot_mask[2] ? plus_spot : diffuse;
    wire signed [19:0] lg_eff = spot_mask[1] ? plus_spot : diffuse;
    wire signed [19:0] lb_eff = spot_mask[0] ? plus_spot : diffuse;

    // A constant shade stays constant after perspective correction.
    // Avoid the reciprocal error amplified by the specular powers.
    logic prep_constant, constant_shade;
    logic signed [13:0] shade_value;

    // Plane zero (1/w) is mandatory. The walker never uses the
    // other planes without their enable, so skip their setup entirely.
    // Code 7 ends the sequence. The triangle and its enables are stable
    // from starting setup through the FIFO handshake.
    function automatic logic [2:0] next_plane(input logic [2:0] idx);
        if (idx < 3 && tri_in.textured)                                    next_plane = idx + 3'd1;
        else if (idx < 4 && !prep_constant &&
                 (tri_in.lighting || (step15_lum_en && tri_in.fixed_shading))) next_plane = 3'd4;
        else if (idx < 5 && prep_need_vz) next_plane = 3'd5;
        else if (idx < 6 && prep_need_fd) next_plane = 3'd6;
        else                              next_plane = 3'd7;
    endfunction

    // Use the signed area and original vertex order for the planes.
    // Only the integer coverage test needs positive winding. With both
    // factors and area in the same orientation, division cancels the
    // sign. The reciprocal can start as soon as the triangle is valid.
    function automatic logic [31:0] negate(input logic [31:0] a);
        negate = {~a[31], a[30:0]};
    endfunction
    logic [31:0] x10, y10, x20, y20, x02, area_p, area_n, area, inv_area;
    logic [31:0] edge1, edge2;
    logic [31:0] grad1 [0:2], grad2 [0:2];
    wire [31:0] sx1 = tri_in.v1.sx, sy1 = tri_in.v1.sy;
    wire [31:0] sx2 = tri_in.v2.sx, sy2 = tri_in.v2.sy;
    r3d_fp32_lane sub_x10 (.clk, .a(sx1), .b(negate(tri_in.v0.sx)), .q(x10));
    r3d_fp32_lane sub_y10 (.clk, .a(sy1), .b(negate(tri_in.v0.sy)), .q(y10));
    r3d_fp32_lane sub_x20 (.clk, .a(sx2), .b(negate(tri_in.v0.sx)), .q(x20));
    r3d_fp32_lane sub_y20 (.clk, .a(sy2), .b(negate(tri_in.v0.sy)), .q(y20));
    assign x02 = negate(x20);

    // Every sample centre in the clipped rectangle is an exact half
    // integer. Compute the offset from vertex zero in the same space
    // as the gradients. Starting the plane at a quantised edge value
    // can put every tap in the triangle on the wrong side of a cutoff.
    function automatic logic [31:0] sample_centre(input logic [8:0] pixel);
        casez (pixel)
            9'b1????????: sample_centre = {1'b0, 8'd135, pixel[7:0], 1'b1, 14'd0};
            9'b01???????: sample_centre = {1'b0, 8'd134, pixel[6:0], 1'b1, 15'd0};
            9'b001??????: sample_centre = {1'b0, 8'd133, pixel[5:0], 1'b1, 16'd0};
            9'b0001?????: sample_centre = {1'b0, 8'd132, pixel[4:0], 1'b1, 17'd0};
            9'b00001????: sample_centre = {1'b0, 8'd131, pixel[3:0], 1'b1, 18'd0};
            9'b000001???: sample_centre = {1'b0, 8'd130, pixel[2:0], 1'b1, 19'd0};
            9'b0000001??: sample_centre = {1'b0, 8'd129, pixel[1:0], 1'b1, 20'd0};
            9'b00000001?: sample_centre = {1'b0, 8'd128, pixel[0:0], 1'b1, 21'd0};
            9'b000000001: sample_centre = {1'b0, 8'd127, 1'b1, 22'd0};
            default:      sample_centre = {1'b0, 8'd126, 23'd0};
        endcase
    endfunction
    wire first_axis = prep_step == 6'd63;
    logic [31:0] offset, offset_x;
    r3d_fp32_lane sample_delta (
        .clk, .a(sample_centre(first_axis ? prep_min_x[8:0] : prep_min_y[8:0])),
        .b(negate(first_axis ? tri_in.v0.sx : tri_in.v0.sy)), .q(offset)
    );
    always_ff @(posedge clk) if (prep_step == 6'd0) offset_x <= offset;
    r3d_fp32_lane #(.MUL(1)) pos_area (.clk, .a(x10), .b(y20), .q(area_p));
    r3d_fp32_lane #(.MUL(1)) neg_area (.clk, .a(x20), .b(y10), .q(area_n));
    r3d_fp32_lane sub_area (.clk, .a(area_p), .b(negate(area_n)), .q(area));
    r3d_rcp_pipe area_rcp (.clk, .a(area), .q(inv_area));
    r3d_fp32_lane #(.MUL(1)) b1 (.clk, .a(edge1),       .b(inv_area), .q(grad1[0]));
    r3d_fp32_lane #(.MUL(1)) b2 (.clk, .a(edge2),       .b(inv_area), .q(grad2[0]));
    // Reuse the gradient multipliers for one cycle. The two
    // attribute subtractors add the products on the following cycle.
    wire [31:0] factor_x = prep_step == 6'd1 ? offset_x : inv_area;
    wire [31:0] factor_y = prep_step == 6'd1 ? offset   : inv_area;
    r3d_fp32_lane #(.MUL(1)) mul_fx1 (.clk, .a(y20),         .b(factor_x), .q(grad1[1]));
    r3d_fp32_lane #(.MUL(1)) mul_fx2 (.clk, .a(negate(y10)), .b(factor_x), .q(grad2[1]));
    r3d_fp32_lane #(.MUL(1)) mul_fy1 (.clk, .a(x02),         .b(factor_y), .q(grad1[2]));
    r3d_fp32_lane #(.MUL(1)) mul_fy2 (.clk, .a(x10),         .b(factor_y), .q(grad2[2]));
    r3d_fp32_lane #(.MUL(1)) depth_scale (.clk, .a(R3D_NEAR_PLANE), .b(z_bias_f), .q(dz_scale_f));

    // One attribute every three clocks. The three independent gradients
    // retain the scalar order base + ((factor1*d1) + (factor2*d2)).
    // Delay dx and dy by one edge to line up with the extra base add.
    function automatic logic [31:0] attr(input r3d_svert_t v, input logic [2:0] idx);
        case (idx)
            3'd0: attr = F32_ONE;
            3'd1: attr = v.u;
            3'd2: attr = v.v;
            3'd3: attr = v.lod_base;
            3'd4: attr = v.shade;
            3'd5: attr = v.view_z;
            default: attr = v.face_dot;
        endcase
    endfunction
    // The numerator is in [0,64]. The highest set bit fixes the
    // biased exponent of weight / 64. Every fraction bit fits in FP32.
    function automatic logic [31:0] fraction64(input logic [6:0] weight);
        casez (weight)
            7'b1??????: fraction64 = F32_ONE;
            7'b01?????: fraction64 = {1'b0, 8'd126, weight[4:0], 18'd0};
            7'b001????: fraction64 = {1'b0, 8'd125, weight[3:0], 19'd0};
            7'b0001???: fraction64 = {1'b0, 8'd124, weight[2:0], 20'd0};
            7'b00001??: fraction64 = {1'b0, 8'd123, weight[1:0], 21'd0};
            7'b000001?: fraction64 = {1'b0, 8'd122, weight[0],   22'd0};
            7'b0000001: fraction64 = {1'b0, 8'd121, 23'd0};
            default:    fraction64 = F32_ZERO;
        endcase
    endfunction

    // The three attribute multipliers are idle during winding and
    // edge setup. Use them for the next triangle's specular gain.
    // Moving a factor of 64 between the first two FP32 operands is
    // exact for all six-bit values. Retain all three rounding points.
    wire prepare_gain = prep_step[5:2] == 4'hf;
    wire [31:0] shine = tri_in.shininess == 2 ? F32_2P4 :
                        tri_in.shininess == 3 ? F32_3P2 : F32_1P6;
    logic [2:0] ps_src;
    logic [31:0] a0, a1, a2, d1, d2, base_q [0:2], plane [0:2], result [0:2];
    r3d_fp32_lane #(.MUL(1)) attr0 (
        .clk, .a(prepare_gain ? fraction64({1'b0, tri_in.spec_val}) : attr(tri_in.v0, ps_src)),
        .b(prepare_gain ? F32_64_63 : tri_in.v0.inv_w), .q(a0)
    );
    r3d_fp32_lane #(.MUL(1)) attr1 (
        .clk, .a(prepare_gain ? a0 : attr(tri_in.v1, ps_src)),
        .b(prepare_gain ? vp.sun_int : tri_in.v1.inv_w), .q(a1)
    );
    r3d_fp32_lane #(.MUL(1)) attr2 (
        .clk, .a(prepare_gain ? a1 : attr(tri_in.v2, ps_src)),
        .b(prepare_gain ? shine : tri_in.v2.inv_w), .q(a2)
    );
    wire seed = prep_step == 6'd2;
    r3d_fp32_lane delta1 (.clk, .a(seed ? grad1[1] : a1), .b(seed ? grad1[2] : negate(a0)), .q(d1));
    r3d_fp32_lane delta2 (.clk, .a(seed ? grad2[1] : a2), .b(seed ? grad2[2] : negate(a0)), .q(d2));
    for (genvar f = 0; f < 3; ++f) begin : gen_coefficient
        logic [31:0] p1, p2;
        r3d_fp32_lane #(.MUL(1)) mul1 (.clk, .a(grad1[f]), .b(d1), .q(p1));
        r3d_fp32_lane #(.MUL(1)) mul2 (.clk, .a(grad2[f]), .b(d2), .q(p2));
        r3d_fp32_lane sum (.clk, .a(p1), .b(p2), .q(plane[f]));
    end
    always_ff @(posedge clk) begin
        base_q[0] <= a0;
        base_q[1] <= base_q[0];
        base_q[2] <= base_q[1];
        result[1] <= plane[1];
        result[2] <= plane[2];
    end
    r3d_fp32_lane add_base (.clk, .a(base_q[2]), .b(plane[0]), .q(result[0]));
    wire [9:0] e0 = f32_eff_exp(result[0], 10'd0);
    wire [9:0] e1 = f32_eff_exp(result[1], 10'd9);
    wire [9:0] e2 = f32_eff_exp(result[2], 10'd9);
    wire [9:0] plane_exp = (e0 > e1) ? ((e0 > e2) ? e0 : e2) : ((e1 > e2) ? e1 : e2);

    // Clamp shade to [-1,1] before queueing. Truncate the unsigned
    // significand before restoring its sign, as in f32_to_blk at Q12.
    function automatic logic signed [13:0] shade_q12(input logic [31:0] x);
        logic [12:0] magnitude;
        if (x[30:23] >= 8'd127) magnitude = 13'd4096;
        else if (x[30:23] < 8'd115) magnitude = 0;
        else magnitude = {1'b1, x[22:11]} >> (4'd15 - x[26:23]);
        shade_q12 = x[31] ? -$signed({1'b0, magnitude}) : $signed({1'b0, magnitude});
    endfunction

    // The only consumer of shade needs signed Q12 in [-4096,4096].
    // Storing that value directly frees one fragment memory block.
    typedef struct packed {
        logic [9:0] x, y;
        logic [31:0] depth, iw, u, v, lod;
        logic signed [13:0] shade;
        logic [31:0] vz;
    } fragment_t;
    typedef struct packed {
        logic [9:0] x, y;
        logic [31:0] depth;
        logic signed [13:0] shade;
        logic [31:0] vz;
        logic [6:0] sx, sy;
        logic from_zero;
    } shade_t;
    logic drawing, walking;
    // Use the unused depth in the existing M20Ks to absorb
    // short texture bursts while the depth walker keeps issuing.
    // Reserve one slot per sample and join the variable-latency depth
    // reply with its fixed-latency perspective result in order. Pointers
    // persist across triangle boundaries because the queue can already
    // contain calculations for the next triangle.
    localparam int FRAG_BITS = 7;
    logic [FRAG_BITS-1:0] reserved, calculated, returned, consumed;
    logic [2:0] covered;
    for (genvar edge_i = 0; edge_i < 3; ++edge_i) begin : gen_inside
        assign covered[edge_i] = !e_cur[edge_i][41];
    end
    wire face_ok = !blk_cur[0][39] && |blk_cur[0] &&
                   (!tri_need_fd || blk_cur[6][39] || !(|blk_cur[6]));
    wire has_room = (reserved + 1'b1) != consumed;
    // After the last active sample, use otherwise idle normalization
    // stages for the next prepared triangle. The old draw owns depth
    // requests up to its frozen end. No address goes to memory early.
    logic preview, preview_valid, preview_done;
    logic [FRAG_BITS-1:0] boundary;
    wire [FRAG_BITS-1:0] active_end = preview ? boundary : reserved;
    wire visiting = walking || (drawing && preview_valid && !preview_done);
    // Texture alpha is at most 1, so it cannot raise the polygon
    // alpha. The cutoff precedes specular. Only a lit specular face
    // with an originally translucent colour can become opaque later.
    // Keep both samples in that case, and the final per-pixel check.
    logic [1:0] walk_layers;
    wire can_raise_alpha = tri_in.lighting && tri_in.specular && tri_in.orig_col_a < 8'd255;
    wire [1:0] prep_layers = prep_ca_q < 20'sd128 ? 2'b00 :
                             prep_ca_q < 20'sd4092 && !can_raise_alpha ?
                             {tri_in.trans_layer, !tri_in.trans_layer} : 2'b11;
    wire visible = face_ok && walk_layers[cur_x[0] ^ cur_y[0]];
    logic hidden_run;
    wire issue = visiting && &covered && visible && has_room && !hidden_run;
    // A nonzero pixel can be populated from zero only once between
    // depth clears. The reverse-Z test never allows a smaller value.
    // Count only stores that survived all texture and parity checks.
    // A 512-wide padded address space gives each 16x16 box a
    // unique ten-bit index. Count and bound share one M20K.
    localparam int BOX_H = 4;
    localparam int INDEX_W = 14-BOX_H;
    localparam int COUNT_W = 4+BOX_H;
    localparam int Z_BITS = 12;
    localparam int BOXES = 1 << INDEX_W;
    localparam int TRACK_W = COUNT_W+Z_BITS;
    logic [INDEX_W-1:0] output_box, write_box;
    logic px_first, output_first, write_first;
    logic erasing, updating, forward_step;
    logic [INDEX_W-1:0] erase_index, update_index;
    logic [Z_BITS-1:0] update_key;
    logic [TRACK_W-1:0] raw_counts, last_counts;
    wire [TRACK_W-1:0] stat = forward_step ? last_counts : raw_counts;
    wire [COUNT_W-1:0] tally = stat[TRACK_W-1:Z_BITS];
    wire [Z_BITS-1:0] minimum = stat[Z_BITS-1:0];
    wire [Z_BITS-1:0] lesser = (|tally && minimum < update_key) ? minimum : update_key;
    wire [TRACK_W-1:0] increment = {tally + 1'b1, lesser};
    wire clear_bounds = state == ST_IDLE && cmd_clear_ds;
    wire first_store = !erasing && drawing && fb_wr_req && fb_wr_ack && fb_wr_ds_we &&
                       write_first && |fb_wr_depth[30:0];
    wire forward_count = updating && write_box == update_index;
    wire [INDEX_W-1:0] table_addr = erasing ? erase_index : update_index;
    wire [INDEX_W-1:0] walk_box = {cur_y[8:BOX_H], cur_x[8:4]};
    // One read port serves both counters and queries. First writes
    // have priority. If a counter is being updated, a pixel in the
    // same box gets an ordinary depth read instead.
    logic floor_ok;
    wire count_read = first_store && !forward_count;
    wire safe_floor = !erasing && !count_read && !(updating && update_index == walk_box);
    wire read_entry = count_read || ((walking || issue) && safe_floor);
    r3d_sdpram #(.WIDTH(TRACK_W), .DEPTH(BOXES), .RAM_STYLE("M20K, no_rw_check")) u_tally (
        .clk, .we(erasing || updating), .waddr(table_addr), .wdata(erasing ? '0 : increment),
        .re(read_entry), .raddr(count_read ? write_box : walk_box), .rdata(raw_counts));

    // Clear in the background. Ignoring stores during the sweep can
    // miss a full box, but it can never falsely certify one.
    always_ff @(posedge clk) begin
        if (rst || clear_bounds) begin
            erasing <= 1'b1;
            erase_index <= 0;
            updating <= 1'b0;
        end else begin
            if (erasing) begin
                erase_index <= erase_index + 1'b1;
                if (&erase_index) erasing <= 1'b0;
            end
            updating <= first_store;
        end
        update_index <= write_box;
        update_key <= fb_wr_depth[30 -: Z_BITS];
        last_counts <= increment;
        forward_step <= forward_count;
        floor_ok <= safe_floor;
    end

    // Keep the bound with the same sample as its depth calculation.
    // A coarse tie must use the exact comparison. Reads for fog and
    // line of sight are independent of this rejection path.
    logic [Z_BITS-1:0] floors [1:5];
    always_ff @(posedge clk) begin
        // A wrapped tally means either a new box (all zeros) or
        // a complete box. A zero lower bound never permits a skip.
        floors[1] <= floor_ok && raw_counts[TRACK_W-1:Z_BITS] == 0 ? raw_counts[Z_BITS-1:0] : '0;
        for (int i=2; i<=5; i++) floors[i] <= floors[i-1];
    end
    // The address port can outrun the depth calculation. Use a
    // conservative rejection only if the matching product is already
    // in the queue. An empty queue bypasses immediately as before.
    logic precluded, ready_skip, stored_skip;
    logic [FRAG_BITS-1:0] requested;
    wire waiting = requested != active_end;
    logic queued;
    logic [17:0] queued_addr;
    wire skip_read = drawing && ready_skip && stored_skip;
    wire launch_depth = drawing && (!read_pending || fb_rd_ack || skip_read) &&
                         (waiting || (issue && walking));
    // Both cursors are at most 127 entries ahead of consumed.
    // Reverse the numeric comparison if exactly one wrapped.
    wire known = (requested < calculated) ^ (requested < consumed) ^ (calculated < consumed);
    r3d_sdpram #(.WIDTH(18), .DEPTH(1 << FRAG_BITS), .RAM_STYLE("M20K, no_rw_check")) u_addresses (
        .clk, .we(issue), .waddr(reserved), .wdata(fb_idx_w),
        .re(launch_depth && waiting), .raddr(requested), .rdata(queued_addr));
    assign fb_rd_req = read_pending && !skip_read;
    assign fb_rd_addr = queued ? queued_addr : direct_addr;
    always_ff @(posedge clk) begin
        if (rst) begin
            requested <= '0;
            queued <= 1'b0;
            ready_skip <= 1'b0;
        end else if (!drawing) begin
            queued <= 1'b0;
            ready_skip <= 1'b0;
        end else if (launch_depth) begin
            requested <= requested + 1'b1;
            queued <= waiting;
            ready_skip <= known;
        end
    end
    // The head stays stable until tri_ready. Give the last plane one
    // clock to finish writing its delta RAM before advancing. Keep a
    // completed walk marked through setup, even for an empty triangle.
    wire start_preview = drawing && !walking && tri_valid && prep_step == PREP_READY && !preview;
    always_ff @(posedge clk) begin
        if (rst || (tri_valid && tri_ready)) begin
            preview <= 1'b0;
            preview_valid <= 1'b0;
        end else begin
            if (start_preview) preview <= 1'b1;
            preview_valid <= preview;
        end
    end
    wire advance = visiting && (issue || hidden_run || !(&covered) || !visible);
    always_ff @(posedge clk) begin
        if (start_preview) boundary <= reserved;
    end

    // All six lanes now accept consecutive fragments. Coordinates and
    // unscaled attributes have the same fixed delay through the block
    // converter and reciprocal as the depth product, even across stalls.
    logic [31:0] cv [0:5], delay_cv [0:5][0:2];
    logic [1:0] cv_valid;
    logic [19:0] position [0:4];
    logic [31:0] depth, depth_q, reciprocal;
    logic reciprocal_valid, result_valid, depth_valid;
    for (genvar i = 0; i < 6; ++i) begin : gen_normalize
        r3d_blk_to_f32 cvt (.clk, .b(blk_cur[i]), .e_max(blk_exp[i]), .q(cv[i]));
        always_ff @(posedge clk) begin
            delay_cv[i][0] <= cv[i];
            delay_cv[i][1] <= delay_cv[i][0];
            delay_cv[i][2] <= delay_cv[i][1];
        end
    end
    r3d_fast_rcp u_rcp (.clk, .rst, .start(cv_valid[1]), .a(cv[0]), .done(reciprocal_valid), .res(reciprocal));
    r3d_fp32_mul_pipe mul_z (.clk, .rst, .in_valid(cv_valid[1]), .a(cv[0]), .b(dz_scale_f),
                             .out_valid(depth_valid), .res(depth));
    fragment_t evaluated, head;
    logic [31:0] shade_f;
    assign evaluated.shade = shade_q12(shade_f);
    r3d_fp32_lane #(.MUL(1)) mul_u (.clk, .a(delay_cv[1][1]), .b(reciprocal), .q(evaluated.u));
    r3d_fp32_lane #(.MUL(1)) mul_v (.clk, .a(delay_cv[2][1]), .b(reciprocal), .q(evaluated.v));
    r3d_fp32_lane #(.MUL(1)) mul_lb (.clk, .a(delay_cv[3][1]), .b(reciprocal), .q(evaluated.lod));
    r3d_fp32_lane #(.MUL(1)) mul_sh (.clk, .a(delay_cv[4][1]), .b(reciprocal), .q(shade_f));
    r3d_fp32_lane #(.MUL(1)) mul_vz (.clk, .a(delay_cv[5][1]), .b(reciprocal), .q(evaluated.vz));

    always_ff @(posedge clk) begin
        cv_valid <= rst ? 2'd0 : {cv_valid[0], issue};
        position[0] <= {cur_x, cur_y};
        for (int i = 1; i < 5; i++) position[i] <= position[i-1];
        if (depth_valid) depth_q <= depth;
        {evaluated.x, evaluated.y} <= position[4];
        evaluated.iw <= delay_cv[0][2];
        evaluated.depth <= depth_q;
        result_valid <= !rst && reciprocal_valid;
    end

    r3d_sdpram #(.WIDTH(1), .DEPTH(1 << FRAG_BITS), .RAM_STYLE("MLAB, no_rw_check")) u_hidden (
        .clk, .we(result_valid), .waddr(calculated), .wdata(precluded),
        .re(launch_depth && known), .raddr(requested), .rdata(stored_skip));
    assign precluded = evaluated.depth[30 -: Z_BITS] < floors[5];
    logic [31:0] old_depth;
    logic head_valid;
    shade_t sample_meta;
    wire [31:0] norm_depth = (head.depth[30:0] == 0) ? 32'd0 : head.depth;
    wire pass_z = !norm_depth[31] && (norm_depth >= old_depth);
    // Keep a metadata slot for each accepted sample until its ordered
    // response has been consumed. The sampler needs no response stalls.
    logic [FRAG_BITS-1:0] sent, received, shaded;
    logic sample_pending, discard;
    logic [36:0] colour;
    wire translucent = !col_a_q[19] && col_a_q < 20'sd4092;
    // Keep the combiner output until the write port is free. The next
    // pixel may already be shading. Only its first colour operation
    // needs to wait before overwriting col_*_q.
    logic output_valid, output_parity;
    logic [17:0] output_addr;
    logic [31:0] output_depth;
    wire skip_pixel = translucent && output_parity != tri_r.trans_layer;
    wire write_slot = !fb_wr_req || fb_wr_ack;
    wire output_ready = !output_valid || skip_pixel || write_slot;
    wire finish_colour = state == ST_PX_COMB2;
    // Light can reach -1 and translator colours can reach 16. The
    // pre-fog channel is therefore in [-65536,4096] in Q12. Keep
    // +69632 in the difference and up to 31/16 for the fog weight.
    logic [12:0] output_fog;
    function automatic logic [7:0] fog_channel(input logic signed [16:0] base,
                                                input logic [12:0] fog);
        logic signed [17:0] diff;
        logic signed [31:0] product;
        logic signed [19:0] blended;
        diff = $signed({5'd0, fog}) - 18'(base);
        product = diff * $signed({1'b0, output_fog}) + 32'sd2048;
        blended = 20'(base) + 20'(product >>> 12);
        fog_channel = q12_to_u8(blended);
    endfunction
    wire take_sample = (state == ST_TRI_PX || finish_colour) && sample_pending;
    // A pixel centre and the light centre are both exact multiples
    // of 1/8. With integral inverse radii every nonzero ellipse weight
    // is an exact multiple of 1/64. Clamp a term at 64 as it already
    // puts the sample on or outside the ellipse.
    function automatic logic [6:0] axis_sq(input logic [9:0] pos,
            input logic [15:0] centre, input logic [3:0] scale);
        logic [15:0] dx;
        logic [3:0] mag;
        dx = {3'b0, pos, 3'b100} - centre;
        // A 16-bit difference cannot wrap into [-8,7] for either
        // signed centre and any point in the 496 by 384 raster.
        mag = !(|dx[15:3]) ? dx[3:0] : &dx[15:3] ? -dx[3:0] : 4'd8;
        // A nonzero product below eight has only these factor pairs.
        // Decode the square directly, without two pixel multipliers.
        if (mag == 0 || scale == 0) axis_sq = 7'd0;
        else case ({mag, scale})
            8'h11:                      axis_sq = 7'd1;
            8'h12, 8'h21:               axis_sq = 7'd4;
            8'h13, 8'h31:               axis_sq = 7'd9;
            8'h14, 8'h22, 8'h41:        axis_sq = 7'd16;
            8'h15, 8'h51:               axis_sq = 7'd25;
            8'h16, 8'h23, 8'h32, 8'h61: axis_sq = 7'd36;
            8'h17, 8'h71:               axis_sq = 7'd49;
            default:                    axis_sq = 7'd64;
        endcase
    endfunction

    wire [6:0] axis_x = axis_sq(head.x, vp.spot_x8, vp.spot_rx);
    wire [6:0] axis_y = axis_sq(head.y, vp.spot_y8, vp.spot_ry);
    wire [7:0] radius_sq = {1'b0, sample_meta.sx} + {1'b0, sample_meta.sy};
    wire inside_spot = radius_sq < 8'd64;
    // Preserve the full depth path for exceptional exponents, where
    // a reciprocal may flush to zero or the lobe may be non-finite.
    wire use_spot = tri_spot_en && (inside_spot || vp.spot_extent[30:23] >= 8'd252);
    wire [12:0] smooth_lobe;
    r3d_specular_lobe u_lobe (
        .clk, .enable(take_sample), .shade(sample_meta.shade),
        .shininess(tri_r.shininess), .lobe(smooth_lobe)
    );
    // mul_fog samples vz at take_sample. Capture the result once,
    // even if the previous output holds COMB1 for several cycles.
    logic sampled;
    always_ff @(posedge clk) sampled <= !rst && take_sample;
    wire next_sample = (!sample_pending || take_sample) && shaded != received;
    wire enqueue = head_valid && pass_z && (sent + 1'b1) != shaded;
    wire dispatch = enqueue && (!tri_r.textured || !ts_busy);
    wire response = tri_r.textured ? ts_resp_valid : dispatch;

    r3d_sdpram #(.WIDTH($bits(shade_t)), .DEPTH(1 << FRAG_BITS), .RAM_STYLE("M20K, no_rw_check")) u_shade (
        .clk, .we(dispatch), .waddr(sent),
        .wdata({head.x, head.y, head.depth, constant_shade ? shade_value : head.shade,
                head.vz, axis_x, axis_y, old_depth == 32'd0}),
        .re(next_sample), .raddr(shaded), .rdata(sample_meta));
    r3d_sdpram #(.WIDTH(38), .DEPTH(1 << FRAG_BITS), .RAM_STYLE("M20K, no_rw_check")) u_colours (
        .clk, .we(response), .waddr(received), .wdata({ts_out_discard, ts_out_r, ts_out_g, ts_out_b, ts_out_a}),
        .re(next_sample), .raddr(shaded), .rdata({discard, colour}));

    always_ff @(posedge clk) begin
        if (rst || !drawing) begin
            sent <= 0;
            received <= 0;
            shaded <= 0;
            sample_pending <= 1'b0;
        end else begin
            if (dispatch) sent <= sent + 1'b1;
            if (response) received <= received + 1'b1;
            if (next_sample) shaded <= shaded + 1'b1;
            sample_pending <= next_sample || (sample_pending && !take_sample);
        end
    end

    wire pop = head_valid && (!pass_z || dispatch);
    wire fetch = (!head_valid || pop) && consumed != calculated && consumed != returned;
    // A hidden sample consumes the normal ordered response slot.
    // No passing magnitude can equal the injected all-ones value.
    wire z_ack = drawing && read_pending && (skip_read || fb_rd_ack);
    r3d_sdpram #(.WIDTH($bits(fragment_t)), .DEPTH(1 << FRAG_BITS), .RAM_STYLE("M20K, no_rw_check")) u_fragments (
        .clk, .we(result_valid), .waddr(calculated), .wdata(evaluated),
        .re(fetch), .raddr(consumed), .rdata(head));
    r3d_sdpram #(.WIDTH(32), .DEPTH(1 << FRAG_BITS), .RAM_STYLE("M20K, no_rw_check")) u_depths (
        .clk, .we(z_ack), .waddr(returned), .wdata(skip_read ? 32'hffff_ffff : fb_rd_depth),
        .re(fetch), .raddr(consumed), .rdata(old_depth));

    always_ff @(posedge clk) begin
        if (rst) begin
            reserved <= 0;
            calculated <= 0;
            returned <= 0;
            consumed <= 0;
            head_valid <= 1'b0;
        end else begin
            if (issue) reserved <= reserved + 1'b1;
            if (result_valid) calculated <= calculated + 1'b1;
            if (z_ack) returned <= returned + 1'b1;
            if (fetch) consumed <= consumed + 1'b1;
            head_valid <= fetch || (head_valid && !pop);
        end
    end

    // The RAM head stays stable until the sampler accepts the request.
    assign ts_req_valid     = enqueue && tri_r.textured;
    assign ts_tex_page      = tri_r.tex_page;
    assign ts_tex_x         = {tri_r.tex_x, 5'b0};
    assign ts_tex_y         = {tri_r.tex_y, 5'b0};
    assign ts_tex_w_code    = tri_r.tex_w_code;
    assign ts_tex_h_code    = tri_r.tex_h_code;
    assign ts_tex_fmt       = tri_r.tex_fmt;
    assign ts_wrap_u        = tri_r.wrap_u;
    assign ts_wrap_v        = tri_r.wrap_v;
    assign ts_alpha_test    = tri_r.alpha_test;
    assign ts_trans_edge    = tri_r.trans_edge;
    assign ts_texture_alpha = tri_r.texture_alpha;
    assign ts_inverted      = tri_r.inverted;
    assign ts_micro_tex     = tri_r.micro_tex;
    assign ts_micro_id      = tri_r.micro_id;
    assign ts_micro_min_lod = tri_r.micro_min_lod;
    assign ts_u_f32         = head.u;
    assign ts_v_f32         = head.v;
    assign ts_inv_w_f32     = head.iw;
    assign ts_lod_base_f32  = head.lod;

    logic [31:0] density;
    r3d_fp32_lane #(.MUL(1)) mul_fog (.clk, .a(negate(sample_meta.vz)), .b(vp.fog_density), .q(density));

    // A negative decreasing edge stays outside for the rest of the
    // row. Bound both operands to leave room for every remaining step
    // even for malformed coordinates. At most 495 * 2^21 < 2^30.
    wire [2:0] past_span, before_short, before_long;
    wire [2:0] lower_rows, rising_edge;
    // Start the six thresholds after the preceding walk releases
    // them. Every triangle needs at least plane zero, so phases
    // 34 through 39 always finish before the next walk.
    logic [24:0] limits [0:5];
    wire [20:0] slope = prep_step < 6'd36 ? prep_e_dx[0][20:0] :
                        prep_step < 6'd38 ? prep_e_dx[1][20:0] : prep_e_dx[2][20:0];
    wire [24:0] stride = {4'd0, slope};
    always_ff @(posedge clk) begin
        if (prep_step >= 6'd34 && prep_step <= 6'd39 && ps_idx == 0) begin
            limits[5] <= (prep_step[0] ? stride << 4 : stride << 2) - stride;
            for (int j = 0; j < 5; j++) limits[j] <= limits[j+1];
        end
    end
    for (genvar i = 0; i < 3; ++i) begin : gen_span
        // The current sample may be on the very last covered column.
        // If E is nonnegative but strictly below -dx, do not visit the
        // next (negative) sample. Compare against -dx-1 so a
        // boundary tie still reaches the coverage test.
        wire last_column = !e_cur[i][41] && !(|e_cur[i][40:21]) &&
                           e_cur[i][20:0] <= ~e_dx[i][20:0];
        assign past_span[i] = (&e_cur[i][41:40] || last_column) && &e_dx[i][41:21];
        // To skip four or sixteen samples, one rising edge must
        // stay negative through E + 3*dx or E + 15*dx. In units
        // of 1/4096, a 21-bit slope needs at most 25 bits for 15*dx.
        wire [24:0] dist3 = limits[2*i];
        wire [24:0] dist15 = limits[2*i+1];
        // For a negative upper part, ~E is the exact number of
        // whole units we may add while remaining strictly outside.
        wire rising = e_cur[i][41] && !(|e_dx[i][41:21]);
        wire [40:0] distance = ~e_cur[i][40:0];
        // With E < 0 and dx >= 0 a point to the left cannot be inside
        // this edge. When dy < 0 the same holds for all remaining rows.
        // At the opposite corner the accumulated step is at most
        // (495 + 383) * 2^21. Leave at least 2^40 units to spare.
        assign lower_rows[i] = &e_cur[i][41:40] && &e_dy[i][41:21];
        assign rising_edge[i] = rising;
        assign before_short[i] = rising && distance >= {16'd0, dist3};
        assign before_long[i] = rising && distance >= {16'd0, dist15};
    end
    // The RAM lookup is two clocks old. Reuse its bound only in
    // the same 16x16 block. No wait on an unfilled or busy entry.
    logic [1:0] can_lookup;
    wire same_square = position[1][18:14] == cur_x[8:4] && position[1][8:4] == cur_y[8:4];
    wire [10:0] last_x = {1'b0, cur_x} + 11'd3;
    always_ff @(posedge clk)
        can_lookup <= rst ? 2'b00 : {can_lookup[0], walking};
    // All four pixels must be covered. Limit the slope to |dx| <=
    // 2^21 in raw units. On a falling edge require E >= 4 * |dx|.
    // E < 2^40 leaves room to add three steps on a rising edge.
    wire [2:0] span_ok;
    for (genvar n = 0; n < 3; ++n) begin : gen_guard_span
        wire small_plus = !(|e_dx[n][41:21]);
        wire small_minus = &e_dx[n][41:21];
        assign span_ok[n] = !(|e_cur[n][41:40]) &&
            (small_plus || (small_minus && (|e_cur[n][39:23] || e_cur[n][22:2] > ~e_dx[n][20:0])));
    end

    // The first inverse W is below (level + 1) * 2^32 raw units.
    // Three steps can add at most 3/8 of a unit at this scale. The
    // level guard and lower limit prevent overflow and sign changes.
    // For the two depth scales including roundoff, 33/2^15 is an
    // upper bound. Choose m with (level + 11/8)*33/32 < 2^(14-m).
    // See the derivation in the Real3D README.
    wire gentle = !(|blk_dx[0][39:29]) || &blk_dx[0][39:29];
    wire [6:0] level = blk_cur[0][38:32];
    wire [3:0] margin = level <= 2 ? 4'd12 :
                        level <= 6 ? 4'd11 :
                        level <= 14 ? 4'd10 :
                        level <= 29 ? 4'd9 :
                        level <= 60 ? 4'd8 :
                        level <= 121 ? 4'd7 : 4'd6;
    wire below = |floors[1][11:4] && blk_exp[0] <= 10'd245 &&
                 blk_exp[0] <= {2'b0,floors[1][11:4]} + {6'b0, margin};
    wire safe_delta = gentle && !(&level) && |blk_cur[0][38:31];
    assign hidden_run = walking && can_lookup[1] && same_square &&
                        cur_x[3:0] <= 12 && last_x <= {1'b0, max_x} &&
                        &covered && visible && &span_ok && &walk_layers &&
                        (!tri_need_fd || blk_dx[6] == 0) && safe_delta && below;

    wire skip_sixteen = |before_long;
    wire skip_four = |before_short || hidden_run;
    wire save_start = skip_sixteen ? |(before_long & lower_rows) :
        skip_four ? |(before_short & lower_rows) : |(rising_edge & lower_rows);
    wire [10:0] x1 = {1'b0, cur_x} + 11'd1;
    wire [10:0] x4 = {1'b0, cur_x} + 11'd4;
    wire [10:0] x16 = {1'b0, cur_x} + 11'd16;
    wire [10:0] forward_x = skip_sixteen ? x16 : skip_four ? x4 : x1;
    wire adv_x_lt = !(|past_span) && (forward_x <= {1'b0, max_x});
    wire adv_y_lt = (cur_y < max_y);
    always_ff @(posedge clk) begin
        if (rst || start_preview || (!preview && state == ST_IDLE)) preview_done <= 1'b0;
        else if (preview && advance && !adv_x_lt && !adv_y_lt) preview_done <= 1'b1;
    end
    wire signed [41:0] e_next[0:2];
    wire signed [39:0] blk_next[0:6];
    // U, V, LOD, shade and view Z do not determine coverage. Delay
    // their stepping by one clock to select dx, dy or dx*4 in RAM.
    // The converter's alignment with the reciprocal then needs one
    // fewer delay. Keep inverse W and face-dot on the issue edge.
    // Use all four addresses in each plane. A plane stores its own
    // dx and dy, then receives the two shifts in the next two cycles.
    // The latter write can overlap the dx of the next active plane.
    logic step_plane, across, store_long, store_last, new_start;
    logic [2:0] long_plane;
    logic [39:0] long_delta;
    wire put_dx = prep_step == 6'd38;
    wire put_dy = prep_step == 6'd39;
    wire [2:0] plane_to_write = store_long ? long_plane : ps_idx;
    wire [1:0] delta_index = store_long ? 2'd2 : {1'b0, put_dy};
    wire [1:0] pixel_step = !adv_x_lt ? 2'd1 : {skip_sixteen || skip_four, skip_sixteen};
    always_ff @(posedge clk) begin
        step_plane <= !rst && advance && (adv_x_lt || adv_y_lt);
        across <= adv_x_lt;
        new_start <= adv_x_lt && save_start;
        // Plane zero has no delta RAM. Its slot can coincide with
        // plane 4's dx when the triangle has lighting but no texture.
        store_last <= !rst && store_long && long_plane != 0;
        store_long <= !rst && put_dy;
        if (put_dx) begin
            long_plane <= ps_idx;
            long_delta <= prep_blk_in_res << 2;
        end
    end
    generate
        for (genvar ej = 0; ej < 3; ej++) begin : g_e_add
            wire signed [41:0] step_x = skip_sixteen ? e_dx[ej] <<< 4 :
                skip_four ? e_dx[ej] <<< 2 : e_dx[ej];
            assign e_next[ej] = (adv_x_lt ? e_cur[ej] : e_row[ej]) + (adv_x_lt ? step_x : e_dy[ej]);
        end
        for (genvar bk = 0; bk < 7; bk++) begin : g_blk_add
            if (bk == 0 || bk == 6) begin : g_test
                wire signed [39:0] step_x = skip_sixteen ? blk_dx[bk] <<< 4 :
                    skip_four ? blk_dx[bk] <<< 2 : blk_dx[bk];
                assign blk_next[bk] = (adv_x_lt ? blk_cur[bk] : blk_row[bk]) + (adv_x_lt ? step_x : blk_dy[bk]);
            end else begin : g_delayed
                wire signed [39:0] delta;
                // Texture planes 1, 2 and 3 are enabled together.
                // Plane 4 can be absent, so 5 has an independent bus.
                wire final_step = store_last && (bk == 5 ? long_plane == 5 :
                                    long_plane[0] == (bk % 2 == 1));
                wire wr = final_step ? long_plane == 3'(bk) :
                    (put_dx || put_dy || store_long) && plane_to_write == 3'(bk);
                wire [39:0] word = final_step ? long_delta << 2 :
                                   store_long ? long_delta : prep_blk_in_res;
                r3d_sdpram #(.WIDTH(40), .DEPTH(4), .RAM_STYLE("M20K, no_rw_check")) u_step (
                    .clk, .we(!rst && wr),
                    .waddr(final_step ? 2'd3 : delta_index), .wdata(word),
                    .re(advance && !rst), .raddr(pixel_step), .rdata(delta));
                assign blk_next[bk] = (across ? blk_cur[bk] : blk_row[bk]) + delta;
            end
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
            drawing <= 1'b0;
            output_valid <= 1'b0;
            alpha_pass   <= 1'b0;
            walking <= 1'b0;
            cmd_done        <= 1'b0;
            read_pending       <= 1'b0;
            fb_rd_need_rgba <= 1'b0;
            direct_addr     <= 18'd0;
            fb_clr_req      <= 1'b0;
            fb_clr_is_fb    <= 1'b0;
            bg_uniform      <= 1'b0;
            fb_clr_left   <= 9'd0;
            fb_clr_right  <= 9'd496;
            fb_clr_top    <= 9'd0;
            fb_clr_bottom <= 9'd384;
            fb_clr_rgba     <= 32'd0;
            fb_wr_req       <= 1'b0;
            fb_wr_addr      <= 18'd0;
            fb_wr_rgba_we   <= 1'b0;
            fb_wr_rgba      <= 32'd0;
            fb_wr_mark      <= 1'b0;
            fb_wr_ds_we     <= 1'b0;
            fb_wr_depth     <= 32'd0;
            fb_wr_stencil   <= 8'd0;
            step            <= 6'd0;
            ps_idx          <= 3'd0;
            prep_step       <= PREP_IDLE;
            dbg_px_tested   <= 32'd0;
            dbg_px_passed_z <= 32'd0;
            dbg_px_shaded   <= 32'd0;
            for (int i = 0; i < 4; i++) los_val[i] <= 32'd0;
            vp    <= '0;
            tri_r <= '0;
            ps_src <= 3'd0;
            for (int i = 0; i < 7; i++) begin
                blk_row[i] <= 40'sd0; blk_cur[i] <= 40'sd0;
                blk_dx[i]  <= 40'sd0; blk_dy[i]  <= 40'sd0;
                blk_exp[i] <= 10'd0;
            end
            for (int i = 0; i < 3; i++) begin
                sx_q[i] <= 32'sd0; sy_q[i] <= 32'sd0;
                e_row[i] <= '0; e_cur[i] <= '0; e_dx[i] <= '0; e_dy[i] <= '0;
            end
            min_x <= 10'd0; max_x <= 10'd0; min_y <= 10'd0; max_y <= 10'd0;
            cur_x <= 10'd0; cur_y <= 10'd0;
            clr_addr <= 18'd0; clr_end <= 18'd0; clr_is_fb <= 1'b0;
            conv_f_r <= 32'd0;
            spec_lobe_q <= 20'sd0;
            los_pri_r <= 2'd0;
            tri_need_fd <= 1'b0; tri_fog_en <= 1'b0; tri_spot_en <= 1'b0; tri_orig_a_lt1 <= 1'b0;
            sp_lobe_q <= 20'sd0; fog_a_q <= 20'sd0; sh_raw_q <= 20'sd0;
            col_r_q <= 20'sd0; col_g_q <= 20'sd0; col_b_q <= 20'sd0; col_a_q <= 20'sd0;
            diffuse_q <= 20'sd0; spot_q <= 20'sd0; spot_mask_q <= 3'd0;
        end else begin
            cmd_done <= 1'b0;
            if (drawing) begin
                if (hidden_run) dbg_px_tested <= dbg_px_tested + 32'd4;
                else if (visiting && &covered && (!visible || issue))
                    dbg_px_tested <= dbg_px_tested + 32'd1;
                if (dispatch) dbg_px_passed_z <= dbg_px_passed_z + 32'd1;
                if (z_ack) read_pending <= 1'b0;
                if (launch_depth) begin
                    read_pending <= 1'b1;
                    direct_addr <= fb_idx_w;
                    fb_rd_need_rgba <= 1'b0;
                end
                if (fb_wr_ack) begin
                    fb_wr_req <= 1'b0;
                    fb_wr_rgba_we <= 1'b0;
                    fb_wr_ds_we <= 1'b0;
                end
                if (output_valid && output_ready) begin
                    output_valid <= 1'b0;
                    if (!skip_pixel) begin
                        dbg_px_shaded <= dbg_px_shaded + 32'd1;
                        fb_wr_req     <= 1'b1;
                        fb_wr_addr    <= output_addr;
                        fb_wr_rgba_we <= 1'b1;
                        fb_wr_rgba    <= {fog_channel($signed(col_r_q[16:0]), fog_cr_q[12:0]),
                                          fog_channel($signed(col_g_q[16:0]), fog_cg_q[12:0]),
                                          fog_channel($signed(col_b_q[16:0]), fog_cb_q[12:0]),
                                          translucent ? q12_to_u8(col_a_q) : 8'd255};
                        fb_wr_mark    <= translucent;
                        fb_wr_ds_we   <= 1'b1;
                        fb_wr_depth   <= output_depth;
                        write_box     <= output_box;
                        write_first   <= output_first;
                        fb_wr_stencil <= tri_r.no_los_return ? 8'd0 : 8'h80;
                    end
                end
                if (finish_colour) begin
                    output_valid  <= alpha_pass;
                    output_addr   <= fb_idx(px_x, px_y);
                    output_parity <= px_x[0] ^ px_y[0];
                    output_depth  <= px_depth;
                    output_first  <= px_first;
                    output_box    <= {px_y[8:BOX_H], px_x[8:4]};
                end
            end
            if (!EXT_FPU || state != ST_FPU_WAIT || fpu_gnt) fpu_start <= 1'b0;
            if (vp_load) vp <= vp_in;

            // Shared signed products first determine winding, then
            // stream the three edge determinants with a two-cycle delay.
            if (prep_step == 6'd60 || prep_step <= 6'd2) begin
                sm_tl <= edge_tl;
                sm_p0 <= $signed(sm_a0) * $signed(sm_b0);
                sm_p1 <= $signed(sm_a1) * $signed(sm_b1);
            end
            if (prep_step <= 6'd2) begin
                prep_e_dx[0] <= prep_e_dx[1];
                prep_e_dx[1] <= prep_e_dx[2];
                prep_e_dx[2] <= -42'(sm_dy);
            end
            if (prep_step >= 6'd1 && prep_step <= 6'd3) begin
                prep_e_row[0] <= prep_e_row[1];
                prep_e_row[1] <= prep_e_row[2];
                prep_e_row[2] <= edge_value[53:12];
            end
            case (prep_step)
                PREP_IDLE: if (tri_valid) begin
                    logic fd0_pos, fd1_pos, fd2_pos;
                    fd0_pos  = !tri_in.v0.face_dot[31] && (tri_in.v0.face_dot[30:23] != 8'd0);
                    fd1_pos  = !tri_in.v1.face_dot[31] && (tri_in.v1.face_dot[30:23] != 8'd0);
                    fd2_pos  = !tri_in.v2.face_dot[31] && (tri_in.v2.face_dot[30:23] != 8'd0);
                    if (fd0_pos && fd1_pos && fd2_pos) begin
                        // Entire triangle is backfacing; drop immediately
                        prep_step <= PREP_SKIP;
                    end else begin
                        logic f_en, s_en;
                        f_en = (vp.fog_density[30:23] != 8'd0) || (vp.fog_start[30:23] != 8'd0);
                        s_en = (vp.spot_extent[30:23] != 8'd0) && (vp.spot_col != 3'b000);
                        prep_need_fd <= fd0_pos || fd1_pos || fd2_pos;
                        prep_need_vz <= f_en || s_en;
                        prep_conv_f_r <= tri_in.v0.sx;
                        prep_conv_eref_r <= 10'd151;
                        prep_step <= 6'd53;
                    end
                end
                PREP_READY, PREP_SKIP: if (tri_valid && tri_ready) prep_step <= PREP_IDLE;
                // Overlap orientation and bounds with conversion of the
                // six colour and light constants. Once the winding has
                // settled, use one pair of differences per clock.
                6'd59: begin
                    logic signed [31:0] dx1, dy1, dx2, dy2;
                    prep_constant <= tri_in.v0.shade == tri_in.v1.shade &&
                                     tri_in.v0.shade == tri_in.v2.shade;
                    prep_ca_q <= prep_q12_conv_res;
                    prep_conv_f_r <= vp.sun_int;
                    dx1 = sx_q[1] - sx_q[0]; dy1 = sy_q[1] - sy_q[0];
                    dx2 = sx_q[2] - sx_q[0]; dy2 = sy_q[2] - sy_q[0];
                    sm_a0 <= dx1[26:0]; sm_b0 <= dy2[26:0];
                    sm_a1 <= dx2[26:0]; sm_b1 <= dy1[26:0];
                    prep_step  <= 6'd60;
                end
                6'd60: begin
                    prep_sun_int_q <= prep_q12_conv_res;
                    prep_conv_f_r <= vp.ambient_int;
                    prep_step <= 6'd61;
                end
                6'd61: begin
                    logic signed [53:0] area_q24;
                    prep_amb_int_q <= prep_q12_conv_res;
                    prep_conv_f_r <= vp.fog_start;
                    area_q24 = sm_p0 - sm_p1;
                    if (area_q24 == 54'sd0 || (bounded && (narrow_x || narrow_y))) begin
                        prep_step <= PREP_SKIP;
                    end else begin
                        if (area_q24 < 54'sd0) begin
                            sx_q[1] <= sx_q[2]; sx_q[2] <= sx_q[1];
                            sy_q[1] <= sy_q[2]; sy_q[2] <= sy_q[1];
                        end
                        prep_step <= 6'd62;
                    end
                end
                6'd62: begin
                    logic signed [9:0] fx0, fx1, fx2, fy0, fy1, fy2;
                    logic signed [9:0] bmnx, bmxx, bmny, bmxy, vmnx, vmxx, vmny, vmxy;
                    prep_fog_start_q <= prep_q12_conv_res;
                    prep_conv_f_r <= tri_in.flat_spec_rz;
                    fx0 = floor_px(sx_q[0]); fx1 = floor_px(sx_q[1]); fx2 = floor_px(sx_q[2]);
                    fy0 = floor_px(sy_q[0]); fy1 = floor_px(sy_q[1]); fy2 = floor_px(sy_q[2]);
                    bmnx = (fx0 < fx1) ? ((fx0 < fx2) ? fx0 : fx2) : ((fx1 < fx2) ? fx1 : fx2);
                    bmxx = (fx0 > fx1) ? ((fx0 > fx2) ? fx0 : fx2) : ((fx1 > fx2) ? fx1 : fx2);
                    bmny = (fy0 < fy1) ? ((fy0 < fy2) ? fy0 : fy2) : ((fy1 < fy2) ? fy1 : fy2);
                    bmxy = (fy0 > fy1) ? ((fy0 > fy2) ? fy0 : fy2) : ((fy1 > fy2) ? fy1 : fy2);
                    vmnx = $signed(view_x0);
                    vmxx = $signed(view_x1) - 10'sd1;
                    vmny = $signed(view_y0);
                    vmxy = $signed(view_y1) - 10'sd1;
                    if (bmnx < vmnx) bmnx = vmnx;
                    if (bmxx > vmxx) bmxx = vmxx;
                    if (bmny < vmny) bmny = vmny;
                    if (bmxy > vmxy) bmxy = vmxy;
                    if (bmnx > bmxx || bmny > bmxy) begin
                        prep_step <= PREP_SKIP;
                    end else begin
                        prep_min_x <= bmnx[9:0]; prep_max_x <= bmxx[9:0];
                        prep_min_y <= bmny[9:0]; prep_max_y <= bmxy[9:0];
                        prep_step <= 6'd63;
                    end
                end
                6'd63, 6'd0, 6'd1: begin
                    logic signed [31:0] dx, dy, rx, ry;
                    if (prep_step == 6'd63) begin
                        prep_flat_spec_q <= prep_q12_conv_res;
                        prep_conv_f_r <= tri_in.smooth_shading ? a2 : a1;
                    end
                    if (prep_step == 6'd0)
                        prep_gain_q <= tri_in.lighting && tri_in.specular ? prep_q12_conv_res : 20'sd0;
                    // Rotate the coordinates through (1,2), (2,0), (0,1).
                    // The full differences define top-left and pixel steps.
                    // A clipped viewport spans at most 16383 pixels on
                    // each axis. A signed 27-bit difference retains Q12.
                    dx = sx_q[2] - sx_q[1];
                    dy = sy_q[2] - sy_q[1];
                    rx = {10'd0, prep_min_x, 12'h800} - sx_q[1];
                    ry = {10'd0, prep_min_y, 12'h800} - sy_q[1];
                    for (int e = 0; e < 3; e++) begin
                        sx_q[e] <= sx_q[(e+1)%3];
                        sy_q[e] <= sy_q[(e+1)%3];
                    end
                    edge_tl <= dy < 0 || (dy == 0 && dx > 0);
                    prep_e_dy[0] <= prep_e_dy[1];
                    prep_e_dy[1] <= prep_e_dy[2];
                    prep_e_dy[2] <= 42'(dx);
                    sm_dy <= dy;
                    sm_a0 <= dx[26:0]; sm_b0 <= ry[26:0];
                    sm_a1 <= dy[26:0]; sm_b1 <= rx[26:0];
                    prep_step <= prep_step + 6'd1;
                end
                6'd2: prep_step <= 6'd3;
                6'd3: begin
                    edge1 <= d1;
                    edge2 <= d2;
                    ps_src <= 3'd0;
                    ps_idx <= 3'd0;
                    prep_step <= 6'd31;
                end
                // Start the first plane as soon as the gradient inputs
                // are stable. Plane zero can repeat in the pipeline for
                // as long as the preceding triangle owns the walker.
                // Only advance the source when the 3-cycle cadence for
                // all following planes can continue without a pause.
                6'd31, 6'd32, 6'd34, 6'd35: prep_step <= prep_step + 6'd1;
                6'd33: if (state == ST_IDLE || (drawing && !walking)) begin
                    ps_src <= next_plane(ps_src);
                    prep_step <= 6'd34;
                end
                6'd36, 6'd39: begin
                    if (prep_step == 6'd39) begin
                        blk_dy[ps_idx] <= prep_blk_in_res;
                        ps_idx <= next_plane(ps_idx);
                    end
                    if (prep_step == 6'd39 && next_plane(ps_idx) == 3'd7) begin
                        prep_step <= PREP_READY;
                    end else begin
                        ps_src <= next_plane(ps_src);
                        prep_conv_eref_r <= plane_exp;
                        prep_conv_f_r <= result[0];
                        prep_step <= 6'd37;
                    end
                end
                6'd37: begin
                    blk_exp[ps_idx] <= prep_conv_eref_r;
                    blk_row[ps_idx] <= prep_blk_in_res;
                    blk_cur[ps_idx] <= prep_blk_in_res;
                    prep_conv_f_r <= result[1];
                    prep_step <= 6'd38;
                end
                6'd38: begin
                    blk_dx[ps_idx] <= prep_blk_in_res;
                    prep_conv_f_r <= result[2];
                    prep_step <= 6'd39;
                end
                6'd53: begin sx_q[0] <= coord_q12; prep_conv_f_r <= tri_in.v0.sy; prep_step <= 6'd54; end
                6'd54: begin sy_q[0] <= coord_q12; prep_conv_f_r <= tri_in.v1.sx; prep_step <= 6'd55; end
                6'd55: begin sx_q[1] <= coord_q12; prep_conv_f_r <= tri_in.v1.sy; prep_step <= 6'd56; end
                6'd56: begin sy_q[1] <= coord_q12; prep_conv_f_r <= tri_in.v2.sx; prep_step <= 6'd57; end
                6'd57: begin sx_q[2] <= coord_q12; prep_conv_f_r <= tri_in.v2.sy; prep_step <= 6'd58; end
                6'd58: begin
                    sy_q[2]     <= coord_q12;
                    prep_conv_f_r    <= tri_in.col_a;
                    prep_conv_eref_r <= 10'd151;
                    prep_step        <= 6'd59;
                end
                default: prep_step <= PREP_IDLE;
            endcase

            unique case (state)
                ST_IDLE: begin
                    read_pending     <= 1'b0;
                    fb_wr_req     <= 1'b0;
                    fb_wr_rgba_we <= 1'b0;
                    fb_wr_ds_we   <= 1'b0;
                    if (cmd_clear_ds || cmd_clear_fb) begin
                        if (cmd_clear_fb) begin
                            fb_clr_rgba <= {32{cmd_clear_white}};
                            for (int i = 0; i < 4; i++) los_val[i] <= 32'd0;
                        end
                        if (FAST_CLEAR) begin
                            if (cmd_clear_fb) begin
                                bg_uniform <= 1'b1;
                                fb_clr_left   <= 9'd0;
                                fb_clr_right  <= 9'd496;
                                fb_clr_top    <= 9'd0;
                                fb_clr_bottom <= 9'd384;
                            end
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
                        cur_x <= view_x0;
                        cur_y <= view_y0;
                        max_x <= view_x1 - 10'd1;
                        max_y <= view_y1 - 10'd1;
                        min_x <= view_x0;
                        step  <= 6'd0;
                        if (view_x0 >= view_x1 || view_y0 >= view_y1)
                            cmd_done <= 1'b1;
                        else
                            state <= ST_FOG_CALC;
                    end else if (cmd_los) begin
                        los_pri_r <= cmd_los_pri;
                        if (cmd_los_x != 16'd0 || cmd_los_y != 16'd0) begin
                            call_fb_rd(fb_idx_w, ST_LOS_RD, 1'b0);
                        end else begin
                            cmd_done <= 1'b1;
                        end
                    end else if (tri_valid && prep_step == PREP_READY) begin
                        bg_uniform     <= 1'b0;
                        tri_r          <= tri_in;
                        constant_shade <= prep_constant;
                        shade_value    <= shade_q12(tri_in.v0.shade);
                        tri_need_fd    <= prep_need_fd;
                        walk_layers    <= prep_layers;
                        tri_fog_en     <= (vp.fog_density[30:23] != 8'd0) || (vp.fog_start[30:23] != 8'd0);
                        tri_spot_en    <= (vp.spot_extent[30:23] != 8'd0) && (vp.spot_col != 3'b000);
                        tri_orig_a_lt1 <= (tri_in.orig_col_a < 8'd255);
                        tri_red        <= u8q_res0[12:0];
                        tri_green      <= u8q_res1[12:0];
                        tri_blue       <= u8q_res2[12:0];
                        fog_amb_r      <= d255_res0;
                        fog_amb_g      <= d255_res1;
                        fog_amb_b      <= d255_res2;
                        fog_int_q      <= $signed({7'd0, tri_in.fog_mod, 8'd0});
                        spec_gain_q    <= prep_gain_q;
                        z_bias_f    <= tri_in.layered ? R3D_LAYER_DEPTH_BIAS : F32_ONE;
                        tri_ca_q   <= prep_ca_q;
                        sun_int_q  <= prep_sun_int_q;
                        amb_int_q  <= prep_amb_int_q;
                        fog_start_q <= prep_fog_start_q;
                        flat_spec_q <= prep_flat_spec_q;
                        if (!preview) begin
                            min_x <= prep_min_x; min_y <= prep_min_y;
                            max_x <= prep_max_x; max_y <= prep_max_y;
                            cur_x <= prep_min_x; cur_y <= prep_min_y;
                            for (int j = 0; j < 3; ++j) begin
                                e_row[j] <= prep_e_row[j]; e_cur[j] <= prep_e_row[j];
                                e_dx[j] <= prep_e_dx[j]; e_dy[j] <= prep_e_dy[j];
                            end
                        end
                        state <= ST_TRI_SETUP;
                    end
                end

                ST_FPU_WAIT: begin
                    if (fpu_fin) state <= fpu_ret;
                end

                ST_FB_RD_WAIT: begin
                    if (fb_rd_ack) begin
                        read_pending <= 1'b0;
                        state     <= rd_ret;
                    end
                end

                ST_FB_WR_WAIT: begin
                    if (fb_wr_ack) begin
                        fb_wr_req     <= 1'b0;
                        fb_wr_rgba_we <= 1'b0;
                        fb_wr_ds_we   <= 1'b0;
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
                        fb_wr_rgba    <= fb_clr_rgba;
                        fb_wr_mark    <= 1'b0;
                        clr_addr      <= clr_addr + 18'd1;
                        wr_ret        <= ST_CLEAR_LOOP;
                        state         <= ST_FB_WR_WAIT;
                    end
                end

                // =============================================================
                // Triangle setup: Q12.8 edges + Block-FP Q4.44 plane steppers
                // =============================================================
                ST_TRI_SETUP: begin
                    fog_cr_q <= u8q_res0;
                    fog_cg_q <= u8q_res1;
                    fog_cb_q <= u8q_res2;
                    walking <= !preview_done;
                    drawing <= 1'b1;
                    state <= ST_TRI_PX;
                end

                // =============================================================
                ST_TRI_PX: begin
                    if (!walking && consumed == active_end && !head_valid &&
                                 !sample_pending && sent == shaded && !output_valid && !fb_wr_req) begin
                        drawing <= 1'b0;
                        state <= ST_IDLE;
                    end
                end

                // Apply the original FP32 depth attenuation to the exact ellipse weight.
                ST_PX_SPOT: begin
                    case (step)
                        6'd2: begin
                            step <= 6'd3; call_fpu(FP32_CMP, {~px_vz_f[31], px_vz_f[30:0]}, vp.spot_start, ST_PX_SPOT);
                        end
                        6'd3: begin
                            // The density product arrived while the FP32 comparison
                            // ran. Save fog before the spotlight reuses conv_f_r.
                            if (tri_fog_en) fog_a_q <= mq3_res;
                            if (vp.spot_extent[30:23] == 8'd0 || fpu_cmp[0]) begin
                                sp_lobe_q <= 20'sd0;
                                state     <= ST_PX_COMB1;
                            end else begin
                                step <= 6'd4; call_fpu(FP32_ADD, vp.spot_start, {1'b0, vp.spot_extent[30:0]}, ST_PX_SPOT);
                            end
                        end
                        6'd4: begin step <= 6'd5; call_fpu(FP32_ADD, fpu_res, px_vz_f, ST_PX_SPOT); end
                        6'd5: begin
                            reg_a <= fpu_res[31] ? fpu_res : F32_ZERO;
                            step <= 6'd6; call_fpu(FP32_ADD, F32_ONE, {1'b0, vp.spot_extent[30:0]}, ST_PX_SPOT);
                        end
                        6'd6: begin step <= 6'd7; call_fpu(FP32_RCP, fpu_res, 32'd0, ST_PX_SPOT); end
                        6'd7: begin step <= 6'd8; call_fpu(FP32_MUL, reg_a, fpu_res, ST_PX_SPOT); end
                        6'd8: begin step <= 6'd9; call_fpu(FP32_SUB, fpu_res, F32_ONE, ST_PX_SPOT); end
                        6'd9: begin step <= 6'd10; call_fpu(FP32_MUL, fpu_res, fpu_res, ST_PX_SPOT); end
                        6'd10: begin step <= 6'd11; call_fpu(FP32_RCP, fpu_res, 32'd0, ST_PX_SPOT); end
                        6'd11: begin step <= 6'd12; call_fpu(FP32_MUL, fpu_res, fraction64(spot_weight), ST_PX_SPOT); end
                        6'd12: begin
                            conv_f_r    <= fpu_res;
                            step        <= 6'd13;
                        end
                        default: begin
                            sp_lobe_q <= q12_conv_res;
                            state     <= ST_PX_COMB1;
                        end
                    endcase
                end

                // =============================================================
                // Q7.12 combiner, lighting and optional fog
                // =============================================================
                ST_PX_COMB1: if (output_ready) begin
                    logic signed [19:0] cr, cg, cb, ca, base_l;
                    if (tri_r.textured) begin
                        cr = mq0_res;
                        cg = mq1_res;
                        cb = mq2_res;
                        ca = mq3_res;
                        alpha_pass <= mq3_product >= 40'sd524288;
                    end else begin
                        cr = tri_cr_q;
                        cg = tri_cg_q;
                        cb = tri_cb_q;
                        ca = tri_ca_q;
                        alpha_pass <= tri_ca_q >= 20'sd128;
                    end
                    col_r_q <= cr; col_g_q <= cg; col_b_q <= cb; col_a_q <= ca;
                    base_l = mq4_res + amb_int_q;
                    if (!tri_r.lighting || !tri_r.specular) spec_lobe_q <= 0;
                    else if (tri_r.smooth_shading) spec_lobe_q <= $signed({7'd0, smooth_lobe});
                    else spec_lobe_q <= flat_spec_q;
                    diffuse_q <= light_level(base_l, 1'b0);
                    spot_q <= light_level(base_l, 1'b1);
                    spot_mask_q <= vp.spot_col;
                    state <= ST_PX_COMB2;
                end

                ST_PX_COMB2: begin
                    output_fog <= !tri_fog_en ? 13'd0 :
                                  sample_spot ? fog_a_q[12:0] : mq3_res[12:0];
                    if (!alpha_pass) begin
                        state <= ST_TRI_PX;
                    end else begin
                        // An unlit pixel has zero specular, so the same
                        // products and caps also implement the unlit copy.
                        col_r_q <= cap_q12(mq0_res + mq4_res);
                        col_g_q <= cap_q12(mq1_res + mq4_res);
                        col_b_q <= cap_q12(mq2_res + mq4_res);
                        if (tri_r.lighting && tri_orig_a_lt1 && !mq4_res[19] && (mq4_res > col_a_q))
                            col_a_q <= mq4_res;
                        state <= ST_TRI_PX;
                    end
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
                    fog_uniform <= FAST_CLEAR && bg_uniform &&
                                   cur_x >= {1'b0, fb_clr_left} && max_x < {1'b0, fb_clr_right} &&
                                   cur_y >= {1'b0, fb_clr_top} && max_y < {1'b0, fb_clr_bottom};
                    step      <= 6'd0;
                    state     <= ST_FOG_LOOP;
                end

                ST_FOG_LOOP: begin
                    if (fog_uniform) begin
                        fb_clr_left   <= cur_x[8:0];
                        fb_clr_right  <= max_x[8:0] + 9'd1;
                        fb_clr_top    <= cur_y[8:0];
                        fb_clr_bottom <= max_y[8:0] + 9'd1;
                        fb_clr_rgba  <= {d255_res0, d255_res1, d255_res2, d255_res3};
                        fb_clr_req   <= 1'b1;
                        fb_clr_is_fb <= 1'b1;
                        state        <= ST_CLEAR_BULK;
                    end else if (step == 6'd0) begin
                        call_fb_rd(fb_idx_w, ST_FOG_LOOP, 1'b1);
                        step <= 6'd1;
                    end else if (step == 6'd1) begin
                        fb_wr_req     <= 1'b1;
                        fb_wr_addr    <= fb_idx_w;
                        fb_wr_rgba_we <= 1'b1;
                        fb_wr_rgba    <= {d255_res0, d255_res1, d255_res2, d255_res3};
                        fb_wr_mark    <= 1'b0;
                        fb_wr_ds_we   <= 1'b0;
                        step          <= 6'd2;
                        wr_ret        <= ST_FOG_LOOP;
                        state         <= ST_FB_WR_WAIT;
                    end else begin
                        step <= 6'd0;
                        if (cur_x < max_x) cur_x <= cur_x + 10'd1;
                        else if (cur_y < max_y) begin cur_x <= min_x; cur_y <= cur_y + 10'd1; end
                        else begin
                            bg_uniform <= 1'b0;
                            cmd_done <= 1'b1;
                            state <= ST_IDLE;
                        end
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

                default: state <= ST_IDLE;
            endcase

            if (sampled) conv_f_r <= density;
            if (take_sample) begin
                if (!tri_r.textured || !discard) begin
                    px_x <= sample_meta.x;
                    px_y <= sample_meta.y;
                    px_depth <= sample_meta.depth;
                    px_first <= sample_meta.from_zero;
                    px_vz_f <= sample_meta.vz;
                    {tex_colour, tex_alpha} <= colour;
                    sh_raw_q <= {{6{sample_meta.shade[13]}}, sample_meta.shade};
                    sp_lobe_q <= 0;
                    fog_a_q <= 0;
                    sample_spot <= tri_r.lighting && use_spot;
                    spot_weight <= inside_spot ? 7'd64 - radius_sq[6:0] : 7'd0;
                    if (tri_r.lighting && use_spot) begin
                        step <= 6'd2;
                        state <= ST_PX_SPOT;
                    end else state <= ST_PX_COMB1;
                end
            end

            // The previous triangle has finished perspective conversion
            // by PREP_READY. Keep its lighting and texture state until
            // the last pixel has been written.
            if (start_preview) begin
                z_bias_f <= tri_in.layered ? R3D_LAYER_DEPTH_BIAS : F32_ONE;
                tri_need_fd <= prep_need_fd;
                walk_layers <= prep_layers;
                min_x <= prep_min_x; min_y <= prep_min_y;
                max_x <= prep_max_x; max_y <= prep_max_y;
                cur_x <= prep_min_x; cur_y <= prep_min_y;
                for (int j = 0; j < 3; ++j) begin
                    e_row[j] <= prep_e_row[j]; e_cur[j] <= prep_e_row[j];
                    e_dx[j] <= prep_e_dx[j]; e_dy[j] <= prep_e_dy[j];
                end
            end
            if (step_plane) begin
                for (int bk = 1; bk <= 5; bk++) begin
                    if (!across || new_start) blk_row[bk] <= blk_next[bk];
                    blk_cur[bk] <= blk_next[bk];
                end
            end
            if (advance) begin
                if (adv_x_lt) begin
                    cur_x <= forward_x[9:0];
                    if (save_start) begin
                        min_x <= forward_x[9:0];
                        for (int ej = 0; ej < 3; ej++) e_row[ej] <= e_next[ej];
                        for (int bk = 0; bk < 7; bk++)
                            if (bk == 0 || bk == 6) blk_row[bk] <= blk_next[bk];
                    end
                    for (int ej = 0; ej < 3; ej++) e_cur[ej]   <= e_next[ej];
                    for (int bk = 0; bk < 7; bk++)
                        if (bk == 0 || bk == 6) blk_cur[bk] <= blk_next[bk];
                end else if (adv_y_lt) begin
                    cur_x <= min_x;
                    cur_y <= cur_y + 10'd1;
                    for (int ej = 0; ej < 3; ej++) begin
                        e_row[ej] <= e_next[ej];
                        e_cur[ej] <= e_next[ej];
                    end
                    for (int bk = 0; bk < 7; bk++) begin
                        if (bk == 0 || bk == 6) begin
                            blk_row[bk] <= blk_next[bk];
                            blk_cur[bk] <= blk_next[bk];
                        end
                    end
                end else begin
                    walking <= 1'b0;
                end
            end
        end
    end

endmodule

// Resolve checkerboard transparency on the scan stream. Feed consecutive
// rows top to bottom, including a dummy column at x=496 and a dummy row
// at y=384. Bubbles are allowed at every pixel. The first row fills the
// window. Each subsequent row produces the previous row's 496 pixels.
module r3d_resolve (
    input  logic clk, rst,
    input  logic valid,
    input  logic [8:0] x_in, y_in,
    input  logic [32:0] pixel,
    output logic out_valid,
    output logic [31:0] rgba
);
    function automatic logic [7:0] div255_16(input logic [16:0] x);
        logic [17:0] t;
        t = {1'b0, x} + 18'd128;
        t = t + {8'd0, t[17:8]};
        div255_16 = (t[17:8] > 10'd255) ? 8'd255 : t[15:8];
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

    // Write one clock behind read to retain the row from two lines ago.
    // Neither memory needs a reset or same-address forwarding.
    logic v;
    logic [8:0] x_q, y_q;
    logic [32:0] p, rows [0:1];
    for (genvar i = 0; i < 2; ++i) begin : gen_rows
        r3d_sdpram #(.WIDTH(33), .DEPTH(512)) u_line (
            .clk, .we(v && y_q[0] == 1'(i)), .waddr(x_q), .wdata(p),
            .re(valid), .raddr(x_in), .rdata(rows[i])
        );
    end
    wire [32:0] right = rows[~y_q[0]];
    logic [32:0] left, center, above, below;
    always_ff @(posedge clk) begin
        v <= !rst && valid;
        if (valid) begin
            x_q <= x_in;
            y_q <= y_in;
            p   <= pixel;
        end
        if (v) begin
            left   <= center;
            center <= right;
            above  <= rows[y_q[0]];
            below  <= p;
        end
    end

    // A marked center with no translucent neighbours composites over
    // the opaque average. Otherwise only marked neighbours contribute.
    typedef enum logic [1:0] {COPY, MIX, OVER} mode_t;
    logic [32:0] nb [0:3];
    logic [3:0] inside_nb, marked, use_nb;
    logic [2:0] nmarked;
    function automatic logic [2:0] count4(input logic [3:0] m);
        count4 = {2'd0, m[0]} + {2'd0, m[1]} + {2'd0, m[2]} + {2'd0, m[3]};
    endfunction
    always_comb begin
        nb[0] = left; nb[1] = right; nb[2] = above; nb[3] = below;
        inside_nb = {y_q != 9'd384, y_q != 9'd1, x_q != 9'd496, x_q != 9'd1};
        marked = inside_nb & {below[32], above[32], right[32], left[32]};
        nmarked = count4(marked);
        use_nb = center[32] && nmarked == 3'd0 ? inside_nb : marked;
    end

    logic [9:0] sum [0:3];
    logic [2:0] count;
    logic [31:0] cp, avg;
    logic center_first;
    mode_t mode, combine;
    logic divide255, divide255_q;
    logic [3:0] pipe_v;
    always_ff @(posedge clk) begin
        pipe_v <= rst ? 4'd0 : {pipe_v[2:0], v && x_q != 9'd0 && y_q != 9'd0};
        out_valid <= !rst && pipe_v[3];
        for (int c = 0; c < 4; ++c) begin
            logic [9:0] accum;
            accum = 10'd0;
            for (int i = 0; i < 4; ++i)
                if (use_nb[i]) accum = accum + {2'd0, nb[i][c*8+:8]};
            sum[c] <= accum;
        end
        count <= count4(use_nb);
        cp <= center[31:0];
        if (!center[32] && nmarked < 3'd2) mode <= COPY;
        else if (center[32] && nmarked != 3'd0) mode <= MIX;
        else mode <= OVER;
        // The stored row runs bottom-up. At (x,y) the center is
        // (x-1,384-y), so layer zero has opposite input parities.
        center_first <= center[32] && (nmarked == 3'd0 || (x_q[0] ^ y_q[0]));
    end
    // Express the old one-, two- and four-way shifts and the
    // rounded 171/512 three-way average with a shared scale.
    logic [9:0] scale;
    always_comb begin
        case (count)
            3'd1: scale = 10'd512;
            3'd2: scale = 10'd256;
            3'd3: scale = 10'd171;
            3'd4: scale = 10'd128;
            default: scale = 10'd0;
        endcase
    end
    for (genvar c = 0; c < 4; ++c) begin : gen_avg
        wire [18:0] product = sum[c] * scale;
        wire [18:0] rounded = product + (count == 3'd3 ? 19'd256 : 19'd0);
        assign avg[c*8+:8] = rounded[16:9];
    end

    logic [31:0] front, back;
    logic [23:0] rgb0, rgb1;
    logic [7:0] wt0, wt1, alpha, alpha_q;
    logic [15:0] num [0:2];
    logic [16:0] inv;
    always_ff @(posedge clk) begin
        front   <= (mode == COPY || center_first) ? cp : avg;
        back    <= center_first ? avg : cp;
        combine <= mode;

        rgb0     <= front[31:8];
        rgb1     <= back[31:8];
        // Copy is the same weighted sum as mix, with all weight
        // on the centre. Preserve its original alpha, including zero.
        divide255 <= combine != OVER;
        if (combine == COPY) begin
            wt0   <= 8'd255;
            wt1   <= 8'd0;
            alpha <= front[7:0];
        end else if (combine == MIX) begin
            logic [8:0] w;
            w = {1'b0, back[7:0]} + (9'd255 - {1'b0, front[7:0]});
            wt0   <= 8'd255 - w[8:1];
            wt1   <= w[8:1];
            alpha <= 8'd255;
        end else begin
            logic [7:0] bg;
            bg = div255_16(17'(back[7:0]) * 17'(8'd255 - front[7:0]));
            wt0   <= front[7:0];
            wt1   <= bg;
            alpha <= front[7:0] + bg;
        end

        for (int c = 0; c < 3; ++c)
            num[c] <= 16'(rgb0[c*8+:8]) * 16'(wt0) + 16'(rgb1[c*8+:8]) * 16'(wt1);
        inv         <= rcp_u8_q16(divide255 ? 8'd255 : alpha);
        alpha_q     <= alpha;
        divide255_q <= divide255;

        // MIX and COPY have weights summing to 255. Over their
        // full range 0..65025, (257*n + 32896) >> 16 rounds n/255
        // exactly. OVER retains the rounded Q16 reciprocal of alpha.
        // Its numerator is at most 255*alpha. With zero alpha the
        // reciprocal is zero. Even rounding the reciprocal upwards
        // by half a unit cannot make the final channel reach 256.
        rgba[7:0] <= alpha_q;
        for (int c = 0; c < 3; ++c) begin
            logic [23:0] prod;
            prod = 24'(num[c]) * 24'(inv) + (divide255_q ? 24'd32896 : 24'd32768);
            rgba[8+c*8+:8] <= prod[23:16];
        end
    end
endmodule

// Two clocks, one 40-bit signed fixed-point input each clock. Each 20-bit
// half is an exact FP32 value after subtracting the exponent bias term.
// The upper half uses a flipped sign bit and an extra 2^39 in its bias.
// Only the final addition can round. Changing its exponent rescales the
// sum from integers to the block exponent (36 fractional bits).
module r3d_blk_to_f32 (
    input  logic clk,
    input  logic signed [39:0] b,
    input  logic [9:0] e_max,
    output logic [31:0] q
);
    logic [31:0] hi, lo, total;
    logic [9:0] e1, e2;
    r3d_fp32_lane upper (.clk, .a({1'b0,8'd170,3'b000,~b[39],b[38:20]}),
                        .b({1'b1,8'd170,3'b000,1'b1,19'd0}), .q(hi));
    r3d_fp32_lane lower (.clk, .a({1'b0,8'd150,3'b000,b[19:0]}),
                        .b({1'b1,8'd150,23'd0}), .q(lo));
    r3d_fp32_lane combine (.clk, .a(hi), .b(lo), .q(total));
    always_ff @(posedge clk) begin
        e1 <= e_max;
        e2 <= e1;
    end
    always_comb begin
        logic signed [11:0] e;
        e = $signed({4'b0, total[30:23]}) + $signed({2'd0, e2}) - 12'sd163;
        if (total[30:23] == 0) q = 32'd0;
        else if (e <= 0) q = {total[31], 31'd0};
        else if (e >= 255) q = {total[31], 8'hff, 23'd0};
        else q = {total[31], e[7:0], total[22:0]};
    end
endmodule

// Positive Q12 sunlight raised to 8, 16, 32 or 64. Each square has
// its own rounding step. All four powers are monotone. For inputs
// 0..1023 all four are zero, at 2047 the maxima are (16,0,0,0),
// and at 3071 they are (409,41,0,0). Pack only the nonzero fields
// for each input band in one 1024 x 68 ROM. Handle unity separately.
module r3d_specular_lobe (
    input  logic clk, enable,
    input  logic signed [13:0] shade,
    input  logic [1:0] shininess,
    output logic [12:0] lobe
);
    function automatic integer unsigned rounded_power(
        input integer unsigned x, input int squares
    );
        integer unsigned y;
        y = x;
        for (int k = 0; k < squares; ++k)
            y = (y*y + 2048) >> 12;
        return y;
    endfunction

    typedef struct packed {
        logic [4:0]  low8;
        logic [8:0]  mid8;
        logic [5:0]  mid16;
        logic [11:0] high8, high16, high32, high64;
    } powers_t;
    (* romstyle = "M20K" *) powers_t powers [0:1023];
    initial begin
        for (int i = 0; i < 1024; ++i) begin
            powers[i] = {5'(rounded_power(i+1024, 3)),
                         9'(rounded_power(i+2048, 3)), 6'(rounded_power(i+2048, 4)),
                         12'(rounded_power(i+3072, 3)), 12'(rounded_power(i+3072, 4)),
                         12'(rounded_power(i+3072, 5)), 12'(rounded_power(i+3072, 6))};
        end
    end

    powers_t q;
    logic [3:0] band;
    logic [1:0] exponent;
    always_ff @(posedge clk) begin
        if (enable) begin
            q <= powers[shade[9:0]];
            band <= shade[13:10];
            exponent <= shininess;
        end
    end
    always_comb begin
        case (band)
            4'd1: lobe = exponent == 0 ? {8'd0, q.low8} : 13'd0;
            4'd2: lobe = exponent == 0 ? {4'd0, q.mid8} :
                         exponent == 1 ? {7'd0, q.mid16} : 13'd0;
            4'd3: begin
                case (exponent)
                    2'd0: lobe = {1'b0, q.high8};
                    2'd1: lobe = {1'b0, q.high16};
                    2'd2: lobe = {1'b0, q.high32};
                    default: lobe = {1'b0, q.high64};
                endcase
            end
            4'd4, 4'd5, 4'd6, 4'd7: lobe = 13'd4096;
            default: lobe = 13'd0;
        endcase
    end
endmodule
