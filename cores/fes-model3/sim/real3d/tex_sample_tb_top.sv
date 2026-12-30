// SPDX-License-Identifier: GPL-3.0-or-later
// Simulation wrapper binding r3d_tex_sample to r3d_tex_cache.

module tex_sample_tb_top (
    input  logic         clk,
    input  logic         rst,
    input  logic         flush,

    input  logic         req_valid,
    output logic         busy,
    input  logic         tex_page,
    input  logic [10:0]  tex_x,
    input  logic [9:0]   tex_y,
    input  logic [2:0]   tex_w_code,
    input  logic [2:0]   tex_h_code,
    input  logic [3:0]   tex_fmt,
    input  logic [1:0]   wrap_u,
    input  logic [1:0]   wrap_v,
    input  logic         alpha_test,
    input  logic         trans_edge,
    input  logic         texture_alpha,
    input  logic         inverted,
    input  logic         micro_tex,
    input  logic [2:0]   micro_id,
    input  logic [1:0]   micro_min_lod,
    input  logic [31:0]  u_f32,
    input  logic [31:0]  v_f32,
    input  logic [31:0]  inv_w_f32,
    input  logic [31:0]  lod_base_f32,

    output logic         mem_req,
    output logic [13:0]  mem_addr,
    output logic [14:0]  mem_next,
    input  logic         mem_ack,
    input  logic [3:0]   mem_row,
    input  logic [255:0] mem_rdata,

    output logic         resp_valid,
    output logic [7:0]   out_r,
    output logic [7:0]   out_g,
    output logic [7:0]   out_b,
    output logic [7:0]   out_a,
    output logic         out_discard,

    output logic signed [31:0] dbg_log_q12,
    output logic [31:0]  dbg_hits,
    output logic [31:0]  dbg_misses
);

    logic        tc_req_valid, tc_req_page, tc_resp_valid, tc_busy;
    logic [10:0] tc_req_x;
    logic [9:0]  tc_req_y;
    logic [15:0] tc_resp_texel, tc_resp_texel1, tc_resp_texel2, tc_resp_texel3;

    r3d_tex_sample u_samp (
        .clk           (clk),
        .rst           (rst),
        .req_valid     (req_valid),
        .busy          (busy),
        .tex_page      (tex_page),
        .tex_x         (tex_x),
        .tex_y         (tex_y),
        .tex_w_code    (tex_w_code),
        .tex_h_code    (tex_h_code),
        .tex_fmt       (tex_fmt),
        .wrap_u        (wrap_u),
        .wrap_v        (wrap_v),
        .alpha_test    (alpha_test),
        .trans_edge    (trans_edge),
        .texture_alpha (texture_alpha),
        .inverted      (inverted),
        .micro_tex     (micro_tex),
        .micro_id      (micro_id),
        .micro_min_lod (micro_min_lod),
        .u_f32         (u_f32),
        .v_f32         (v_f32),
        .inv_w_f32     (inv_w_f32),
        .lod_base_f32  (lod_base_f32),
        .tc_req_valid  (tc_req_valid),
        .tc_req_page   (tc_req_page),
        .tc_req_x      (tc_req_x),
        .tc_req_y      (tc_req_y),
        .tc_busy       (tc_busy),
        .tc_resp_valid (tc_resp_valid),
        .tc_resp_texel (tc_resp_texel),
        .tc_resp_texel1(tc_resp_texel1),
        .tc_resp_texel2(tc_resp_texel2),
        .tc_resp_texel3(tc_resp_texel3),
        .resp_valid    (resp_valid),
        .out_r         (out_r),
        .out_g         (out_g),
        .out_b         (out_b),
        .out_a         (out_a),
        .out_discard   (out_discard)
    );

    r3d_tex_cache u_cache (
        .clk        (clk),
        .rst        (rst),
        .flush      (flush),
        .req_valid  (tc_req_valid),
        .req_page   (tc_req_page),
        .req_x      (tc_req_x),
        .req_y      (tc_req_y),
        .resp_valid (tc_resp_valid),
        .resp_texel (tc_resp_texel),
        .resp_texel1(tc_resp_texel1),
        .resp_texel2(tc_resp_texel2),
        .resp_texel3(tc_resp_texel3),
        .busy       (tc_busy),
        .mem_req    (mem_req),
        .mem_addr   (mem_addr),
        .mem_next   (mem_next),
        .mem_ack    (mem_ack),
        .mem_row    (mem_row),
        .mem_rdata  (mem_rdata),
        .dbg_hits   (dbg_hits),
        .dbg_misses (dbg_misses)
    );

    // With no pending pair, the shared log input is inv_w_f32.
    assign dbg_log_q12 = 32'($signed(u_samp.log2_res));
endmodule
