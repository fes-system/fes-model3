// SPDX-License-Identifier: GPL-3.0-or-later
// Top-level Sega Model 3 Step 1.0 Real3D renderer core.
// Integrates:
//   - r3d_tex_upload (VROM -> 8 MiB tex_ram de-swizzler)
//   - r3d_geom       (viewport walk, culling, matrix/trav stacks, T&L, clipper)
//   - r3d_tex_cache  (64 KiB M20K texture cache with 16x16 tile refills)
//   - r3d_tex_sample (12 formats, bilinear/trilinear/micro, dilate/contour)
//   - r3d_raster     (immediate-mode reverse-Z raster, lighting, fog, LOS)
//   - r3d_resolve    (streaming 4-neighbour checkerboard resolve during scanout)

module r3d_top
    import r3d_pkg::*;
#(
    parameter bit FAST_CLEAR = 1'b0
) (
    input  logic         clk,
    input  logic         rst,
    input  logic         step15,
    input  logic         step20 = 1'b0,

    // Texture upload command port
    input  logic         txup_start,
    input  logic [23:0]  txup_vrom_addr,
    input  logic         txup_direct_en,
    input  logic [31:0]  txup_direct_hdr,
    output logic         txup_busy,
    output logic         txup_done,

    // Frame render command port
    input  logic         frame_start,
    input  logic         block_culling,
    input  logic         sun_clamp,
    output logic         frame_busy,
    output logic         frame_done,
    output logic [31:0]  los_val [0:3],

    // 32-bit read-only geometry port (0=cull_lo, 1=cull_hi, 2=poly_ram, 3=vrom)
    output logic         geom_mem_req,
    output logic [1:0]   geom_mem_region,
    output logic [22:0]  geom_mem_addr,
    input  logic         geom_mem_ack,
    input  logic [31:0]  geom_mem_rdata,

    // VROM read port for texture uploader
    output logic         txup_vrom_req,
    output logic [23:0]  txup_vrom_addr_o,
    input  logic         txup_vrom_ack,
    input  logic [31:0]  txup_vrom_rdata,

    // tex_ram byte-enabled write port (from texture uploader)
    output logic         tex_req,
    output logic [21:0]  tex_addr,
    output logic [15:0]  tex_wdata,
    output logic [1:0]   tex_be,
    input  logic         tex_ack,

    // Overflow for the on-chip triangle FIFO
    output logic         tri_wr_req,
    output logic [14:0]  tri_wr_addr,
    output logic [255:0] tri_wr_data,
    input  logic         tri_wr_grant,
    input  logic [5:0]   tri_wr_pending,
    output logic         tri_rd_req,
    output logic [12:0]  tri_rd_addr,
    output logic         tri_rd_four,
    input  logic         tri_rd_valid,
    input  logic [255:0] tri_rd_data,
    input  logic         tri_rd_last,

    // tex_ram 16x16 tile refill port (for texture cache)
    output logic         tc_mem_req,
    output logic [13:0]  tc_mem_addr,
    output logic [14:0]  tc_mem_next,
    input  logic         tc_mem_ack,
    input  logic [3:0]   tc_mem_row,
    input  logic [255:0] tc_mem_rdata,

    // Framebuffer read/write ports (496x384 = 190,464 pixels)
    output logic         fb_rd_req,
    output logic         fb_rd_need_rgba,
    output logic [17:0]  fb_rd_addr,
    input  logic         fb_rd_ack,
    input  logic [31:0]  fb_rd_rgba,
    input  logic [31:0]  fb_rd_depth,
    input  logic [7:0]   fb_rd_stencil,

    output logic         fb_clr_req,
    output logic         fb_clr_is_fb,
    output logic [8:0]   fb_clr_left,
    output logic [8:0]   fb_clr_right,
    output logic [8:0]   fb_clr_top,
    output logic [8:0]   fb_clr_bottom,
    output logic [31:0]  fb_clr_rgba,
    input  logic         fb_clr_ack,

    output logic         fb_wr_req,
    output logic [17:0]  fb_wr_addr,
    output logic         fb_wr_rgba_we,
    output logic [31:0]  fb_wr_rgba,
    output logic         fb_wr_mark,
    output logic         fb_wr_ds_we,
    output logic [31:0]  fb_wr_depth,
    output logic [7:0]   fb_wr_stencil,
    input  logic         fb_wr_ack,

    // Scan the stable front slot independently of the rendering engine.
    input  logic         scan_valid,
    input  logic [8:0]   scan_x, scan_y,
    input  logic [32:0]  scan_pixel,
    output logic         scan_out_valid,
    output logic [31:0]  scan_rgba,

    // Telemetry
    output logic [31:0]  dbg_nodes_visited,
    output logic [31:0]  dbg_nodes_culled,
    output logic [31:0]  dbg_tris_out,
    output logic [27:0]  phase_events,
    output logic [31:0]  dbg_px_tested,
    output logic [31:0]  dbg_px_passed_z,
    output logic [31:0]  dbg_px_shaded,
    output logic [31:0]  dbg_tc_hits,
    output logic [31:0]  dbg_tc_misses
);

    // -------------------------------------------------------------------------
    // Scanout and texture upload
    // -------------------------------------------------------------------------
    r3d_resolve u_resolve (
        .clk, .rst, .valid(scan_valid), .x_in(scan_x), .y_in(scan_y), .pixel(scan_pixel),
        .out_valid(scan_out_valid), .rgba(scan_rgba)
    );

    r3d_tex_upload u_txup (
        .clk            (clk),
        .rst            (rst),
        .start          (txup_start),
        .vrom_word_addr (txup_vrom_addr),
        .direct_en      (txup_direct_en),
        .direct_hdr     (txup_direct_hdr),
        .busy           (txup_busy),
        .done           (txup_done),
        .vrom_req       (txup_vrom_req),
        .vrom_addr      (txup_vrom_addr_o),
        .vrom_ack       (txup_vrom_ack),
        .vrom_rdata     (txup_vrom_rdata),
        .tex_req        (tex_req),
        .tex_addr       (tex_addr),
        .tex_be         (tex_be),
        .tex_wdata      (tex_wdata),
        .tex_ack        (tex_ack)
    );

    // -------------------------------------------------------------------------
    // Shared 2-stage pipelined FP32 ALU + 2-client arbiter
    // (client 0 = u_rast, client 1 = u_geom)
    // -------------------------------------------------------------------------
    logic         g_fpu_req, g_fpu_gnt, g_fpu_done;
    r3d_fp32_op_t g_fpu_op;
    logic [31:0]  g_fpu_a, g_fpu_b;
    logic         r_fpu_req, r_fpu_gnt, r_fpu_done;
    r3d_fp32_op_t r_fpu_op;
    logic [31:0]  r_fpu_a, r_fpu_b;

    logic         fpu_start, fpu_busy, fpu_done, fpu_done_next, fpu_active, fpu_owner;
    r3d_fp32_op_t fpu_op;
    logic [31:0]  fpu_a, fpu_b, fpu_res;
    logic [3:0]   fpu_cmp;

    assign fpu_start  = !fpu_active && !fpu_busy && !fpu_done && (r_fpu_req || g_fpu_req);
    assign r_fpu_gnt  = fpu_start && r_fpu_req;
    assign g_fpu_gnt  = fpu_start && !r_fpu_req && g_fpu_req;
    assign fpu_op     = r_fpu_req ? r_fpu_op : g_fpu_op;
    assign fpu_a      = r_fpu_req ? r_fpu_a  : g_fpu_a;
    assign fpu_b      = r_fpu_req ? r_fpu_b  : g_fpu_b;
    assign r_fpu_done = (fpu_done || fpu_done_next) && fpu_active && !fpu_owner;
    assign g_fpu_done = (fpu_done || fpu_done_next) && fpu_active &&  fpu_owner;

    always_ff @(posedge clk) begin
        if (rst) begin
            fpu_active <= 1'b0;
            fpu_owner  <= 1'b0;
        end else if (fpu_start) begin
            fpu_active <= 1'b1;
            fpu_owner  <= !r_fpu_req;
        end else if (fpu_done || fpu_done_next) begin
            fpu_active <= 1'b0;
        end
    end

    r3d_fp32 #(.WITH_LOG2(1'b0)) u_fpu (
        .clk       (clk),
        .rst       (rst),
        .start     (fpu_start),
        .op        (fpu_op),
        .a         (fpu_a),
        .b         (fpu_b),
        .busy      (fpu_busy),
        .done      (fpu_done),
        .done_next (fpu_done_next),
        .res       (fpu_res),
        .cmp_flags (fpu_cmp)
    );

    // -------------------------------------------------------------------------
    // Geometry engine
    // -------------------------------------------------------------------------
    logic        g_start, g_busy, g_done, g_found_ov;
    logic [1:0]  g_pri;
    logic        g_ov;
    logic        g_mem_req, g_mem_ack;
    logic [1:0]  g_mem_region;
    logic [22:0] g_mem_addr;
    r3d_vp_t     g_vp_cfg;
    logic        g_tri_valid, g_tri_ready, g_vp_valid, vp_hold;
    r3d_tri_t    g_tri_out;

    r3d_geom #(.EXT_FPU(1'b1)) u_geom (
        .clk               (clk),
        .rst               (rst),
        .step15            (step15),
        .start             (g_start),
        .sun_clamp         (sun_clamp),
        .pass_pri          (g_pri),
        .pass_overlay      (g_ov),
        .busy              (g_busy),
        .done              (g_done),
        .found_overlay     (g_found_ov),
        .ext_fpu_req       (g_fpu_req),
        .ext_fpu_op        (g_fpu_op),
        .ext_fpu_a         (g_fpu_a),
        .ext_fpu_b         (g_fpu_b),
        .ext_fpu_gnt       (g_fpu_gnt),
        .ext_fpu_done      (g_fpu_done),
        .ext_fpu_res       (fpu_res),
        .ext_fpu_cmp       (fpu_cmp),
        .mem_req           (g_mem_req),
        .mem_region        (g_mem_region),
        .mem_addr          (g_mem_addr),
        .mem_ack           (g_mem_ack),
        .mem_rdata         (geom_mem_rdata),
        /* verilator lint_off PINCONNECTEMPTY */
        .vp_valid          (g_vp_valid),
        .vp_hold,
        /* verilator lint_on PINCONNECTEMPTY */
        .vp_cfg            (g_vp_cfg),
        .tri_valid         (g_tri_valid),
        .tri_ready         (g_tri_ready),
        .tri_out           (g_tri_out),
        .dbg_nodes_visited (dbg_nodes_visited),
        .dbg_nodes_culled  (dbg_nodes_culled),
        /* verilator lint_off PINCONNECTEMPTY */
        .dbg_tris_out      ()
        /* verilator lint_on PINCONNECTEMPTY */
    );

    // Accumulate all triangles, including per-viewport decals, across priorities and overlays.
    logic [31:0] frame_tris_out;
    assign dbg_tris_out = frame_tris_out;
    always_ff @(posedge clk) begin
        if (rst) begin
            frame_tris_out <= 32'd0;
        end else if (state == ST_IDLE && frame_start) begin
            frame_tris_out <= 32'd0;
        end else if (r_tri_valid && r_tri_ready) begin
            frame_tris_out <= frame_tris_out + 32'd1;
        end
    end

    // -------------------------------------------------------------------------
    // Texture cache & sampler
    // -------------------------------------------------------------------------
    logic        tc_req_valid, tc_req_page, tc_resp_valid, tc_busy;
    logic [10:0] tc_req_x;
    logic [9:0]  tc_req_y;
    logic [15:0] tc_resp_texel, tc_resp_texel1, tc_resp_texel2, tc_resp_texel3;

    logic        ts_req_valid, ts_busy, ts_resp_valid;
    logic        ts_tex_page, ts_alpha_test, ts_trans_edge, ts_texture_alpha;
    logic        ts_inverted, ts_micro_tex, ts_out_discard;
    logic [10:0] ts_tex_x;
    logic [9:0]  ts_tex_y;
    logic [2:0]  ts_tex_w_code, ts_tex_h_code, ts_micro_id;
    logic [3:0]  ts_tex_fmt;
    logic [1:0]  ts_wrap_u, ts_wrap_v, ts_micro_min_lod;
    logic [31:0] ts_u_f32, ts_v_f32, ts_inv_w_f32, ts_lod_base_f32;
    logic [7:0]  ts_out_r, ts_out_g, ts_out_b, ts_out_a;

    r3d_tex_cache u_tcache (
        .clk        (clk),
        .rst        (rst),
        // Keep texture cache warm across frames; only flush after texture uploads.
        .flush      (txup_done),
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
        .mem_req    (tc_mem_req),
        .mem_addr   (tc_mem_addr),
        .mem_next   (tc_mem_next),
        .mem_ack    (tc_mem_ack),
        .mem_row    (tc_mem_row),
        .mem_rdata  (tc_mem_rdata),
        .dbg_hits   (dbg_tc_hits),
        .dbg_misses (dbg_tc_misses)
    );

    r3d_tex_sample u_tsamp (
        .clk           (clk),
        .rst           (rst),
        .req_valid     (ts_req_valid),
        .busy          (ts_busy),
        .tex_page      (ts_tex_page),
        .tex_x         (ts_tex_x),
        .tex_y         (ts_tex_y),
        .tex_w_code    (ts_tex_w_code),
        .tex_h_code    (ts_tex_h_code),
        .tex_fmt       (ts_tex_fmt),
        .wrap_u        (ts_wrap_u),
        .wrap_v        (ts_wrap_v),
        .alpha_test    (ts_alpha_test),
        .trans_edge    (ts_trans_edge),
        .texture_alpha (ts_texture_alpha),
        .inverted      (ts_inverted),
        .micro_tex     (ts_micro_tex),
        .micro_id      (ts_micro_id),
        .micro_min_lod (ts_micro_min_lod),
        .u_f32         (ts_u_f32),
        .v_f32         (ts_v_f32),
        .inv_w_f32     (ts_inv_w_f32),
        .lod_base_f32  (ts_lod_base_f32),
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
        .resp_valid    (ts_resp_valid),
        .out_r         (ts_out_r),
        .out_g         (ts_out_g),
        .out_b         (ts_out_b),
        .out_a         (ts_out_a),
        .out_discard   (ts_out_discard)
    );

    // -------------------------------------------------------------------------
    // Rasteriser / fog / LOS
    // -------------------------------------------------------------------------
    wire [21:0] raster_events;
    logic        r_vp_load, r_tri_valid, r_tri_ready, r_busy, r_done;
    r3d_vp_t     r_vp_in;
    r3d_tri_t    r_tri_in;
    logic        r_clear_ds, r_clear_fb, r_fog_rect, r_los;
    logic        blocked;
    logic [1:0]  r_los_pri;
    logic [7:0]  r_fr, r_fg, r_fb, r_fa, r_fatt, r_famb;

    r3d_raster #(
        .EXT_FPU             (1'b1),
        .FAST_CLEAR          (FAST_CLEAR)
    ) u_rast (
        .clk              (clk),
        .rst              (rst),
        .step15           (step15),
        .step20           (step20),
        .ext_fpu_req      (r_fpu_req),
        .ext_fpu_op       (r_fpu_op),
        .ext_fpu_a        (r_fpu_a),
        .ext_fpu_b        (r_fpu_b),
        .ext_fpu_gnt      (r_fpu_gnt),
        .ext_fpu_done     (r_fpu_done),
        .ext_fpu_res      (fpu_res),
        .ext_fpu_cmp      (fpu_cmp),
        .vp_load          (r_vp_load),
        .vp_in            (r_vp_in),
        .tri_valid        (r_tri_valid),
        .tri_ready        (r_tri_ready),
        .tri_in           (r_tri_in),
        .cmd_clear_ds     (r_clear_ds),
        .cmd_clear_fb     (r_clear_fb),
        .cmd_clear_white  (blocked),
        .cmd_fog_rect     (r_fog_rect),
        .fog_rect_r       (r_fr),
        .fog_rect_g       (r_fg),
        .fog_rect_b       (r_fb),
        .fog_rect_a       (r_fa),
        .fog_rect_atten   (r_fatt),
        .fog_rect_amb     (r_famb),
        .cmd_los          (r_los),
        .cmd_los_pri      (r_los_pri),
        .busy             (r_busy),
        .cmd_done         (r_done),
        .los_val          (los_val),
        .ts_req_valid     (ts_req_valid),
        .ts_busy          (ts_busy),
        .ts_tex_page      (ts_tex_page),
        .ts_tex_x         (ts_tex_x),
        .ts_tex_y         (ts_tex_y),
        .ts_tex_w_code    (ts_tex_w_code),
        .ts_tex_h_code    (ts_tex_h_code),
        .ts_tex_fmt       (ts_tex_fmt),
        .ts_wrap_u        (ts_wrap_u),
        .ts_wrap_v        (ts_wrap_v),
        .ts_alpha_test    (ts_alpha_test),
        .ts_trans_edge    (ts_trans_edge),
        .ts_texture_alpha (ts_texture_alpha),
        .ts_inverted      (ts_inverted),
        .ts_micro_tex     (ts_micro_tex),
        .ts_micro_id      (ts_micro_id),
        .ts_micro_min_lod (ts_micro_min_lod),
        .ts_u_f32         (ts_u_f32),
        .ts_v_f32         (ts_v_f32),
        .ts_inv_w_f32     (ts_inv_w_f32),
        .ts_lod_base_f32  (ts_lod_base_f32),
        .ts_resp_valid    (ts_resp_valid),
        .ts_out_r         (ts_out_r),
        .ts_out_g         (ts_out_g),
        .ts_out_b         (ts_out_b),
        .ts_out_a         (ts_out_a),
        .ts_out_discard   (ts_out_discard),
        .fb_rd_req        (fb_rd_req),
        .fb_rd_need_rgba  (fb_rd_need_rgba),
        .fb_rd_addr       (fb_rd_addr),
        .fb_rd_ack        (fb_rd_ack),
        .fb_rd_rgba       (fb_rd_rgba),
        .fb_rd_depth      (fb_rd_depth),
        .fb_rd_stencil    (fb_rd_stencil),
        .fb_clr_req       (fb_clr_req),
        .fb_clr_is_fb     (fb_clr_is_fb),
        .fb_clr_left      (fb_clr_left),
        .fb_clr_right     (fb_clr_right),
        .fb_clr_top       (fb_clr_top),
        .fb_clr_bottom    (fb_clr_bottom),
        .fb_clr_rgba      (fb_clr_rgba),
        .fb_clr_ack       (fb_clr_ack),
        .fb_wr_req        (fb_wr_req),
        .fb_wr_addr       (fb_wr_addr),
        .fb_wr_rgba_we    (fb_wr_rgba_we),
        .fb_wr_rgba       (fb_wr_rgba),
        .fb_wr_mark       (fb_wr_mark),
        .fb_wr_ds_we      (fb_wr_ds_we),
        .fb_wr_depth      (fb_wr_depth),
        .fb_wr_stencil    (fb_wr_stencil),
        .fb_wr_ack        (fb_wr_ack),
        .raster_events,
        .dbg_px_tested    (dbg_px_tested),
        .dbg_px_passed_z  (dbg_px_passed_z),
        .dbg_px_shaded    (dbg_px_shaded)
    );

    // -------------------------------------------------------------------------
    // Frame sequencer & viewport pre-scan (scroll/ambient fog + per-pri LOS)
    // -------------------------------------------------------------------------
    typedef enum logic [3:0] {
        ST_IDLE       = 4'd0,
        ST_CLR_FB     = 4'd1,
        ST_PRE_VP_RD  = 4'd2,
        ST_PRE_VP_WT  = 4'd3,
        ST_SCROLL_FOG = 4'd4,
        ST_CLR_DS     = 4'd5,
        ST_RUN_GEOM   = 4'd6,
        ST_WAIT_RAST  = 4'd7,
        ST_RUN_LOS    = 4'd8,
        ST_DONE       = 4'd10,
        ST_AMB_FOG    = 4'd11
    } state_t;

    state_t state;
    assign frame_busy = (state != ST_IDLE);

    function automatic logic pre_cull_addr_ok(input logic [23:0] a);
        pre_cull_addr_ok = (a != 24'd0) && (((a >= 24'h80_0000) && (a < 24'h84_0000)) || (a < 24'h10_0000));
    endfunction
    function automatic logic [1:0] pre_cull_region(input logic [23:0] a);
        pre_cull_region = (a >= 24'h80_0000) ? 2'd1 : 2'd0;
    endfunction
    function automatic logic [22:0] pre_cull_offset(input logic [23:0] a);
        pre_cull_offset = (a >= 24'h80_0000) ? {5'd0, a[17:0]} : {3'd0, a[19:0]};
    endfunction

    // Geometry memory mux: pre-scan uses geom_mem_* when active, else r3d_geom
    logic        pre_mem_req;
    logic [1:0]  pre_mem_region;
    logic [22:0] pre_mem_addr;
    logic        pre_active;
    assign pre_active      = (state == ST_PRE_VP_RD) || (state == ST_PRE_VP_WT);
    assign geom_mem_req    = pre_active ? pre_mem_req    : g_mem_req;
    assign geom_mem_region = pre_active ? pre_mem_region : g_mem_region;
    assign geom_mem_addr   = pre_active ? pre_mem_addr   : g_mem_addr;
    assign g_mem_ack       = pre_active ? 1'b0           : geom_mem_ack;

    // Geometry can continue walking the display list while the rasterizer
    // draws a large triangle. The output register counts as another entry.
    // Keep the new viewport in the geometry registers and mark the first
    // triangle that needs it. Geometry can enqueue all of its triangles
    // before waiting at the next viewport. No wide viewport RAM or mux.
    logic [13:0] tri_wr, tri_rd;
    logic vp_pending;
    logic [13:0] vp_first;
    wire tri_empty = tri_wr == tri_rd;
    logic front_available, queue_ready;
    // During a depth clear only the write channel is active. Geometry
    // can queue the next viewport, but rasterization must wait for the
    // final write response, even if the whole list fits in the FIFO.
    logic clearing;
    always_ff @(posedge clk) begin
        if (rst) clearing <= 1'b0;
        else if (r_clear_ds) clearing <= 1'b1;
        else if (r_done) clearing <= 1'b0;
    end
    wire no_triangles = tri_empty && !r_tri_valid;
    wire tri_drained = no_triangles && !r_busy && !clearing;
    wire change_vp = vp_hold && tri_rd == vp_first;
    assign g_tri_ready = state == ST_RUN_GEOM && queue_ready;
    wire tri_push = g_tri_valid && g_tri_ready;
    wire tri_fetch = !clearing && front_available && (!r_tri_valid || r_tri_ready) &&
                     (!change_vp || (!r_tri_valid && !r_busy));

    r3d_tri_queue tri_fifo (
        .clk, .rst,
        .push_valid(g_tri_valid && state == ST_RUN_GEOM), .push_ready(queue_ready),
        .data_in(g_tri_out), .tail(tri_wr), .head(tri_rd),
        .available(front_available), .fetch(tri_fetch), .data_out(r_tri_in),
        .tri_wr_req, .tri_wr_addr, .tri_wr_data, .tri_wr_grant, .tri_wr_pending,
        .tri_rd_req, .tri_rd_addr, .tri_rd_four, .tri_rd_valid, .tri_rd_data, .tri_rd_last
    );

    always_ff @(posedge clk) begin
        if (rst) begin
            r_tri_valid <= 1'b0;
            vp_pending  <= 1'b1;
            vp_hold     <= 1'b0;
            vp_first    <= '0;
        end else begin
            if (tri_fetch || r_tri_ready) r_tri_valid <= tri_fetch;
            if (g_start || g_vp_valid) vp_pending <= 1'b1;
            else if (tri_push) vp_pending <= 1'b0;
            if (tri_push && vp_pending) begin
                vp_first <= tri_wr;
                vp_hold <= 1'b1;
            end else if (tri_fetch && change_vp) begin
                vp_hold <= 1'b0;
            end
        end
    end

    // Sequencer state
    logic [1:0]  seq_pri;
    logic        seq_ov;
    logic [15:0] los_x_tbl [0:3], los_y_tbl [0:3];

    // Pre-scan scratch for ambient/scroll fog and LOS
    logic [23:0] pv_addr, pv_next;
    logic [5:0]  pv_step;
    logic [6:0]  pv_cnt;
    logic        pv_end, pv_fdens_pos;
    logic [1:0]  pv_pri;
    logic [7:0]  pv_sfog, pv_fog_r, pv_fog_g, pv_fog_b, pv_famb, pv_fatt;
    logic [15:0] pv_w, pv_h, pv_x, pv_y, pv_losx, pv_losy;
    logic [3:0]  pri_seen, afog_found;
    logic [7:0]  afog_amb [0:3];
    logic [15:0] afog_x [0:3], afog_y [0:3], afog_w [0:3], afog_h [0:3];
    logic        fog_is_amb;
    logic [1:0]  afog_sel_pri;
    logic        sfog_found;
    logic [1:0]  sfog_pri;
    logic [7:0]  sfog_a, sfog_r, sfog_g, sfog_b, sfog_amb, sfog_att;
    logic [15:0] sfog_x, sfog_y, sfog_w, sfog_h;

    always_comb begin
        r_vp_load = 1'b0;
        r_vp_in   = '0;
        if (r_fog_rect) begin
            r_vp_load    = 1'b1;
            r_vp_in.vp_x = fog_is_amb ? afog_x[afog_sel_pri] : sfog_x;
            r_vp_in.vp_y = fog_is_amb ? afog_y[afog_sel_pri] : sfog_y;
            r_vp_in.vp_w = fog_is_amb ? afog_w[afog_sel_pri] : sfog_w;
            r_vp_in.vp_h = fog_is_amb ? afog_h[afog_sel_pri] : sfog_h;
        end else if (r_los) begin
            r_vp_load     = 1'b1;
            r_vp_in.los_x = los_x_tbl[r_los_pri];
            r_vp_in.los_y = los_y_tbl[r_los_pri];
        end else if (tri_fetch && change_vp) begin
            r_vp_load = 1'b1;
            r_vp_in   = g_vp_cfg;
        end
    end

    function automatic logic [1:0] first_pri(input logic [3:0] seen);
        if (seen[0])      first_pri = 2'd0;
        else if (seen[1]) first_pri = 2'd1;
        else if (seen[2]) first_pri = 2'd2;
        else              first_pri = 2'd3;
    endfunction
    function automatic logic has_next_pri(input logic [3:0] seen, input logic [1:0] cur_p);
        case (cur_p)
            2'd0:    has_next_pri = |seen[3:1];
            2'd1:    has_next_pri = |seen[3:2];
            2'd2:    has_next_pri = seen[3];
            default: has_next_pri = 1'b0;
        endcase
    endfunction
    function automatic logic [1:0] pick_next_pri(input logic [3:0] seen, input logic [1:0] cur_p);
        case (cur_p)
            2'd0:    pick_next_pri = seen[1] ? 2'd1 : (seen[2] ? 2'd2 : 2'd3);
            2'd1:    pick_next_pri = seen[2] ? 2'd2 : 2'd3;
            default: pick_next_pri = 2'd3;
        endcase
    endfunction

    always_ff @(posedge clk) begin
        if (rst) begin
            state       <= ST_IDLE;
            frame_done  <= 1'b0;
            g_start     <= 1'b0;
            g_pri       <= 2'd0;
            g_ov        <= 1'b0;
            r_clear_ds  <= 1'b0;
            r_clear_fb  <= 1'b0;
            blocked     <= 1'b0;
            r_fog_rect  <= 1'b0;
            r_los       <= 1'b0;
            r_los_pri   <= 2'd0;
            r_fr <= 8'd0; r_fg <= 8'd0; r_fb <= 8'd0; r_fa <= 8'd0; r_fatt <= 8'd0; r_famb <= 8'd0;
            pre_mem_req   <= 1'b0;
            pre_mem_region<= 2'd1;
            pre_mem_addr  <= 23'd0;
            seq_pri     <= 2'd0;
            seq_ov      <= 1'b0;
            pv_addr     <= 24'd0;
            pv_next     <= 24'd0;
            pv_step     <= 6'd0;
            pv_cnt      <= 7'd0;
            pv_end      <= 1'b0;
            pv_fdens_pos<= 1'b0;
            pv_pri      <= 2'd0;
            pv_sfog     <= 8'd0;
            pv_fog_r    <= 8'd0; pv_fog_g <= 8'd0; pv_fog_b <= 8'd0;
            pv_famb     <= 8'd0; pv_fatt  <= 8'd0;
            pv_w <= 16'd0; pv_h <= 16'd0; pv_x <= 16'd0; pv_y <= 16'd0;
            pv_losx <= 16'd0; pv_losy <= 16'd0;
            pri_seen    <= 4'd0;
            afog_found  <= 4'd0;
            fog_is_amb  <= 1'b0;
            afog_sel_pri<= 2'd0;
            sfog_found  <= 1'b0;
            sfog_pri    <= 2'd3;
            sfog_a <= 8'd0; sfog_r <= 8'd0; sfog_g <= 8'd0; sfog_b <= 8'd0;
            sfog_amb <= 8'd0; sfog_att <= 8'd0;
            sfog_x <= 16'd0; sfog_y <= 16'd0; sfog_w <= 16'd0; sfog_h <= 16'd0;
            for (int i = 0; i < 4; i++) begin
                los_x_tbl[i] <= 16'd0; los_y_tbl[i] <= 16'd0;
                afog_amb[i]  <= 8'hFF;
                afog_x[i]    <= 16'd0; afog_y[i] <= 16'd0; afog_w[i] <= 16'd0; afog_h[i] <= 16'd0;
            end
        end else begin
            frame_done <= 1'b0;
            g_start    <= 1'b0;
            r_clear_ds <= 1'b0;
            r_clear_fb <= 1'b0;
            r_fog_rect <= 1'b0;
            r_los      <= 1'b0;

            unique case (state)
                ST_IDLE: begin
                    pre_mem_req <= 1'b0;
                    if (frame_start) begin
                        pri_seen     <= 4'd0;
                        afog_found   <= 4'd0;
                        fog_is_amb   <= 1'b0;
                        pv_fdens_pos <= 1'b0;
                        sfog_found   <= 1'b0;
                        sfog_pri     <= 2'd3;
                        sfog_a       <= 8'd0;
                        for (int i = 0; i < 4; i++) begin
                            los_x_tbl[i] <= 16'd0; los_y_tbl[i] <= 16'd0;
                            afog_amb[i]  <= 8'hFF;
                        end
                        // A blocked draw publishes an opaque white frame
                        // through the normal completion and scan queue.
                        blocked    <= block_culling;
                        r_clear_fb <= 1'b1;
                        state      <= ST_CLR_FB;
                    end
                end

                ST_CLR_FB: begin
                    if (r_done) begin
                        pv_addr <= 24'h80_0000;
                        pv_step <= 6'd0;
                        pv_cnt  <= 7'd0;
                        state   <= blocked ? ST_DONE : ST_PRE_VP_RD;
                    end
                end

                ST_PRE_VP_RD: begin
                    if (pv_cnt >= 7'd64 || !pre_cull_addr_ok(pv_addr)) begin
                        logic [1:0] ap;
                        ap = pri_seen[0] ? 2'd0 : pri_seen[1] ? 2'd1 : pri_seen[2] ? 2'd2 : 2'd3;
                        if ((pri_seen != 4'd0) && afog_found[ap]) begin
                            afog_sel_pri <= ap;
                            fog_is_amb   <= 1'b1;
                            r_fr         <= 8'd0;
                            r_fg         <= 8'd0;
                            r_fb         <= 8'd0;
                            r_fa         <= 8'd255 - afog_amb[ap];
                            r_fatt       <= 8'd0;
                            r_famb       <= 8'd255;
                            r_fog_rect   <= 1'b1;
                            state        <= ST_AMB_FOG;
                        end else if (sfog_found) begin
                            fog_is_amb   <= 1'b0;
                            r_fr         <= sfog_r;
                            r_fg         <= sfog_g;
                            r_fb         <= sfog_b;
                            r_fa         <= sfog_a;
                            r_fatt       <= sfog_att;
                            r_famb       <= sfog_amb;
                            r_fog_rect   <= 1'b1;
                            state        <= ST_SCROLL_FOG;
                        end else if (pri_seen == 4'd0) begin
                            state <= ST_DONE;
                        end else begin
                            seq_pri    <= first_pri(pri_seen);
                            seq_ov     <= 1'b0;
                            r_clear_ds <= 1'b1;
                            state      <= ST_CLR_DS;
                        end
                    end else begin
                        pre_mem_req    <= 1'b1;
                        pre_mem_region <= pre_cull_region(pv_addr);
                        pre_mem_addr   <= pre_cull_offset(pv_addr) + {17'd0, pv_step};
                        state          <= ST_PRE_VP_WT;
                    end
                end

                ST_PRE_VP_WT: begin
                    if (geom_mem_ack) begin
                        pre_mem_req <= 1'b0;
                        case (pv_step)
                            6'h00: pv_pri  <= geom_mem_rdata[4:3];
                            6'h01: begin pv_next <= geom_mem_rdata[23:0]; pv_end <= (geom_mem_rdata == 32'h0100_0000); end
                            6'h14: begin pv_w <= {2'd0, geom_mem_rdata[15:2]}; pv_h <= {2'd0, geom_mem_rdata[31:18]}; end
                            6'h1A: begin pv_x <= {4'd0, geom_mem_rdata[15:4]}; pv_y <= 16'd384 - ({4'd0, geom_mem_rdata[31:20]} + pv_h); end
                            6'h1C: begin pv_losx <= (geom_mem_rdata[15:0] + 16'd8) >> 4; pv_losy <= (geom_mem_rdata[31:16] + 16'd8) >> 4; end
                            6'h20: pv_sfog <= geom_mem_rdata[7:0];
                            6'h22: begin pv_fog_r <= geom_mem_rdata[23:16]; pv_fog_g <= geom_mem_rdata[15:8]; pv_fog_b <= geom_mem_rdata[7:0]; end
                            6'h23: pv_fdens_pos <= (geom_mem_rdata[30:23] != 8'd0) && ({1'b0, geom_mem_rdata[30:0]} < 32'h47C3_4F80);
                            6'h24: pv_fatt <= geom_mem_rdata[23:16];
                            6'h25: pv_famb <= geom_mem_rdata[23:16];
                            default: ;
                        endcase
                        if (pv_step == 6'h25) begin
                            logic       fstart_pos;
                            logic [7:0] famb_u8;
                            fstart_pos = !geom_mem_rdata[15] && (geom_mem_rdata[14:0] != 15'd0);
                            famb_u8    = geom_mem_rdata[23:16];
                            pri_seen[pv_pri] <= 1'b1;
                            if (pv_losx != 16'd0 || pv_losy != 16'd0) begin
                                los_x_tbl[pv_pri] <= pv_losx;
                                los_y_tbl[pv_pri] <= pv_losy;
                            end
                            if (pv_sfog == 8'd0 && (pv_fdens_pos || fstart_pos) && (famb_u8 < afog_amb[pv_pri])) begin
                                afog_found[pv_pri] <= 1'b1;
                                afog_amb[pv_pri]   <= famb_u8;
                                afog_x[pv_pri]     <= pv_x;
                                afog_y[pv_pri]     <= pv_y;
                                afog_w[pv_pri]     <= pv_w;
                                afog_h[pv_pri]     <= pv_h;
                            end
                            if (pv_sfog != 8'd0 && (!sfog_found || pv_pri < sfog_pri || (pv_pri == sfog_pri && pv_sfog > sfog_a))) begin
                                sfog_found <= 1'b1;
                                sfog_pri   <= pv_pri;
                                sfog_a     <= pv_sfog;
                                sfog_r     <= pv_fog_r;
                                sfog_g     <= pv_fog_g;
                                sfog_b     <= pv_fog_b;
                                sfog_att   <= pv_fatt;
                                sfog_amb   <= famb_u8;
                                sfog_x     <= pv_x;
                                sfog_y     <= pv_y;
                                sfog_w     <= pv_w;
                                sfog_h     <= pv_h;
                            end
                            pv_cnt  <= pv_cnt + 7'd1;
                            pv_step <= 6'd0;
                            pv_addr <= pv_end ? 24'd0 : pv_next;
                        end else begin
                            pv_step <= pv_step + 6'd1;
                        end
                        state <= ST_PRE_VP_RD;
                    end
                end

                ST_AMB_FOG: begin
                    if (r_done) begin
                        if (sfog_found) begin
                            fog_is_amb <= 1'b0;
                            r_fr       <= sfog_r;
                            r_fg       <= sfog_g;
                            r_fb       <= sfog_b;
                            r_fa       <= sfog_a;
                            r_fatt     <= sfog_att;
                            r_famb     <= sfog_amb;
                            r_fog_rect <= 1'b1;
                            state      <= ST_SCROLL_FOG;
                        end else if (pri_seen == 4'd0) begin
                            state <= ST_DONE;
                        end else begin
                            seq_pri    <= first_pri(pri_seen);
                            seq_ov     <= 1'b0;
                            r_clear_ds <= 1'b1;
                            state      <= ST_CLR_DS;
                        end
                    end
                end

                ST_SCROLL_FOG: begin
                    if (r_done) begin
                        if (pri_seen == 4'd0) begin
                            state <= ST_DONE;
                        end else begin
                            seq_pri    <= first_pri(pri_seen);
                            seq_ov     <= 1'b0;
                            r_clear_ds <= 1'b1;
                            state      <= ST_CLR_DS;
                        end
                    end
                end

                ST_CLR_DS: begin
                    g_pri   <= seq_pri;
                    g_ov    <= seq_ov;
                    g_start <= 1'b1;
                    state   <= ST_RUN_GEOM;
                end

                ST_RUN_GEOM: begin
                    // g_found_ov stays valid through raster drain and LOS,
                    // until geometry accepts the next start.
                    if (g_done) state <= ST_WAIT_RAST;
                end

                ST_WAIT_RAST: begin
                    if (tri_drained) begin
                        if (!seq_ov && (los_x_tbl[seq_pri] != 16'd0 || los_y_tbl[seq_pri] != 16'd0)) begin
                            r_los_pri     <= seq_pri;
                            r_los         <= 1'b1;
                            state         <= ST_RUN_LOS;
                        end else if (!seq_ov && g_found_ov) begin
                            seq_ov     <= 1'b1;
                            r_clear_ds <= 1'b1;
                            state      <= ST_CLR_DS;
                        end else if (has_next_pri(pri_seen, seq_pri)) begin
                            seq_pri    <= pick_next_pri(pri_seen, seq_pri);
                            seq_ov     <= 1'b0;
                            r_clear_ds <= 1'b1;
                            state      <= ST_CLR_DS;
                        end else begin
                            state <= ST_DONE;
                        end
                    end
                end

                ST_RUN_LOS: begin
                    if (r_done) begin
                        if (g_found_ov) begin
                            seq_ov     <= 1'b1;
                            r_clear_ds <= 1'b1;
                            state      <= ST_CLR_DS;
                        end else if (has_next_pri(pri_seen, seq_pri)) begin
                            seq_pri    <= pick_next_pri(pri_seen, seq_pri);
                            seq_ov     <= 1'b0;
                            r_clear_ds <= 1'b1;
                            state      <= ST_CLR_DS;
                        end else begin
                            state <= ST_DONE;
                        end
                    end
                end

                ST_DONE: begin
                    frame_done <= 1'b1;
                    state      <= ST_IDLE;
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

    // Both groups sample the same frame clock. Exclude idle intervals.
    logic [27:22] top_events;
    always_ff @(posedge clk) begin
        phase_events <= top_events[22] ? {top_events, raster_events} : 28'd0;
        top_events[22] <= frame_busy;
        top_events[23] <= r_tri_ready && r_tri_valid;
        top_events[24] <= tc_req_valid && tc_busy;
        top_events[25] <= tc_mem_req;
        top_events[26] <= g_tri_valid && !g_tri_ready;
        top_events[27] <= state == ST_RUN_GEOM && !r_tri_valid && !r_busy;
    end
endmodule

// A triangle occupies four 256-bit beats. Keep the oldest 512 entries
// on chip. When the rasterizer falls behind, the producer can append up
// to 8192 more to an ordered ring in Bank B. A viewport marker uses the
// sequence number, independent of which memory holds its first triangle.
module r3d_tri_queue
    import r3d_pkg::*;
(
    input  logic clk, rst,
    input  logic push_valid,
    output logic push_ready,
    input  r3d_tri_t data_in,
    output logic [13:0] tail, head,
    output logic available,
    input  logic fetch,
    output r3d_tri_t data_out,

    output logic         tri_wr_req,
    output logic [14:0]  tri_wr_addr,
    output logic [255:0] tri_wr_data,
    input  logic         tri_wr_grant,
    input  logic [5:0]   tri_wr_pending,
    output logic         tri_rd_req,
    output logic [12:0]  tri_rd_addr,
    output logic         tri_rd_four,
    input  logic         tri_rd_valid,
    input  logic [255:0] tri_rd_data,
    input  logic         tri_rd_last
);
    // head..resident are available, resident..tail are in external
    // memory or still waiting for their write responses. Never advance
    // any pointer until all four words of its entry have transferred.
    logic [13:0] resident;
    logic [1:0] word_out, word_in;
    wire [13:0] backlog = tail - resident;
    wire [9:0] used = resident[9:0] - head[9:0];
    wire direct = !used[9] && backlog == 0 && word_out == 0;
    wire [1023:0] record_in = {4'd0, data_in};
    wire [1023:0] record_out;
    assign data_out = r3d_tri_t'(record_out);
    assign available = head != resident;

    // Before the first grant the producer may use a newly freed local
    // slot. After it, stay on the same record until the final grant.
    assign tri_wr_req  = push_valid && !direct && !backlog[13];
    assign tri_wr_addr = {tail[12:0], word_out};
    wire [1:0] beat = direct ? word_in : word_out;
    assign tri_wr_data = record_in[{beat, 8'd0} +: 256];
    wire send = tri_wr_req && tri_wr_grant;
    assign push_ready = direct ? &word_in : (send && &word_out);
    wire local_word = push_valid && direct;
    wire write_front = local_word || tri_rd_valid;

    // All posted writes share an AXI ID. Subtract every outstanding
    // word, including any from a partial tail or a previous guest, so
    // every burst reads only complete, acknowledged records. Read four
    // at a time when aligned. A single record also drains a short tail.
    wire [15:0] queued_words = {backlog, 2'b00};
    wire [15:0] unsettled = {10'd0, tri_wr_pending};
    wire one_ready = queued_words >= unsettled + 16'd4;
    wire four_ready = queued_words >= unsettled + 16'd16;
    always_ff @(posedge clk) begin
        if (rst) begin
            head        <= '0;
            tail        <= '0;
            resident    <= '0;
            word_out    <= '0;
            word_in     <= '0;
            tri_rd_req  <= 1'b0;
            tri_rd_addr <= '0;
            tri_rd_four <= 1'b0;
        end else begin
            if (fetch) head <= head + 1'b1;
            if (push_valid && push_ready) tail <= tail + 1'b1;
            if (send) word_out <= word_out + 1'b1;
            if (write_front && &word_in)
                resident <= resident + 1'b1;
            // Leave room for a full burst. Refilling on the first
            // free slot turns a steady backlog into single reads.
            if (!tri_rd_req && used <= 10'd508 && one_ready) begin
                tri_rd_req  <= 1'b1;
                tri_rd_addr <= resident[12:0];
                tri_rd_four <= resident[1:0] == 0 && four_ready;
            end
            if (write_front) word_in <= word_in + 1'b1;
            if (tri_rd_valid && tri_rd_last) tri_rd_req <= 1'b0;
        end
    end
    // The local path uses the same serializer as the ring. Store
    // 240 bits of each word in six 40-bit RAMs. Commit the remaining
    // 16 bits from each word together in two more RAMs on word four.
    wire [255:0] front_data = tri_rd_valid ? tri_rd_data : tri_wr_data;
    logic [47:0] saved_high;
    wire [63:0] high_out;
    for (genvar n = 0; n < 4; ++n) begin : gen_bank
        wire write_bank = write_front && word_in == 2'(n);
        r3d_sdpram #(.WIDTH(240), .DEPTH(512), .RAM_STYLE("M20K, no_rw_check")) bank (
            .clk, .we(write_bank), .waddr(resident[8:0]), .wdata(front_data[239:0]),
            .re(fetch), .raddr(head[8:0]), .rdata(record_out[n*256 +: 240])
        );
        assign record_out[n*256 + 240 +: 16] = high_out[n*16 +: 16];
        if (n < 3) begin : gen_save
            always_ff @(posedge clk)
                if (write_bank) saved_high[n*16 +: 16] <= front_data[255:240];
        end
    end
    r3d_sdpram #(.WIDTH(64), .DEPTH(512), .RAM_STYLE("M20K, no_rw_check")) high_bank (
        .clk, .we(write_front && &word_in), .waddr(resident[8:0]),
        .wdata({front_data[255:240], saved_high}),
        .re(fetch), .raddr(head[8:0]), .rdata(high_out)
    );
endmodule
