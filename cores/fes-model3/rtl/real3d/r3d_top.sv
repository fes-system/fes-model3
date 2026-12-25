// SPDX-License-Identifier: GPL-3.0-or-later
// Top-level Sega Model 3 Step 1.0 Real3D renderer core.
// Integrates:
//   - r3d_tex_upload (VROM -> 8 MiB tex_ram de-swizzler)
//   - r3d_geom       (viewport walk, culling, matrix/trav stacks, T&L, clipper)
//   - r3d_tex_cache  (16 KiB 2-way set-associative M20K texture cache)
//   - r3d_tex_sample (12 formats, bilinear/trilinear/micro, dilate/contour)
//   - r3d_raster     (immediate-mode reverse-Z raster, lighting, fog, LOS, resolve)

module r3d_top
    import r3d_pkg::*;
(
    input  logic         clk,
    input  logic         rst,

    // Texture upload command port
    input  logic         txup_start,
    input  logic [23:0]  txup_vrom_addr,
    output logic         txup_busy,
    output logic         txup_done,

    // Frame render command port
    input  logic         frame_start,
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

    // tex_ram 128-bit refill read port (for texture cache)
    output logic         tc_mem_req,
    output logic [18:0]  tc_mem_addr,
    input  logic         tc_mem_ack,
    input  logic [127:0] tc_mem_rdata,

    // Framebuffer read/write ports (496x384 = 190,464 pixels)
    output logic         fb_rd_req,
    output logic [17:0]  fb_rd_addr,
    input  logic         fb_rd_ack,
    input  logic [31:0]  fb_rd_rgba,
    input  logic         fb_rd_mark,
    input  logic [31:0]  fb_rd_depth,
    input  logic [7:0]   fb_rd_stencil,

    output logic         fb_wr_req,
    output logic [17:0]  fb_wr_addr,
    output logic         fb_wr_rgba_we,
    output logic [31:0]  fb_wr_rgba,
    output logic         fb_wr_mark,
    output logic         fb_wr_ds_we,
    output logic [31:0]  fb_wr_depth,
    output logic [7:0]   fb_wr_stencil,
    output logic         fb_wr_res_we,
    output logic [31:0]  fb_wr_res_rgba,
    input  logic         fb_wr_ack,

    // Telemetry
    output logic [31:0]  dbg_nodes_visited,
    output logic [31:0]  dbg_nodes_culled,
    output logic [31:0]  dbg_tris_out,
    output logic [31:0]  dbg_px_tested,
    output logic [31:0]  dbg_px_passed_z,
    output logic [31:0]  dbg_px_shaded,
    output logic [31:0]  dbg_tc_hits,
    output logic [31:0]  dbg_tc_misses
);

    // -------------------------------------------------------------------------
    // Texture uploader
    // -------------------------------------------------------------------------
    r3d_tex_upload u_txup (
        .clk            (clk),
        .rst            (rst),
        .start          (txup_start),
        .vrom_word_addr (txup_vrom_addr),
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
    // Shared 2-stage pipelined FP32 ALU (1 DSP) + 2-client arbiter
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

    r3d_fp32 u_fpu (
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
    logic        g_start, g_busy, g_done, g_found_ov, g_found_lay;
    logic [1:0]  g_pri;
    logic        g_ov, g_lay;
    logic        g_mem_req, g_mem_ack;
    logic [1:0]  g_mem_region;
    logic [22:0] g_mem_addr;
    logic        g_vp_valid;
    r3d_vp_t     g_vp_cfg;
    logic        g_tri_valid, g_tri_ready;
    r3d_tri_t    g_tri_out;

    r3d_geom #(.EXT_FPU(1'b1)) u_geom (
        .clk               (clk),
        .rst               (rst),
        .start             (g_start),
        .sun_clamp         (sun_clamp),
        .pass_pri          (g_pri),
        .pass_overlay      (g_ov),
        .pass_layered      (g_lay),
        .busy              (g_busy),
        .done              (g_done),
        .found_overlay     (g_found_ov),
        .found_layered     (g_found_lay),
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
        .vp_valid          (g_vp_valid),
        .vp_cfg            (g_vp_cfg),
        .tri_valid         (g_tri_valid),
        .tri_ready         (g_tri_ready),
        .tri_out           (g_tri_out),
        .dbg_nodes_visited (dbg_nodes_visited),
        .dbg_nodes_culled  (dbg_nodes_culled),
        .dbg_tris_out      (dbg_tris_out)
    );

    // -------------------------------------------------------------------------
    // Texture cache & sampler
    // -------------------------------------------------------------------------
    logic        tc_req_valid, tc_req_page, tc_resp_valid, tc_busy;
    logic [10:0] tc_req_x;
    logic [9:0]  tc_req_y;
    logic [15:0] tc_resp_texel;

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
        .flush      (txup_done || frame_start),
        .req_valid  (tc_req_valid),
        .req_page   (tc_req_page),
        .req_x      (tc_req_x),
        .req_y      (tc_req_y),
        .resp_valid (tc_resp_valid),
        .resp_texel (tc_resp_texel),
        .busy       (tc_busy),
        .mem_req    (tc_mem_req),
        .mem_addr   (tc_mem_addr),
        .mem_ack    (tc_mem_ack),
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
        .tc_resp_valid (tc_resp_valid),
        .tc_resp_texel (tc_resp_texel),
        .resp_valid    (ts_resp_valid),
        .out_r         (ts_out_r),
        .out_g         (ts_out_g),
        .out_b         (ts_out_b),
        .out_a         (ts_out_a),
        .out_discard   (ts_out_discard)
    );

    // -------------------------------------------------------------------------
    // Rasteriser / fog / LOS / resolve
    // -------------------------------------------------------------------------
    logic        r_vp_load, r_tri_valid, r_tri_ready, r_busy, r_done;
    r3d_vp_t     r_vp_in;
    logic        r_clear_ds, r_clear_fb, r_fog_rect, r_los, r_resolve;
    logic [1:0]  r_los_pri;
    logic [7:0]  r_fr, r_fg, r_fb, r_fa, r_fatt, r_famb;

    r3d_raster #(.EXT_FPU(1'b1)) u_rast (
        .clk              (clk),
        .rst              (rst),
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
        .tri_in           (g_tri_out),
        .cmd_clear_ds     (r_clear_ds),
        .cmd_clear_fb     (r_clear_fb),
        .cmd_fog_rect     (r_fog_rect),
        .fog_rect_r       (r_fr),
        .fog_rect_g       (r_fg),
        .fog_rect_b       (r_fb),
        .fog_rect_a       (r_fa),
        .fog_rect_atten   (r_fatt),
        .fog_rect_amb     (r_famb),
        .cmd_los          (r_los),
        .cmd_los_pri      (r_los_pri),
        .cmd_resolve      (r_resolve),
        .busy             (r_busy),
        .cmd_done         (r_done),
        .los_val          (los_val),
        .ts_req_valid     (ts_req_valid),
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
        .fb_rd_addr       (fb_rd_addr),
        .fb_rd_ack        (fb_rd_ack),
        .fb_rd_rgba       (fb_rd_rgba),
        .fb_rd_mark       (fb_rd_mark),
        .fb_rd_depth      (fb_rd_depth),
        .fb_rd_stencil    (fb_rd_stencil),
        .fb_wr_req        (fb_wr_req),
        .fb_wr_addr       (fb_wr_addr),
        .fb_wr_rgba_we    (fb_wr_rgba_we),
        .fb_wr_rgba       (fb_wr_rgba),
        .fb_wr_mark       (fb_wr_mark),
        .fb_wr_ds_we      (fb_wr_ds_we),
        .fb_wr_depth      (fb_wr_depth),
        .fb_wr_stencil    (fb_wr_stencil),
        .fb_wr_res_we     (fb_wr_res_we),
        .fb_wr_res_rgba   (fb_wr_res_rgba),
        .fb_wr_ack        (fb_wr_ack),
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
        ST_RESOLVE    = 4'd9,
        ST_DONE       = 4'd10
    } state_t;

    state_t state;
    assign frame_busy = (state != ST_IDLE);

    // Geometry memory mux: pre-scan uses geom_mem_* when active, else r3d_geom
    logic        pre_mem_req;
    logic [22:0] pre_mem_addr;
    logic        pre_active;
    assign pre_active      = (state == ST_PRE_VP_RD) || (state == ST_PRE_VP_WT);
    assign geom_mem_req    = pre_active ? pre_mem_req : g_mem_req;
    assign geom_mem_region = pre_active ? 2'd1        : g_mem_region;
    assign geom_mem_addr   = pre_active ? pre_mem_addr: g_mem_addr;
    assign g_mem_ack       = pre_active ? 1'b0        : geom_mem_ack;

    // Safe viewport latch: hold latest vp_cfg from r3d_geom, load into r3d_raster
    // immediately when a triangle is accepted (prevents clobbering active VP mid-tri).
    r3d_vp_t pending_vp, fog_vp;
    logic    tri_pass_active;
    assign tri_pass_active = (state == ST_RUN_GEOM);
    assign r_tri_valid     = tri_pass_active && g_tri_valid;
    assign g_tri_ready     = tri_pass_active && r_tri_ready;

    // Sequencer state
    logic [1:0]  seq_pri;
    logic        seq_ov, seq_lay;
    logic        seen_ov, seen_lay;
    logic [15:0] los_x_tbl [0:3], los_y_tbl [0:3];

    // Pre-scan scratch for scroll fog
    logic [23:0] pv_addr, pv_next;
    logic [5:0]  pv_step;
    logic        pv_end;
    logic [1:0]  pv_pri;
    logic [7:0]  pv_sfog, pv_fog_r, pv_fog_g, pv_fog_b, pv_famb, pv_fatt;
    logic [15:0] pv_w, pv_h, pv_x, pv_y, pv_losx, pv_losy;
    logic        sfog_found;
    logic [1:0]  sfog_pri;
    logic [7:0]  sfog_a, sfog_r, sfog_g, sfog_b, sfog_amb, sfog_att;
    logic [15:0] sfog_x, sfog_y, sfog_w, sfog_h;

    always_ff @(posedge clk) begin
        if (rst) begin
            state       <= ST_IDLE;
            frame_done  <= 1'b0;
            g_start     <= 1'b0;
            g_pri       <= 2'd0;
            g_ov        <= 1'b0;
            g_lay       <= 1'b0;
            r_vp_load   <= 1'b0;
            r_vp_in     <= '0;
            r_clear_ds  <= 1'b0;
            r_clear_fb  <= 1'b0;
            r_fog_rect  <= 1'b0;
            r_los       <= 1'b0;
            r_los_pri   <= 2'd0;
            r_resolve   <= 1'b0;
            r_fr <= 8'd0; r_fg <= 8'd0; r_fb <= 8'd0; r_fa <= 8'd0; r_fatt <= 8'd0; r_famb <= 8'd0;
            pre_mem_req <= 1'b0;
            pre_mem_addr<= 23'd0;
            pending_vp  <= '0;
            fog_vp      <= '0;
            seq_pri     <= 2'd0;
            seq_ov      <= 1'b0;
            seq_lay     <= 1'b0;
            seen_ov     <= 1'b0;
            seen_lay    <= 1'b0;
            pv_addr     <= 24'd0;
            pv_next     <= 24'd0;
            pv_step     <= 6'd0;
            pv_end      <= 1'b0;
            pv_pri      <= 2'd0;
            pv_sfog     <= 8'd0;
            pv_fog_r    <= 8'd0; pv_fog_g <= 8'd0; pv_fog_b <= 8'd0;
            pv_famb     <= 8'd0; pv_fatt  <= 8'd0;
            pv_w <= 16'd0; pv_h <= 16'd0; pv_x <= 16'd0; pv_y <= 16'd0;
            pv_losx <= 16'd0; pv_losy <= 16'd0;
            sfog_found  <= 1'b0;
            sfog_pri    <= 2'd3;
            sfog_a <= 8'd0; sfog_r <= 8'd0; sfog_g <= 8'd0; sfog_b <= 8'd0;
            sfog_amb <= 8'd0; sfog_att <= 8'd0;
            sfog_x <= 16'd0; sfog_y <= 16'd0; sfog_w <= 16'd0; sfog_h <= 16'd0;
            for (int i = 0; i < 4; i++) begin los_x_tbl[i] <= 16'd0; los_y_tbl[i] <= 16'd0; end
        end else begin
            frame_done <= 1'b0;
            g_start    <= 1'b0;
            r_vp_load  <= 1'b0;
            r_clear_ds <= 1'b0;
            r_clear_fb <= 1'b0;
            r_fog_rect <= 1'b0;
            r_los      <= 1'b0;
            r_resolve  <= 1'b0;

            if (g_vp_valid) pending_vp <= g_vp_cfg;
            if (r_tri_valid && r_tri_ready) begin
                r_vp_in   <= pending_vp;
                r_vp_load <= 1'b1;
            end

            unique case (state)
                ST_IDLE: begin
                    pre_mem_req <= 1'b0;
                    if (frame_start) begin
                        sfog_found <= 1'b0;
                        sfog_pri   <= 2'd3;
                        sfog_a     <= 8'd0;
                        for (int i = 0; i < 4; i++) begin los_x_tbl[i] <= 16'd0; los_y_tbl[i] <= 16'd0; end
                        r_clear_fb <= 1'b1;
                        state      <= ST_CLR_FB;
                    end
                end

                ST_CLR_FB: begin
                    if (r_done) begin
                        pv_addr <= 24'h80_0000;
                        pv_step <= 6'd0;
                        state   <= ST_PRE_VP_RD;
                    end
                end

                ST_PRE_VP_RD: begin
                    if (pv_addr < 24'h80_0000 || pv_addr >= 24'h84_0000) begin
                        if (sfog_found) begin
                            r_vp_in      <= '0;
                            r_vp_in.vp_x <= sfog_x;
                            r_vp_in.vp_y <= sfog_y;
                            r_vp_in.vp_w <= sfog_w;
                            r_vp_in.vp_h <= sfog_h;
                            r_vp_load    <= 1'b1;
                            r_fr         <= sfog_r;
                            r_fg         <= sfog_g;
                            r_fb         <= sfog_b;
                            r_fa         <= sfog_a;
                            r_fatt       <= sfog_att;
                            r_famb       <= sfog_amb;
                            r_fog_rect   <= 1'b1;
                            state        <= ST_SCROLL_FOG;
                        end else begin
                            seq_pri    <= 2'd0;
                            seq_ov     <= 1'b0;
                            seq_lay    <= 1'b0;
                            seen_ov    <= 1'b0;
                            seen_lay   <= 1'b0;
                            r_clear_ds <= 1'b1;
                            state      <= ST_CLR_DS;
                        end
                    end else begin
                        pre_mem_req  <= 1'b1;
                        pre_mem_addr <= {5'd0, pv_addr[17:0]} + {17'd0, pv_step};
                        state        <= ST_PRE_VP_WT;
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
                            6'h24: pv_fatt <= geom_mem_rdata[23:16];
                            6'h25: pv_famb <= geom_mem_rdata[23:16];
                            default: ;
                        endcase
                        if (pv_step == 6'h25) begin
                            if (pv_losx != 16'd0 || pv_losy != 16'd0) begin
                                los_x_tbl[pv_pri] <= pv_losx;
                                los_y_tbl[pv_pri] <= pv_losy;
                            end
                            if (pv_sfog != 8'd0 && (!sfog_found || pv_pri < sfog_pri || (pv_pri == sfog_pri && pv_sfog > sfog_a))) begin
                                sfog_found <= 1'b1;
                                sfog_pri   <= pv_pri;
                                sfog_a     <= pv_sfog;
                                sfog_r     <= pv_fog_r;
                                sfog_g     <= pv_fog_g;
                                sfog_b     <= pv_fog_b;
                                sfog_att   <= pv_fatt;
                                sfog_amb   <= geom_mem_rdata[23:16];
                                sfog_x     <= pv_x;
                                sfog_y     <= pv_y;
                                sfog_w     <= pv_w;
                                sfog_h     <= pv_h;
                            end
                            pv_step <= 6'd0;
                            pv_addr <= pv_end ? 24'd0 : pv_next;
                        end else begin
                            pv_step <= pv_step + 6'd1;
                        end
                        state <= ST_PRE_VP_RD;
                    end
                end

                ST_SCROLL_FOG: begin
                    if (r_done) begin
                        seq_pri    <= 2'd0;
                        seq_ov     <= 1'b0;
                        seq_lay    <= 1'b0;
                        seen_ov    <= 1'b0;
                        seen_lay   <= 1'b0;
                        r_clear_ds <= 1'b1;
                        state      <= ST_CLR_DS;
                    end
                end

                ST_CLR_DS: begin
                    if (r_done) begin
                        g_pri   <= seq_pri;
                        g_ov    <= seq_ov;
                        g_lay   <= seq_lay;
                        g_start <= 1'b1;
                        state   <= ST_RUN_GEOM;
                    end
                end

                ST_RUN_GEOM: begin
                    if (g_done) begin
                        if (!seq_lay && g_found_ov) seen_ov <= 1'b1;
                        if (!seq_lay) seen_lay <= g_found_lay;
                        state <= ST_WAIT_RAST;
                    end
                end

                ST_WAIT_RAST: begin
                    if (!r_busy) begin
                        if (!seq_lay && seen_lay) begin
                            seq_lay <= 1'b1;
                            g_pri   <= seq_pri;
                            g_ov    <= seq_ov;
                            g_lay   <= 1'b1;
                            g_start <= 1'b1;
                            state   <= ST_RUN_GEOM;
                        end else if (!seq_ov && (los_x_tbl[seq_pri] != 16'd0 || los_y_tbl[seq_pri] != 16'd0)) begin
                            r_vp_in       <= '0;
                            r_vp_in.los_x <= los_x_tbl[seq_pri];
                            r_vp_in.los_y <= los_y_tbl[seq_pri];
                            r_vp_load     <= 1'b1;
                            r_los_pri     <= seq_pri;
                            r_los         <= 1'b1;
                            state         <= ST_RUN_LOS;
                        end else if (!seq_ov && seen_ov) begin
                            seq_ov     <= 1'b1;
                            seq_lay    <= 1'b0;
                            seen_lay   <= 1'b0;
                            r_clear_ds <= 1'b1;
                            state      <= ST_CLR_DS;
                        end else if (seq_pri < 2'd3) begin
                            seq_pri    <= seq_pri + 2'd1;
                            seq_ov     <= 1'b0;
                            seq_lay    <= 1'b0;
                            seen_ov    <= 1'b0;
                            seen_lay   <= 1'b0;
                            r_clear_ds <= 1'b1;
                            state      <= ST_CLR_DS;
                        end else begin
                            r_resolve <= 1'b1;
                            state     <= ST_RESOLVE;
                        end
                    end
                end

                ST_RUN_LOS: begin
                    if (r_done) begin
                        if (seen_ov) begin
                            seq_ov     <= 1'b1;
                            seq_lay    <= 1'b0;
                            seen_lay   <= 1'b0;
                            r_clear_ds <= 1'b1;
                            state      <= ST_CLR_DS;
                        end else if (seq_pri < 2'd3) begin
                            seq_pri    <= seq_pri + 2'd1;
                            seq_ov     <= 1'b0;
                            seq_lay    <= 1'b0;
                            seen_ov    <= 1'b0;
                            seen_lay   <= 1'b0;
                            r_clear_ds <= 1'b1;
                            state      <= ST_CLR_DS;
                        end else begin
                            r_resolve <= 1'b1;
                            state     <= ST_RESOLVE;
                        end
                    end
                end

                ST_RESOLVE: begin
                    if (r_done) state <= ST_DONE;
                end

                ST_DONE: begin
                    frame_done <= 1'b1;
                    state      <= ST_IDLE;
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
