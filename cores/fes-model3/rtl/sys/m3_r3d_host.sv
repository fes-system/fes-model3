// SPDX-License-Identifier: GPL-3.0-or-later
// Clean-room Sega Model 3 Step 1.0 Real3D Host Interface & Coordinator.
//   - Status / LOS registers (0x8400_0000..0x8400_003F, LE32)
//   - Command port flush trigger (0x8800_0000)
//   - VROM/poly_ram texture upload queue (0x9000_0000, 512x57 M20K)
//   - CPU Texture FIFO writer & packet drainer (0x9400_0000 -> r3d_mem region 4)
//   - Configuration registers (0x9C00_0000..0x9C00_000F)
//   - Ordered culling and polygon updates (r3d_mem region 5)
//   - Ping-pong / Tilegen draw-frame / VBlank synchronization for r3d_top

module m3_r3d_host (
    input  logic        clk,
    input  logic        rst,
    input  logic        step15,

    // Register reads (0x8400_0000..0x8400_003F, LE32)
    input  logic [3:0]  stat_addr,
    output logic [31:0] stat_rdata,

    // Command port flush pulse (0x8800_0000 write)
    input  logic        cmd_flush_pulse,

    // VROM / poly_ram texture port (0x9000_0000 write: 1-word Step 1.0, 3-word Step 1.5)
    input  logic        tex_port_we,
    input  logic [31:0] tex_port_wdata,
    output logic        tex_port_full,

    // CPU Texture FIFO write (0x9400_0000 write, LE32, hold req until ack)
    input  logic        tex_fifo_req,
    input  logic [31:0] tex_fifo_wdata,
    output logic        tex_fifo_ack,

    // Configuration register writes (0x9C00_0000..0x9C00_000F, LE32)
    input  logic        cfg_we,
    input  logic [1:0]  cfg_addr,
    input  logic [31:0] cfg_wdata,

    // Buffered Real3D PPC bus port (cull_lo region 2'd0, cull_hi region 2'd1, poly_ram region 2'd2)
    input  logic        upd_bus_req,
    input  logic        upd_bus_we,
    input  logic [1:0]  upd_bus_region,
    input  logic [19:0] upd_bus_addr,
    input  logic [3:0]  upd_bus_be,
    input  logic [31:0] upd_bus_wdata,
    output logic        upd_bus_ack,
    output logic [31:0] upd_bus_rdata,

    // External Real3D host backing memory port (r3d_mem regions 0, 1, 2, 4, 5)
    output logic        fifo_mem_req,
    output logic        fifo_mem_we,
    output logic [2:0]  fifo_mem_region,
    output logic [22:0] fifo_mem_addr,
    output logic [3:0]  fifo_mem_be,
    // Region 5 transfers an aligned two-word update in one request.
    // Other regions use bits 31:0 only, with their usual byte enables.
    output logic [63:0] fifo_mem_wdata,
    input  logic        fifo_mem_ack,
    input  logic [63:0] fifo_mem_rdata,

    // Tilegen & JTAG sync inputs
    input  logic        tg_ping_pong_flip,
    input  logic        tg_draw_frame_pulse,
    input  logic        tg_vbl,
    input  logic        block_culling,
    input  logic [3:0]  tg_live_order,

    // r3d_top control & status interface
    output logic        txup_start,
    output logic [23:0] txup_vrom_addr,
    output logic        txup_src_fifo,
    output logic        txup_direct_en,
    output logic [31:0] txup_direct_hdr,
    input  logic        txup_busy,
    input  logic        txup_done,

    output logic        r3d_frame_start,
    output logic        r3d_block_culling,
    output logic [3:0]  fb_frame_order,
    output logic        fb_pending,
    input  logic        r3d_frame_busy,
    input  logic [31:0] los_val [0:3],

    // Update-buffer configuration and debug
    output logic [31:0] cfg_pp_size,
    output logic [31:0] cfg_flags,
    output logic [31:0] cfg_pp_upd_size
);

    // -------------------------------------------------------------------------
    // Status / LOS counter and readback
    // -------------------------------------------------------------------------
    logic        ping_pong;
    logic        pp_flipped;
    logic        cmd_flush_seen;
    logic        tg_draw_frame_seen;
    logic        flush_pend;
    logic        render_pend;
    logic [22:0] tot_clks;
    logic        tot_div;

    always_comb begin
        case (stat_addr)
            4'h0:    stat_rdata = {6'b111111, ping_pong, 1'b1, ~r3d_frame_busy, tot_clks};
            4'h5:    stat_rdata = los_val[0];
            4'h6:    stat_rdata = los_val[1];
            4'h7:    stat_rdata = los_val[2];
            4'h8:    stat_rdata = los_val[3];
            default: stat_rdata = 32'hFFFF_FFFF;
        endcase
    end

    // -------------------------------------------------------------------------
    // 512-entry x 57-bit VROM / poly_ram Texture Port upload queue
    //   Entry format: {direct_hdr_en, direct_hdr[31:0], word_addr[23:0]}
    //   Step 1.0: 1 write pushes {0, 32'd0, {1'b0, wdata[22:0]}}
    //   Step 1.5: 3 writes (addr, hdr, third) push {1, hdr, addr[23:0]}
    //             (raw addr < 24'h10_0000 selects poly_ram, else VROM)
    // -------------------------------------------------------------------------
    logic [8:0]  q_rd, q_wr;
    logic [9:0]  q_cnt;
    logic        q_re;
    logic [56:0] q_rdata;
    logic [1:0]  vrom_port_idx;
    logic [23:0] vrom_port_w0;
    logic [31:0] vrom_port_w1;

    wire q_push = tex_port_we && (q_cnt < 10'd512) && (!step15 || vrom_port_idx == 2'd2);
    wire [56:0] q_wdata = step15 ? {1'b1, vrom_port_w1, vrom_port_w0}
                                 : {1'b0, 32'd0, 1'b0, tex_port_wdata[22:0]};
    assign tex_port_full = (q_cnt == 10'd512);

    m3_sdpram #(.WIDTH(57), .DEPTH(512)) u_tx_q (
        .clk   (clk),
        .we    (q_push),
        .waddr (q_wr),
        .wdata (q_wdata),
        .re    (q_re),
        .raddr (q_rd),
        .rdata (q_rdata)
    );

    // -------------------------------------------------------------------------
    // Drain / Render / Update-Buffer FSM
    // -------------------------------------------------------------------------
    typedef enum logic [3:0] {
        ST_IDLE           = 4'd0,
        ST_Q_WAIT_RAM     = 4'd1,
        ST_Q_RD           = 4'd2,
        ST_Q_WAIT         = 4'd3,
        ST_FIFO_WR        = 4'd4,
        ST_FIFO_RD        = 4'd5,
        ST_FIFO_PARSE     = 4'd6,
        ST_FIFO_WAIT      = 4'd7,
        ST_UPD_DIRECT     = 4'd8,
        ST_UPD_LOG        = 4'd9,
        ST_UPD_DRAIN_RD   = 4'd10,
        ST_UPD_DRAIN_WR   = 4'd11
    } state_t;

    state_t      state;
    logic [18:0] fifo_wr_ptr;
    logic [18:0] fifo_rd_ptr;
    logic [23:0] cur_pkt_words;
    logic [31:0] fifo_hdr0;
    logic        fifo_flushed_after_wr;
    logic [18:0] upd_wr_ptr;
    logic [18:0] upd_rd_ptr;
    logic        upd_drain_force;
    logic [18:0] upd_end;
    logic        upd_waiting;

    wire q_pop          = (state == ST_Q_RD);
    wire upd_draining   = (state == ST_UPD_DRAIN_RD) ||
                          (state == ST_UPD_DRAIN_WR);
    wire upd_logging    = state == ST_UPD_LOG;

    // A render can be waiting when the next upload starts. Stop replay
    // at the last submitted scene. Later pairs stay in the same ring for
    // the following frame. The high bit distinguishes full from empty.
    wire [18:0] upd_count = upd_wr_ptr - upd_rd_ptr;
    wire upd_empty = upd_rd_ptr == upd_wr_ptr;
    wire upd_full = upd_count >= 19'd262140;
    wire [18:0] upd_limit = (render_pend && !upd_waiting) ? upd_end : upd_wr_ptr;
    wire upd_replayed = upd_rd_ptr == upd_limit;
    wire upd_request = upd_bus_req && !upd_bus_ack;

    // After a flip the same pair of events takes effect at VBlank.
    wire cmd_now = cmd_flush_seen || cmd_flush_pulse;
    wire draw_now = tg_draw_frame_seen || tg_draw_frame_pulse;
    wire submit = !tg_ping_pong_flip && (tg_vbl || !pp_flipped) && cmd_now && draw_now;
    wire rearm_flush = (!pp_flipped && cmd_flush_pulse) ||
                       (q_cnt != 10'd0) || q_push ||
                       (tg_vbl && cmd_now);

    assign fb_pending = render_pend || submit;

    wire upd_buf_active = r3d_frame_busy || r3d_frame_start ||
                          (pp_flipped && (cfg_pp_upd_size > cfg_pp_size));

    always_ff @(posedge clk) begin
        if (rst) begin
            state              <= ST_IDLE;
            ping_pong          <= 1'b0;
            pp_flipped         <= 1'b0;
            cmd_flush_seen     <= 1'b0;
            tg_draw_frame_seen <= 1'b0;
            flush_pend         <= 1'b0;
            render_pend        <= 1'b0;
            tot_clks           <= 23'h7F_FFFF;
            tot_div            <= 1'b0;
            q_rd               <= 9'd0;
            q_wr               <= 9'd0;
            q_cnt              <= 10'd0;
            q_re               <= 1'b0;
            vrom_port_idx      <= 2'd0;
            vrom_port_w0       <= 24'd0;
            vrom_port_w1       <= 32'd0;
            fifo_wr_ptr        <= 19'd0;
            fifo_rd_ptr        <= 19'd0;
            cur_pkt_words      <= 24'd0;
            fifo_hdr0          <= 32'd0;
            fifo_flushed_after_wr <= 1'b0;
            upd_wr_ptr         <= 19'd0;
            upd_rd_ptr         <= 19'd0;
            upd_drain_force    <= 1'b0;
            upd_end            <= 19'd0;
            upd_waiting        <= 1'b0;
            upd_bus_ack        <= 1'b0;
            upd_bus_rdata      <= 32'd0;
            fifo_mem_req       <= 1'b0;
            fifo_mem_we        <= 1'b0;
            fifo_mem_region    <= 3'd4;
            fifo_mem_addr      <= 23'd0;
            fifo_mem_be        <= 4'hF;
            fifo_mem_wdata     <= 64'd0;
            tex_fifo_ack       <= 1'b0;
            txup_start         <= 1'b0;
            txup_vrom_addr     <= 24'd0;
            txup_src_fifo      <= 1'b0;
            txup_direct_en     <= 1'b0;
            txup_direct_hdr    <= 32'd0;
            r3d_frame_start    <= 1'b0;
            r3d_block_culling  <= 1'b0;
            fb_frame_order     <= '0;
            cfg_pp_size        <= 32'd0;
            cfg_flags          <= 32'd0;
            cfg_pp_upd_size    <= 32'd0;
        end else begin
            // Single-cycle output pulses
            q_re            <= 1'b0;
            tex_fifo_ack    <= 1'b0;
            upd_bus_ack     <= 1'b0;
            txup_start      <= 1'b0;
            r3d_frame_start <= 1'b0;

            // Track whether a command-port flush (0x8800_0000) has arrived
            // since the last accepted CPU Texture FIFO word write.
            if (cmd_flush_pulse)   fifo_flushed_after_wr <= 1'b1;
            else if (tex_fifo_ack) fifo_flushed_after_wr <= 1'b0;

            // Configuration registers (0x9C00_0000..0x9C00_000F)
            if (cfg_we) begin
                case (cfg_addr)
                    2'd0:    cfg_pp_size     <= cfg_wdata;
                    2'd1:    cfg_flags       <= cfg_wdata;
                    2'd2:    cfg_pp_upd_size <= cfg_wdata;
                    default: ;
                endcase
            end

            // Real3D status tot_clks (~33 MHz = clk/2 while rendering)
            if (r3d_frame_start) begin
                tot_clks <= 23'd0;
                tot_div  <= 1'b0;
            end else if (r3d_frame_busy) begin
                tot_div <= ~tot_div;
                if (tot_div && tot_clks < 23'h7F_FFFF)
                    tot_clks <= tot_clks + 23'd1;
            end

            // Queue pointer/count accounting and Step 1.5 3-word accumulation
            if (!step15) begin
                vrom_port_idx <= 2'd0;
            end else if (tex_port_we && !tex_port_full) begin
                if (vrom_port_idx == 2'd0) begin
                    vrom_port_w0  <= tex_port_wdata[23:0];
                    vrom_port_idx <= 2'd1;
                end else if (vrom_port_idx == 2'd1) begin
                    vrom_port_w1  <= tex_port_wdata;
                    vrom_port_idx <= 2'd2;
                end else begin
                    vrom_port_idx <= 2'd0;
                end
            end
            if (q_push) q_wr <= q_wr + 9'd1;
            if (q_pop)  q_rd <= q_rd + 9'd1;
            case ({q_push, q_pop})
                2'b10:   q_cnt <= q_cnt + 10'd1;
                2'b01:   q_cnt <= q_cnt - 10'd1;
                default: ;
            endcase

            // Frame / ping-pong / flush event tracking
            cmd_flush_seen     <= cmd_now && !submit;
            tg_draw_frame_seen <= draw_now && !submit;
            if (tg_ping_pong_flip) begin
                if (!r3d_frame_busy && !txup_busy && !r3d_frame_start && !txup_start &&
                    !flush_pend && !render_pend && !upd_draining && !upd_logging && upd_empty) begin
                    ping_pong          <= ~ping_pong;
                    pp_flipped         <= 1'b1;
                    cmd_flush_seen     <= 1'b0;
                    tg_draw_frame_seen <= 1'b0;
                end
            end else if (tg_vbl) begin
                pp_flipped <= 1'b0;
                if (upd_logging || !upd_empty) upd_drain_force <= 1'b1;
                if (cmd_now || q_cnt != 10'd0 || q_push) flush_pend <= 1'b1;
            end else if (!pp_flipped && cmd_flush_pulse) begin
                flush_pend <= 1'b1;
            end

            // The bus can be a store ahead of the memory port. Count
            // that pair now. If another access was already waiting on
            // the bus, close the submission when we acknowledge it.
            // A newer complete submission can replace a pending one.
            // Mercury's mode and the foreground planes belong to this
            // scene. Both can change while writes are still draining.
            if (submit) begin
                render_pend       <= 1'b1;
                r3d_block_culling <= block_culling;
                fb_frame_order    <= tg_live_order;
            end
            if (submit || (upd_waiting && upd_bus_ack)) begin
                upd_end <= upd_wr_ptr + 19'(upd_logging);
                upd_waiting <= submit && upd_request;
            end

            // Drain / FIFO write / Update-Buffer / Render FSM
            unique case (state)
                ST_IDLE: begin
                    fifo_mem_req <= 1'b0;
                    fifo_mem_we  <= 1'b0;
                    // 1. Service incoming CPU Texture FIFO writes first
                    if (tex_fifo_req && !tex_fifo_ack) begin
                        if (fifo_wr_ptr < 19'd262144) begin
                            fifo_mem_req    <= 1'b1;
                            fifo_mem_we     <= 1'b1;
                            fifo_mem_region <= 3'd4;
                            fifo_mem_addr   <= {5'd0, fifo_wr_ptr[17:0]};
                            fifo_mem_be     <= 4'hF;
                            fifo_mem_wdata  <= {32'd0, tex_fifo_wdata};
                            state           <= ST_FIFO_WR;
                        end else begin
                            // FIFO full: acknowledge and drop to avoid bus hang
                            tex_fifo_ack <= 1'b1;
                        end
                    // 2. Replay up to the submitted boundary when idle
                    end else if (!r3d_frame_busy && !r3d_frame_start && !txup_busy &&
                                 !upd_replayed &&
                                 (upd_drain_force || !pp_flipped ||
                                  (upd_request && (!upd_bus_we || upd_full)))) begin
                        // Start at the oldest pair still in the ring.
                        fifo_mem_req    <= 1'b1;
                        fifo_mem_we     <= 1'b0;
                        fifo_mem_region <= 3'd5;
                        fifo_mem_addr   <= {4'd0, upd_rd_ptr[17:0], 1'b0};
                        fifo_mem_be     <= 4'hF;
                        state           <= ST_UPD_DRAIN_RD;
                    // 3. While busy we can still log later stores. When
                    // idle, launch the pending scene before another
                    // access can change its culling or polygon data.
                    end else if (upd_request && (r3d_frame_busy || !render_pend || upd_waiting)) begin
                        if (upd_bus_we) begin
                            if (upd_buf_active || !upd_empty) begin
                                if (!upd_full) begin
                                    fifo_mem_req    <= 1'b1;
                                    fifo_mem_we     <= 1'b1;
                                    fifo_mem_region <= 3'd5;
                                    fifo_mem_addr   <= {4'd0, upd_wr_ptr[17:0], 1'b0};
                                    fifo_mem_be     <= 4'hF;
                                    fifo_mem_wdata  <= {upd_bus_wdata, 6'd0, upd_bus_be,
                                                        upd_bus_region, upd_bus_addr};
                                    upd_bus_ack     <= 1'b1;
                                    state           <= ST_UPD_LOG;
                                end
                                // else: buffer full while busy -> stall until idle drain
                            end else begin
                                fifo_mem_req    <= 1'b1;
                                fifo_mem_we     <= 1'b1;
                                fifo_mem_region <= {1'b0, upd_bus_region};
                                fifo_mem_addr   <= {3'd0, upd_bus_addr};
                                fifo_mem_be     <= upd_bus_be;
                                upd_bus_ack     <= 1'b1;
                                fifo_mem_wdata  <= {32'd0, upd_bus_wdata};
                                state           <= ST_UPD_DIRECT;
                            end
                        end else if (upd_empty) begin
                            fifo_mem_req    <= 1'b1;
                            fifo_mem_we     <= 1'b0;
                            fifo_mem_region <= {1'b0, upd_bus_region};
                            fifo_mem_addr   <= {3'd0, upd_bus_addr};
                            fifo_mem_be     <= 4'hF;
                            fifo_mem_wdata  <= 64'd0;
                            state           <= ST_UPD_DIRECT;
                        end
                        // else: read-after-write while busy -> stall until idle drain
                    // 4. Flush texture upload queue / CPU FIFO when updates are drained
                    end else if ((flush_pend || tex_port_full) && !txup_busy && !r3d_frame_busy && upd_replayed) begin
                        if (q_cnt != 10'd0) begin
                            q_re  <= 1'b1;
                            state <= ST_Q_WAIT_RAM;
                        end else if (fifo_rd_ptr == fifo_wr_ptr) begin
                            fifo_wr_ptr <= 19'd0;
                            fifo_rd_ptr <= 19'd0;
                            flush_pend  <= rearm_flush;
                        end else if (fifo_rd_ptr + 19'd2 < fifo_wr_ptr) begin
                            state <= ST_FIFO_RD;
                        end else begin
                            // 1..2 unread header words waiting for payload: preserve pointers.
                            flush_pend <= rearm_flush;
                        end
                    // 5. A new submission on this clock moves the boundary
                    end else if (!flush_pend && render_pend && !txup_busy && !r3d_frame_busy &&
                                 upd_replayed && !upd_waiting && !submit) begin
                        render_pend <= 1'b0;
                        r3d_frame_start <= 1'b1;
                    end
                end

                ST_UPD_DIRECT: begin
                    if (fifo_mem_ack) begin
                        fifo_mem_req <= 1'b0;
                        fifo_mem_we  <= 1'b0;
                        if (!fifo_mem_we) upd_bus_rdata <= fifo_mem_rdata[31:0];
                        upd_bus_ack  <= !fifo_mem_we;
                        state        <= ST_IDLE;
                    end
                end

                ST_UPD_LOG: begin
                    if (fifo_mem_ack) begin
                        fifo_mem_req <= 1'b0;
                        fifo_mem_we  <= 1'b0;
                        upd_wr_ptr   <= upd_wr_ptr + 19'd1;
                        state        <= ST_IDLE;
                    end
                end

                ST_UPD_DRAIN_RD: begin
                    if (fifo_mem_ack) begin
                        fifo_mem_req    <= 1'b1;
                        fifo_mem_we     <= 1'b1;
                        fifo_mem_region <= {1'b0, fifo_mem_rdata[21:20]};
                        fifo_mem_addr   <= {3'd0, fifo_mem_rdata[19:0]};
                        fifo_mem_be     <= fifo_mem_rdata[25:22];
                        fifo_mem_wdata  <= {32'd0, fifo_mem_rdata[63:32]};
                        state           <= ST_UPD_DRAIN_WR;
                    end
                end

                ST_UPD_DRAIN_WR: begin
                    if (fifo_mem_ack) begin
                        logic [18:0] next_ptr;
                        next_ptr = upd_rd_ptr + 19'd1;
                        fifo_mem_we <= 1'b0;
                        upd_rd_ptr <= next_ptr;
                        if (next_ptr != upd_limit) begin
                            fifo_mem_region <= 3'd5;
                            fifo_mem_addr   <= {4'd0, next_ptr[17:0], 1'b0};
                            fifo_mem_be     <= 4'hF;
                            state           <= ST_UPD_DRAIN_RD;
                        end else begin
                            fifo_mem_req    <= 1'b0;
                            upd_drain_force <= 1'b0;
                            state           <= ST_IDLE;
                        end
                    end
                end

                ST_FIFO_WR: begin
                    if (fifo_mem_ack) begin
                        fifo_mem_req <= 1'b0;
                        fifo_mem_we  <= 1'b0;
                        fifo_wr_ptr  <= fifo_wr_ptr + 19'd1;
                        tex_fifo_ack <= 1'b1;
                        state        <= ST_IDLE;
                    end
                end

                ST_Q_WAIT_RAM: begin
                    // Allow 1 cycle for m3_sdpram registered read output to settle
                    state <= ST_Q_RD;
                end

                ST_Q_RD: begin
                    // q_rdata = {direct_hdr_en, direct_hdr[31:0], word_addr[23:0]}
                    txup_direct_en  <= q_rdata[56];
                    txup_direct_hdr <= q_rdata[55:24];
                    txup_vrom_addr  <= q_rdata[56] ? q_rdata[23:0] : {1'b0, q_rdata[22:0]};
                    txup_src_fifo   <= 1'b0;
                    txup_start      <= 1'b1;
                    state           <= ST_Q_WAIT;
                end

                ST_Q_WAIT: begin
                    if (txup_done) state <= ST_IDLE;
                end

                ST_FIFO_RD: begin
                    if (!fifo_mem_req) begin
                        if (fifo_rd_ptr == fifo_wr_ptr) begin
                            fifo_wr_ptr <= 19'd0;
                            fifo_rd_ptr <= 19'd0;
                            flush_pend  <= rearm_flush;
                            state       <= ST_IDLE;
                        end else if (fifo_rd_ptr + 19'd2 < fifo_wr_ptr) begin
                            fifo_mem_req    <= 1'b1;
                            fifo_mem_we     <= 1'b0;
                            fifo_mem_region <= 3'd4;
                            fifo_mem_addr   <= {5'd0, fifo_rd_ptr[17:0]};
                            fifo_mem_be     <= 4'hF;
                        end else begin
                            // 1..2 trailing words: discard if the CPU already closed the batch
                            // with 0x8800_0000; preserve otherwise for in-flight headers.
                            if (fifo_flushed_after_wr) begin
                                fifo_wr_ptr <= 19'd0;
                                fifo_rd_ptr <= 19'd0;
                            end
                            flush_pend <= rearm_flush;
                            state      <= ST_IDLE;
                        end
                    end else if (fifo_mem_ack) begin
                        fifo_mem_req <= 1'b0;
                        fifo_hdr0    <= fifo_mem_rdata[31:0];
                        state        <= ST_FIFO_PARSE;
                    end
                end

                ST_FIFO_PARSE: begin
                    logic [24:0] sum_h;
                    logic [23:0] pkt_words;
                    logic [23:0] avail_words;
                    sum_h       = 25'd2 + {1'b0, fifo_hdr0[24:1]};
                    pkt_words   = {2'd0, sum_h[23:2]};
                    avail_words = {5'd0, fifo_wr_ptr} - {5'd0, fifo_rd_ptr};
                    if ((fifo_hdr0[31:25] != 7'd0) || (pkt_words < 24'd2) ||
                        ({5'd0, fifo_rd_ptr} + pkt_words > 24'd262144)) begin
                        fifo_wr_ptr <= 19'd0;
                        fifo_rd_ptr <= 19'd0;
                        flush_pend  <= rearm_flush;
                        state       <= ST_IDLE;
                    end else if ((pkt_words > avail_words) &&
                                 !(fifo_flushed_after_wr && (pkt_words == avail_words + 24'd1))) begin
                        // Valid header whose payload is still arriving via CPU/DMA: preserve pointers.
                        flush_pend <= rearm_flush;
                        state      <= ST_IDLE;
                    end else begin
                        cur_pkt_words   <= pkt_words;
                        txup_direct_en  <= 1'b0;
                        txup_direct_hdr <= 32'd0;
                        txup_vrom_addr  <= {6'd0, fifo_rd_ptr[17:0]};
                        txup_src_fifo   <= 1'b1;
                        txup_start      <= 1'b1;
                        state           <= ST_FIFO_WAIT;
                    end
                end

                ST_FIFO_WAIT: begin
                    if (txup_done) begin
                        if ({5'd0, fifo_rd_ptr} + cur_pkt_words >= {5'd0, fifo_wr_ptr}) begin
                            fifo_wr_ptr <= 19'd0;
                            fifo_rd_ptr <= 19'd0;
                            flush_pend  <= rearm_flush;
                            state       <= ST_IDLE;
                        end else begin
                            fifo_rd_ptr <= fifo_rd_ptr + cur_pkt_words[18:0];
                            state       <= ST_FIFO_RD;
                        end
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
