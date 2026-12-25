// SPDX-License-Identifier: GPL-3.0-or-later
// Clean-room Sega Model 3 Step 1.0 Real3D Host Interface & Coordinator.
//   - Status / LOS registers (0x8400_0000..0x8400_003F, LE32)
//   - Command port flush trigger (0x8800_0000)
//   - Single-word VROM texture upload queue (0x9000_0000, 64x24 M20K)
//   - CPU Texture FIFO writer & packet drainer (0x9400_0000 -> r3d_mem region 4)
//   - Configuration registers (0x9C00_0000..0x9C00_000F)
//   - Ping-pong / Tilegen draw-frame / VBlank synchronization for r3d_top

module m3_r3d_host (
    input  logic        clk,
    input  logic        rst,

    // Register reads (0x8400_0000..0x8400_003F, LE32)
    input  logic [3:0]  stat_addr,
    output logic [31:0] stat_rdata,

    // Command port flush pulse (0x8800_0000 write)
    input  logic        cmd_flush_pulse,

    // VROM texture port (0x9000_0000 write, LE32 word address)
    input  logic        tex_port_we,
    input  logic [23:0] tex_port_wdata,
    output logic        tex_port_full,

    // CPU Texture FIFO write (0x9400_0000 write, LE32, hold req until ack)
    input  logic        tex_fifo_req,
    input  logic [31:0] tex_fifo_wdata,
    output logic        tex_fifo_ack,

    // Configuration register writes (0x9C00_0000..0x9C00_000F, LE32)
    input  logic        cfg_we,
    input  logic [1:0]  cfg_addr,
    input  logic [31:0] cfg_wdata,

    // External tex_fifo backing memory port (r3d_mem region 4, 256K x 32-bit LE)
    output logic        fifo_mem_req,
    output logic        fifo_mem_we,
    output logic [17:0] fifo_mem_addr,
    output logic [31:0] fifo_mem_wdata,
    input  logic        fifo_mem_ack,
    input  logic [31:0] fifo_mem_rdata,

    // Tilegen & JTAG sync inputs
    input  logic        tg_ping_pong_flip,
    input  logic        tg_draw_frame_pulse,
    input  logic        tg_vbl,
    input  logic        block_culling,

    // r3d_top control & status interface
    output logic        txup_start,
    output logic [23:0] txup_vrom_addr,
    output logic        txup_src_fifo,
    input  logic        txup_busy,
    input  logic        txup_done,

    output logic        r3d_frame_start,
    input  logic        r3d_frame_busy,
    input  logic [31:0] los_val [0:3],

    // Exported config regs (for future update-buffer support / debug)
    output logic [31:0] cfg_pp_size,
    output logic [31:0] cfg_flags,
    output logic [31:0] cfg_pp_upd_size
);

    // -------------------------------------------------------------------------
    // Status / LOS counter and readback
    // -------------------------------------------------------------------------
    logic        ping_pong;
    logic        pp_flipped;
    logic        pp_flip_pend;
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
    // 64-entry x 24-bit VROM Texture Port upload queue (1 M20K)
    // -------------------------------------------------------------------------
    logic [5:0]  q_rd, q_wr;
    logic [6:0]  q_cnt;
    logic        q_re;
    logic [23:0] q_rdata;

    wire q_push = tex_port_we && (q_cnt < 7'd64);
    assign tex_port_full = (q_cnt == 7'd64);

    m3_sdpram #(.WIDTH(24), .DEPTH(64)) u_tx_q (
        .clk   (clk),
        .we    (q_push),
        .waddr (q_wr),
        .wdata ({1'b0, tex_port_wdata[22:0]}),
        .re    (q_re),
        .raddr (q_rd),
        .rdata (q_rdata)
    );

    // -------------------------------------------------------------------------
    // Drain / Render FSM
    // -------------------------------------------------------------------------
    typedef enum logic [3:0] {
        ST_IDLE       = 4'd0,
        ST_Q_WAIT_RAM = 4'd1,
        ST_Q_RD       = 4'd2,
        ST_Q_WAIT     = 4'd3,
        ST_FIFO_WR    = 4'd4,
        ST_FIFO_RD    = 4'd5,
        ST_FIFO_PARSE = 4'd6,
        ST_FIFO_WAIT  = 4'd7
    } state_t;

    state_t      state;
    logic [18:0] fifo_wr_ptr;
    logic [18:0] fifo_rd_ptr;
    logic [23:0] cur_pkt_words;
    logic [31:0] fifo_hdr0;

    wire q_pop = (state == ST_Q_RD);

    always_ff @(posedge clk) begin
        if (rst) begin
            state              <= ST_IDLE;
            ping_pong          <= 1'b0;
            pp_flipped         <= 1'b0;
            pp_flip_pend       <= 1'b0;
            cmd_flush_seen     <= 1'b0;
            tg_draw_frame_seen <= 1'b0;
            flush_pend         <= 1'b0;
            render_pend        <= 1'b0;
            tot_clks           <= 23'h7F_FFFF;
            tot_div            <= 1'b0;
            q_rd               <= 6'd0;
            q_wr               <= 6'd0;
            q_cnt              <= 7'd0;
            q_re               <= 1'b0;
            fifo_wr_ptr        <= 19'd0;
            fifo_rd_ptr        <= 19'd0;
            cur_pkt_words      <= 24'd0;
            fifo_hdr0          <= 32'd0;
            fifo_mem_req       <= 1'b0;
            fifo_mem_we        <= 1'b0;
            fifo_mem_addr      <= 18'd0;
            fifo_mem_wdata     <= 32'd0;
            tex_fifo_ack       <= 1'b0;
            txup_start         <= 1'b0;
            txup_vrom_addr     <= 24'd0;
            txup_src_fifo      <= 1'b0;
            r3d_frame_start    <= 1'b0;
            cfg_pp_size        <= 32'd0;
            cfg_flags          <= 32'd0;
            cfg_pp_upd_size    <= 32'd0;
        end else begin
            // Single-cycle output pulses
            q_re            <= 1'b0;
            tex_fifo_ack    <= 1'b0;
            txup_start      <= 1'b0;
            r3d_frame_start <= 1'b0;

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

            // Queue pointer/count accounting
            if (q_push) q_wr <= q_wr + 6'd1;
            if (q_pop)  q_rd <= q_rd + 6'd1;
            case ({q_push, q_pop})
                2'b10:   q_cnt <= q_cnt + 7'd1;
                2'b01:   q_cnt <= q_cnt - 7'd1;
                default: ;
            endcase

            // Frame / ping-pong / flush event tracking
            begin
                logic next_cmd_seen, next_tg_seen, next_pp_flip;
                logic r3d_idle_now;
                next_cmd_seen = cmd_flush_seen;
                next_tg_seen  = tg_draw_frame_seen;
                next_pp_flip  = pp_flipped;
                r3d_idle_now  = !r3d_frame_busy && !txup_busy && !r3d_frame_start && !txup_start &&
                                !flush_pend && !render_pend;

                if (cmd_flush_pulse)     next_cmd_seen = 1'b1;
                if (tg_draw_frame_pulse) next_tg_seen  = 1'b1;

                if (tg_ping_pong_flip) begin
                    if (r3d_idle_now) begin
                        ping_pong     <= ~ping_pong;
                        pp_flip_pend  <= 1'b0;
                        next_pp_flip   = 1'b1;
                        next_cmd_seen  = 1'b0;
                        next_tg_seen   = 1'b0;
                    end else begin
                        // Hold ping_pong steady while Real3D is rendering/uploading so
                        // the CPU does not overwrite dynamic poly_ram/cull_lo mid-frame.
                        pp_flip_pend  <= 1'b1;
                    end
                end else if (pp_flip_pend && r3d_idle_now) begin
                    ping_pong     <= ~ping_pong;
                    pp_flip_pend  <= 1'b0;
                    next_pp_flip   = 1'b1;
                    next_cmd_seen  = 1'b0;
                    next_tg_seen   = 1'b0;
                end else if (tg_vbl) begin
                    next_pp_flip = 1'b0;
                    if (next_cmd_seen) flush_pend <= 1'b1;
                    if (next_cmd_seen && next_tg_seen) begin
                        render_pend   <= 1'b1;
                        next_cmd_seen  = 1'b0;
                        next_tg_seen   = 1'b0;
                    end
                end else if (!next_pp_flip) begin
                    if (cmd_flush_pulse) flush_pend <= 1'b1;
                    if (next_cmd_seen && next_tg_seen) begin
                        render_pend   <= 1'b1;
                        next_cmd_seen  = 1'b0;
                        next_tg_seen   = 1'b0;
                    end
                end

                cmd_flush_seen     <= next_cmd_seen;
                tg_draw_frame_seen <= next_tg_seen;
                pp_flipped         <= next_pp_flip;
            end

            // Drain / FIFO write / Render FSM
            unique case (state)
                ST_IDLE: begin
                    fifo_mem_req <= 1'b0;
                    fifo_mem_we  <= 1'b0;
                    // Service incoming CPU Texture FIFO writes first when not draining
                    if (tex_fifo_req && !tex_fifo_ack) begin
                        if (fifo_wr_ptr < 19'd262144) begin
                            fifo_mem_req   <= 1'b1;
                            fifo_mem_we    <= 1'b1;
                            fifo_mem_addr  <= fifo_wr_ptr[17:0];
                            fifo_mem_wdata <= tex_fifo_wdata;
                            state          <= ST_FIFO_WR;
                        end else begin
                            // FIFO full: acknowledge and drop to avoid bus hang
                            tex_fifo_ack <= 1'b1;
                        end
                    end else if (flush_pend && !txup_busy && !r3d_frame_busy) begin
                        if (q_cnt != 7'd0) begin
                            q_re  <= 1'b1;
                            state <= ST_Q_WAIT_RAM;
                        end else if (fifo_wr_ptr > 19'd2) begin
                            fifo_rd_ptr <= 19'd0;
                            state       <= ST_FIFO_RD;
                        end else begin
                            fifo_wr_ptr <= 19'd0;
                            fifo_rd_ptr <= 19'd0;
                            flush_pend  <= 1'b0;
                        end
                    end else if (!flush_pend && render_pend && !txup_busy && !r3d_frame_busy) begin
                        render_pend <= 1'b0;
                        if (!block_culling) r3d_frame_start <= 1'b1;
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
                    // q_rdata now holds the popped VROM word address
                    txup_vrom_addr <= {1'b0, q_rdata[22:0]};
                    txup_src_fifo  <= 1'b0;
                    txup_start     <= 1'b1;
                    state          <= ST_Q_WAIT;
                end

                ST_Q_WAIT: begin
                    if (txup_done) state <= ST_IDLE;
                end

                ST_FIFO_RD: begin
                    if (!fifo_mem_req) begin
                        if (fifo_rd_ptr + 19'd2 < fifo_wr_ptr) begin
                            fifo_mem_req  <= 1'b1;
                            fifo_mem_we   <= 1'b0;
                            fifo_mem_addr <= fifo_rd_ptr[17:0];
                        end else begin
                            fifo_wr_ptr <= 19'd0;
                            fifo_rd_ptr <= 19'd0;
                            flush_pend  <= 1'b0;
                            state       <= ST_IDLE;
                        end
                    end else if (fifo_mem_ack) begin
                        fifo_mem_req <= 1'b0;
                        fifo_hdr0    <= fifo_mem_rdata;
                        state        <= ST_FIFO_PARSE;
                    end
                end

                ST_FIFO_PARSE: begin
                    logic [24:0] sum_h;
                    logic [23:0] pkt_words;
                    sum_h     = 25'd2 + {1'b0, fifo_hdr0[24:1]};
                    pkt_words = {2'd0, sum_h[23:2]};
                    if ((fifo_hdr0[31:25] != 7'd0) || (pkt_words == 24'd0) ||
                        ({5'd0, fifo_rd_ptr} + pkt_words > {5'd0, fifo_wr_ptr})) begin
                        fifo_wr_ptr <= 19'd0;
                        fifo_rd_ptr <= 19'd0;
                        flush_pend  <= 1'b0;
                        state       <= ST_IDLE;
                    end else begin
                        cur_pkt_words  <= pkt_words;
                        txup_vrom_addr <= {6'd0, fifo_rd_ptr[17:0]};
                        txup_src_fifo  <= 1'b1;
                        txup_start     <= 1'b1;
                        state          <= ST_FIFO_WAIT;
                    end
                end

                ST_FIFO_WAIT: begin
                    if (txup_done) begin
                        fifo_rd_ptr <= fifo_rd_ptr + cur_pkt_words[18:0];
                        state       <= ST_FIFO_RD;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
