// SPDX-License-Identifier: GPL-3.0-or-later
// Clean-room Sega Model 3 Step 1.0 4-layer Tilegen + 424-line raster timing +
// 2D/3D compositor.
//
// Internal word endianness: 32-bit little-endian (PPC BE writes are swapped).
// Each compositor plane (above or below 3D) uses two 512 x 32-bit pages
// in M20K ({generation, R8, G8, B8}).
//
// VRAM word offsets (inside 1 MiB Tilegen VRAM, 18-bit word address):
//   0x00000..0x3D7FF: Tile patterns (4bpp=8 words/tile, 8bpp=16 words/tile)
//   0x3D800..0x3DBFF: Line scroll tables (4 layers x 256 words)
//   0x3DC00..0x3DDFF: Per-line stencil mask table (512 words; [31:16]=A, [15:0]=B)
//   0x3E000..0x3FFFF: Name tables (4 layers x 2048 words; 32 pairs x 64 rows)

module m3_tilegen #(
    // The local palette accepts a request every clock, with a registered
    // response one cycle later. The external bus uses held requests.
    parameter bit STREAM_PALETTE = 1'b0,
    parameter bit LATCH_DISPLAY = 1'b0
) (
    input  logic        clk,
    input  logic        rst,

    // Register port (0xF1180000..0xF118007F, reg_addr = offset[7:2], 32b LE)
    input  logic        reg_req,
    input  logic        reg_we,
    input  logic [4:0]  reg_addr,
    input  logic [31:0] reg_wdata,
    output logic [31:0] reg_rdata,

    // Side-effect pulses from register writes
    output logic [3:0]  tg_live_order,
    input  logic [3:0]  tg_scan_order,
    output logic        draw_frame_pulse, // write to reg 0x0C
    output logic        irq_ack_valid,    // write to reg 0x10
    output logic [7:0]  irq_ack_mask,

    // 424-line raster timing (1 pulse per horizontal line @ 24.39 kHz)
    input  logic        line_tick,
    output logic [8:0]  active_y,
    output logic        in_active,
    output logic        vblank,
    output logic        irq_vblank_end,   // transition 24 -> 25 (asserts 0x0D)
    output logic        ping_pong_flip,   // active_y == reg 0x08
    output logic        irq_vbl,          // start of active line 383 (asserts 0x02)

    // Scanline render trigger
    input  logic        line_start,
    input  logic [8:0]  line_y,
    output logic        line_busy,
    output logic        line_done,

    // External Tilegen VRAM read port (32-bit LE words)
    output logic        vram_req,
    output logic [17:0] vram_addr,
    input  logic        vram_ack,
    input  logic [31:0] vram_rdata,

    // External Palette RAM read port (15-bit index, 16-bit tBGR555 entry)
    output logic        pal_req,
    output logic [14:0] pal_addr,
    input  logic        pal_ack,
    input  logic [15:0] pal_rdata,

    // Scanout compositor read port (1-cycle registered latency)
    input  logic        comp_re,
    input  logic [8:0]  comp_x,
    input  logic        comp_page,
    input  logic [31:0] r3d_rgba, // straight-alpha 3D pixel {R8, G8, B8, A8}
    output logic [23:0] comp_rgb  // composited {R8, G8, B8}
);

    // -------------------------------------------------------------------------
    // Registers (0x00..0x7F -> 32 words)
    // -------------------------------------------------------------------------
    logic [31:0] regs [0:31];

    // Only the parallel display and raster taps need flip-flops. Keep
    // CPU readback for all 32 words in a single asynchronous MLAB bank.
    // Invalidate on reset without clearing the memory itself.
    (* ramstyle = "MLAB" *) logic [31:0] readback [0:31];
    logic [31:0] written;
    always_ff @(posedge clk) begin
        if (rst) written <= '0;
        else if (reg_req && reg_we) written[reg_addr] <= 1'b1;
        if (!rst && reg_req && reg_we) readback[reg_addr] <= reg_wdata;
    end
    assign reg_rdata = written[reg_addr] ? readback[reg_addr] : 32'd0;
    assign tg_live_order = regs[5'h08][11:8];

    wire [8:0] pp_line = regs[5'h02][8:0]; // 0x08
    // A display scan can cross a guest blank. Keep its layer settings
    // together with its name tables. DE25 supplies the four plane
    // priorities for the chosen 3D surface. The CPU and raster continue to
    // use the live registers, including the ping-pong line above.
    logic [31:0] screen_layer [0:3];
    logic [31:0] screen_color [0:1];
    logic [7:0] screen_flags;
    always_ff @(posedge clk) begin
        if (line_start && line_y == 0) begin
            screen_flags <= {regs[5'h08][15:12], tg_scan_order};
            for (int i = 0; i < 4; i++) screen_layer[i] <= regs[24+i];
            for (int i = 0; i < 2; i++) screen_color[i] <= regs[16+i];
        end
    end
    wire [3:0] above3d = LATCH_DISPLAY ? screen_flags[3:0] : tg_live_order;
    wire [3:0] is4bit  = LATCH_DISPLAY ? screen_flags[7:4] : regs[5'h08][15:12];

    function automatic logic [7:0] col_off_chan(input logic pair_b, input logic [1:0] ch);
        logic [31:0] r;
        r = LATCH_DISPLAY ? screen_color[pair_b] : (pair_b ? regs[5'h11] : regs[5'h10]); // 0x44 / 0x40
        case (ch)
            2'd0:    col_off_chan = r[7:0];   // R
            2'd1:    col_off_chan = r[15:8];  // G
            default: col_off_chan = r[23:16]; // B
        endcase
    endfunction

    function automatic logic [31:0] layer_reg(input logic [1:0] l);
        layer_reg = LATCH_DISPLAY ? screen_layer[l] : regs[5'h18 + {3'd0, l}]; // 0x60, 0x64, 0x68, 0x6C
    endfunction

    function automatic logic [7:0] expand_ch(input logic [4:0] c5, input logic [7:0] off_s8);
        logic signed [10:0] base, off2, sum;
        base = {3'b000, c5, c5[4:2]};
        off2 = {{2{off_s8[7]}}, off_s8, 1'b0}; // 2 * int8_t
        sum  = base + off2;
        if (sum < 11'sd0)        expand_ch = 8'd0;
        else if (sum > 11'sd255) expand_ch = 8'd255;
        else                     expand_ch = sum[7:0];
    endfunction

    // Exact /255 for x in 0..65025 (zero divider)
    function automatic logic [7:0] div255_16(input logic [16:0] x);
        logic [17:0] t;
        t = {1'b0, x} + 18'd128;
        t = t + {8'd0, t[17:8]};
        div255_16 = (t[17:8] > 10'd255) ? 8'd255 : t[15:8];
    endfunction

    // -------------------------------------------------------------------------
    // Use spare M20K width for an opaque pixel's generation. Each
    // page advances independently. Tag zero is always transparent.
    // Scrub both layers on the first row after reset and before a tag
    // is reused. Other rows need no 496-cycle clear pass.
    // -------------------------------------------------------------------------
    logic        bot_we, top_we;
    logic [9:0]  buf_waddr;
    logic [31:0] buf_wdata, bot_rdata, top_rdata;
    logic [7:0] page_tag [0:1];
    logic [7:0] read_tag;

    m3_sdpram #(.WIDTH(32), .DEPTH(1024)) u_bot_buf (
        .clk   (clk),
        .we    (bot_we),
        .waddr (buf_waddr),
        .wdata (buf_wdata),
        .re    (comp_re),
        .raddr ({comp_page, comp_x}),
        .rdata (bot_rdata)
    );

    m3_sdpram #(.WIDTH(32), .DEPTH(1024)) u_top_buf (
        .clk   (clk),
        .we    (top_we),
        .waddr (buf_waddr),
        .wdata (buf_wdata),
        .re    (comp_re),
        .raddr ({comp_page, comp_x}),
        .rdata (top_rdata)
    );

    // 1-cycle registered compositor aligned with M20K read latency
    logic [31:0] comp_r3d_d;
    logic        comp_re_d;

    always_ff @(posedge clk) begin
        if (rst) begin
            comp_r3d_d <= 32'd0;
            comp_re_d  <= 1'b0;
            read_tag   <= 8'd0;
            comp_rgb   <= 24'd0;
        end else begin
            comp_re_d <= comp_re;
            if (comp_re) begin
                comp_r3d_d <= r3d_rgba;
                read_tag   <= page_tag[comp_page];
            end
            if (comp_re_d) begin
                logic [23:0] bg, mid;
                logic [7:0]  a3, ia3;
                bg  = read_tag != 0 && bot_rdata[31:24] == read_tag ? bot_rdata[23:0] : 24'd0;
                a3  = comp_r3d_d[7:0];
                ia3 = 8'd255 - a3;
                if (read_tag != 0 && top_rdata[31:24] == read_tag) begin
                    comp_rgb <= top_rdata[23:0];
                end else if (a3 == 8'd255) begin
                    comp_rgb <= comp_r3d_d[31:8];
                end else if (a3 == 8'd0) begin
                    comp_rgb <= bg;
                end else begin
                    mid[23:16] = div255_16({1'b0, {8'd0, comp_r3d_d[31:24]} * {8'd0, a3}} + {1'b0, {8'd0, bg[23:16]} * {8'd0, ia3}});
                    mid[15:8]  = div255_16({1'b0, {8'd0, comp_r3d_d[23:16]} * {8'd0, a3}} + {1'b0, {8'd0, bg[15:8]}  * {8'd0, ia3}});
                    mid[7:0]   = div255_16({1'b0, {8'd0, comp_r3d_d[15:8]}  * {8'd0, a3}} + {1'b0, {8'd0, bg[7:0]}   * {8'd0, ia3}});
                    comp_rgb   <= mid;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // 424-line raster timer (0..24 top border, 25..408 active, 409..423 bottom/vsync)
    // -------------------------------------------------------------------------
    logic [8:0] raster_line;
    assign in_active = (raster_line >= 9'd25) && (raster_line <= 9'd408);
    assign vblank    = !in_active;
    assign active_y  = in_active ? (raster_line - 9'd25) : 9'd0;

    // -------------------------------------------------------------------------
    // Scanline renderer FSM
    // -------------------------------------------------------------------------
    typedef enum logic [3:0] {
        ST_IDLE     = 4'd0,
        ST_CLEAR    = 4'd1,
        ST_RD_MASK  = 4'd2,
        ST_RD_SCR   = 4'd3,
        ST_PAIR_CHK = 4'd4,
        ST_RD_NT    = 4'd5,
        ST_RD_PAT   = 4'd6,
        ST_PAT_HOLD = 4'd7,
        ST_DONE     = 4'd8
    } state_t;

    state_t      state;
    logic [8:0]  cur_y;
    logic [9:0]  cur_x;
    logic        cur_pair;     // 0 = Pair B (layers 2,3), 1 = Pair A (layers 0,1)
    logic [31:0] mask_word;
    logic [8:0]  scr_x [0:3];
    logic [1:0]  scr_idx;
    logic [1:0]  layer_idx;
    logic [3:0]  h_cur, h_last;
    logic [2:0]  v_fine;
    logic [31:0] nt_word;
    logic [31:0] held_word;

    // Emit one pattern word while fetching the next. If the next read
    // returns early, ST_PAT_HOLD keeps its data and the fetch position.
    logic        emitting, emit_four, emit_pb, emit_above;
    logic [31:0] emit_word;
    logic [14:4] emit_base;
    logic [8:0]  emit_x;
    logic [2:0]  emit_pos, emit_last;
    wire emit_take = STREAM_PALETTE || (pal_req && pal_ack);
    wire emit_ready = !emitting || (emit_take && (emit_pos == emit_last || emit_x == 9'd495));

    // Accompany a palette request through the registered output and RAM.
    logic [8:0] issue_x, return_x;
    logic issue_pb, return_pb, issue_above, return_above;
    wire [8:0] pal_x = STREAM_PALETTE ? return_x : emit_x;
    wire pal_pb = STREAM_PALETTE ? return_pb : emit_pb;
    wire pal_above = STREAM_PALETTE ? return_above : emit_above;

    assign line_busy = (state != ST_IDLE);

    // Mask bit helper (screen-space MSB-first: x=0..31 -> bit 15)
    function automatic logic mask_at(input logic [15:0] pmask, input logic [8:0] px);
        mask_at = pmask[4'd15 - px[8:5]];
    endfunction

    // One name word covers two adjacent tiles. Each row consumes
    // one pattern word per 4-bit tile, or two per 8-bit tile.
    function automatic logic [17:0] pattern_addr(
        input logic [31:0] names, input logic [1:0] idx,
        input logic [2:0] row, input logic narrow
    );
        logic [15:0] sel;
        sel = (narrow ? idx[0] : idx[1]) ? names[15:0] : names[31:16];
        pattern_addr = narrow ? {sel[13:0], sel[15], row}
                              : {sel[13:0], row, idx[0]};
    endfunction

    wire [1:0]  prim_idx  = cur_pair ? 2'd0 : 2'd2;
    wire [15:0] cur_pmask = cur_pair ? mask_word[31:16] : mask_word[15:0];
    wire        four      = is4bit[layer_idx];
    wire [1:0]  pat_idx   = four ? {1'b0, h_cur[3]} : h_cur[3:2];
    wire [15:0] cur_tile  = h_cur[3] ? nt_word[15:0] : nt_word[31:16];

    always_ff @(posedge clk) begin
        if (rst) begin
            for (int i = 0; i < 32; i++) regs[i] <= 32'd0;
            draw_frame_pulse <= 1'b0;
            irq_ack_valid    <= 1'b0;
            irq_ack_mask     <= 8'd0;
            raster_line      <= 9'd0;
            irq_vblank_end   <= 1'b0;
            ping_pong_flip   <= 1'b0;
            irq_vbl          <= 1'b0;
            state            <= ST_IDLE;
            line_done        <= 1'b0;
            vram_req         <= 1'b0;
            vram_addr        <= 18'd0;
            pal_req          <= 1'b0;
            pal_addr         <= 15'd0;
            bot_we           <= 1'b0;
            top_we           <= 1'b0;
            buf_waddr        <= 10'd0;
            buf_wdata        <= 32'd0;
            page_tag[0]      <= 8'd0;
            page_tag[1]      <= 8'd0;
            cur_y            <= 9'd0;
            cur_x            <= 10'd0;
            cur_pair         <= 1'b0;
            mask_word        <= 32'd0;
            scr_idx          <= 2'd0;
            layer_idx        <= 2'd0;
            h_cur            <= 4'd0;
            h_last           <= 4'd0;
            v_fine           <= 3'd0;
            nt_word          <= 32'd0;
            emitting         <= 1'b0;
            for (int i = 0; i < 4; i++) scr_x[i] <= 9'd0;
        end else begin
            draw_frame_pulse <= 1'b0;
            irq_ack_valid    <= 1'b0;
            irq_vblank_end   <= 1'b0;
            ping_pong_flip   <= 1'b0;
            irq_vbl          <= 1'b0;
            line_done        <= 1'b0;
            bot_we           <= 1'b0;
            top_we           <= 1'b0;

            if (STREAM_PALETTE) begin
                issue_x      <= emit_x;
                issue_pb     <= emit_pb;
                issue_above  <= emit_above;
                return_x     <= issue_x;
                return_pb    <= issue_pb;
                return_above <= issue_above;
            end
            if (STREAM_PALETTE || pal_ack) pal_req <= 1'b0;
            if (emitting) begin
                if (STREAM_PALETTE || !pal_req) begin
                    pal_req <= 1'b1;
                    if (emit_four)
                        pal_addr <= {emit_base, emit_word[{~emit_pos, 2'b00} +: 4]};
                    else
                        pal_addr <= {emit_base[14:8], emit_word[{~emit_pos[1:0], 3'b000} +: 8]};
                end
                if (emit_take) begin
                    emit_x   <= emit_x + 9'd1;
                    emit_pos <= emit_pos + 3'd1;
                    if (emit_ready) emitting <= 1'b0;
                end
            end
            if (pal_ack && (STREAM_PALETTE || pal_req) &&
                !pal_rdata[15] && pal_x < 9'd496) begin
                buf_waddr <= {cur_y[0], pal_x};
                buf_wdata <= {page_tag[cur_y[0]],
                    expand_ch(pal_rdata[4:0],   col_off_chan(pal_pb, 2'd0)),
                    expand_ch(pal_rdata[9:5],   col_off_chan(pal_pb, 2'd1)),
                    expand_ch(pal_rdata[14:10], col_off_chan(pal_pb, 2'd2))};
                bot_we <= !pal_above;
                top_we <=  pal_above;
            end

            // Register writes
            if (reg_req && reg_we) begin
                regs[reg_addr] <= reg_wdata;
                if (reg_addr == 5'h03) draw_frame_pulse <= 1'b1; // 0x0C
                if (reg_addr == 5'h04) begin                     // 0x10
                    irq_ack_valid <= 1'b1;
                    irq_ack_mask  <= reg_wdata[7:0];
                end
            end

            // 424-line raster timer
            if (line_tick) begin
                logic [8:0] nxt_line;
                nxt_line = (raster_line == 9'd423) ? 9'd0 : (raster_line + 9'd1);
                raster_line <= nxt_line;
                if (nxt_line == 9'd25) begin
                    irq_vblank_end <= 1'b1; // end of VBlank -> asserts 0x0D
                end
                if (nxt_line >= 9'd25 && nxt_line <= 9'd408) begin
                    logic [8:0] ny;
                    ny = nxt_line - 9'd25;
                    if (ny == pp_line) ping_pong_flip <= 1'b1;
                    if (ny == 9'd383)  irq_vbl        <= 1'b1; // start of line 383 -> 0x02
                end
            end

            // Scanline renderer FSM
            unique case (state)
                ST_IDLE: begin
                    vram_req <= 1'b0;
                    pal_req  <= 1'b0;
                    if (line_start) begin
                        cur_y <= line_y;
                        cur_x <= 10'd0;
                        if (page_tag[line_y[0]] == 0 || &page_tag[line_y[0]]) begin
                            page_tag[line_y[0]] <= 8'd1;
                            state <= ST_CLEAR;
                        end else begin
                            page_tag[line_y[0]] <= page_tag[line_y[0]] + 8'd1;
                            vram_req  <= 1'b1;
                            vram_addr <= 18'h3DC00 + {9'd0, line_y};
                            state     <= ST_RD_MASK;
                        end
                    end
                end

                ST_CLEAR: begin
                    bot_we    <= 1'b1;
                    top_we    <= 1'b1;
                    buf_waddr <= {cur_y[0], cur_x[8:0]};
                    buf_wdata <= 32'd0;
                    if (cur_x == 10'd495) begin
                        cur_x    <= 10'd0;
                        vram_req <= 1'b1;
                        vram_addr<= 18'h3DC00 + {9'd0, cur_y}; // 0xF7000/4 + y
                        state    <= ST_RD_MASK;
                    end else begin
                        cur_x <= cur_x + 10'd1;
                    end
                end

                ST_RD_MASK: begin
                    if (vram_ack) begin
                        vram_req  <= 1'b0;
                        mask_word <= vram_rdata;
                        scr_idx   <= 2'd0;
                        state     <= ST_RD_SCR;
                    end
                end

                ST_RD_SCR: begin
                    logic [31:0] lr;
                    lr = layer_reg(scr_idx);
                    if (!vram_req) begin
                        if (lr[31] && lr[15]) begin
                            vram_req  <= 1'b1;
                            vram_addr <= 18'h3D800 + {8'd0, scr_idx, 8'd0} + {10'd0, cur_y[8:1]};
                        end else begin
                            scr_x[scr_idx] <= lr[8:0];
                            if (scr_idx == 2'd3) begin
                                cur_pair <= 1'b0; // Pair B first (2,3)
                                cur_x    <= 10'd0;
                                state    <= ST_PAIR_CHK;
                            end else begin
                                scr_idx <= scr_idx + 2'd1;
                            end
                        end
                    end else if (vram_ack) begin
                        vram_req       <= 1'b0;
                        scr_x[scr_idx] <= cur_y[0] ? vram_rdata[8:0] : vram_rdata[24:16];
                        if (scr_idx == 2'd3) begin
                            cur_pair <= 1'b0;
                            cur_x    <= 10'd0;
                            state    <= ST_PAIR_CHK;
                        end else begin
                            scr_idx <= scr_idx + 2'd1;
                        end
                    end
                end

                ST_PAIR_CHK: begin
                    logic [31:0] lr0, lr1, lsel;
                    logic        lsel_bit, m0, m1, msw;
                    logic [1:0]  lidx;
                    logic [8:0]  x_eff, pair_x, pair_y, cur_sx;
                    logic [4:0]  hs, he;

                    lr0 = layer_reg(prim_idx);
                    lr1 = layer_reg(prim_idx + 2'd1);
                    if (cur_x >= 10'd496 || (!lr0[31] && !lr1[31])) begin
                        if (!cur_pair) begin
                            cur_pair <= 1'b1; // move to Pair A (0,1)
                            cur_x    <= 10'd0;
                        end else begin
                            state <= ST_DONE;
                        end
                    end else begin
                        m0       = mask_at(cur_pmask, cur_x[8:0]);
                        m1       = mask_at(cur_pmask, cur_x[8:0] + 9'd15);
                        lsel_bit = m0 ? 1'b0 : 1'b1;
                        lidx     = prim_idx + {1'b0, lsel_bit};
                        lsel     = lsel_bit ? lr1 : lr0;
                        if (!lsel[31]) begin
                            // Selected layer disabled: skip to next 32-px boundary
                            cur_x <= cur_x + (10'd32 - {5'd0, cur_x[4:0]});
                        end else begin
                            msw    = (m0 != m1);
                            cur_sx = scr_x[lidx];
                            x_eff  = msw ? (cur_x[8:0] - 9'd16) : cur_x[8:0];
                            pair_x = x_eff + cur_sx;
                            pair_y = cur_y + lsel[24:16];
                            hs     = {1'b0, cur_x[3:0] + cur_sx[3:0]};
                            he     = msw ? (5'd16 - {1'b0, cur_x[3:0]}) : 5'd16;
                            if (hs >= he) begin
                                cur_x <= cur_x + (10'd32 - {5'd0, cur_x[4:0]});
                            end else begin
                                layer_idx <= lidx;
                                h_cur     <= hs[3:0];
                                h_last    <= msw ? ~cur_x[3:0] : 4'd15;
                                v_fine    <= pair_y[2:0];
                                vram_req  <= 1'b1;
                                vram_addr <= 18'h3E000 + {5'd0, lidx, 11'd0} + {7'd0, pair_y[8:3], pair_x[8:4]};
                                state     <= ST_RD_NT;
                            end
                        end
                    end
                end

                // Keep req asserted across words. Only advance the
                // address on ack, including the name-to-pattern turn.
                ST_RD_NT: begin
                    if (vram_ack) begin
                        nt_word   <= vram_rdata;
                        vram_addr <= pattern_addr(vram_rdata, pat_idx, v_fine, four);
                        state     <= ST_RD_PAT;
                    end
                end

                ST_RD_PAT, ST_PAT_HOLD: begin
                    if (state == ST_PAT_HOLD || vram_ack) begin
                        if (!emit_ready) begin
                            if (state == ST_RD_PAT) held_word <= vram_rdata;
                            vram_req <= 1'b0;
                            state    <= ST_PAT_HOLD;
                        end else begin
                            logic [3:0] word_last, last;
                            logic [9:0] next_x;
                            word_last = four ? {h_cur[3], 3'b111} : {h_cur[3:2], 2'b11};
                            last      = word_last < h_last ? word_last : h_last;
                            next_x    = cur_x + {6'd0, last - h_cur} + 10'd1;
                            emitting   <= 1'b1;
                            emit_word  <= state == ST_PAT_HOLD ? held_word : vram_rdata;
                            emit_base  <= cur_tile[14:4];
                            emit_four  <= four;
                            emit_pb    <= !cur_pair;
                            emit_above <= above3d[layer_idx];
                            emit_x     <= cur_x[8:0];
                            emit_pos   <= h_cur[2:0];
                            emit_last  <= last[2:0];
                            cur_x      <= next_x;
                            if (last == h_last || next_x >= 10'd496) begin
                                vram_req <= 1'b0;
                                state    <= ST_PAIR_CHK;
                            end else begin
                                h_cur     <= last + 4'd1;
                                vram_req  <= 1'b1;
                                vram_addr <= pattern_addr(nt_word, pat_idx + 2'd1, v_fine, four);
                                state     <= ST_RD_PAT;
                            end
                        end
                    end
                end

                // Wait for the final palette request to leave the port.
                ST_DONE: if (!emitting && !pal_req) begin
                    line_done <= 1'b1;
                    state     <= ST_IDLE;
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
