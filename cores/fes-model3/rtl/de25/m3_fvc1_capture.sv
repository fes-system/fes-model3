// SPDX-License-Identifier: GPL-3.0-or-later
// Clean-room DE25 raw-frame FVC1 (BGRX8888) HPS DDR capture writer for Model 3.
// Emits 496x384 frames matching FES's shared CPU-HDMI capture window contract
// (3 x 2 MiB slots at word offset 0x000A_0000 = byte 0x00A0_0000, stride 200
// 128-bit words = 800 u32 words = 3,200 bytes/row, FVC1 magic, TRAILER+3
// stripe progress watermark every 16 lines, slot-0 TRAILER+4 RAST beacon).
// Single clock domain (clk); plugs directly into fes_de25_hps_window_capture.

module m3_fvc1_capture #(
    parameter int          FRAME_WIDTH  = 496,
    parameter int          FRAME_HEIGHT = 384,
    parameter logic [27:0] CAPTURE_BASE = 28'h000A_0000,
    parameter logic [27:0] SLOT_WORDS   = 28'h0002_0000,
    parameter logic [15:0] STRIDE_WORDS = 16'd200
) (
    input  logic         clk,
    input  logic         rst,

    // Composited RGB888 stream from model3_sys
    input  logic         vid_de,
    input  logic [8:0]   vid_x,
    input  logic [8:0]   vid_y,
    input  logic [23:0]  vid_rgb,
    input  logic         vid_frame_done,

    // Optional HDMI raster beacon (forwarded from fes_de25_min_scanout)
    input  logic         beacon_valid,
    input  logic [31:0]  beacon_word,

    // 64-bit monotonic timestamp clock
    input  logic [63:0]  clocks,

    // 128-bit Avalon-MM write master (to fes_de25_hps_window_capture)
    output logic [27:0]  cap_avm_address,
    output logic [7:0]   cap_avm_burstcount,
    output logic         cap_avm_write,
    output logic [127:0] cap_avm_writedata,
    output logic [15:0]  cap_avm_byteenable,
    input  logic         cap_avm_waitrequest,

    // Telemetry
    output logic [31:0]  cap_frame_count,
    output logic [1:0]   cap_last_slot,
    output logic [31:0]  cap_last_seq,
    output logic [31:0]  cap_dropped
);

    localparam logic [31:0] FVC1_MAGIC     = 32'h3143_5646; // "FVC1"
    localparam logic [31:0] RAST_MAGIC     = 32'h5241_5354; // "RAST"
    localparam int          BEATS_PER_LINE = FRAME_WIDTH / 4; // 124 beats (4 px/beat)
    localparam logic [9:0]  WIDTH_10       = 10'(FRAME_WIDTH);
    localparam logic [9:0]  HEIGHT_10      = 10'(FRAME_HEIGHT);
    localparam logic [15:0] WIDTH_16       = 16'(FRAME_WIDTH);
    localparam logic [15:0] HEIGHT_16      = 16'(FRAME_HEIGHT);
    localparam logic [6:0]  LAST_BEAT_7    = 7'(BEATS_PER_LINE - 1);

    // -------------------------------------------------------------------------
    // Dual-port ping-pong M20K line buffer (2 lines x 128 x 128-bit, 4 M20Ks)
    // -------------------------------------------------------------------------
    (* ramstyle = "M20K, no_rw_check" *) logic [127:0] line_buf [0:255];
    logic [127:0] line_buf_q;
    logic [95:0]  pack_data;

    // 2-entry pending line queue (one entry per ping-pong bank)
    logic       line_q_valid [0:1];
    logic [9:0] line_q_y     [0:1];
    logic       line_q_buf   [0:1];
    logic       q_wr, q_rd;

    logic [1:0]  slot;
    logic [31:0] seq;
    logic        frame_open, frame_valid, eof_valid, slot_dirty;
    logic        sof_pending, eof_pending;
    logic        beacon_pending;
    logic [31:0] beacon_latched;
    logic [63:0] frame_stamp;

    typedef enum logic [3:0] {
        ST_INIT_SETUP = 4'd0,
        ST_INIT_WRITE = 4'd1,
        ST_IDLE       = 4'd2,
        ST_SOF_WRITE  = 4'd3,
        ST_LINE_PREP  = 4'd4,
        ST_LINE_READ  = 4'd5,
        ST_LINE_BURST = 4'd6,
        ST_WRITE_ONE  = 4'd7
    } state_t;

    state_t      state;
    logic [1:0]  init_slot, init_word, sof_step, write_kind;
    logic [9:0]  active_y;
    logic        active_buf;
    logic [27:0] cur_addr;
    logic [6:0]  cur_beat, line_rem, burst_rem;

    function automatic logic [27:0] slot_offset(input logic [1:0] s);
        case (s)
            2'd0:    slot_offset = CAPTURE_BASE;
            2'd1:    slot_offset = CAPTURE_BASE + SLOT_WORDS;
            default: slot_offset = CAPTURE_BASE + {SLOT_WORDS[26:0], 1'b0};
        endcase
    endfunction

    wire [27:0] active_base   = slot_offset(slot);
    wire [27:0] init_base     = slot_offset(init_slot);
    wire [9:0]  progress_line = active_y + 10'd1;

    // Split bursts at 4 KiB (256 x 128-bit word) boundaries and cap at 64 beats
    wire [8:0]  page_space     = 9'd256 - {1'b0, cur_addr[7:0]};
    wire [6:0]  capped_rem     = (line_rem < 7'd64) ? line_rem : 7'd64;
    wire [6:0]  next_burst_len = ({2'd0, capped_rem} <= page_space) ? capped_rem : page_space[6:0];

    // Pixel packing into 128-bit BGRX8888 beat (LE32 0x00RRGGBB per lane)
    wire        px_valid       = vid_de && (vid_x < 9'(FRAME_WIDTH)) && (vid_y < 9'(FRAME_HEIGHT));
    wire        beat_we        = px_valid && (vid_x[1:0] == 2'd3);
    wire [6:0]  beat_idx       = vid_x[8:2];
    wire        frame_start    = beat_we && (vid_y == 9'd0) && (beat_idx == 7'd0);
    wire        last_line_beat = beat_we && (beat_idx == LAST_BEAT_7);
    wire [127:0] beat_wdata    = {{8'h00, vid_rgb}, pack_data};

    wire bank_in_use = (line_q_valid[0] && (line_q_buf[0] == vid_y[0])) ||
                       (line_q_valid[1] && (line_q_buf[1] == vid_y[0])) ||
                       ((state == ST_LINE_PREP || state == ST_LINE_READ || state == ST_LINE_BURST) &&
                        (active_buf == vid_y[0]));
    wire eof_busy = eof_pending || (state == ST_WRITE_ONE && (write_kind == 2'd1 || write_kind == 2'd2));
    wire drop_sof = beat_we && frame_start && eof_busy;
    wire drop_eof = (state == ST_IDLE) && eof_pending && !line_q_valid[q_rd] && !eof_valid;

    // Pure synchronous dual-port M20K RAM (write and read disjoint by bank_in_use)
    wire       line_wr_en   = !rst && !eof_busy && beat_we && (frame_start ? !bank_in_use : (frame_open && !bank_in_use && frame_valid));
    wire [7:0] line_wr_addr = {vid_y[0], beat_idx};
    wire [6:0] line_rd_beat = (state == ST_LINE_PREP) ? cur_beat :
                              (state == ST_LINE_READ) ? (cur_beat + 7'd1) :
                                                        (cur_beat + 7'd2);
    wire [7:0] line_rd_addr = {active_buf, line_rd_beat};
    wire       line_rd_en   = (state == ST_LINE_PREP) ||
                              ((state == ST_LINE_READ) && (burst_rem > 7'd1)) ||
                              ((state == ST_LINE_BURST) && !cap_avm_waitrequest && (burst_rem > 7'd2));

    always_ff @(posedge clk) begin
        if (line_wr_en) line_buf[line_wr_addr] <= beat_wdata;
        if (line_rd_en) line_buf_q <= line_buf[line_rd_addr];
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            pack_data          <= 96'd0;
            line_q_valid[0]    <= 1'b0;
            line_q_valid[1]    <= 1'b0;
            q_wr               <= 1'b0;
            q_rd               <= 1'b0;
            slot               <= 2'd0;
            seq                <= 32'd1;
            frame_open         <= 1'b0;
            frame_valid        <= 1'b0;
            eof_valid          <= 1'b0;
            slot_dirty         <= 1'b0;
            sof_pending        <= 1'b0;
            eof_pending        <= 1'b0;
            beacon_pending     <= 1'b0;
            beacon_latched     <= 32'd0;
            frame_stamp        <= 64'd0;
            state              <= ST_INIT_SETUP;
            init_slot          <= 2'd0;
            init_word          <= 2'd0;
            sof_step           <= 2'd0;
            write_kind         <= 2'd0;
            active_y           <= 10'd0;
            active_buf         <= 1'b0;
            cur_addr           <= 28'd0;
            cur_beat           <= 7'd0;
            line_rem           <= 7'd0;
            burst_rem          <= 7'd0;
            cap_avm_address    <= 28'd0;
            cap_avm_burstcount <= 8'd0;
            cap_avm_write      <= 1'b0;
            cap_avm_writedata  <= 128'd0;
            cap_avm_byteenable <= 16'd0;
            cap_frame_count    <= 32'd0;
            cap_last_slot      <= 2'd0;
            cap_last_seq       <= 32'd0;
            cap_dropped        <= 32'd0;
        end else begin
            // Accumulate 3 pixels before the 4th completes a 128-bit beat
            if (px_valid && (vid_x[1:0] != 2'd3)) begin
                pack_data[vid_x[1:0] * 32 +: 32] <= {8'h00, vid_rgb};
            end

            if (beacon_valid) begin
                beacon_pending <= 1'b1;
                beacon_latched <= beacon_word;
            end

            if (drop_sof || drop_eof) begin
                cap_dropped <= cap_dropped + {31'd0, drop_sof} + {31'd0, drop_eof};
            end

            // SOF / bank-hazard tracking
            if (beat_we) begin
                if (frame_start) begin
                    if (!eof_busy) begin
                        frame_open <= 1'b1;
                        if (!bank_in_use) begin
                            frame_valid <= 1'b1;
                            sof_pending <= 1'b1;
                            frame_stamp <= clocks;
                        end else begin
                            frame_valid <= 1'b0;
                            sof_pending <= 1'b0;
                        end
                    end
                end else if (bank_in_use && frame_open) begin
                    frame_valid <= 1'b0;
                    sof_pending <= 1'b0;
                end
            end

            if (last_line_beat && frame_open) begin
                if (!bank_in_use && !eof_busy && frame_valid && !line_q_valid[q_wr]) begin
                    line_q_valid[q_wr] <= 1'b1;
                    line_q_y[q_wr]     <= {1'b0, vid_y};
                    line_q_buf[q_wr]   <= vid_y[0];
                    q_wr               <= ~q_wr;
                end else begin
                    frame_valid <= 1'b0;
                    sof_pending <= 1'b0;
                end
            end

            if (vid_frame_done && frame_open) begin
                frame_open  <= 1'b0;
                eof_pending <= 1'b1;
                eof_valid   <= frame_valid && (!last_line_beat || (!bank_in_use && !eof_busy && !line_q_valid[q_wr]));
            end

            unique case (state)
                ST_INIT_SETUP: begin
                    cap_avm_write      <= 1'b1;
                    cap_avm_burstcount <= 8'd1;
                    cap_avm_writedata  <= 128'd0;
                    cap_avm_address    <= init_base + ((init_word == 2'd0) ? 28'h0001_FFFC :
                                                       (init_word == 2'd1) ? 28'h0001_FFFD :
                                                                             28'h0001_FFFE);
                    cap_avm_byteenable <= (init_word == 2'd2) ? ((init_slot == 2'd0) ? 16'hFFFF : 16'hFF00) : 16'hFFFF;
                    state              <= ST_INIT_WRITE;
                end

                ST_INIT_WRITE: begin
                    if (!cap_avm_waitrequest) begin
                        cap_avm_write <= 1'b0;
                        if (init_word == 2'd2) begin
                            init_word <= 2'd0;
                            if (init_slot == 2'd2) begin
                                state <= ST_IDLE;
                            end else begin
                                init_slot <= init_slot + 2'd1;
                                state     <= ST_INIT_SETUP;
                            end
                        end else begin
                            init_word <= init_word + 2'd1;
                            state     <= ST_INIT_SETUP;
                        end
                    end
                end

                ST_IDLE: begin
                    cap_avm_write <= 1'b0;
                    if (eof_pending && !line_q_valid[q_rd]) begin
                        eof_pending <= 1'b0;
                        if (eof_valid) begin
                            write_kind         <= 2'd1;
                            cap_avm_write      <= 1'b1;
                            cap_avm_burstcount <= 8'd1;
                            cap_avm_address    <= active_base + 28'h0001_FFFD;
                            cap_avm_byteenable <= 16'hFFFF;
                            cap_avm_writedata  <= {1'b1, 1'b1, HEIGHT_10, WIDTH_10, HEIGHT_10, seq, 32'd0, FVC1_MAGIC};
                            state              <= ST_WRITE_ONE;
                        end else if (slot_dirty) begin
                            write_kind         <= 2'd1;
                            cap_avm_write      <= 1'b1;
                            cap_avm_burstcount <= 8'd1;
                            cap_avm_address    <= active_base + 28'h0001_FFFD;
                            cap_avm_byteenable <= 16'hFFFF;
                            cap_avm_writedata  <= 128'd0;
                            state              <= ST_WRITE_ONE;
                        end else begin
                            seq         <= (seq == 32'hFFFF_FFFF) ? 32'd1 : (seq + 32'd1);
                        end
                    end else if (sof_pending) begin
                        sof_pending <= 1'b0;
                        if (frame_valid) begin
                            slot_dirty         <= 1'b1;
                            sof_step           <= 2'd0;
                            cap_avm_write      <= 1'b1;
                            cap_avm_burstcount <= 8'd1;
                            cap_avm_address    <= active_base + 28'h0001_FFFC;
                            cap_avm_byteenable <= 16'hFFFF;
                            cap_avm_writedata  <= 128'd0;
                            state              <= ST_SOF_WRITE;
                        end
                    end else if (beacon_pending) begin
                        beacon_pending     <= 1'b0;
                        write_kind         <= 2'd3;
                        cap_avm_write      <= 1'b1;
                        cap_avm_burstcount <= 8'd1;
                        cap_avm_address    <= CAPTURE_BASE + 28'h0001_FFFE;
                        cap_avm_byteenable <= 16'h00FF;
                        cap_avm_writedata  <= {64'd0, RAST_MAGIC, beacon_latched};
                        state              <= ST_WRITE_ONE;
                    end else if (line_q_valid[q_rd]) begin
                        if (!slot_dirty) begin
                            // SOF was cancelled before invalidating this slot; discard
                            // queued lines without modifying previously committed DDR slot.
                            line_q_valid[q_rd] <= 1'b0;
                            q_rd               <= ~q_rd;
                        end else begin
                            active_y   <= line_q_y[q_rd];
                            active_buf <= line_q_buf[q_rd];
                            cur_addr   <= active_base + ({{18{1'b0}}, line_q_y[q_rd]} * {12'd0, STRIDE_WORDS});
                            cur_beat   <= 7'd0;
                            line_rem   <= 7'(BEATS_PER_LINE);
                            state      <= ST_LINE_PREP;
                        end
                    end
                end

                ST_SOF_WRITE: begin
                    if (!cap_avm_waitrequest) begin
                        if (sof_step == 2'd0) begin
                            sof_step           <= 2'd1;
                            cap_avm_write      <= 1'b1;
                            cap_avm_burstcount <= 8'd1;
                            cap_avm_address    <= active_base + 28'h0001_FFFD;
                            cap_avm_byteenable <= 16'hFF00;
                            cap_avm_writedata  <= 128'd0;
                        end else if (sof_step == 2'd1) begin
                            sof_step           <= 2'd2;
                            cap_avm_write      <= 1'b1;
                            cap_avm_burstcount <= 8'd1;
                            cap_avm_address    <= active_base + 28'h0001_FFFE;
                            cap_avm_byteenable <= 16'hFF00;
                            cap_avm_writedata  <= {FVC1_MAGIC, seq, 64'd0};
                        end else if (sof_step == 2'd2) begin
                            sof_step           <= 2'd3;
                            cap_avm_write      <= 1'b1;
                            cap_avm_burstcount <= 8'd1;
                            cap_avm_address    <= active_base + 28'h0001_FFFD;
                            cap_avm_byteenable <= 16'hFF00;
                            cap_avm_writedata  <= {1'b1, 1'b1, HEIGHT_10, WIDTH_10, 10'd0, seq, 64'd0};
                        end else begin
                            cap_avm_write <= 1'b0;
                            state         <= ST_IDLE;
                        end
                    end
                end

                ST_LINE_PREP: begin
                    burst_rem          <= next_burst_len;
                    cap_avm_address    <= cur_addr;
                    cap_avm_burstcount <= {1'b0, next_burst_len};
                    cap_avm_byteenable <= 16'hFFFF;
                    state              <= ST_LINE_READ;
                end

                ST_LINE_READ: begin
                    cap_avm_write     <= 1'b1;
                    cap_avm_writedata <= line_buf_q;
                    state             <= ST_LINE_BURST;
                end

                ST_LINE_BURST: begin
                    if (!cap_avm_waitrequest) begin
                        if (line_rem == 7'd1) begin
                            cap_avm_write      <= 1'b0;
                            line_q_valid[q_rd] <= 1'b0;
                            q_rd               <= ~q_rd;
                            if (frame_valid && (active_y[3:0] == 4'hF || active_y == (HEIGHT_10 - 10'd1))) begin
                                write_kind         <= 2'd0;
                                cap_avm_write      <= 1'b1;
                                cap_avm_burstcount <= 8'd1;
                                cap_avm_address    <= active_base + 28'h0001_FFFD;
                                cap_avm_byteenable <= 16'hFF00;
                                cap_avm_writedata  <= {1'b1, 1'b1, HEIGHT_10, WIDTH_10, progress_line, seq, 64'd0};
                                state              <= ST_WRITE_ONE;
                            end else begin
                                state <= ST_IDLE;
                            end
                        end else if (burst_rem == 7'd1) begin
                            cap_avm_write <= 1'b0;
                            cur_addr      <= cur_addr + 28'd1;
                            cur_beat      <= cur_beat + 7'd1;
                            line_rem      <= line_rem - 7'd1;
                            state         <= ST_LINE_PREP;
                        end else begin
                            cur_addr          <= cur_addr + 28'd1;
                            cur_beat          <= cur_beat + 7'd1;
                            line_rem          <= line_rem - 7'd1;
                            burst_rem         <= burst_rem - 7'd1;
                            cap_avm_writedata <= line_buf_q;
                        end
                    end
                end

                ST_WRITE_ONE: begin
                    if (!cap_avm_waitrequest) begin
                        if (write_kind == 2'd1) begin
                            write_kind         <= 2'd2;
                            cap_avm_write      <= 1'b1;
                            cap_avm_burstcount <= 8'd1;
                            if (eof_valid) begin
                                cap_avm_address    <= active_base + 28'h0001_FFFC;
                                cap_avm_byteenable <= 16'hFFFF;
                                cap_avm_writedata  <= {frame_stamp, HEIGHT_16, WIDTH_16, seq};
                            end else begin
                                cap_avm_address    <= active_base + 28'h0001_FFFE;
                                cap_avm_byteenable <= 16'hFF00;
                                cap_avm_writedata  <= 128'd0;
                            end
                        end else begin
                            cap_avm_write <= 1'b0;
                            if (write_kind == 2'd2) begin
                                slot_dirty <= 1'b0;
                                if (eof_valid) begin
                                    cap_frame_count <= cap_frame_count + 32'd1;
                                    cap_last_slot   <= slot;
                                    cap_last_seq    <= seq;
                                end
                                slot <= (slot == 2'd2) ? 2'd0 : (slot + 2'd1);
                                seq  <= (seq == 32'hFFFF_FFFF) ? 32'd1 : (seq + 32'd1);
                            end
                            state <= ST_IDLE;
                        end
                    end
                end

                default: state <= ST_INIT_SETUP;
            endcase
        end
    end

endmodule
