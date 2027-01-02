// SPDX-License-Identifier: GPL-3.0-or-later
// Optional Model 3 digital sound board. The command stream is broadcast by
// the mainboard UART. The DSB2 CPU executes its own program from Bank B.
// Behaviour references:
//   MAME src/mame/sega/dsb2.cpp, dsb2_map, system_control_w and fifo_w
//   MAME src/mame/sega/dsbz80.cpp, dsbz80_map, dsbz80_io_map
//   Supermodel Src/Model3/DSB.cpp, CDSB1 / CDSB2::RunFrame and WriteMPEGFIFO
//   Supermodel Src/Model3/SoundBoard.cpp, CSoundBoard::WriteMIDIPort
module m3_dsb2 #(
    parameter int CLK_HZ = 100_000_000
) (
    input  logic clk, rst, enable, banked, dsb1_mode,
    input  logic midi_valid,
    input  logic [7:0] midi_data,

    input  logic scsp_req, scsp_we,
    input  logic [1:0] scsp_region, scsp_be,
    input  logic [23:1] scsp_addr,
    input  logic [15:0] scsp_wdata,
    output logic scsp_ack,

    output logic mem_req, mem_we,
    output logic [2:0] mem_region,
    output logic [23:1] mem_addr,
    output logic [1:0] mem_be,
    output logic [15:0] mem_wdata,
    input  logic mem_ack,
    input  logic [15:0] mem_rdata,

    input  logic signed [15:0] scsp_left, scsp_right,
    output logic signed [15:0] audio_left, audio_right
);
    // 11 MHz is the Supermodel estimate. Alternate half cycles on the
    // machine clock. Even the 66 MHz system bench has two idle clocks
    // between strobes, as required by the registered address path.
    localparam int DEN = CLK_HZ / 1_000_000;
    wire reset = rst || !enable;
    wire m68k_rst = reset || dsb1_mode;
    wire z80_rst = reset || !dsb1_mode;
    logic [6:0] phase;
    logic falling;
    wire [7:0] sum = {1'b0, phase} + 8'd22;
    wire edge_due = sum >= 8'(DEN);
    // ~1 MHz transaction cadence for fes_z80_fast (no T-state padding),
    // comparable to a ~4 MHz physical Z80 executing DSB1 firmware.
    localparam int Z80_DIV = CLK_HZ / 1_000_000;
    logic [$clog2(Z80_DIV)-1:0] z80_div;
    wire z80_tick = dsb1_mode && !reset && (z80_div == $bits(z80_div)'(Z80_DIV - 1));
    always_ff @(posedge clk) begin
        if (reset) begin
            phase <= '0;
            falling <= 1'b0;
            z80_div <= '0;
        end else begin
            phase <= edge_due ? 7'(sum - 8'(DEN)) : sum[6:0];
            falling <= falling ^ edge_due;
            z80_div <= (z80_div == $bits(z80_div)'(Z80_DIV - 1)) ? '0 : (z80_div + 1'b1);
        end
    end

    wire [23:1] addr;
    wire [15:0] dout;
    wire [2:0] fc;
    wire as_n, uds_n, lds_n, rw;
    wire data_oe, vma_n, e_clk, bg_n, reset_out, halt_out, bus_oe;
    logic [15:0] din;
    logic ack, timer_irq;
    wire bus = !as_n && (!uds_n || !lds_n);
    wire iack = !as_n && fc == 3'd7;
    wire access = !dsb1_mode && bus && !iack && !ack;
    wire [23:0] low_addr = {addr, 1'b1};
    wire ram = addr[23:17] == 7'h78;
    wire m68k_req = access && (ram || (rw && addr[23:17] == 0));

    // Z80 (DSB1) transaction signals.
    wire        z80_bus_req;
    wire [2:0]  z80_bus_kind;
    wire [3:0]  z80_bus_extra;
    wire [4:0]  z80_bus_delay;
    wire [15:0] z80_bus_addr;
    wire [7:0]  z80_bus_wdata;
    wire [15:0] z80_refresh_addr;
    wire        z80_halted, z80_illegal, z80_retired;
    wire [15:0] z80_retire_pc;
    wire [15:0] z80_dbg_pc, z80_dbg_sp, z80_dbg_af, z80_dbg_bc, z80_dbg_de;
    wire [15:0] z80_dbg_hl, z80_dbg_ix, z80_dbg_iy, z80_dbg_ir;
    wire [2:0]  z80_dbg_iff;
    logic       z80_ack;
    logic [7:0] z80_rdata_q;
    wire z80_is_mem_rd = z80_bus_kind == 3'd0 || z80_bus_kind == 3'd1;
    wire z80_is_mem_wr = z80_bus_kind == 3'd2 && z80_bus_addr[15];
    wire z80_is_io_rd  = z80_bus_kind == 3'd3;
    wire z80_is_io_wr  = z80_bus_kind == 3'd4;
    wire z80_is_iack   = z80_bus_kind == 3'd5;
    wire z80_mem_req   = dsb1_mode && !reset && z80_bus_req && !z80_ack && (z80_is_mem_rd || z80_is_mem_wr);
    wire z80_bus_ready = (z80_is_mem_rd || z80_is_mem_wr) ? z80_ack : 1'b1;
    wire z80_commit    = z80_tick && z80_bus_req && z80_bus_ready;
    wire z80_io_wr     = z80_commit && z80_is_io_wr;
    wire z80_io_rd     = z80_commit && z80_is_io_rd;
    wire [7:0] z80_io_addr = z80_bus_addr[7:0];

    // Keep reception independent of the SCSP. A mainboard TX FIFO
    // burst can arrive before the first receive interrupt is serviced.
    (* ramstyle = "MLAB, no_rw_check" *) logic [7:0] midi [0:31];
    logic [5:0] rd, wr;
    wire pending = rd != wr;
    wire full = (rd ^ wr) == 6'd32;
    wire m68k_pop = access && rw && !lds_n && low_addr == 24'hc00001 && pending;
    wire z80_pop  = z80_io_rd && z80_io_addr == 8'hf0 && pending;
    wire pop = m68k_pop || z80_pop;
    localparam int TICKS = CLK_HZ / 1000;
    logic [$clog2(TICKS)-1:0] timer;
    always_ff @(posedge clk) begin
        if (midi_valid && !full) midi[wr[4:0]] <= midi_data;
        if (reset) begin
            rd <= '0;
            wr <= '0;
            timer <= '0;
            timer_irq <= 1'b0;
        end else begin
            if (pop) rd <= rd + 1'b1;
            if (midi_valid && !full) wr <= wr + 1'b1;
            if (!dsb1_mode && iack && addr[3:1] == 3'd2) timer_irq <= 1'b0;
            if (timer == $bits(timer)'(TICKS - 1)) begin
                timer <= '0;
                timer_irq <= 1'b1;
            end else timer <= timer + 1'b1;
        end
    end

    m68000 #(.ADDR_REG(1), .STEP_RAM(1)) u_m68k (
        .clk, .rst(m68k_rst), .clk_en_p(edge_due && !falling), .clk_en_n(edge_due && falling),
        .addr, .as_n, .uds_n, .lds_n, .rw, .data_in(din), .data_out(dout), .data_oe, .fc,
        .dtack_n(!ack), .berr_n(1'b1), .vpa_n(!iack), .vma_n, .e(e_clk),
        .ipl_n(timer_irq ? 3'b101 : pending ? 3'b110 : 3'b111),
        .br_n(1'b1), .bg_n, .bgack_n(1'b1), .reset_in_n(!m68k_rst), .halt_in_n(!m68k_rst),
        .reset_out, .halt_out, .bus_oe
    );

    logic [7:0] z80_bus_rdata;
    fes_z80_fast u_z80 (
        .clk, .reset(z80_rst), .enable(z80_tick),
        .int_n(!pending), .nmi_n(1'b1),
        .bus_ready(z80_bus_ready), .bus_rdata(z80_bus_rdata),
        .bus_req(z80_bus_req), .bus_kind(z80_bus_kind),
        .bus_extra(z80_bus_extra), .bus_delay(z80_bus_delay),
        .bus_addr(z80_bus_addr), .bus_wdata(z80_bus_wdata),
        .refresh_addr(z80_refresh_addr),
        .halted(z80_halted), .illegal(z80_illegal),
        .retired(z80_retired), .retire_pc(z80_retire_pc),
        .debug_pc(z80_dbg_pc), .debug_sp(z80_dbg_sp), .debug_af(z80_dbg_af),
        .debug_bc(z80_dbg_bc), .debug_de(z80_dbg_de), .debug_hl(z80_dbg_hl),
        .debug_ix(z80_dbg_ix), .debug_iy(z80_dbg_iy), .debug_ir(z80_dbg_ir),
        .debug_iff(z80_dbg_iff)
    );

    wire cpu_req = dsb1_mode ? z80_mem_req : m68k_req;
    wire cpu_we  = dsb1_mode ? z80_is_mem_wr : !rw;
    wire [1:0] cpu_be = dsb1_mode ? (z80_bus_addr[0] ? 2'b10 : 2'b01) : {!uds_n, !lds_n};
    wire [15:0] cpu_wdata = dsb1_mode ? {z80_bus_wdata, z80_bus_wdata} : dout;

    typedef enum logic [1:0] {SCSP, CPU, MPEG} owner_t;
    owner_t owner;
    wire cpu_ack = owner == CPU && mem_ack;
    wire stream_ack = owner == MPEG && mem_ack;
    wire ctrl_write = access && !rw && !lds_n;
    wire command = ctrl_write && low_addr == 24'he00003;
    logic bank;
    always_ff @(posedge clk) begin
        if (reset) begin
            ack <= 1'b0;
            bank <= 1'b0;
            z80_ack <= 1'b0;
            z80_rdata_q <= 8'd0;
        end else begin
            if (!bus) ack <= 1'b0;
            if (z80_commit) z80_ack <= 1'b0;
            if (cpu_ack) begin
                if (dsb1_mode) begin
                    z80_ack <= 1'b1;
                    z80_rdata_q <= z80_bus_addr[0] ? mem_rdata[15:8] : mem_rdata[7:0];
                end else begin
                    ack <= 1'b1;
                    din <= mem_rdata;
                end
            end else if (access && !m68k_req) begin
                ack <= 1'b1;
                if (ctrl_write && low_addr == 24'hd00001) bank <= banked && !dout[3];
                case (low_addr)
                    24'hc00001: din <= pending ? {8'd0, midi[rd[4:0]]} : 16'd0;
                    24'hc00003: din <= {14'd0, pending, 1'b1};
                    24'he80001: din <= 16'd1;
                    default: din <= 16'd0;
                endcase
            end
        end
    end

    // A start or end address consumes three big-endian argument bytes.
    // The low opcode bit selects a channel, independent of the ROM bank.
    logic [7:0] opcode;
    logic [1:0] remaining;
    logic [15:0] argument;
    logic [23:0] start_addr, end_addr, position, limit;
    logic [23:0] dsb1_start_latch, dsb1_end_latch;
    logic [7:0] gain_l, gain_r;
    logic [1:0] mono;
    logic playing, looping, play_bank;
    wire [7:0] data = dout[7:0];
    wire first = remaining == 0;
    wire dsb2_play = command && (first ? data[7:1] == 7'h3a : (opcode == 8'ha4 && data == 8'h75));
    wire dsb2_stop = command && (first ? data[7:1] == 7'h42 : (opcode == 8'hb4 && data == 8'h96));
    wire dsb1_play = z80_io_wr && z80_io_addr == 8'he0 && (z80_bus_wdata == 8'd1 || z80_bus_wdata == 8'd2);
    wire dsb1_stop = z80_io_wr && z80_io_addr == 8'he0 && z80_bus_wdata == 8'd0;
    wire play = dsb1_mode ? dsb1_play : dsb2_play;
    wire stop = dsb1_mode ? dsb1_stop : dsb2_stop;
    wire flush = reset || play || stop;
    wire decoder_reset = flush || !playing;
    wire [23:0] value = {argument, data};
    wire [23:0] dsb1_start_next = {dsb1_start_latch[23:8], z80_bus_wdata};
    wire [23:0] dsb1_end_next   = {dsb1_end_latch[23:8], z80_bus_wdata};
    wire set_start = dsb1_mode ? (z80_io_wr && z80_io_addr == 8'he4) :
                                 (command && remaining == 1 && opcode[7:1] == 7'h0a);
    wire dsb1_set_end = z80_io_wr && z80_io_addr == 8'he7;
    always_comb begin
        if (z80_is_io_rd) begin
            case (z80_io_addr)
                8'he2: z80_bus_rdata = position[23:16];
                8'he3: z80_bus_rdata = position[15:8];
                8'he4: z80_bus_rdata = position[7:0];
                8'hf0: z80_bus_rdata = pending ? midi[rd[4:0]] : 8'h00;
                8'hf1: z80_bus_rdata = {6'd0, pending, 1'b1};
                default: z80_bus_rdata = 8'h00;
            endcase
        end else if (z80_is_iack) begin
            z80_bus_rdata = 8'hff; // RST 38h for IM 0; IM 1 ignores vector
        end else begin
            z80_bus_rdata = z80_rdata_q;
        end
    end
    always_ff @(posedge clk) begin
        if (reset) begin
            remaining <= '0;
            start_addr <= '0;
            end_addr <= '0;
            dsb1_start_latch <= '0;
            dsb1_end_latch <= '0;
            gain_l <= '1;
            gain_r <= '1;
            mono <= '0;
        end else if (dsb1_mode) begin
            if (z80_io_wr) begin
                case (z80_io_addr)
                    8'he2: dsb1_start_latch[23:16] <= z80_bus_wdata;
                    8'he3: dsb1_start_latch[15:8]  <= z80_bus_wdata;
                    8'he4: begin
                        dsb1_start_latch[7:0] <= z80_bus_wdata;
                        start_addr <= dsb1_start_next;
                    end
                    8'he5: dsb1_end_latch[23:16] <= z80_bus_wdata;
                    8'he6: dsb1_end_latch[15:8]  <= z80_bus_wdata;
                    8'he7: begin
                        dsb1_end_latch[7:0] <= z80_bus_wdata;
                        // Match Supermodel CDSB1: loopEnd == 0 keeps previous end marker.
                        if (!playing || dsb1_end_next != 24'd0)
                            end_addr <= dsb1_end_next;
                    end
                    8'he8: begin
                        gain_l <= {~z80_bus_wdata[6:0], ~z80_bus_wdata[6]};
                        gain_r <= {~z80_bus_wdata[6:0], ~z80_bus_wdata[6]};
                    end
                    8'he9: mono <= z80_bus_wdata[1:0];
                    default: ;
                endcase
            end
        end else if (command) begin
            if (first) begin
                opcode <= data;
                case (data)
                    8'h14, 8'h15, 8'h24, 8'h25: remaining <= 3;
                    8'ha0, 8'ha1, 8'ha3, 8'ha4, 8'ha5, 8'ha7,
                    8'hb0, 8'hb1, 8'hb2, 8'hb4, 8'hb5, 8'hb6: remaining <= 1;
                    default: remaining <= 0;
                endcase
            end else begin
                remaining <= remaining - 1'b1;
                argument <= {argument[7:0], data};
                if (remaining == 1) begin
                    case (opcode)
                        8'h14, 8'h15: start_addr <= value;
                        8'h24, 8'h25: begin end_addr <= value; mono <= 0; end
                        8'hb0, 8'hb6: gain_l <= data;
                        8'ha1, 8'ha7: gain_r <= data;
                        8'ha0: mono <= (data != 0) ? 2'd1 : 2'd0;
                        8'hb1: mono <= (data != 0) ? 2'd2 : 2'd0;
                        default: ;
                    endcase
                end
            end
        end
    end

    // Leave the normal SCSP path transparent. Both DSB clients latch the
    // address at grant and hold the port until the matching acknowledge.
    logic [2:0] region_q;
    logic [23:1] addr_q;
    logic word_valid, drop_read;
    logic [15:0] word_q;
    wire byte_ready;
    wire byte_valid = word_valid && position < limit;
    wire take = byte_valid && byte_ready;
    wire [23:0] next_byte = position + 1'b1;
    wire fetch = !decoder_reset && !word_valid && position < limit;
    wire wrap = looping && start_addr < end_addr;
    always_ff @(posedge clk) begin
        if (reset) begin
            owner <= SCSP;
        end else if (owner == SCSP) begin
            if (!scsp_req || scsp_ack) begin
                if (cpu_req) begin
                    owner <= CPU;
                    region_q <= dsb1_mode ? {2'b10, z80_bus_addr[15]} : {2'b10, ram};
                    addr_q <= dsb1_mode ? {9'd0, z80_bus_addr[14:1]} : {7'd0, addr[16:1]};
                end else if (fetch) begin
                    owner <= MPEG;
                    region_q <= {2'b11, play_bank};
                    addr_q <= position[23:1];
                end
            end
        end else if (mem_ack) owner <= SCSP;
    end
    assign scsp_ack = owner == SCSP && mem_ack;
    assign mem_req = owner != SCSP || scsp_req;
    assign mem_we = owner == SCSP ? scsp_we : owner == CPU && cpu_we;
    assign mem_region = owner == SCSP ? {1'b0, scsp_region} : region_q;
    assign mem_addr = owner == SCSP ? scsp_addr : addr_q;
    assign mem_be = owner == SCSP ? scsp_be : owner == CPU ? cpu_be : 2'b11;
    assign mem_wdata = owner == SCSP ? scsp_wdata : cpu_wdata;

    // A new end address applies on play or loop entry. It must not move
    // the boundary under a pending read or extend an exhausted window.
    // A restart may race an outstanding ROM read. Drain that response
    // without forwarding it to the new stream. A word can supply two bytes
    // even if the decoder stalls between them. The end address is exclusive.
    always_ff @(posedge clk) begin
        if (flush) begin
            playing <= !reset && play && start_addr < end_addr;
            looping <= 1'b0;
            play_bank <= dsb1_mode ? 1'b0 : bank;
            position <= start_addr;
            limit <= end_addr;
            word_valid <= 1'b0;
            drop_read <= !reset && owner == MPEG && !mem_ack;
        end else begin
            if ((set_start || (dsb1_mode && dsb1_set_end)) && playing) looping <= 1'b1;
            if (stream_ack) begin
                word_q <= mem_rdata;
                word_valid <= !drop_read;
                drop_read <= 1'b0;
            end
            if (take) begin
                word_valid <= !position[0] && next_byte < limit;
                position <= next_byte;
            end
            if (position >= limit && wrap) begin
                position <= start_addr;
                limit <= end_addr;
                word_valid <= 1'b0;
            end
        end
    end

    wire pcm_valid, pcm_ready, frame_start;
    wire signed [15:0] pcm_l, pcm_r;
    wire [1:0] rate;
    cdi_fmv_mp2 u_mp2 (
        .clk, .reset(decoder_reset),
        .in_valid(byte_valid), .in_ready(byte_ready),
        .in_data(position[0] ? word_q[15:8] : word_q[7:0]),
        .out_valid(pcm_valid), .out_ready(pcm_ready),
        .out_left(pcm_l), .out_right(pcm_r), .out_rate(rate), .frame_start
    );

    // Synthesis emits 32 samples at a time. Queue a half block before
    // starting the sample clock, so matrix/window calculations can overlap
    // playback. Preserve the rate across frame boundaries in the FIFO.
    (* ramstyle = "MLAB, no_rw_check" *) logic [33:0] fifo [0:31];
    logic [5:0] head, tail;
    wire [5:0] level = tail - head;
    assign pcm_ready = !decoder_reset && level != 6'd32;
    wire put = pcm_valid && pcm_ready;
    wire [33:0] sample_word = fifo[head[4:0]];
    logic active;
    logic [27:0] fraction, step;
    wire [28:0] advance = {1'b0, fraction} + {1'b0, step};
    wire tick = active && advance[28];

    function automatic logic [27:0] increment(input int hz);
        return 28'(((64'(hz) << 28) + 64'(CLK_HZ / 2)) / 64'(CLK_HZ));
    endfunction
    logic signed [15:0] cur_l, cur_r, prev_l, prev_r;
    always_ff @(posedge clk) begin
        if (put) fifo[tail[4:0]] <= {rate, pcm_l, pcm_r};
        if (decoder_reset) begin
            head <= '0;
            tail <= '0;
            active <= 1'b0;
            fraction <= '0;
            step <= increment(32000);
            cur_l <= '0;
            cur_r <= '0;
            prev_l <= '0;
            prev_r <= '0;
        end else begin
            if (put) tail <= tail + 1'b1;
            if (active) fraction <= advance[27:0];
            else if (level >= 16) begin
                active <= 1'b1;
                fraction <= '1;
            end
            if (tick) begin
                prev_l <= cur_l;
                prev_r <= cur_r;
                if (level != 0) begin
                    head <= head + 1'b1;
                    case (sample_word[33:32])
                        2'd0: step <= increment(44100);
                        2'd1: step <= increment(48000);
                        default: step <= increment(32000);
                    endcase
                    cur_l <= sample_word[31:16];
                    cur_r <= sample_word[15:0];
                end else begin
                    cur_l <= '0;
                    cur_r <= '0;
                    if (cur_l == 0 && cur_r == 0) active <= 1'b0;
                end
            end
        end
    end

    // Interpolate at machine clock resolution, as in the main SCSP
    // resampler. The HDMI and PCM2 consumers see the same saturated mix.
    function automatic logic signed [15:0] mix(input logic signed [15:0] a, b);
        logic signed [16:0] total;
        total = 17'(a) + 17'(b);
        return total[16] == total[15] ? total[15:0] : total[16] ? 16'h8000 : 16'h7fff;
    endfunction
    wire signed [8:0] alpha = $signed({1'b0, fraction[27:20]});
    wire signed [16:0] diff_l = 17'(cur_l) - 17'(prev_l);
    wire signed [16:0] diff_r = 17'(cur_r) - 17'(prev_r);
    logic signed [25:0] interp_l, interp_r;
    logic signed [15:0] base_l, base_r, scaled_l, scaled_r;
    wire signed [15:0] sample_l = base_l + interp_l[23:8];
    wire signed [15:0] sample_r = base_r + interp_r[23:8];
    wire signed [24:0] product_l = sample_l * $signed({1'b0, gain_l});
    wire signed [24:0] product_r = sample_r * $signed({1'b0, gain_r});
    always_ff @(posedge clk) begin
        interp_l <= diff_l * alpha;
        interp_r <= diff_r * alpha;
        base_l <= prev_l;
        base_r <= prev_r;
        scaled_l <= product_l[23:8];
        scaled_r <= product_r[23:8];
    end
    wire mute = decoder_reset || !active;
    assign audio_left = mute ? scsp_left : mix(scsp_left, mono[1] ? scaled_r : scaled_l);
    assign audio_right = mute ? scsp_right : mix(scsp_right, mono[0] ? scaled_l : scaled_r);
endmodule
