// SPDX-License-Identifier: GPL-3.0-or-later
// Clean-room Dual-SCSP Common Control Registers (0x400..0x42F),
// Master MIDI RX/TX FIFOs, Hardware Timers A/B/C, DMA control, and 68K IPL encoder.

module m3_scsp_timers
    import m3_scsp_pkg::*;
(
    input  logic        clk,
    input  logic        rst,

    // 1-cycle pulse at 44.1 kHz sample tick
    input  logic        sample_tick,
    input  logic [31:0] sample_cnt,

    // CPU register port for 0x400..0x42F (reg_addr = byte_offset[5:1], even-word index 0..23)
    input  logic        reg_req,
    input  logic        reg_we,
    input  logic        reg_chip,     // 0=Master, 1=Slave
    input  logic [4:0]  reg_idx,      // 0..23 -> 0x400..0x42E
    input  logic [1:0]  reg_be,       // [1]=high byte (even), [0]=low byte (odd)
    input  logic [15:0] reg_wdata,
    output logic [15:0] reg_rdata,

    // MIDI stream (Master SCSP only)
    input  logic        midi_in_valid,
    input  logic [7:0]  midi_in_data,
    output logic        midi_in_ready,
    output logic        midi_out_valid,
    output logic [7:0]  midi_out_data,

    // Slot monitor interface (0x408 MSLC)
    output logic        mon_chip,
    output logic [4:0]  mon_slot,
    input  logic [10:0] mon_data,     // {CA[3:0], SGC[1:0], EG[4:0]}

    // Exported common control fields for Voice & DSP engines
    output logic [3:0]  mvol [0:1],
    output logic        dac18b [0:1],
    output logic [1:0]  dsp_rbl [0:1],
    output logic [6:0]  dsp_rbp [0:1],

    // DMA control handshake to m3_sound_board
    output logic [1:0]  dma_start_pulse,
    output logic [19:1] dma_dmea [0:1],
    output logic [11:1] dma_drga [0:1],
    output logic [11:1] dma_dtlg [0:1],
    output logic [1:0]  dma_dgate,
    output logic [1:0]  dma_ddir,
    input  logic [1:0]  dma_done_pulse,

    // Master SCSP interrupt output to 68000 (active-low IPL)
    output logic [2:0]  ipl_n,

    // Telemetry
    output logic [15:0] dbg_midi_rx_cnt,
    output logic [7:0]  dbg_irq_cnt
);

    // Common control registers per chip
    logic [3:0]  mvol_r [0:1];
    logic        dac18b_r [0:1];
    logic [1:0]  rbl_r [0:1];
    logic [6:0]  rbp_r [0:1];
    logic [4:0]  mslc_r [0:1];
    logic [15:0] dmea_lo [0:1];
    logic [3:0]  dmea_hi [0:1];
    logic [10:0] drga_r [0:1];
    logic        dgate_r [0:1], ddir_r [0:1], dexe_r [0:1];
    logic [10:0] dtlg_r [0:1];

    // Timers A/B/C (Master only drives 68K IRQ)
    logic [2:0] tim_ctl [0:2];
    logic [7:0] tim_cnt [0:2];
    logic [2:0] tim_reload_pend;
    logic [7:0] tim_reload_val [0:2];

    // Interrupt registers per chip
    logic [10:0] scieb [0:1], scipd [0:1];
    logic [10:0] scilv0 [0:1], scilv1 [0:1], scilv2 [0:1];
    logic [10:0] mcieb [0:1], mcipd [0:1];

    // Master MIDI RX FIFO (256 bytes, FWFT M20K with same-address write bypass)
    (* ramstyle = "M20K, no_rw_check" *) logic [7:0] mi_fifo [0:SCSP_MIDI_RX_DEPTH-1];
    logic [7:0] mi_wr_ptr, mi_rd_ptr;
    logic [8:0] mi_cnt;
    logic       mi_ovf;
    logic [7:0] mi_ram_q, mi_byp_data;
    logic       mi_byp_valid;

    wire mi_emp  = (mi_cnt == 9'd0);
    wire mi_full = (mi_cnt == 9'd255);
    assign midi_in_ready = 1'b1; // Always accept; overflow flags MIOVF if full

    // Master MIDI TX FIFO (4 bytes)
    logic [7:0] mo_fifo [0:SCSP_MIDI_OUT_DEPTH-1];
    logic [1:0] mo_wr_ptr, mo_rd_ptr;
    logic [2:0] mo_cnt;
    logic [3:0] mo_drain;

    wire mo_emp  = (mo_cnt == 3'd0);
    wire mo_full = (mo_cnt >= 3'd4);

    // Exported outputs
    always_comb begin
        for (int c = 0; c < 2; c++) begin
            mvol[c]     = mvol_r[c];
            dac18b[c]   = dac18b_r[c];
            dsp_rbl[c]  = rbl_r[c];
            dsp_rbp[c]  = rbp_r[c];
            dma_dmea[c] = {dmea_hi[c], dmea_lo[c][15:1]};
            dma_drga[c] = drga_r[c];
            dma_dtlg[c] = dtlg_r[c];
            dma_dgate[c]= dgate_r[c];
            dma_ddir[c] = ddir_r[c];
        end
    end

    assign mon_chip = reg_chip;
    assign mon_slot = mslc_r[reg_chip];

    // Live pending interrupts (Master drives 68K IPL)
    wire [10:0] scipd_eff0 = {scipd[0][10], mo_emp, scipd[0][8:4], !mi_emp, scipd[0][2:0]};
    wire [10:0] scipd_eff1 = {scipd[1][10], 1'b1,   scipd[1][8:4], 1'b0,    scipd[1][2:0]};
    wire [10:0] irq_pend   = scipd_eff0 & scieb[0];

    logic [2:0] max_lvl;
    always_comb begin
        max_lvl = 3'd0;
        for (int b = 0; b <= 10; b++) begin
            logic [2:0] lv;
            int lb;
            lb = (b < 7) ? b : 7;
            lv = {scilv2[0][lb], scilv1[0][lb], scilv0[0][lb]};
            if (irq_pend[b] && (lv > max_lvl))
                max_lvl = lv;
        end
        ipl_n = ~max_lvl;
    end

    // Combinational MIDI FIFO pop/push helpers
    wire mi_pop     = reg_req && !reg_we && (reg_chip == 1'b0) && (reg_idx == 5'h02) && reg_be[0] && !mi_emp;
    wire mi_push    = midi_in_valid && midi_in_ready;
    wire mi_do_push = mi_push && (!mi_full || mi_pop);
    wire [7:0] mi_rd_next = mi_pop ? (mi_rd_ptr + 8'd1) : mi_rd_ptr;
    wire [7:0] mi_head    = mi_byp_valid ? mi_byp_data : mi_ram_q;
    wire mo_push = reg_req && reg_we && (reg_chip == 1'b0) && (reg_idx == 5'h03) && reg_be[0] && !mo_full;
    wire mo_pop  = sample_tick && !mo_emp && (mo_drain <= 4'd1);

    // Read mux (matches s_commonReadMask in SCSP.cpp)
    always_comb begin
        reg_rdata = 16'h0000;
        unique case (reg_idx)
            5'h02: begin // 0x404 MIDI status + MIBUF
                if (reg_chip == 1'b0)
                    reg_rdata = {3'b000, mo_full, mo_emp, mi_ovf, mi_full, mi_emp,
                                 mi_emp ? 8'h00 : mi_head};
                else
                    reg_rdata = 16'h0900;
            end
            5'h04: reg_rdata = {5'd0, mon_data}; // 0x408 CA/SGC/EG
            5'h0B: reg_rdata = {1'b0, dgate_r[reg_chip], ddir_r[reg_chip], dexe_r[reg_chip], 12'd0}; // 0x416
            5'h0F: reg_rdata = {5'd0, scieb[reg_chip]}; // 0x41E
            5'h10: reg_rdata = {5'd0, reg_chip ? scipd_eff1 : scipd_eff0}; // 0x420
            5'h15: reg_rdata = {5'd0, mcieb[reg_chip]}; // 0x42A
            5'h16: reg_rdata = {5'd0, mcipd[reg_chip]}; // 0x42C
            default: reg_rdata = 16'h0000;
        endcase
    end

    // Reset-free M20K SDP block for MIDI RX FIFO
    always_ff @(posedge clk) begin
        if (!rst && mi_do_push) mi_fifo[mi_wr_ptr] <= midi_in_data;
        mi_ram_q <= mi_fifo[mi_rd_next];
    end

    logic prev_irq_active;

    always_ff @(posedge clk) begin
        dma_start_pulse <= 2'b00;
        midi_out_valid  <= 1'b0;

        if (rst) begin
            for (int c = 0; c < 2; c++) begin
                mvol_r[c]   <= 4'd0;
                dac18b_r[c] <= 1'b0;
                rbl_r[c]    <= 2'd0;
                rbp_r[c]    <= 7'd0;
                mslc_r[c]   <= 5'd0;
                dmea_lo[c]  <= 16'd0;
                dmea_hi[c]  <= 4'd0;
                drga_r[c]   <= 11'd0;
                dgate_r[c]  <= 1'b0;
                ddir_r[c]   <= 1'b0;
                dexe_r[c]   <= 1'b0;
                dtlg_r[c]   <= 11'd0;
                scieb[c]    <= 11'd0;
                scipd[c]    <= 11'd0;
                scilv0[c]   <= 11'd0;
                scilv1[c]   <= 11'd0;
                scilv2[c]   <= 11'd0;
                mcieb[c]    <= 11'd0;
                mcipd[c]    <= 11'd0;
            end
            for (int t = 0; t < 3; t++) begin
                tim_ctl[t]        <= 3'd0;
                tim_cnt[t]        <= 8'd0;
                tim_reload_val[t] <= 8'd0;
            end
            tim_reload_pend <= 3'b000;
            mi_wr_ptr       <= 8'd0;
            mi_rd_ptr       <= 8'd0;
            mi_cnt          <= 9'd0;
            mi_ovf          <= 1'b0;
            mi_byp_data     <= 8'd0;
            mi_byp_valid    <= 1'b0;
            mo_wr_ptr       <= 2'd0;
            mo_rd_ptr       <= 2'd0;
            mo_cnt          <= 3'd0;
            mo_drain        <= 4'd0;
            midi_out_data   <= 8'd0;
            dbg_midi_rx_cnt <= 16'd0;
            dbg_irq_cnt     <= 8'd0;
            prev_irq_active <= 1'b0;
        end else begin
            // Track rising edge of asserted 68K IRQ for telemetry
            prev_irq_active <= (ipl_n != 3'b111);
            if ((ipl_n != 3'b111) && !prev_irq_active)
                dbg_irq_cnt <= dbg_irq_cnt + 8'd1;

            // MIDI RX FIFO
            mi_byp_valid <= mi_do_push && (mi_wr_ptr == mi_rd_next);
            if (mi_do_push && (mi_wr_ptr == mi_rd_next))
                mi_byp_data <= midi_in_data;
            if (mi_push) begin
                if (!mi_full || mi_pop) begin
                    mi_wr_ptr       <= mi_wr_ptr + 8'd1;
                    dbg_midi_rx_cnt <= dbg_midi_rx_cnt + 16'd1;
                end else begin
                    mi_ovf <= 1'b1;
                end
            end
            if (mi_pop) begin
                mi_rd_ptr <= mi_rd_ptr + 8'd1;
                mi_ovf    <= 1'b0;
            end
            case ({mi_do_push, mi_pop})
                2'b10:   mi_cnt <= mi_cnt + 9'd1;
                2'b01:   mi_cnt <= mi_cnt - 9'd1;
                default: ;
            endcase

            // MIDI TX FIFO
            if (mo_push) begin
                mo_fifo[mo_wr_ptr] <= reg_wdata[7:0];
                mo_wr_ptr          <= mo_wr_ptr + 2'd1;
                if (mo_emp) mo_drain <= 4'(SCSP_MIDI_OUT_SPB);
            end
            if (sample_tick && !mo_emp) begin
                if (mo_drain <= 4'd1) begin
                    midi_out_valid <= 1'b1;
                    midi_out_data  <= mo_fifo[mo_rd_ptr];
                    mo_rd_ptr      <= mo_rd_ptr + 2'd1;
                    mo_drain       <= 4'(SCSP_MIDI_OUT_SPB);
                end else begin
                    mo_drain <= mo_drain - 4'd1;
                end
            end
            case ({mo_push, mo_pop})
                2'b10:   mo_cnt <= mo_cnt + 3'd1;
                2'b01:   mo_cnt <= mo_cnt - 3'd1;
                default: ;
            endcase

            // 1-sample interrupt (bit 10) & Timers A/B/C on sample_tick
            if (sample_tick) begin
                scipd[0][10] <= 1'b1;
                for (int t = 0; t < 3; t++) begin
                    logic [31:0] mask;
                    mask = (32'd1 << tim_ctl[t]) - 32'd1;
                    if ((sample_cnt & mask) == 32'd0) begin
                        logic [7:0] next_cnt;
                        if (tim_reload_pend[t]) begin
                            next_cnt           = tim_reload_val[t];
                            tim_reload_pend[t] <= 1'b0;
                        end else begin
                            next_cnt = tim_cnt[t] + 8'd1;
                        end
                        tim_cnt[t] <= next_cnt;
                        if (next_cnt == 8'hFF)
                            scipd[0][6 + t] <= 1'b1;
                    end
                end
            end

            // DMA completion flags
            for (int c = 0; c < 2; c++) begin
                if (dma_done_pulse[c]) begin
                    dexe_r[c]   <= 1'b0;
                    scipd[c][4] <= 1'b1;
                    mcipd[c][4] <= 1'b1;
                end
            end

            // CPU register writes
            if (reg_req && reg_we) begin
                logic c;
                c = reg_chip;
                unique case (reg_idx)
                    5'h00: begin // 0x400 MVOL / DAC18B
                        if (reg_be[0]) mvol_r[c]   <= reg_wdata[3:0];
                        if (reg_be[1]) dac18b_r[c] <= reg_wdata[8];
                    end
                    5'h01: begin // 0x402 RBL / RBP
                        if (reg_be[0]) begin
                            rbl_r[c][0] <= reg_wdata[7];
                            rbp_r[c]    <= reg_wdata[6:0];
                        end
                        if (reg_be[1]) begin
                            rbl_r[c][1] <= reg_wdata[8];
                        end
                    end
                    5'h04: begin // 0x408 MSLC
                        if (reg_be[1]) mslc_r[c] <= reg_wdata[15:11];
                    end
                    5'h09: begin // 0x412 DMEA[15:1]
                        if (reg_be[0]) dmea_lo[c][7:0]  <= {reg_wdata[7:1], 1'b0};
                        if (reg_be[1]) dmea_lo[c][15:8] <= reg_wdata[15:8];
                    end
                    5'h0A: begin // 0x414 DMEA[19:16] / DRGA[11:1]
                        if (reg_be[0]) drga_r[c][6:0]  <= reg_wdata[7:1];
                        if (reg_be[1]) begin
                            drga_r[c][10:7] <= reg_wdata[11:8];
                            dmea_hi[c]      <= reg_wdata[15:12];
                        end
                    end
                    5'h0B: begin // 0x416 DGATE / DDIR / DEXE / DTLG
                        if (reg_be[0]) dtlg_r[c][6:0] <= reg_wdata[7:1];
                        if (reg_be[1]) begin
                            dtlg_r[c][10:7] <= reg_wdata[11:8];
                            dgate_r[c]      <= reg_wdata[14];
                            ddir_r[c]       <= reg_wdata[13];
                            if (reg_wdata[12]) begin
                                dexe_r[c]          <= 1'b1;
                                dma_start_pulse[c] <= 1'b1;
                            end else begin
                                dexe_r[c] <= 1'b0;
                            end
                        end
                    end
                    5'h0C: if (c == 1'b0) begin // 0x418 TIMA
                        if (reg_be[1]) tim_ctl[0] <= reg_wdata[10:8];
                        if (reg_be[0]) begin
                            tim_reload_val[0]  <= reg_wdata[7:0];
                            tim_reload_pend[0] <= 1'b1;
                        end
                    end
                    5'h0D: if (c == 1'b0) begin // 0x41A TIMB
                        if (reg_be[1]) tim_ctl[1] <= reg_wdata[10:8];
                        if (reg_be[0]) begin
                            tim_reload_val[1]  <= reg_wdata[7:0];
                            tim_reload_pend[1] <= 1'b1;
                        end
                    end
                    5'h0E: if (c == 1'b0) begin // 0x41C TIMC
                        if (reg_be[1]) tim_ctl[2] <= reg_wdata[10:8];
                        if (reg_be[0]) begin
                            tim_reload_val[2]  <= reg_wdata[7:0];
                            tim_reload_pend[2] <= 1'b1;
                        end
                    end
                    5'h0F: begin // 0x41E SCIEB
                        if (reg_be[0]) scieb[c][7:0]  <= reg_wdata[7:0];
                        if (reg_be[1]) scieb[c][10:8] <= reg_wdata[10:8];
                    end
                    5'h10: begin // 0x420 SCIPD (only bit 5 writable, write-1-to-set)
                        if (reg_be[0] && reg_wdata[5]) scipd[c][5] <= 1'b1;
                    end
                    5'h11: begin // 0x422 SCIRE (write-1-to-clear)
                        if (reg_be[0]) scipd[c][7:0]  <= scipd[c][7:0]  & ~reg_wdata[7:0];
                        if (reg_be[1]) scipd[c][10:8] <= scipd[c][10:8] & ~reg_wdata[10:8];
                    end
                    5'h12: begin // 0x424 SCILV0
                        if (reg_be[0]) scilv0[c][7:0]  <= reg_wdata[7:0];
                        if (reg_be[1]) scilv0[c][10:8] <= reg_wdata[10:8];
                    end
                    5'h13: begin // 0x426 SCILV1
                        if (reg_be[0]) scilv1[c][7:0]  <= reg_wdata[7:0];
                        if (reg_be[1]) scilv1[c][10:8] <= reg_wdata[10:8];
                    end
                    5'h14: begin // 0x428 SCILV2
                        if (reg_be[0]) scilv2[c][7:0]  <= reg_wdata[7:0];
                        if (reg_be[1]) scilv2[c][10:8] <= reg_wdata[10:8];
                    end
                    5'h15: begin // 0x42A MCIEB
                        if (reg_be[0]) mcieb[c][7:0]  <= reg_wdata[7:0];
                        if (reg_be[1]) mcieb[c][10:8] <= reg_wdata[10:8];
                    end
                    5'h16: begin // 0x42C MCIPD (only bit 5 writable, write-1-to-set)
                        if (reg_be[0] && reg_wdata[5]) mcipd[c][5] <= 1'b1;
                    end
                    5'h17: begin // 0x42E MCIRE (write-1-to-clear)
                        if (reg_be[0]) mcipd[c][7:0]  <= mcipd[c][7:0]  & ~reg_wdata[7:0];
                        if (reg_be[1]) mcipd[c][10:8] <= mcipd[c][10:8] & ~reg_wdata[10:8];
                    end
                    default: ;
                endcase
            end
        end
    end

endmodule
