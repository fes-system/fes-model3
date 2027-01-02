// SPDX-License-Identifier: GPL-3.0-or-later
// Clean-room NCR 53C810A SCRIPTS initiator-mode DMA engine for Sega Model 3
// Step 1.0 (0xC0000000..0xC000005F). No SCSI bus state machine — supports:
//   - MEMORY MOVE (DCMD[7:5] == 3'b110, 3 words, byte-address invariant)
//   - JUMP / CALL / RETURN (DCMD[7:5] == 3'b100, DCMD[4:3] in {0,1,2})
//   - INT / INTFLY (DCMD[7:3] == 5'b10011, leaves DSP pointing at INT)
//   - Register Move / RMW (DCMD[7:3] in {5'b01101, 5'b01110, 5'b01111})
// Includes the Step 1.0 VF3 single-step quirk: DSP[31:24] auto-starts even
// if SSM=1 when DMODE.MAN=0, and writing DCNTL=0x14 (SSM|STD) executes one
// instruction at DSP even if halted and raises SSI (ISTAT.DIP | DSTAT.SSI).

module m3_53c810 (
    input  logic        clk,
    input  logic        rst,

    // 8-bit register interface (ascending byte order for multi-byte writes)
    input  logic        reg_req,
    input  logic        reg_we,
    input  logic [6:0]  reg_addr,
    input  logic [7:0]  reg_wdata,
    output logic [7:0]  reg_rdata,

    // 32-bit byte-invariant DMA master port (be[3]=addr+0, be[0]=addr+3)
    output logic        dma_req,
    output logic        dma_we,
    output logic [31:2] dma_addr,
    output logic [3:0]  dma_be,
    output logic [31:0] dma_wdata,
    input  logic        dma_ack,
    input  logic [31:0] dma_rdata,

    // Interrupt & status
    output logic        irq_out,
    output logic        busy
);

    // Core operating registers (LE multi-byte)
    logic [7:0]  scntl0, scntl1, sfbr, dstat, istat;
    logic [7:0]  ctest0, ctest1, ctest2, ctest3;
    logic [7:0]  dcmd, dmode, dien, dcntl;
    logic [7:0]  sien0, sien1, sist0, sist1, stest3;
    logic [23:0] dbc;
    logic [31:0] dsa, temp, dnad, dsp, dsps, scratcha, scratchb;

    logic        halt, idle, single_step, carry;

    // Byte-swap helper for LE32 SCRIPTS fetches
    function automatic logic [31:0] bswap32(input logic [31:0] x);
        bswap32 = {x[7:0], x[15:8], x[23:16], x[31:24]};
    endfunction

    // Selected register read helper (for CPU reads and SCRIPTS RMW/Move)
    function automatic logic [7:0] read_reg_byte(input logic [6:0] a);
        case (a)
            7'h00: read_reg_byte = scntl0;
            7'h01: read_reg_byte = scntl1;
            7'h08: read_reg_byte = sfbr;
            7'h0C: read_reg_byte = dstat;
            7'h0F: read_reg_byte = 8'h02; // SSTAT2
            7'h10: read_reg_byte = dsa[7:0];
            7'h11: read_reg_byte = dsa[15:8];
            7'h12: read_reg_byte = dsa[23:16];
            7'h13: read_reg_byte = dsa[31:24];
            7'h14: read_reg_byte = istat;
            7'h18: read_reg_byte = ctest0;
            7'h19: read_reg_byte = ctest1;
            7'h1A: read_reg_byte = {ctest2[7], istat[5], ctest2[5:0]};
            7'h1B: read_reg_byte = ctest3;
            7'h1C: read_reg_byte = temp[7:0];
            7'h1D: read_reg_byte = temp[15:8];
            7'h1E: read_reg_byte = temp[23:16];
            7'h1F: read_reg_byte = temp[31:24];
            7'h24: read_reg_byte = dbc[7:0];
            7'h25: read_reg_byte = dbc[15:8];
            7'h26: read_reg_byte = dbc[23:16];
            7'h27: read_reg_byte = dcmd;
            7'h28: read_reg_byte = dnad[7:0];
            7'h29: read_reg_byte = dnad[15:8];
            7'h2A: read_reg_byte = dnad[23:16];
            7'h2B: read_reg_byte = dnad[31:24];
            7'h2C: read_reg_byte = dsp[7:0];
            7'h2D: read_reg_byte = dsp[15:8];
            7'h2E: read_reg_byte = dsp[23:16];
            7'h2F: read_reg_byte = dsp[31:24];
            7'h30: read_reg_byte = dsps[7:0];
            7'h31: read_reg_byte = dsps[15:8];
            7'h32: read_reg_byte = dsps[23:16];
            7'h33: read_reg_byte = dsps[31:24];
            7'h34: read_reg_byte = scratcha[7:0];
            7'h35: read_reg_byte = scratcha[15:8];
            7'h36: read_reg_byte = scratcha[23:16];
            7'h37: read_reg_byte = scratcha[31:24];
            7'h38: read_reg_byte = dmode;
            7'h39: read_reg_byte = dien;
            7'h3B: read_reg_byte = dcntl;
            7'h40: read_reg_byte = sien0;
            7'h41: read_reg_byte = sien1;
            7'h42: read_reg_byte = sist0;
            7'h43: read_reg_byte = sist1;
            7'h46: read_reg_byte = 8'h60; // MACNTL
            7'h47: read_reg_byte = 8'h0F; // GPCNTL
            7'h4C: read_reg_byte = 8'h03; // STEST0
            7'h4F: read_reg_byte = stest3;
            7'h5C: read_reg_byte = scratchb[7:0];
            7'h5D: read_reg_byte = scratchb[15:8];
            7'h5E: read_reg_byte = scratchb[23:16];
            7'h5F: read_reg_byte = scratchb[31:24];
            default: read_reg_byte = 8'd0;
        endcase
    endfunction

    wire [6:0] rd_addr = (reg_req && !reg_we) ? reg_addr : dbc[22:16];
    wire [7:0] rd_val  = read_reg_byte(rd_addr);
    assign reg_rdata   = rd_val;
    assign busy        = !idle;

    // Level-sensitive interrupt output
    assign irq_out = istat[0] && ((dstat & dien & 8'h0F) != 8'd0);

    // Condition evaluation for JUMP/CALL/RETURN/INT
    function automatic logic cond_met(
        input logic [23:0] dbc_v,
        input logic [7:0]  sfbr_v,
        input logic        carry_v
    );
        logic j_true;
        j_true = dbc_v[19];
        if (dbc_v[21]) begin
            cond_met = (carry_v == j_true);
        end else if (dbc_v[18]) begin
            logic cmp_eq;
            cmp_eq   = ((sfbr_v & ~dbc_v[15:8]) == (dbc_v[7:0] & ~dbc_v[15:8]));
            cond_met = (cmp_eq == j_true);
        end else if (dbc_v[17]) begin
            // No SCSI bus phase on Model 3 -> phase never matches
            cond_met = !j_true;
        end else begin
            cond_met = j_true;
        end
    endfunction

    // Reset helper task
    task automatic reset_core_regs();
        scntl0   <= 8'hC0;
        scntl1   <= 8'd0;
        sfbr     <= 8'd0;
        dstat    <= 8'h80; // DFE=1
        istat    <= 8'd0;
        ctest0   <= 8'hFF;
        ctest1   <= 8'hF0;
        ctest2   <= 8'h01;
        ctest3   <= 8'd0;
        dcmd     <= 8'd0;
        dmode    <= 8'd0;
        dien     <= 8'd0;
        dcntl    <= 8'd0;
        sien0    <= 8'd0;
        sien1    <= 8'd0;
        sist0    <= 8'd0;
        sist1    <= 8'd0;
        stest3   <= 8'd0;
        dbc      <= 24'd0;
        dsa      <= 32'd0;
        temp     <= 32'd0;
        dnad     <= 32'd0;
        dsp      <= 32'd0;
        dsps     <= 32'd0;
        scratcha <= 32'd0;
        scratchb <= 32'd0;
        halt     <= 1'b0;
        idle     <= 1'b1;
        single_step <= 1'b0;
        carry    <= 1'b0;
    endtask

    task automatic write_reg_byte(input logic [6:0] a, input logic [7:0] v);
        case (a)
            7'h00: scntl0        <= v;
            7'h01: scntl1        <= v;
            7'h08: sfbr          <= v;
            7'h10: dsa[7:0]      <= v;
            7'h11: dsa[15:8]     <= v;
            7'h12: dsa[23:16]    <= v;
            7'h13: dsa[31:24]    <= v;
            7'h18: ctest0        <= v;
            7'h1B: ctest3        <= v & ~8'h04; // CLF self-clears
            7'h1C: temp[7:0]     <= v;
            7'h1D: temp[15:8]    <= v;
            7'h1E: temp[23:16]   <= v;
            7'h1F: temp[31:24]   <= v;
            7'h24: dbc[7:0]      <= v;
            7'h25: dbc[15:8]     <= v;
            7'h26: dbc[23:16]    <= v;
            7'h27: dcmd          <= v;
            7'h28: dnad[7:0]     <= v;
            7'h29: dnad[15:8]    <= v;
            7'h2A: dnad[23:16]   <= v;
            7'h2B: dnad[31:24]   <= v;
            7'h2C: dsp[7:0]      <= v;
            7'h2D: dsp[15:8]     <= v;
            7'h2E: dsp[23:16]    <= v;
            7'h2F: dsp[31:24]    <= v;
            7'h30: dsps[7:0]     <= v;
            7'h31: dsps[15:8]    <= v;
            7'h32: dsps[23:16]   <= v;
            7'h33: dsps[31:24]   <= v;
            7'h34: scratcha[7:0]   <= v;
            7'h35: scratcha[15:8]  <= v;
            7'h36: scratcha[23:16] <= v;
            7'h37: scratcha[31:24] <= v;
            7'h38: dmode         <= v;
            7'h39: dien          <= v;
            7'h40: sien0         <= v;
            7'h41: sien1         <= v;
            7'h42: sist0         <= v;
            7'h43: sist1         <= v;
            7'h4F: stest3        <= v & ~8'h02; // CSF self-clears
            7'h5C: scratchb[7:0]   <= v;
            7'h5D: scratchb[15:8]  <= v;
            7'h5E: scratchb[23:16] <= v;
            7'h5F: scratchb[31:24] <= v;
            default: ;
        endcase
    endtask

    typedef enum logic [3:0] {
        ST_IDLE     = 4'd0,
        ST_FETCH_W0 = 4'd1,
        ST_FETCH_W1 = 4'd2,
        ST_DECODE   = 4'd3,
        ST_FETCH_W2 = 4'd4,
        ST_MV_RD    = 4'd5,
        ST_MV_WR    = 4'd6,
        ST_STEP_END = 4'd7
    } state_t;

    state_t      state;
    logic [31:0] mv_src, mv_dst, mv_buf;
    logic [23:0] mv_rem;
    logic        mv_word;

    task automatic finish_instr(input logic halted_now);
        if (single_step) begin
            single_step <= 1'b0;
            idle        <= 1'b1;
            istat[0]    <= 1'b1; // DIP
            dstat[3]    <= 1'b1; // SSI
            state       <= ST_IDLE;
        end else if (halted_now) begin
            idle  <= 1'b1;
            state <= ST_IDLE;
        end else begin
            state <= ST_FETCH_W0;
        end
    endtask

    always_ff @(posedge clk) begin
        logic       wr_en;
        logic [6:0] wr_addr;
        logic [7:0] wr_data;
        wr_en   = 1'b0;
        wr_addr = 7'd0;
        wr_data = 8'd0;
        if (rst) begin
            state   <= ST_IDLE;
            dma_req <= 1'b0;
            dma_we  <= 1'b0;
            dma_addr<= 30'd0;
            dma_be  <= 4'd0;
            dma_wdata <= 32'd0;
            mv_src  <= 32'd0;
            mv_dst  <= 32'd0;
            mv_buf  <= 32'd0;
            mv_rem  <= 24'd0;
            mv_word <= 1'b0;
            reset_core_regs();
        end else begin
            if (reg_req && reg_we && reg_addr == 7'h14 && reg_wdata[6]) begin
                // ISTAT.SRST has top priority and preempts the SCRIPTS FSM
                reset_core_regs();
                istat   <= 8'h40; // hold SRST until cleared
                state   <= ST_IDLE;
                dma_req <= 1'b0;
            end else begin
                // CPU register read side effects
                if (reg_req && !reg_we) begin
                    if (reg_addr == 7'h0C) begin
                        // Reading DSTAT clears DIP and latched status bits (keeps DFE=1)
                        dstat    <= 8'h80;
                        istat[0] <= 1'b0;
                    end else if (reg_addr == 7'h1A) begin
                        istat[5] <= 1'b0; // CTEST2 read clears SIGP
                    end
                end

                // SCRIPTS execution FSM (runs concurrently with non-SRST CPU accesses)
                unique case (state)
                    ST_IDLE: begin
                        dma_req <= 1'b0;
                    end

                    ST_FETCH_W0: begin
                        if (!dma_req) begin
                            dma_req  <= 1'b1;
                            dma_we   <= 1'b0;
                            dma_addr <= dsp[31:2];
                            dma_be   <= 4'hF;
                        end else if (dma_ack) begin
                            logic [31:0] w0;
                            w0 = bswap32(dma_rdata);
                            dma_req <= 1'b0;
                            dcmd    <= w0[31:24];
                            dbc     <= w0[23:0];
                            state   <= ST_FETCH_W1;
                        end
                    end

                    ST_FETCH_W1: begin
                        if (!dma_req) begin
                            dma_req  <= 1'b1;
                            dma_we   <= 1'b0;
                            dma_addr <= dsp[31:2] + 30'd1;
                            dma_be   <= 4'hF;
                        end else if (dma_ack) begin
                            dma_req <= 1'b0;
                            dsps    <= bswap32(dma_rdata);
                            state   <= ST_DECODE;
                        end
                    end

                    ST_DECODE: begin
                        if (dcmd[7:5] == 3'b110) begin
                            // MEMORY MOVE (3 words)
                            state <= ST_FETCH_W2;
                        end else if (dcmd[7:3] == 5'b10011) begin
                            // INT / INTFLY
                            if (cond_met(dbc, sfbr, carry)) begin
                                // Leave DSP pointing at INT (VF3 single-step quirk!)
                                halt     <= 1'b1;
                                istat[0] <= 1'b1; // DIP
                                dstat[2] <= 1'b1; // SIR
                                finish_instr(1'b1);
                            end else begin
                                dsp <= dsp + 32'd8;
                                finish_instr(1'b0);
                            end
                        end else if (dcmd[7:5] == 3'b100) begin
                            // JUMP / CALL / RETURN
                            logic [31:0] target;
                            logic signed [31:0] rel;
                            rel    = {{8{dsps[23]}}, dsps[23:0]};
                            target = dbc[23] ? (dsp + 32'd8 + rel) : dsps;
                            if (cond_met(dbc, sfbr, carry)) begin
                                case (dcmd[4:3])
                                    2'd0: dsp <= target;                                 // JUMP
                                    2'd1: begin temp <= dsp + 32'd8; dsp <= target; end  // CALL
                                    2'd2: dsp <= temp;                                   // RETURN
                                    default: dsp <= dsp + 32'd8;
                                endcase
                            end else begin
                                dsp <= dsp + 32'd8;
                            end
                            finish_instr(1'b0);
                        end else if (dcmd[7:3] == 5'b01101 || dcmd[7:3] == 5'b01110 || dcmd[7:3] == 5'b01111) begin
                            // Defer 1 cycle if a CPU register read is sharing read_reg_byte.
                            if (reg_req && !reg_we) begin
                                state <= ST_DECODE;
                            end else begin
                            // Register Move / Read-Modify-Write
                            logic [6:0] ridx;
                            logic [7:0] rval, opa, opb, res8;
                            logic [8:0] sum9;
                            logic       ncarry;
                            ridx   = dbc[22:16];
                            rval   = rd_val;
                            opa    = (dcmd[4:3] == 2'b01) ? sfbr : rval;
                            opb    = (dcmd[4:3] == 2'b11 && dbc[23]) ? sfbr : dbc[15:8];
                            ncarry = carry;
                            sum9   = 9'd0;
                            case (dcmd[2:0])
                                3'd0: res8 = (dcmd[4:3] == 2'b11) ? opb : opa; // MOV
                                3'd1: begin res8 = {opa[6:0], carry}; ncarry = opa[7]; end // SHL
                                3'd2: res8 = opa | opb; // OR
                                3'd3: res8 = opa ^ opb; // XOR
                                3'd4: res8 = opa & opb; // AND
                                3'd5: begin res8 = {carry, opa[7:1]}; ncarry = opa[0]; end // SHR
                                3'd6: begin sum9 = {1'b0, opa} + {1'b0, opb}; res8 = sum9[7:0]; ncarry = sum9[8]; end // ADD
                                default: begin sum9 = {1'b0, opa} + {1'b0, opb} + {8'd0, carry}; res8 = sum9[7:0]; ncarry = sum9[8]; end // ADC
                            endcase
                            carry <= ncarry;
                            if (dcmd[4:3] == 2'b10) begin
                                sfbr <= res8;
                            end else begin
                                wr_en   = 1'b1;
                                wr_addr = ridx;
                                wr_data = res8;
                            end
                            dsp <= dsp + 32'd8;
                            finish_instr(1'b0);
                            end
                        end else begin
                            // Illegal instruction
                            halt     <= 1'b1;
                            istat[0] <= 1'b1;
                            dstat[0] <= 1'b1; // IID
                            finish_instr(1'b1);
                        end
                    end

                    ST_FETCH_W2: begin
                        if (!dma_req) begin
                            dma_req  <= 1'b1;
                            dma_we   <= 1'b0;
                            dma_addr <= dsp[31:2] + 30'd2;
                            dma_be   <= 4'hF;
                        end else if (dma_ack) begin
                            logic [31:0] w2;
                            w2      = bswap32(dma_rdata);
                            dma_req <= 1'b0;
                            temp    <= w2;
                            mv_src  <= dsps;
                            mv_dst  <= w2;
                            mv_rem  <= dbc;
                            if (dbc == 24'd0) begin
                                dsp <= dsp + 32'd12;
                                finish_instr(1'b0);
                            end else begin
                                state <= ST_MV_RD;
                            end
                        end
                    end

                    ST_MV_RD: begin
                        if (!dma_req) begin
                            logic use_w;
                            use_w    = (mv_src[1:0] == 2'b00) && (mv_dst[1:0] == 2'b00) && (mv_rem >= 24'd4);
                            mv_word  <= use_w;
                            dma_req  <= 1'b1;
                            dma_we   <= 1'b0;
                            dma_addr <= mv_src[31:2];
                            dma_be   <= use_w ? 4'hF : (4'b1000 >> mv_src[1:0]);
                        end else if (dma_ack) begin
                            dma_req <= 1'b0;
                            if (mv_word) begin
                                mv_buf <= dma_rdata;
                            end else begin
                                logic [7:0] b;
                                case (mv_src[1:0])
                                    2'd0: b = dma_rdata[31:24];
                                    2'd1: b = dma_rdata[23:16];
                                    2'd2: b = dma_rdata[15:8];
                                    default: b = dma_rdata[7:0];
                                endcase
                                mv_buf <= {4{b}};
                            end
                            state <= ST_MV_WR;
                        end
                    end

                    ST_MV_WR: begin
                        if (!dma_req) begin
                            dma_req   <= 1'b1;
                            dma_we    <= 1'b1;
                            dma_addr  <= mv_dst[31:2];
                            dma_be    <= mv_word ? 4'hF : (4'b1000 >> mv_dst[1:0]);
                            dma_wdata <= mv_buf;
                        end else if (dma_ack) begin
                            logic [23:0] step_b;
                            step_b  = mv_word ? 24'd4 : 24'd1;
                            dma_req <= 1'b0;
                            mv_src  <= mv_src + {8'd0, step_b};
                            mv_dst  <= mv_dst + {8'd0, step_b};
                            mv_rem  <= mv_rem - step_b;
                            if (mv_rem == step_b) begin
                                dbc  <= 24'd0;
                                dsps <= mv_src + {8'd0, step_b};
                                temp <= mv_dst + {8'd0, step_b};
                                dsp  <= dsp + 32'd12;
                                finish_instr(1'b0);
                            end else begin
                                state <= ST_MV_RD;
                            end
                        end
                    end

                    default: state <= ST_IDLE;
                endcase

                // Non-SRST CPU register writes
                if (reg_req && reg_we) begin
                    if (reg_addr == 7'h14) begin
                        istat[6] <= 1'b0;
                        istat[5] <= reg_wdata[5];
                    end else if (reg_addr == 7'h3B) begin
                        dcntl <= reg_wdata & ~8'h04; // STD self-clears
                        if ((reg_wdata & 8'h14) == 8'h14) begin
                            // VF3 quirk: single-step executes one instruction even if halted
                            if (state == ST_IDLE) begin
                                halt        <= 1'b0;
                                idle        <= 1'b0;
                                single_step <= 1'b1;
                                state       <= ST_FETCH_W0;
                            end
                        end else if ((reg_wdata & 8'h14) == 8'h04) begin
                            if (state == ST_IDLE) begin
                                halt        <= 1'b0;
                                idle        <= 1'b0;
                                single_step <= 1'b0;
                                state       <= ST_FETCH_W0;
                            end
                        end
                    end else begin
                        wr_en   = 1'b1;
                        wr_addr = reg_addr;
                        wr_data = reg_wdata;
                        if (reg_addr == 7'h2F) begin
                            // Auto-start on DSP[31:24] write if DMODE.MAN == 0 (ignores SSM)
                            if (state == ST_IDLE) begin
                                halt <= 1'b0;
                                if (!dmode[0]) begin
                                    idle        <= 1'b0;
                                    single_step <= 1'b0;
                                    state       <= ST_FETCH_W0;
                                end
                            end
                        end
                    end
                end
                if (wr_en) begin
                    write_reg_byte(wr_addr, wr_data);
                end
            end
        end
    end

endmodule
