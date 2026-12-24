// SPDX-License-Identifier: GPL-3.0-or-later
// PowerPC 603e Load/Store Unit driving a 64-bit big-endian data port.
// Handles:
//   - single byte/half/word loads & stores (algebraic, byte-reverse, update)
//   - hardware splitting of misaligned single integer accesses
//   - microsequenced lmw/stmw (alignment exception if ea[1:0] != 0)
//   - microsequenced lswi/lswx/stswi/stswx (byte-granular, big-endian)
//   - dcbz (4 x 64-bit zero beats at 32-byte aligned line)
//   - lwarx/stwcx. single-core reservation

module ppc603e_lsu
    import ppc603e_pkg::*;
    import ppc603e_fp_pkg::*;
(
    input  logic        clk,
    input  logic        rst,

    // Start command from core (pulsed when idle)
    input  logic        start,
    input  lsu_op_t     op,
    input  logic [31:0] inst,       // faulting instruction word for alignment DSISR
    input  logic [31:0] ea,
    input  logic [1:0]  mem_size,   // 0=byte, 1=half, 2=word
    input  logic        mem_sign,
    input  logic        mem_rev,
    input  logic        is_ext,     // eciwx / ecowx
    input  logic        ear_en,     // EAR[E] (Verilog bit 31)
    input  logic [4:0]  rd_start,   // rD/rS index
    input  logic [4:0]  ra_idx,     // rA index (for lmw skip rule)
    input  logic [4:0]  nb_field,   // lswi/stswi NB field
    input  logic [6:0]  xer_cnt,    // lswx/stswx byte count
    input  logic [31:0] store_val,  // single-word store data
    input  logic [63:0] fp_store_val, // FP store data (from FPR)

    // GPR read port for stmw/stsw* (combinational read from core)
    output logic [4:0]  rf_raddr,
    input  logic [31:0] rf_rdata,

    // GPR write port for load/lmw/lsw*
    output logic        rf_we,
    output logic [4:0]  rf_waddr,
    output logic [31:0] rf_wdata,

    // FPR write port for lfs/lfd
    output logic        fp_rf_we,
    output logic [4:0]  fp_rf_waddr,
    output logic [63:0] fp_rf_wdata,

    // Completion status
    output logic        busy,
    output logic        done,
    output logic        align_exc,
    output logic        dsi_exc,
    output logic [31:0] align_dar,
    output logic [31:0] align_dsisr,
    output logic        stwcx_ok,   // CR0.EQ for stwcx.

    // 64-bit big-endian data bus
    output logic        d_req,
    output logic        d_we,
    output logic [31:3] d_addr,
    output logic [7:0]  d_be,
    output logic [63:0] d_wdata,
    input  logic        d_ack,
    input  logic [63:0] d_rdata
);

    typedef enum logic [2:0] {
        ST_IDLE   = 3'd0,
        ST_REQ    = 3'd1,
        ST_STR_RD = 3'd2,
        ST_STR_WR = 3'd3,
        ST_DCBZ   = 3'd4,
        ST_MULT   = 3'd5
    } state_t;

    state_t      state;
    lsu_op_t     cur_op;
    logic [31:0] cur_ea;
    logic [1:0]  cur_size;
    logic        cur_sign;
    logic        cur_rev;
    logic [4:0]  cur_reg;
    logic [4:0]  cur_ra;
    logic [6:0]  byte_idx;
    logic [6:0]  byte_total;
    logic [31:0] accum;
    logic [63:0] fp_accum;
    logic [31:0] cur_wdata;
    logic [63:0] cur_fp_wdata;
    logic [1:0]  dcbz_beat;
    logic [2:0]  byte_off;     // remaining bytes in single misaligned access
    logic        split_second; // second beat of split single access

    // Reservation for lwarx/stwcx.
    logic        res_valid;
    logic [31:2] res_addr;

    // Helpers for big-endian byte placement on 64-bit bus.
    function automatic logic [7:0] get_byte_be(input logic [63:0] w, input logic [2:0] off);
        get_byte_be = w[63 - 8*int'(off) -: 8];
    endfunction

    function automatic logic [31:0] bswap16(input logic [15:0] v);
        bswap16 = {16'd0, v[7:0], v[15:8]};
    endfunction

    function automatic logic [31:0] bswap32(input logic [31:0] v);
        bswap32 = {v[7:0], v[15:8], v[23:16], v[31:24]};
    endfunction

    // Combinational request builder.
    logic [31:0] single_wdata_raw;
    logic [31:0] nbytes_single;
    assign nbytes_single = (cur_size == 2'd0) ? 32'd1 :
                           (cur_size == 2'd1) ? 32'd2 :
                           (cur_size == 2'd2) ? 32'd4 : 32'd8;

    always_comb begin
        single_wdata_raw = cur_wdata;
        if (cur_op == LSU_FSTORE && cur_size == 2'd2)
            single_wdata_raw = fp_double_to_single_store(cur_fp_wdata);
        else if (cur_op == LSU_STFIWX)
            single_wdata_raw = cur_fp_wdata[31:0];
        else if (cur_rev) begin
            if (cur_size == 2'd1)      single_wdata_raw = bswap16(cur_wdata[15:0]);
            else if (cur_size == 2'd2) single_wdata_raw = bswap32(cur_wdata);
        end
    end

    // Compute bus signals from current state.
    int lsu_bi;
    always_comb begin
        lsu_bi   = 0;
        d_req    = 1'b0;
        d_we     = 1'b0;
        d_addr   = cur_ea[31:3];
        d_be     = 8'd0;
        d_wdata  = 64'd0;
        rf_raddr = cur_reg;

        unique case (state)
            ST_REQ: begin
                d_req  = 1'b1;
                d_we   = (cur_op == LSU_STORE) || (cur_op == LSU_STWCX) ||
                         (cur_op == LSU_FSTORE) || (cur_op == LSU_STFIWX);
                d_addr = cur_ea[31:3];
                if (cur_size == 2'd3) begin
                    // Byte-granular 8-byte FP double load/store (splits across 8B boundary).
                    if (!split_second) begin
                        for (int i = 0; i < 8; i++) begin
                            if (i >= int'(cur_ea[2:0])) begin
                                lsu_bi = i - int'(cur_ea[2:0]);
                                d_be[7 - i] = 1'b1;
                                d_wdata[63 - 8*i -: 8] = cur_fp_wdata[8*(7 - lsu_bi) +: 8];
                            end
                        end
                    end else begin
                        for (int i = 0; i < 8; i++) begin
                            if (i < int'(byte_off)) begin
                                lsu_bi = (8 - int'(byte_off)) + i;
                                d_be[7 - i] = 1'b1;
                                d_wdata[63 - 8*i -: 8] = cur_fp_wdata[8*(7 - lsu_bi) +: 8];
                            end
                        end
                    end
                end else if (!split_second) begin
                    // First beat: bytes from cur_ea[2:0] up to min(nbytes_single, 8 - cur_ea[2:0]).
                    for (int i = 0; i < 8; i++) begin
                        if (i >= int'(cur_ea[2:0]) && i < int'(cur_ea[2:0]) + int'(nbytes_single)) begin
                            lsu_bi = i - int'(cur_ea[2:0]);
                            d_be[7 - i] = 1'b1;
                            if (cur_size == 2'd0)
                                d_wdata[63 - 8*i -: 8] = single_wdata_raw[7:0];
                            else if (cur_size == 2'd1)
                                d_wdata[63 - 8*i -: 8] = single_wdata_raw[8*(1 - lsu_bi) +: 8];
                            else
                                d_wdata[63 - 8*i -: 8] = single_wdata_raw[8*(3 - lsu_bi) +: 8];
                        end
                    end
                end else begin
                    // Second beat at next 8-byte aligned address (cur_ea already advanced to 8B boundary).
                    for (int i = 0; i < 8; i++) begin
                        if (i < int'(byte_off)) begin
                            lsu_bi = (int'(nbytes_single) - int'(byte_off)) + i;
                            d_be[7 - i] = 1'b1;
                            if (cur_size == 2'd1)
                                d_wdata[63 - 8*i -: 8] = single_wdata_raw[8*(1 - lsu_bi) +: 8];
                            else
                                d_wdata[63 - 8*i -: 8] = single_wdata_raw[8*(3 - lsu_bi) +: 8];
                        end
                    end
                end
            end

            ST_MULT: begin
                d_req  = 1'b1;
                d_we   = (cur_op == LSU_STMW);
                d_addr = cur_ea[31:3];
                if (cur_ea[2]) begin
                    d_be    = 8'h0F;
                    d_wdata = {32'd0, rf_rdata};
                end else begin
                    d_be    = 8'hF0;
                    d_wdata = {rf_rdata, 32'd0};
                end
            end

            ST_STR_RD: begin
                d_req  = 1'b1;
                d_we   = 1'b0;
                d_addr = cur_ea[31:3];
                d_be   = 8'h01 << (3'd7 - cur_ea[2:0]);
            end

            ST_STR_WR: begin
                d_req   = 1'b1;
                d_we    = 1'b1;
                d_addr  = cur_ea[31:3];
                d_be    = 8'h01 << (3'd7 - cur_ea[2:0]);
                d_wdata = {8{rf_rdata[8*(3 - int'(byte_idx[1:0])) +: 8]}};
            end

            ST_DCBZ: begin
                d_req   = 1'b1;
                d_we    = 1'b1;
                d_addr  = {cur_ea[31:5], dcbz_beat};
                d_be    = 8'hFF;
                d_wdata = 64'd0;
            end

            default: ;
        endcase
    end

    // Helper: assemble bytes from first+second beat into final loaded word.
    function automatic logic [31:0] format_load(
        input logic [31:0] raw,
        input logic [1:0]  sz,
        input logic        sgn,
        input logic        rev
    );
        logic [31:0] v;
        v = raw;
        if (sz == 2'd0) begin
            format_load = {24'd0, v[7:0]};
        end else if (sz == 2'd1) begin
            if (rev)
                format_load = {16'd0, v[7:0], v[15:8]};
            else if (sgn)
                format_load = {{16{v[15]}}, v[15:0]};
            else
                format_load = {16'd0, v[15:0]};
        end else begin
            if (rev)
                format_load = bswap32(v);
            else
                format_load = v;
        end
    endfunction

    assign busy = (state != ST_IDLE);

    // Count bytes that fit in the first beat.
    logic [3:0] first_fit;
    assign first_fit = 4'd8 - {1'b0, cur_ea[2:0]};

    always_ff @(posedge clk) begin
        if (rst) begin
            state        <= ST_IDLE;
            cur_op       <= LSU_LOAD;
            cur_ea       <= 32'd0;
            cur_size     <= 2'd0;
            cur_sign     <= 1'b0;
            cur_rev      <= 1'b0;
            cur_reg      <= 5'd0;
            cur_ra       <= 5'd0;
            byte_idx     <= 7'd0;
            byte_total   <= 7'd0;
            accum        <= 32'd0;
            fp_accum     <= 64'd0;
            cur_wdata    <= 32'd0;
            cur_fp_wdata <= 64'd0;
            dcbz_beat    <= 2'd0;
            byte_off     <= 3'd0;
            split_second <= 1'b0;
            res_valid    <= 1'b0;
            res_addr     <= 30'd0;
            rf_we        <= 1'b0;
            rf_waddr     <= 5'd0;
            rf_wdata     <= 32'd0;
            fp_rf_we     <= 1'b0;
            fp_rf_waddr  <= 5'd0;
            fp_rf_wdata  <= 64'd0;
            done         <= 1'b0;
            align_exc    <= 1'b0;
            dsi_exc      <= 1'b0;
            align_dar    <= 32'd0;
            align_dsisr  <= 32'd0;
            stwcx_ok     <= 1'b0;
        end else begin
            rf_we     <= 1'b0;
            fp_rf_we  <= 1'b0;
            done      <= 1'b0;
            align_exc <= 1'b0;
            dsi_exc   <= 1'b0;
            stwcx_ok  <= 1'b0;

            unique case (state)
                ST_IDLE: begin
                    if (start) begin
                        cur_op       <= op;
                        cur_ea       <= ea;
                        cur_size     <= mem_size;
                        cur_sign     <= mem_sign;
                        cur_rev      <= mem_rev;
                        cur_reg      <= rd_start;
                        cur_ra       <= ra_idx;
                        cur_wdata    <= store_val;
                        cur_fp_wdata <= fp_store_val;
                        accum        <= 32'd0;
                        fp_accum     <= 64'd0;
                        byte_idx     <= 7'd0;
                        split_second <= 1'b0;
                        byte_off     <= 3'd0;
                        dcbz_beat    <= 2'd0;

                        unique case (op)
                            LSU_LOAD, LSU_STORE, LSU_FLOAD, LSU_FSTORE, LSU_STFIWX: begin
                                if (is_ext && !ear_en) begin
                                    dsi_exc     <= 1'b1;
                                    align_dar   <= ea;
                                    align_dsisr <= DSISR_EAR_DIS | ((op == LSU_STORE) ? DSISR_STORE : 32'd0);
                                    done        <= 1'b1;
                                end else if (is_ext && ea[1:0] != 2'b00) begin
                                    align_exc   <= 1'b1;
                                    align_dar   <= ea;
                                    align_dsisr <= align_dsisr_from_inst(inst);
                                    done        <= 1'b1;
                                end else begin
                                    state <= ST_REQ;
                                end
                            end
                            LSU_LWARX: begin
                                if (ea[1:0] != 2'b00) begin
                                    align_exc   <= 1'b1;
                                    align_dar   <= ea + 32'd4;
                                    align_dsisr <= align_dsisr_from_inst(inst);
                                    done        <= 1'b1;
                                end else begin
                                    res_valid <= 1'b1;
                                    res_addr  <= ea[31:2];
                                    state     <= ST_REQ;
                                end
                            end
                            LSU_STWCX: begin
                                if (ea[1:0] != 2'b00) begin
                                    align_exc   <= 1'b1;
                                    align_dar   <= ea + 32'd4;
                                    align_dsisr <= align_dsisr_from_inst(inst);
                                    res_valid   <= 1'b0;
                                    done        <= 1'b1;
                                end else if (res_valid && res_addr == ea[31:2]) begin
                                    res_valid <= 1'b0;
                                    state     <= ST_REQ;
                                end else begin
                                    res_valid <= 1'b0;
                                    stwcx_ok  <= 1'b0;
                                    done      <= 1'b1;
                                end
                            end
                            LSU_LMW, LSU_STMW: begin
                                if (ea[1:0] != 2'b00) begin
                                    align_exc   <= 1'b1;
                                    align_dar   <= ea + 32'd4;
                                    align_dsisr <= align_dsisr_from_inst(inst);
                                    done        <= 1'b1;
                                end else begin
                                    state <= ST_MULT;
                                end
                            end
                            LSU_LSWI, LSU_STSWI: begin
                                byte_total <= (nb_field == 5'd0) ? 7'd32 : {2'd0, nb_field};
                                state      <= (op == LSU_LSWI) ? ST_STR_RD : ST_STR_WR;
                            end
                            LSU_LSWX, LSU_STSWX: begin
                                if (xer_cnt == 7'd0) begin
                                    done <= 1'b1;
                                end else begin
                                    byte_total <= xer_cnt;
                                    state      <= (op == LSU_LSWX) ? ST_STR_RD : ST_STR_WR;
                                end
                            end
                            LSU_DCBZ: begin
                                state <= ST_DCBZ;
                            end
                            default: done <= 1'b1;
                        endcase
                    end
                end

                ST_REQ: begin
                    if (d_ack) begin
                        logic [31:0] next_acc;
                        next_acc = accum;
                        if (!split_second) begin
                            if (cur_op == LSU_FLOAD && cur_size == 2'd3) begin
                                if (cur_ea[2:0] == 3'b000) begin
                                    fp_rf_we    <= 1'b1;
                                    fp_rf_waddr <= cur_reg;
                                    fp_rf_wdata <= d_rdata;
                                    done        <= 1'b1;
                                    state       <= ST_IDLE;
                                end else begin
                                    logic [63:0] fp_next;
                                    fp_next = 64'd0;
                                    for (int i = 0; i < 8; i++) begin
                                        if (i < int'(first_fit))
                                            fp_next[8*(7 - i) +: 8] = get_byte_be(d_rdata, cur_ea[2:0] + 3'(i));
                                    end
                                    fp_accum     <= fp_next;
                                    byte_off     <= 3'(4'd8 - first_fit);
                                    cur_ea       <= {cur_ea[31:3] + 29'd1, 3'b000};
                                    split_second <= 1'b1;
                                end
                            end else if (cur_op == LSU_LOAD || cur_op == LSU_LWARX ||
                                         (cur_op == LSU_FLOAD && cur_size == 2'd2)) begin
                                if (nbytes_single <= {28'd0, first_fit}) begin
                                    // Fits in one 64-bit beat.
                                    for (int i = 0; i < 4; i++) begin
                                        if (i < int'(nbytes_single))
                                            next_acc[8*(int'(nbytes_single) - 1 - i) +: 8] = get_byte_be(d_rdata, cur_ea[2:0] + 3'(i));
                                    end
                                    if (cur_op == LSU_FLOAD) begin
                                        fp_rf_we    <= 1'b1;
                                        fp_rf_waddr <= cur_reg;
                                        fp_rf_wdata <= fp_single_to_double_load(next_acc);
                                    end else begin
                                        rf_we    <= 1'b1;
                                        rf_waddr <= cur_reg;
                                        rf_wdata <= format_load(next_acc, cur_size, cur_sign, cur_rev);
                                    end
                                    done     <= 1'b1;
                                    state    <= ST_IDLE;
                                end else begin
                                    // Crosses 8-byte boundary: collect first half.
                                    for (int i = 0; i < 4; i++) begin
                                        if (i < int'(first_fit))
                                            next_acc[8*(int'(nbytes_single) - 1 - i) +: 8] = get_byte_be(d_rdata, cur_ea[2:0] + 3'(i));
                                    end
                                    accum        <= next_acc;
                                    byte_off     <= 3'(int'(nbytes_single) - int'(first_fit));
                                    cur_ea       <= {cur_ea[31:3] + 29'd1, 3'b000};
                                    split_second <= 1'b1;
                                end
                            end else begin
                                // Store / stwcx.
                                if (nbytes_single <= {28'd0, first_fit}) begin
                                    stwcx_ok <= (cur_op == LSU_STWCX);
                                    done     <= 1'b1;
                                    state    <= ST_IDLE;
                                end else begin
                                    byte_off     <= 3'(int'(nbytes_single) - int'(first_fit));
                                    cur_ea       <= {cur_ea[31:3] + 29'd1, 3'b000};
                                    split_second <= 1'b1;
                                end
                            end
                        end else begin
                            // Second beat completes the misaligned access.
                            if (cur_op == LSU_FLOAD && cur_size == 2'd3) begin
                                logic [63:0] fp_next;
                                fp_next = fp_accum;
                                for (int i = 0; i < 8; i++) begin
                                    if (i < int'(byte_off))
                                        fp_next[8*(int'(byte_off) - 1 - i) +: 8] = get_byte_be(d_rdata, 3'(i));
                                end
                                fp_rf_we    <= 1'b1;
                                fp_rf_waddr <= cur_reg;
                                fp_rf_wdata <= fp_next;
                            end else if (cur_op == LSU_FLOAD && cur_size == 2'd2) begin
                                for (int i = 0; i < 4; i++) begin
                                    if (i < int'(byte_off))
                                        next_acc[8*(int'(byte_off) - 1 - i) +: 8] = get_byte_be(d_rdata, 3'(i));
                                end
                                fp_rf_we    <= 1'b1;
                                fp_rf_waddr <= cur_reg;
                                fp_rf_wdata <= fp_single_to_double_load(next_acc);
                            end else if (cur_op == LSU_LOAD) begin
                                logic [31:0] got;
                                got = 32'd0;
                                for (int i = 0; i < 4; i++) begin
                                    if (i < int'(byte_off))
                                        next_acc[8*(int'(byte_off) - 1 - i) +: 8] = get_byte_be(d_rdata, 3'(i));
                                end
                                got      = format_load(next_acc, cur_size, cur_sign, cur_rev);
                                rf_we    <= 1'b1;
                                rf_waddr <= cur_reg;
                                rf_wdata <= got;
                            end
                            done         <= 1'b1;
                            split_second <= 1'b0;
                            state        <= ST_IDLE;
                        end
                    end
                end

                ST_MULT: begin
                    if (d_ack) begin
                        if (cur_op == LSU_LMW) begin
                            // MPCFPE32B: rA is not overwritten when in range rD..r31 (unless rA==0).
                            if (cur_reg != cur_ra || cur_ra == 5'd0) begin
                                rf_we    <= 1'b1;
                                rf_waddr <= cur_reg;
                                rf_wdata <= cur_ea[2] ? d_rdata[31:0] : d_rdata[63:32];
                            end
                        end
                        if (cur_reg == 5'd31) begin
                            done  <= 1'b1;
                            state <= ST_IDLE;
                        end else begin
                            cur_reg <= cur_reg + 5'd1;
                            cur_ea  <= cur_ea + 32'd4;
                        end
                    end
                end

                ST_STR_RD: begin
                    if (d_ack) begin
                        logic [7:0]  b;
                        logic [31:0] next_w;
                        b = get_byte_be(d_rdata, cur_ea[2:0]);
                        // Zero remaining bytes on first byte of a register word.
                        next_w = (byte_idx[1:0] == 2'b00) ? 32'd0 : accum;
                        next_w[8*(3 - int'(byte_idx[1:0])) +: 8] = b;

                        if (byte_idx[1:0] == 2'b11 || (byte_idx + 7'd1) == byte_total) begin
                            // Skip overwriting rA if lswi/lswx targets it (except last-check).
                            if (cur_reg != cur_ra || cur_ra == 5'd0) begin
                                rf_we    <= 1'b1;
                                rf_waddr <= cur_reg;
                                rf_wdata <= next_w;
                            end
                            accum   <= 32'd0;
                            cur_reg <= cur_reg + 5'd1;
                        end else begin
                            accum <= next_w;
                        end

                        if ((byte_idx + 7'd1) == byte_total) begin
                            done  <= 1'b1;
                            state <= ST_IDLE;
                        end else begin
                            byte_idx <= byte_idx + 7'd1;
                            cur_ea   <= cur_ea + 32'd1;
                        end
                    end
                end

                ST_STR_WR: begin
                    if (d_ack) begin
                        if (byte_idx[1:0] == 2'b11)
                            cur_reg <= cur_reg + 5'd1;
                        if ((byte_idx + 7'd1) == byte_total) begin
                            done  <= 1'b1;
                            state <= ST_IDLE;
                        end else begin
                            byte_idx <= byte_idx + 7'd1;
                            cur_ea   <= cur_ea + 32'd1;
                        end
                    end
                end

                ST_DCBZ: begin
                    if (d_ack) begin
                        if (dcbz_beat == 2'd3) begin
                            done  <= 1'b1;
                            state <= ST_IDLE;
                        end else begin
                            dcbz_beat <= dcbz_beat + 2'd1;
                        end
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
