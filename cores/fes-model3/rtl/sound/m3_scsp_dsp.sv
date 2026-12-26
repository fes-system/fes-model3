// SPDX-License-Identifier: GPL-3.0-or-later
// Clean-room Dual-SCSP FX DSP Engine (time-multiplexed Master + Slave).
// Matches SCSP DSP execution timing (COEF, MADRS, MPRO, TEMP, MEMS, MIXS, EFREG):
//   - 0x7C0..0x7FF is UNMAPPED (not a MADRS mirror — VF3 clears 0x7C0..0x7FF).
//   - IWT commits after INPUTS is read in the same step (critical for VF3 reverb).
//   - MRD/MWT execute on the following step; read takes priority over write.
//   - Steps LastStep..min(127, LastStep+1) execute as NOPs to drain memory pipeline.

module m3_scsp_dsp
    import m3_scsp_pkg::*;
(
    input  logic        clk,
    input  logic        rst,

    // CPU register access port (offset 0x700..0xEDF, byte addr[11:1])
    input  logic        reg_req,
    input  logic        reg_we,
    input  logic        reg_chip,
    input  logic [11:1] reg_addr,      // byte offset[11:1] (0x380..0x76F)
    input  logic [1:0]  reg_be,
    input  logic [15:0] reg_wdata,
    output logic        reg_ready,
    output logic [15:0] reg_rdata,

    // Voice-mixer MIXS accumulate port
    input  logic        mixs_we,
    input  logic        mixs_chip,
    input  logic [3:0]  mixs_sel,
    input  logic signed [19:0] mixs_add,

    // Voice-mixer EFREG read port
    input  logic        ef_chip,
    input  logic [3:0]  ef_sel,
    output logic [15:0] ef_val,

    // Sample execution handshake
    input  logic        dsp_start,
    input  logic        dsp_chip,
    input  logic [1:0]  rbl_in,
    input  logic [6:0]  rbp_in,
    output logic        dsp_busy,
    output logic        dsp_done,

    // Sound memory port (16-bit word, region = chip: 0=ram1, 1=ram2)
    output logic        mem_req,
    output logic        mem_we,
    output logic        mem_chip,
    output logic [19:1] mem_addr,
    output logic [15:0] mem_wdata,
    input  logic        mem_ack,
    input  logic [15:0] mem_rdata
);

    // -------------------------------------------------------------------------
    // M20K / MLAB storage for both SCSPs (chip bit is MSB)
    // -------------------------------------------------------------------------
    (* ramstyle = "M20K, no_rw_check" *) logic [15:0] coef_ram  [0:127];
    (* ramstyle = "M20K, no_rw_check" *) logic [15:0] madrs_ram [0:63];
    (* ramstyle = "M20K, no_rw_check" *) logic [15:0] mpro_w0   [0:255];
    (* ramstyle = "M20K, no_rw_check" *) logic [15:0] mpro_w1   [0:255];
    (* ramstyle = "M20K, no_rw_check" *) logic [15:0] mpro_w2   [0:255];
    (* ramstyle = "M20K, no_rw_check" *) logic [15:0] mpro_w3   [0:255];
    (* ramstyle = "M20K, no_rw_check" *) logic [23:0] temp_ram  [0:255];
    (* ramstyle = "MLAB, no_rw_check" *) logic [23:0] mems_ram  [0:63];
    (* ramstyle = "MLAB, no_rw_check" *) logic [19:0] mixs_ram  [0:31];
    (* ramstyle = "MLAB, no_rw_check" *) logic [15:0] efreg_ram [0:31];

    // Per-chip persistent DSP state
    logic signed [25:0] acc        [0:1];
    logic signed [23:0] inputs_r   [0:1];
    logic signed [12:0] frc_reg    [0:1];
    logic signed [23:0] y_reg      [0:1];
    logic [11:0]        adrs_reg   [0:1];
    logic signed [23:0] memval     [0:1];
    logic [18:0]        rwaddr     [0:1];
    logic [15:0]        writeval   [0:1];
    logic [1:0]         read_pend  [0:1]; // 0=none, 1=float, 2=NOFL int16
    logic [1:0]         write_pend;
    logic [15:0]        dec_r      [0:1];
    logic [1:0]         stopped;
    logic [7:0]         last_step  [0:1];

    // Decode CPU register region (byte offset = {cpu_addr_l, 1'b0})
    wire is_coef  = (cpu_addr_l >= 11'h380) && (cpu_addr_l < 11'h3C0); // 0x700..0x77F
    wire is_madrs = (cpu_addr_l >= 11'h3C0) && (cpu_addr_l < 11'h3E0); // 0x780..0x7BF
    // 0x7C0..0x7FF intentionally unmapped (never mirror MADRS)
    wire is_mpro  = (cpu_addr_l >= 11'h400) && (cpu_addr_l < 11'h600); // 0x800..0xBFF
    wire is_temp  = (cpu_addr_l >= 11'h600) && (cpu_addr_l < 11'h700); // 0xC00..0xDFF
    wire is_mems  = (cpu_addr_l >= 11'h700) && (cpu_addr_l < 11'h740); // 0xE00..0xE7F
    wire is_mixs  = (cpu_addr_l >= 11'h740) && (cpu_addr_l < 11'h760); // 0xE80..0xEBF
    wire is_efreg = (cpu_addr_l >= 11'h760) && (cpu_addr_l < 11'h770); // 0xEC0..0xEDF

    // Execution & scan FSM
    typedef enum logic [3:0] {
        ST_IDLE     = 4'd0,
        ST_SCAN     = 4'd1,
        ST_SCAN_RD  = 4'd2,
        ST_FETCH    = 4'd3,
        ST_EXEC1    = 4'd4,
        ST_EXEC2    = 4'd5,
        ST_MEM_WAIT = 4'd6,
        ST_NEXT     = 4'd7,
        ST_CLR_MIXS = 4'd8,
        ST_CPU_RMW  = 4'd9
    } state_t;

    state_t state;
    logic       cur_chip;
    logic [7:0] step_idx;
    logic [7:0] end_step;
    logic [1:0] cur_rbl;
    logic [6:0] cur_rbp;
    logic [3:0] clr_idx;
    logic       scan_chip;
    logic [7:0] scan_step;
    logic [7:0] scan_last;

    // CPU RMW latch for byte writes & synchronous readback
    logic        cpu_rd_pend;
    logic        cpu_wr_pend;
    logic        cpu_chip_l;
    logic [11:1] cpu_addr_l;
    logic [1:0]  cpu_be_l;
    logic [15:0] cpu_wdata_l;
    logic [15:0] cpu_rdata_q;
    logic        cpu_ready_q;

    // Stage latches
    logic [63:0] cur_mpro;
    logic [15:0] cur_coef;
    logic [15:0] cur_madrs;
    logic [23:0] cur_temp;
    logic [23:0] cur_mems;
    logic [19:0] cur_mixs;
    logic signed [23:0] exec_inputs;
    logic signed [23:0] exec_shifted;
    logic signed [25:0] exec_b;
    logic signed [36:0] exec_prod;
    logic [15:0] exec_next_rwaddr;
    logic [11:0] exec_adrs_next;
    logic        exec_is_nop;

    // MPRO decoded fields (valid in ST_EXEC1/2)
    wire [6:0] tra   = cur_mpro[62:56];
    wire       twt   = cur_mpro[55];
    wire [6:0] twa   = cur_mpro[54:48];
    wire       xsel  = cur_mpro[47];
    wire [1:0] ysel  = cur_mpro[46:45];
    wire [5:0] ira   = cur_mpro[43:38];
    wire       iwt   = cur_mpro[37];
    wire [4:0] iwa   = cur_mpro[36:32];
    wire       tbl   = cur_mpro[31];
    wire       mwt   = cur_mpro[30];
    wire       mrd   = cur_mpro[29];
    wire       ewt   = cur_mpro[28];
    wire [3:0] ewa   = cur_mpro[27:24];
    wire       adrl  = cur_mpro[23];
    wire       frcl  = cur_mpro[22];
    wire [1:0] shf   = cur_mpro[21:20];
    wire       yrl   = cur_mpro[19];
    wire       negb  = cur_mpro[18];
    wire       zero  = cur_mpro[17];
    wire       bsel  = cur_mpro[16];
    wire [5:0] cidx  = cur_mpro[14:9];
    wire       nofl  = cur_mpro[8];
    wire [4:0] masa  = cur_mpro[6:2];
    wire       adreb = cur_mpro[1];
    wire       nxadr = cur_mpro[0];

    // MIXS accumulate staging (1-cycle RMW when DSP is idle)
    logic        mixs_acc_pend;
    logic        mixs_acc_chip;
    logic [3:0]  mixs_acc_sel;
    logic signed [19:0] mixs_acc_add;

    // Direct outputs
    assign dsp_busy  = (state != ST_IDLE) && (state != ST_CPU_RMW);
    assign reg_ready = cpu_ready_q;
    assign reg_rdata = cpu_rdata_q;
    assign ef_val    = efreg_ram[{ef_chip, ef_sel}];

    // Synchronous read ports for M20K inference
    logic [7:0]  mpro_raddr;
    logic [15:0] mpro_rq0, mpro_rq1, mpro_rq2, mpro_rq3;
    logic [6:0]  coef_raddr;
    logic [15:0] coef_rq;
    logic [5:0]  madrs_raddr;
    logic [15:0] madrs_rq;
    logic [7:0]  temp_raddr;
    logic [23:0] temp_rq;

    wire [15:0] rbl_mask = (16'd8192 << cur_rbl) - 16'd1;

    // Helper: merge byte write into 16-bit word
    function automatic logic [15:0] merge16(input logic [15:0] old_v, input logic [15:0] new_v, input logic [1:0] be);
        merge16 = {be[1] ? new_v[15:8] : old_v[15:8], be[0] ? new_v[7:0] : old_v[7:0]};
    endfunction

    // Helper: compute step memory address
    logic [15:0] rw_mask_val;
    logic [15:0] rw_base_add;
    logic [18:0] rw_final_addr;
    always_comb begin
        rw_base_add = cur_madrs + (nxadr ? 16'd1 : 16'd0)
                      + (adreb ? {{4{adrs_reg[cur_chip][11]}}, adrs_reg[cur_chip]} : 16'd0);
        if (!tbl)
            rw_mask_val = (rw_base_add + dec_r[cur_chip]) & rbl_mask;
        else
            rw_mask_val = rw_base_add;
        rw_final_addr = ({3'd0, rw_mask_val} + {cur_rbp, 12'd0});
    end

    // Synchronous RAM read address muxes
    always_comb begin
        mpro_raddr  = {cur_chip, step_idx[6:0]};
        coef_raddr  = {cur_chip, fetch_cidx_c};
        madrs_raddr = {cur_chip, fetch_masa_c};
        temp_raddr  = {cur_chip, 7'({1'b0, fetch_tra_c} + dec_r[cur_chip][6:0])};
        if (state == ST_IDLE && dsp_start) begin
            mpro_raddr = {dsp_chip, 7'd0};
        end else if (state == ST_NEXT) begin
            mpro_raddr = {cur_chip, 7'(step_idx[6:0] + 7'd1)};
        end else if (state == ST_SCAN) begin
            mpro_raddr = {scan_chip, scan_step[6:0]};
        end else if (state == ST_IDLE && reg_req) begin
            mpro_raddr  = {reg_chip, reg_addr[9:3]};
            coef_raddr  = {reg_chip, reg_addr[6:1]};
            madrs_raddr = {reg_chip, reg_addr[5:1]};
            temp_raddr  = {reg_chip, reg_addr[8:2]};
        end
    end

    always_ff @(posedge clk) begin
        mpro_rq0 <= mpro_w0[mpro_raddr];
        mpro_rq1 <= mpro_w1[mpro_raddr];
        mpro_rq2 <= mpro_w2[mpro_raddr];
        mpro_rq3 <= mpro_w3[mpro_raddr];
        coef_rq  <= coef_ram[coef_raddr];
        madrs_rq <= madrs_ram[madrs_raddr];
        temp_rq  <= temp_ram[temp_raddr];
    end

    // Temporary combinational helpers hoisted cleanly for Verilator
    logic [63:0]        fetch_mpro_c;
    logic [6:0]         fetch_tra_c;
    logic [5:0]         fetch_cidx_c;
    logic [4:0]         fetch_masa_c;
    logic [15:0]        mpro_sel_q;
    logic [15:0]        cpu_old_w;
    logic signed [23:0] eff_temp_c;
    logic signed [23:0] eff_inp_c;
    logic signed [12:0] y_op_c;
    logic signed [25:0] shf_raw_c;
    logic signed [23:0] shf_val_c;
    logic signed [23:0] x_op_c;
    logic signed [25:0] b_op_c;
    logic signed [36:0] mul_res_c;
    logic signed [23:0] acc_in_c;
    logic [19:0]        mixs_cur_c;
    logic signed [20:0] mixs_sum_c;

    always_comb begin
        fetch_mpro_c = (step_idx >= last_step[cur_chip]) ? 64'd0 : {mpro_rq0, mpro_rq1, mpro_rq2, mpro_rq3};
        fetch_tra_c  = fetch_mpro_c[62:56];
        fetch_cidx_c = fetch_mpro_c[14:9];
        fetch_masa_c = fetch_mpro_c[6:2];

        unique case (cpu_addr_l[2:1])
            2'd0:    mpro_sel_q = mpro_rq0;
            2'd1:    mpro_sel_q = mpro_rq1;
            2'd2:    mpro_sel_q = mpro_rq2;
            default: mpro_sel_q = mpro_rq3;
        endcase

        cpu_old_w = 16'd0;
        if (is_coef)      cpu_old_w = coef_rq;
        else if (is_madrs) cpu_old_w = madrs_rq;
        else if (is_mpro)  cpu_old_w = mpro_sel_q;
        else if (is_temp)  cpu_old_w = cpu_addr_l[1] ? temp_rq[23:8] : {8'd0, temp_rq[7:0]};
        else if (is_mems)  cpu_old_w = cpu_addr_l[1] ? mems_ram[{cpu_chip_l, cpu_addr_l[6:2]}][23:8]
                                                     : {8'd0, mems_ram[{cpu_chip_l, cpu_addr_l[6:2]}][7:0]};
        else if (is_mixs)  cpu_old_w = cpu_addr_l[1] ? mixs_ram[{cpu_chip_l, cpu_addr_l[5:2]}][19:4]
                                                     : {12'd0, mixs_ram[{cpu_chip_l, cpu_addr_l[5:2]}][3:0]};
        else if (is_efreg) cpu_old_w = efreg_ram[{cpu_chip_l, cpu_addr_l[4:1]}];

        // ST_EXEC1 combinational ALU
        eff_temp_c = $signed(cur_temp);
        if (ira <= 6'h1F)      eff_inp_c = $signed(cur_mems);
        else if (ira <= 6'h2F) eff_inp_c = $signed({cur_mixs, 4'd0});
        else if (ira <= 6'h31) eff_inp_c = 24'sd0; // EXTS external input unused on Model 3 Step 1.0
        else                   eff_inp_c = inputs_r[cur_chip];

        unique case (ysel)
            2'd0:    y_op_c = frc_reg[cur_chip];
            2'd1:    y_op_c = $signed(cur_coef[15:3]);
            2'd2:    y_op_c = $signed(y_reg[cur_chip][23:11]);
            default: y_op_c = $signed({1'b0, y_reg[cur_chip][15:4]});
        endcase

        shf_raw_c = (shf == 2'd1 || shf == 2'd2) ? (acc[cur_chip] <<< 1) : acc[cur_chip];
        if (shf < 2'd2) shf_val_c = scsp_clamp24(shf_raw_c);
        else            shf_val_c = shf_raw_c[23:0];

        x_op_c    = xsel ? eff_inp_c : eff_temp_c;
        b_op_c    = bsel ? acc[cur_chip] : {{2{eff_temp_c[23]}}, eff_temp_c};
        if (negb) b_op_c = -b_op_c;
        if (zero) b_op_c = 26'sd0;
        mul_res_c = $signed(x_op_c) * $signed(y_op_c);
        acc_in_c  = eff_inp_c;

        mixs_cur_c = mixs_ram[{mixs_acc_chip, mixs_acc_sel}];
        mixs_sum_c = $signed({mixs_cur_c[19], mixs_cur_c}) + $signed({mixs_acc_add[19], mixs_acc_add});
    end

    // Intermediate fetch registers for 1-cycle RAM reads in ST_FETCH
    logic fetch_phase;

    always_ff @(posedge clk) begin
        dsp_done    <= 1'b0;
        cpu_ready_q <= 1'b0;

        if (rst) begin
            state            <= ST_IDLE;
            cur_chip         <= 1'b0;
            step_idx         <= 8'd0;
            end_step         <= 8'd0;
            cur_rbl          <= 2'd0;
            cur_rbp          <= 7'd0;
            clr_idx          <= 4'd0;
            scan_chip        <= 1'b0;
            scan_step        <= 8'd0;
            scan_last        <= 8'd0;
            stopped          <= 2'b11;
            write_pend       <= 2'b00;
            mem_req          <= 1'b0;
            mem_we           <= 1'b0;
            mem_chip         <= 1'b0;
            mem_addr         <= 19'd0;
            mem_wdata        <= 16'd0;
            cpu_rd_pend      <= 1'b0;
            cpu_wr_pend      <= 1'b0;
            cpu_chip_l       <= 1'b0;
            cpu_addr_l       <= 11'd0;
            cpu_be_l         <= 2'b00;
            cpu_wdata_l      <= 16'd0;
            cpu_rdata_q      <= 16'd0;
            fetch_phase      <= 1'b0;
            cur_mpro         <= 64'd0;
            cur_coef         <= 16'd0;
            cur_madrs        <= 16'd0;
            cur_temp         <= 24'd0;
            cur_mems         <= 24'd0;
            cur_mixs         <= 20'd0;
            exec_inputs      <= 24'sd0;
            exec_shifted     <= 24'sd0;
            exec_b           <= 26'sd0;
            exec_prod        <= 37'sd0;
            exec_next_rwaddr <= 16'd0;
            exec_adrs_next   <= 12'd0;
            exec_is_nop      <= 1'b0;
            mixs_acc_pend    <= 1'b0;
            mixs_acc_chip    <= 1'b0;
            mixs_acc_sel     <= 4'd0;
            mixs_acc_add     <= 20'sd0;
            for (int c = 0; c < 2; c++) begin
                acc[c]       <= 26'sd0;
                inputs_r[c]  <= 24'sd0;
                frc_reg[c]   <= 13'sd0;
                y_reg[c]     <= 24'sd0;
                adrs_reg[c]  <= 12'd0;
                memval[c]    <= 24'sd0;
                rwaddr[c]    <= 19'd0;
                writeval[c]  <= 16'd0;
                read_pend[c] <= 2'd0;
                dec_r[c]     <= 16'd0;
                last_step[c] <= 8'd0;
            end
        end else begin
            // Latch MIXS voice accumulate request (always serviced while DSP idle)
            if (mixs_we) begin
                mixs_acc_pend <= 1'b1;
                mixs_acc_chip <= mixs_chip;
                mixs_acc_sel  <= mixs_sel;
                mixs_acc_add  <= mixs_add;
            end

            // Commit pending MIXS accumulation when FSM is idle
            if (mixs_acc_pend && (state == ST_IDLE)) begin
                mixs_ram[{mixs_acc_chip, mixs_acc_sel}] <=
                    (mixs_sum_c > 21'sd524287) ? 20'h7FFFF :
                    (mixs_sum_c < -21'sd524288) ? 20'h80000 : mixs_sum_c[19:0];
                if (!mixs_we) mixs_acc_pend <= 1'b0;
            end

            unique case (state)
                ST_IDLE: begin
                    mem_req <= 1'b0;
                    if (dsp_start) begin
                        cur_chip    <= dsp_chip;
                        cur_rbl     <= rbl_in;
                        cur_rbp     <= rbp_in;
                        step_idx    <= 8'd0;
                        clr_idx     <= 4'd0;
                        fetch_phase <= 1'b0;
                        if (stopped[dsp_chip]) begin
                            state <= ST_CLR_MIXS;
                        end else begin
                            logic [8:0] es;
                            es = {1'b0, last_step[dsp_chip]} + 9'd2;
                            end_step <= (es > 9'd128) ? 8'd128 : es[7:0];
                            state    <= ST_FETCH;
                        end
                    end else if (reg_req && !cpu_ready_q && !mixs_acc_pend) begin
                        cpu_chip_l  <= reg_chip;
                        cpu_addr_l  <= reg_addr;
                        cpu_be_l    <= reg_be;
                        cpu_wdata_l <= reg_wdata;
                        cpu_rd_pend <= !reg_we;
                        cpu_wr_pend <= reg_we;
                        state       <= ST_CPU_RMW;
                    end
                end

                ST_CPU_RMW: begin
                    logic [15:0] merged;
                    merged = merge16(cpu_old_w, cpu_wdata_l, cpu_be_l);
                    if (cpu_rd_pend) begin
                        cpu_rdata_q <= cpu_old_w;
                    end
                    if (cpu_wr_pend) begin
                        if (cpu_addr_l >= 11'h380 && cpu_addr_l < 11'h3C0) begin
                            coef_ram[{cpu_chip_l, cpu_addr_l[6:1]}] <= merged;
                        end else if (cpu_addr_l >= 11'h3C0 && cpu_addr_l < 11'h3E0) begin
                            madrs_ram[{cpu_chip_l, cpu_addr_l[5:1]}] <= merged;
                        end else if (cpu_addr_l >= 11'h400 && cpu_addr_l < 11'h600) begin
                            unique case (cpu_addr_l[2:1])
                                2'd0:    mpro_w0[{cpu_chip_l, cpu_addr_l[9:3]}] <= merged;
                                2'd1:    mpro_w1[{cpu_chip_l, cpu_addr_l[9:3]}] <= merged;
                                2'd2:    mpro_w2[{cpu_chip_l, cpu_addr_l[9:3]}] <= merged;
                                default: mpro_w3[{cpu_chip_l, cpu_addr_l[9:3]}] <= merged;
                            endcase
                        end else if (cpu_addr_l >= 11'h600 && cpu_addr_l < 11'h700) begin
                            if (cpu_addr_l[1])
                                temp_ram[{cpu_chip_l, cpu_addr_l[8:2]}] <= {merged, temp_rq[7:0]};
                            else
                                temp_ram[{cpu_chip_l, cpu_addr_l[8:2]}] <= {temp_rq[23:8], merged[7:0]};
                        end else if (cpu_addr_l >= 11'h700 && cpu_addr_l < 11'h740) begin
                            logic [23:0] cur_m;
                            cur_m = mems_ram[{cpu_chip_l, cpu_addr_l[6:2]}];
                            if (cpu_addr_l[1])
                                mems_ram[{cpu_chip_l, cpu_addr_l[6:2]}] <= {merged, cur_m[7:0]};
                            else
                                mems_ram[{cpu_chip_l, cpu_addr_l[6:2]}] <= {cur_m[23:8], merged[7:0]};
                        end else if (cpu_addr_l >= 11'h740 && cpu_addr_l < 11'h760) begin
                            logic [19:0] cur_mx;
                            cur_mx = mixs_ram[{cpu_chip_l, cpu_addr_l[5:2]}];
                            if (cpu_addr_l[1])
                                mixs_ram[{cpu_chip_l, cpu_addr_l[5:2]}] <= {merged, cur_mx[3:0]};
                            else
                                mixs_ram[{cpu_chip_l, cpu_addr_l[5:2]}] <= {cur_mx[19:4], merged[3:0]};
                        end else if (cpu_addr_l >= 11'h760 && cpu_addr_l < 11'h770) begin
                            efreg_ram[{cpu_chip_l, cpu_addr_l[4:1]}] <= merged;
                        end
                    end
                    // Trigger DSP scan & start on write to 0xBF0 (word addr 11'h5F8)
                    if (cpu_wr_pend && (cpu_addr_l == 11'h5F8)) begin
                        stopped[cpu_chip_l] <= 1'b0;
                        scan_chip           <= cpu_chip_l;
                        scan_step           <= 8'd0;
                        scan_last           <= 8'd0;
                        cpu_ready_q         <= 1'b1;
                        state               <= ST_SCAN;
                    end else begin
                        cpu_ready_q <= 1'b1;
                        state       <= ST_IDLE;
                    end
                end

                ST_SCAN: begin
                    state <= ST_SCAN_RD;
                end

                ST_SCAN_RD: begin
                    if ({mpro_rq0, mpro_rq1, mpro_rq2, mpro_rq3} != 64'd0)
                        scan_last <= scan_step + 8'd1;
                    if (scan_step == 8'd127) begin
                        last_step[scan_chip] <= ({mpro_rq0, mpro_rq1, mpro_rq2, mpro_rq3} != 64'd0)
                                                ? 8'd128 : scan_last;
                        state <= ST_IDLE;
                    end else begin
                        scan_step <= scan_step + 8'd1;
                        state     <= ST_SCAN;
                    end
                end

                ST_FETCH: begin
                    // Cycle 0: mpro_rq0..3 are ready (issued on transition into ST_FETCH).
                    // Capture MPRO, and drive TEMP/COEF/MADRS read addresses combinationally.
                    if (!fetch_phase) begin
                        cur_mpro    <= (step_idx >= last_step[cur_chip]) ? 64'd0 : {mpro_rq0, mpro_rq1, mpro_rq2, mpro_rq3};
                        exec_is_nop <= (step_idx >= last_step[cur_chip]);
                        fetch_phase <= 1'b1;
                    end else begin
                        // Cycle 1: temp_rq, coef_rq, madrs_rq are now valid for cur_mpro!
                        cur_temp    <= temp_rq;
                        cur_coef    <= coef_rq;
                        cur_madrs   <= madrs_rq;
                        cur_mems    <= mems_ram[{cur_chip, ira[4:0]}];
                        cur_mixs    <= mixs_ram[{cur_chip, ira[3:0]}];
                        fetch_phase <= 1'b0;
                        state       <= ST_EXEC1;
                    end
                end

                ST_EXEC1: begin
                    // Compute INPUTS, Y, SHIFTED, launch multiply; write Y_REG, FRC_REG, EFREG, TEMP
                    exec_inputs  <= acc_in_c;
                    inputs_r[cur_chip] <= acc_in_c;
                    exec_shifted <= shf_val_c;
                    exec_b       <= b_op_c;
                    exec_prod    <= mul_res_c;

                    if (yrl)  y_reg[cur_chip]   <= acc_in_c;
                    if (frcl) frc_reg[cur_chip] <= (shf == 2'd3) ? {1'b0, shf_val_c[11:0]} : shf_val_c[23:11];
                    if (ewt)  efreg_ram[{cur_chip, ewa}] <= shf_val_c[23:8];
                    if (twt)  temp_ram[{cur_chip, 7'(twa + dec_r[cur_chip][6:0])}] <= shf_val_c;

                    state <= ST_EXEC2;
                end

                ST_EXEC2: begin
                    // Commit ACC (26-bit wrapped) and post-input IWT (matches VF3 feedback loop)
                    logic signed [25:0] p26;
                    p26 = {exec_prod[36], exec_prod[36:12]};
                    acc[cur_chip] <= p26 + exec_b;
                    if (iwt)
                        mems_ram[{cur_chip, iwa}] <= memval[cur_chip];

                    // Execute pending memory access from PREVIOUS step (read > write priority)
                    if (read_pend[cur_chip] != 2'd0) begin
                        mem_req   <= 1'b1;
                        mem_we    <= 1'b0;
                        mem_chip  <= cur_chip;
                        mem_addr  <= rwaddr[cur_chip];
                        mem_wdata <= 16'd0;
                        state     <= ST_MEM_WAIT;
                    end else if (write_pend[cur_chip]) begin
                        mem_req   <= 1'b1;
                        mem_we    <= 1'b1;
                        mem_chip  <= cur_chip;
                        mem_addr  <= rwaddr[cur_chip];
                        mem_wdata <= writeval[cur_chip];
                        state     <= ST_MEM_WAIT;
                    end else begin
                        state <= ST_NEXT;
                    end
                end

                ST_MEM_WAIT: begin
                    if (mem_ack) begin
                        mem_req <= 1'b0;
                        if (read_pend[cur_chip] != 2'd0) begin
                            memval[cur_chip]    <= (read_pend[cur_chip] == 2'd2)
                                                   ? $signed({mem_rdata, 8'd0})
                                                   : scsp_dsp_unpack(mem_rdata);
                            read_pend[cur_chip] <= 2'd0;
                        end else begin
                            write_pend[cur_chip] <= 1'b0;
                        end
                        state <= ST_NEXT;
                    end
                end

                ST_NEXT: begin
                    // Update rwaddr & latch this step's MRD/MWT/ADRL for the next step
                    rwaddr[cur_chip] <= rw_final_addr;
                    if (!exec_is_nop) begin
                        if (mrd) read_pend[cur_chip] <= nofl ? 2'd2 : 2'd1;
                        if (mwt) begin
                            write_pend[cur_chip] <= 1'b1;
                            writeval[cur_chip]   <= nofl ? exec_shifted[23:8] : scsp_dsp_pack(exec_shifted);
                        end
                        if (adrl)
                            adrs_reg[cur_chip] <= (shf == 2'd3) ? exec_shifted[23:12] : {{4{exec_inputs[23]}}, exec_inputs[23:16]};
                    end

                    if (step_idx + 8'd1 >= end_step) begin
                        dec_r[cur_chip] <= dec_r[cur_chip] - 16'd1;
                        clr_idx         <= 4'd0;
                        state           <= ST_CLR_MIXS;
                    end else begin
                        step_idx <= step_idx + 8'd1;
                        state    <= ST_FETCH;
                    end
                end

                ST_CLR_MIXS: begin
                    mixs_ram[{cur_chip, clr_idx}] <= 20'd0;
                    if (clr_idx == 4'd15) begin
                        dsp_done <= 1'b1;
                        state    <= ST_IDLE;
                    end else begin
                        clr_idx <= clr_idx + 4'd1;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
