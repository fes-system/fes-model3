// SPDX-License-Identifier: GPL-3.0-or-later
// Clean-room Dual-SCSP FX DSP Engine (time-multiplexed Master + Slave).
// All storage uses m3_scsp_sdpram (100% M20K inference, zero Warning 14496).
//   - 0x7C0..0x7FF is UNMAPPED (not a MADRS mirror — VF3 clears 0x7C0..0x7FF).
//   - IWT commits after INPUTS is read in the same step (critical for VF3 reverb).
//   - MRD/MWT execute on the following step; read takes priority over write
//     (matching Supermodel SCSPDSP.cpp:221).
//   - dsp_start is latched into dsp_start_pend[1:0] so it is never dropped during
//     ST_CPU_RMW or ST_SCAN.
//   - 3-cycle instruction pipeline (ST_FETCH -> ST_EXEC1 -> ST_EXEC2).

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

    // Voice-mixer EFREG read port (1-cycle synchronous read)
    input  logic        ef_chip,
    input  logic [3:0]  ef_sel,
    output logic [15:0] ef_val,

    // Sample execution handshake (dsp_start is latched if DSP is busy)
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
    // FSM states & declarations (declared before combinational uses)
    // -------------------------------------------------------------------------
    typedef enum logic [3:0] {
        ST_IDLE     = 4'd0,
        ST_MIXS_ACC = 4'd1,
        ST_CPU_RMW  = 4'd2,
        ST_SCAN     = 4'd3,
        ST_SCAN_RD  = 4'd4,
        ST_FETCH    = 4'd5,
        ST_EXEC1    = 4'd6,
        ST_EXEC2    = 4'd7,
        ST_MEM_WAIT = 4'd8,
        ST_CLR_MIXS = 4'd9
    } state_t;

    state_t      state;
    logic        cur_chip;
    logic [7:0]  step_idx;
    logic [7:0]  end_step;
    logic [1:0]  cur_rbl;
    logic [6:0]  cur_rbp;
    logic [3:0]  clr_idx;
    logic        scan_chip;
    logic [7:0]  scan_step;
    logic [7:0]  scan_last;

    // Pending dsp_start latches (prevents deadlock when voice finishes during CPU/scan)
    logic [1:0]  dsp_start_pend;
    logic [1:0]  dsp_rbl_lat [0:1];
    logic [6:0]  dsp_rbp_lat [0:1];

    // MIXS accumulate staging
    logic        mixs_acc_pend;
    logic        mixs_acc_chip;
    logic [3:0]  mixs_acc_sel;
    logic signed [19:0] mixs_acc_add;

    // CPU RMW latch
    logic        cpu_rd_pend;
    logic        cpu_wr_pend;
    logic        cpu_chip_l;
    logic [11:1] cpu_addr_l;
    logic [1:0]  cpu_be_l;
    logic [15:0] cpu_wdata_l;
    logic [15:0] cpu_rdata_q;
    logic        cpu_ready_q;

    // Decode latched CPU register region (byte offset = {cpu_addr_l, 1'b0})
    wire is_coef_l  = (cpu_addr_l >= 11'h380) && (cpu_addr_l < 11'h3C0); // 0x700..0x77F
    wire is_madrs_l = (cpu_addr_l >= 11'h3C0) && (cpu_addr_l < 11'h3E0); // 0x780..0x7BF
    // 0x7C0..0x7FF intentionally unmapped (never mirror MADRS)
    wire is_mpro_l  = (cpu_addr_l >= 11'h400) && (cpu_addr_l < 11'h600); // 0x800..0xBFF
    wire is_temp_l  = (cpu_addr_l >= 11'h600) && (cpu_addr_l < 11'h700); // 0xC00..0xDFF
    wire is_mems_l  = (cpu_addr_l >= 11'h700) && (cpu_addr_l < 11'h740); // 0xE00..0xE7F
    wire is_mixs_l  = (cpu_addr_l >= 11'h740) && (cpu_addr_l < 11'h760); // 0xE80..0xEBF
    wire is_efreg_l = (cpu_addr_l >= 11'h760) && (cpu_addr_l < 11'h770); // 0xEC0..0xEDF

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

    // Stage latches
    logic [63:0]        cur_mpro;
    logic [15:0]        cur_madrs;
    logic signed [23:0] exec_inputs;
    logic signed [23:0] exec_shifted;
    logic signed [25:0] exec_b;
    logic signed [36:0] exec_prod;
    logic               exec_is_nop;

    // MPRO decoded fields (valid in ST_EXEC1/ST_EXEC2/ST_MEM_WAIT)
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

    // -------------------------------------------------------------------------
    // M20K RAM instances (single write port + single read port each)
    // -------------------------------------------------------------------------
    logic        coef_we, madrs_we, mpro0_we, mpro1_we, mpro2_we, mpro3_we;
    logic        temp_we, mems_we, mixs_ram_we, efreg_we;
    logic [6:0]  coef_waddr, coef_raddr;
    logic [5:0]  madrs_waddr, madrs_raddr;
    logic [7:0]  mpro_waddr, mpro_raddr;
    logic [7:0]  temp_waddr, temp_raddr;
    logic [5:0]  mems_waddr, mems_raddr;
    logic [4:0]  mixs_waddr, mixs_raddr;
    logic [4:0]  efreg_waddr, efreg_raddr;
    logic [15:0] coef_wd, coef_rq, madrs_wd, madrs_rq;
    logic [15:0] mpro_wd, mpro_rq0, mpro_rq1, mpro_rq2, mpro_rq3;
    logic [23:0] temp_wd, temp_rq, mems_wd, mems_rq;
    logic [19:0] mixs_wd, mixs_rq;
    logic [15:0] efreg_wd, efreg_rq, efreg_mix_rq;

    m3_scsp_sdpram #(.ADDR_W(7), .DATA_W(16)) u_coef  (.clk(clk), .we(coef_we),     .waddr(coef_waddr),  .wdata(coef_wd),  .raddr(coef_raddr),  .rdata(coef_rq));
    m3_scsp_sdpram #(.ADDR_W(6), .DATA_W(16)) u_madrs (.clk(clk), .we(madrs_we),    .waddr(madrs_waddr), .wdata(madrs_wd), .raddr(madrs_raddr), .rdata(madrs_rq));
    m3_scsp_sdpram #(.ADDR_W(8), .DATA_W(16)) u_mpro0 (.clk(clk), .we(mpro0_we),    .waddr(mpro_waddr),  .wdata(mpro_wd),  .raddr(mpro_raddr),  .rdata(mpro_rq0));
    m3_scsp_sdpram #(.ADDR_W(8), .DATA_W(16)) u_mpro1 (.clk(clk), .we(mpro1_we),    .waddr(mpro_waddr),  .wdata(mpro_wd),  .raddr(mpro_raddr),  .rdata(mpro_rq1));
    m3_scsp_sdpram #(.ADDR_W(8), .DATA_W(16)) u_mpro2 (.clk(clk), .we(mpro2_we),    .waddr(mpro_waddr),  .wdata(mpro_wd),  .raddr(mpro_raddr),  .rdata(mpro_rq2));
    m3_scsp_sdpram #(.ADDR_W(8), .DATA_W(16)) u_mpro3 (.clk(clk), .we(mpro3_we),    .waddr(mpro_waddr),  .wdata(mpro_wd),  .raddr(mpro_raddr),  .rdata(mpro_rq3));
    m3_scsp_sdpram #(.ADDR_W(8), .DATA_W(24)) u_temp  (.clk(clk), .we(temp_we),     .waddr(temp_waddr),  .wdata(temp_wd),  .raddr(temp_raddr),  .rdata(temp_rq));
    m3_scsp_sdpram #(.ADDR_W(6), .DATA_W(24)) u_mems  (.clk(clk), .we(mems_we),     .waddr(mems_waddr),  .wdata(mems_wd),  .raddr(mems_raddr),  .rdata(mems_rq));
    m3_scsp_sdpram #(.ADDR_W(5), .DATA_W(20)) u_mixs  (.clk(clk), .we(mixs_ram_we), .waddr(mixs_waddr),  .wdata(mixs_wd),  .raddr(mixs_raddr),  .rdata(mixs_rq));
    m3_scsp_sdpram #(.ADDR_W(5), .DATA_W(16)) u_efreg (.clk(clk), .we(efreg_we),    .waddr(efreg_waddr), .wdata(efreg_wd), .raddr(efreg_raddr), .rdata(efreg_rq));
    m3_scsp_sdpram #(.ADDR_W(5), .DATA_W(16)) u_efreg_mix (.clk(clk), .we(efreg_we), .waddr(efreg_waddr), .wdata(efreg_wd), .raddr({ef_chip, ef_sel}), .rdata(efreg_mix_rq));

    // Outputs
    assign dsp_busy  = (state != ST_IDLE) && (state != ST_CPU_RMW) && (state != ST_MIXS_ACC);
    assign reg_ready = cpu_ready_q;
    assign reg_rdata = cpu_rdata_q;
    assign ef_val    = efreg_mix_rq;

    // Helpers
    function automatic logic [15:0] merge16(input logic [15:0] old_v, input logic [15:0] new_v, input logic [1:0] be);
        merge16 = {be[1] ? new_v[15:8] : old_v[15:8], be[0] ? new_v[7:0] : old_v[7:0]};
    endfunction

    wire [15:0] rbl_mask = (16'd8192 << cur_rbl) - 16'd1;

    // Hoisted combinational signals
    logic [63:0]        fetch_mpro_c;
    logic [15:0]        mpro_sel_q;
    logic [15:0]        cpu_old_w;
    logic [15:0]        cpu_merged_w;
    logic signed [23:0] eff_temp_c;
    logic signed [23:0] eff_inp_c;
    logic signed [12:0] y_op_c;
    logic signed [25:0] shf_raw_c;
    logic signed [23:0] shf_val_c;
    logic signed [23:0] x_op_c;
    logic signed [25:0] b_op_c;
    logic signed [36:0] mul_res_c;
    logic [15:0]        rw_base_add;
    logic [15:0]        rw_mask_val;
    logic [18:0]        rw_final_addr;
    logic signed [20:0] mixs_sum_c;
    logic [19:0]        mixs_clamped_c;
    logic [1:0]         pending_launch_chip;
    logic               can_launch_dsp;

    always_comb begin
        pending_launch_chip = dsp_start_pend[0] ? 2'd1 : (dsp_start_pend[1] ? 2'd2 : 2'd0);
        can_launch_dsp      = (state == ST_IDLE) && !mixs_acc_pend && (pending_launch_chip != 2'd0);

        fetch_mpro_c = (step_idx >= last_step[cur_chip]) ? 64'd0 : {mpro_rq0, mpro_rq1, mpro_rq2, mpro_rq3};

        unique case (cpu_addr_l[2:1])
            2'd0:    mpro_sel_q = mpro_rq0;
            2'd1:    mpro_sel_q = mpro_rq1;
            2'd2:    mpro_sel_q = mpro_rq2;
            default: mpro_sel_q = mpro_rq3;
        endcase

        cpu_old_w = 16'd0;
        if (is_coef_l)       cpu_old_w = coef_rq;
        else if (is_madrs_l) cpu_old_w = madrs_rq;
        else if (is_mpro_l)  cpu_old_w = mpro_sel_q;
        else if (is_temp_l)  cpu_old_w = cpu_addr_l[1] ? temp_rq[23:8] : {8'd0, temp_rq[7:0]};
        else if (is_mems_l)  cpu_old_w = cpu_addr_l[1] ? mems_rq[23:8] : {8'd0, mems_rq[7:0]};
        else if (is_mixs_l)  cpu_old_w = cpu_addr_l[1] ? mixs_rq[19:4] : {12'd0, mixs_rq[3:0]};
        else if (is_efreg_l) cpu_old_w = efreg_rq;
        cpu_merged_w = merge16(cpu_old_w, cpu_wdata_l, cpu_be_l);

        // ST_EXEC1 combinational ALU (reads directly from registered M20K Q outputs)
        eff_temp_c = $signed(temp_rq);
        if (ira <= 6'h1F)      eff_inp_c = $signed(mems_rq);
        else if (ira <= 6'h2F) eff_inp_c = $signed({mixs_rq, 4'd0});
        else if (ira <= 6'h31) eff_inp_c = 24'sd0; // EXTS unused on Model 3 Step 1.0
        else                   eff_inp_c = inputs_r[cur_chip];

        unique case (ysel)
            2'd0:    y_op_c = frc_reg[cur_chip];
            2'd1:    y_op_c = $signed(coef_rq[15:3]);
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

        rw_base_add   = cur_madrs + (nxadr ? 16'd1 : 16'd0)
                        + (adreb ? {{4{adrs_reg[cur_chip][11]}}, adrs_reg[cur_chip]} : 16'd0);
        rw_mask_val   = (!tbl) ? ((rw_base_add + dec_r[cur_chip]) & rbl_mask) : rw_base_add;
        rw_final_addr = {3'd0, rw_mask_val} + {cur_rbp, 12'd0};

        mixs_sum_c     = $signed({mixs_rq[19], mixs_rq}) + $signed({mixs_acc_add[19], mixs_acc_add});
        mixs_clamped_c = (mixs_sum_c > 21'sd524287)  ? 20'h7FFFF :
                         (mixs_sum_c < -21'sd524288) ? 20'h80000 : mixs_sum_c[19:0];
    end

    // Read address muxes (1 read port per M20K)
    always_comb begin
        coef_raddr  = {cur_chip, fetch_mpro_c[14:9]};
        madrs_raddr = {cur_chip, fetch_mpro_c[6:2]};
        temp_raddr  = {cur_chip, 7'({1'b0, fetch_mpro_c[62:56]} + dec_r[cur_chip][6:0])};
        mems_raddr  = {cur_chip, fetch_mpro_c[42:38]};
        mixs_raddr  = {cur_chip, fetch_mpro_c[41:38]};
        mpro_raddr  = {cur_chip, step_idx[6:0]};
        efreg_raddr = {reg_chip, reg_addr[4:1]};

        if (state == ST_IDLE) begin
            if (mixs_acc_pend) begin
                mixs_raddr = {mixs_acc_chip, mixs_acc_sel};
            end else if (can_launch_dsp) begin
                mpro_raddr = {pending_launch_chip[1], 7'd0};
            end else if (reg_req && !cpu_ready_q) begin
                coef_raddr  = {reg_chip, reg_addr[6:1]};
                madrs_raddr = {reg_chip, reg_addr[5:1]};
                mpro_raddr  = {reg_chip, reg_addr[9:3]};
                temp_raddr  = {reg_chip, reg_addr[8:2]};
                mems_raddr  = {reg_chip, reg_addr[6:2]};
                mixs_raddr  = {reg_chip, reg_addr[5:2]};
            end
        end else if (state == ST_SCAN) begin
            mpro_raddr = {scan_chip, scan_step[6:0]};
        end else if (state == ST_EXEC2 || state == ST_MEM_WAIT) begin
            mpro_raddr = {cur_chip, 7'(step_idx[6:0] + 7'd1)};
        end
    end

    // Write port muxes (1 write port per M20K — eliminates Warning 14496)
    always_comb begin
        coef_we     = 1'b0; coef_waddr  = {cpu_chip_l, cpu_addr_l[6:1]}; coef_wd  = cpu_merged_w;
        madrs_we    = 1'b0; madrs_waddr = {cpu_chip_l, cpu_addr_l[5:1]}; madrs_wd = cpu_merged_w;
        mpro0_we    = 1'b0; mpro1_we    = 1'b0; mpro2_we = 1'b0; mpro3_we = 1'b0;
        mpro_waddr  = {cpu_chip_l, cpu_addr_l[9:3]}; mpro_wd = cpu_merged_w;
        temp_we     = 1'b0; temp_waddr  = {cpu_chip_l, cpu_addr_l[8:2]}; temp_wd  = 24'd0;
        mems_we     = 1'b0; mems_waddr  = {cpu_chip_l, cpu_addr_l[6:2]}; mems_wd  = 24'd0;
        mixs_ram_we = 1'b0; mixs_waddr  = {cpu_chip_l, cpu_addr_l[5:2]}; mixs_wd  = 20'd0;
        efreg_we    = 1'b0; efreg_waddr = {cpu_chip_l, cpu_addr_l[4:1]}; efreg_wd = cpu_merged_w;

        if (state == ST_MIXS_ACC) begin
            mixs_ram_we = 1'b1;
            mixs_waddr  = {mixs_acc_chip, mixs_acc_sel};
            mixs_wd     = mixs_clamped_c;
        end else if (state == ST_CLR_MIXS) begin
            mixs_ram_we = 1'b1;
            mixs_waddr  = {cur_chip, clr_idx};
            mixs_wd     = 20'd0;
        end else if (state == ST_EXEC1) begin
            if (twt) begin
                temp_we    = 1'b1;
                temp_waddr = {cur_chip, 7'(twa + dec_r[cur_chip][6:0])};
                temp_wd    = shf_val_c;
            end
            if (ewt) begin
                efreg_we    = 1'b1;
                efreg_waddr = {cur_chip, ewa};
                efreg_wd    = shf_val_c[23:8];
            end
        end else if (state == ST_EXEC2) begin
            if (iwt) begin
                mems_we    = 1'b1;
                mems_waddr = {cur_chip, iwa};
                mems_wd    = memval[cur_chip];
            end
        end else if (state == ST_CPU_RMW && cpu_wr_pend) begin
            if (is_coef_l) begin
                coef_we = 1'b1;
            end else if (is_madrs_l) begin
                madrs_we = 1'b1;
            end else if (is_mpro_l) begin
                unique case (cpu_addr_l[2:1])
                    2'd0:    mpro0_we = 1'b1;
                    2'd1:    mpro1_we = 1'b1;
                    2'd2:    mpro2_we = 1'b1;
                    default: mpro3_we = 1'b1;
                endcase
            end else if (is_temp_l) begin
                temp_we = 1'b1;
                temp_wd = cpu_addr_l[1] ? {cpu_merged_w, temp_rq[7:0]} : {temp_rq[23:8], cpu_merged_w[7:0]};
            end else if (is_mems_l) begin
                mems_we = 1'b1;
                mems_wd = cpu_addr_l[1] ? {cpu_merged_w, mems_rq[7:0]} : {mems_rq[23:8], cpu_merged_w[7:0]};
            end else if (is_mixs_l) begin
                mixs_ram_we = 1'b1;
                mixs_wd     = cpu_addr_l[1] ? {cpu_merged_w, mixs_rq[3:0]} : {mixs_rq[19:4], cpu_merged_w[3:0]};
            end else if (is_efreg_l) begin
                efreg_we = 1'b1;
            end
        end
    end

    // Sequential control FSM
    always_ff @(posedge clk) begin
        dsp_done    <= 1'b0;
        cpu_ready_q <= 1'b0;

        if (rst) begin
            state          <= ST_IDLE;
            cur_chip       <= 1'b0;
            step_idx       <= 8'd0;
            end_step       <= 8'd0;
            cur_rbl        <= 2'd0;
            cur_rbp        <= 7'd0;
            clr_idx        <= 4'd0;
            scan_chip      <= 1'b0;
            scan_step      <= 8'd0;
            scan_last      <= 8'd0;
            dsp_start_pend <= 2'b00;
            stopped        <= 2'b11;
            write_pend     <= 2'b00;
            mem_req        <= 1'b0;
            mem_we         <= 1'b0;
            mem_chip       <= 1'b0;
            mem_addr       <= 19'd0;
            mem_wdata      <= 16'd0;
            cpu_rd_pend    <= 1'b0;
            cpu_wr_pend    <= 1'b0;
            cpu_chip_l     <= 1'b0;
            cpu_addr_l     <= 11'd0;
            cpu_be_l       <= 2'b00;
            cpu_wdata_l    <= 16'd0;
            cpu_rdata_q    <= 16'd0;
            cur_mpro       <= 64'd0;
            cur_madrs      <= 16'd0;
            exec_inputs    <= 24'sd0;
            exec_shifted   <= 24'sd0;
            exec_b         <= 26'sd0;
            exec_prod      <= 37'sd0;
            exec_is_nop    <= 1'b0;
            mixs_acc_pend  <= 1'b0;
            mixs_acc_chip  <= 1'b0;
            mixs_acc_sel   <= 4'd0;
            mixs_acc_add   <= 20'sd0;
            for (int c = 0; c < 2; c++) begin
                dsp_rbl_lat[c] <= 2'd0;
                dsp_rbp_lat[c] <= 7'd0;
                acc[c]         <= 26'sd0;
                inputs_r[c]    <= 24'sd0;
                frc_reg[c]     <= 13'sd0;
                y_reg[c]       <= 24'sd0;
                adrs_reg[c]    <= 12'd0;
                memval[c]      <= 24'sd0;
                rwaddr[c]      <= 19'd0;
                writeval[c]    <= 16'd0;
                read_pend[c]   <= 2'd0;
                dec_r[c]       <= 16'd0;
                last_step[c]   <= 8'd0;
            end
        end else begin
            // Latch dsp_start regardless of current FSM state (fixes Codex P1 #1)
            if (dsp_start) begin
                dsp_start_pend[dsp_chip] <= 1'b1;
                dsp_rbl_lat[dsp_chip]    <= rbl_in;
                dsp_rbp_lat[dsp_chip]    <= rbp_in;
            end

            // Latch incoming voice MIXS accumulate request
            if (mixs_we) begin
                mixs_acc_pend <= 1'b1;
                mixs_acc_chip <= mixs_chip;
                mixs_acc_sel  <= mixs_sel;
                mixs_acc_add  <= mixs_add;
            end

            unique case (state)
                ST_IDLE: begin
                    mem_req <= 1'b0;
                    if (mixs_acc_pend) begin
                        state <= ST_MIXS_ACC;
                    end else if (can_launch_dsp) begin
                        logic c;
                        c = pending_launch_chip[1];
                        dsp_start_pend[c] <= 1'b0;
                        cur_chip          <= c;
                        cur_rbl           <= dsp_rbl_lat[c];
                        cur_rbp           <= dsp_rbp_lat[c];
                        step_idx          <= 8'd0;
                        clr_idx           <= 4'd0;
                        if (stopped[c]) begin
                            state <= ST_CLR_MIXS;
                        end else begin
                            logic [8:0] es;
                            es = {1'b0, last_step[c]} + 9'd2;
                            end_step <= (es > 9'd128) ? 8'd128 : es[7:0];
                            state    <= ST_FETCH;
                        end
                    end else if (reg_req && !cpu_ready_q) begin
                        cpu_chip_l  <= reg_chip;
                        cpu_addr_l  <= reg_addr;
                        cpu_be_l    <= reg_be;
                        cpu_wdata_l <= reg_wdata;
                        cpu_rd_pend <= !reg_we;
                        cpu_wr_pend <= reg_we;
                        state       <= ST_CPU_RMW;
                    end
                end

                ST_MIXS_ACC: begin
                    if (!mixs_we) mixs_acc_pend <= 1'b0;
                    state <= ST_IDLE;
                end

                ST_CPU_RMW: begin
                    if (cpu_rd_pend) cpu_rdata_q <= cpu_old_w;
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
                    // mpro_rq0..3 valid now; combinational mux drives TEMP/COEF/MADRS/MEMS/MIXS raddr
                    cur_mpro    <= fetch_mpro_c;
                    exec_is_nop <= (step_idx >= last_step[cur_chip]);
                    state       <= ST_EXEC1;
                end

                ST_EXEC1: begin
                    // All 5 operand RAM Q outputs valid now; compute & commit Y/FRC/EFREG/TEMP
                    exec_inputs        <= eff_inp_c;
                    inputs_r[cur_chip] <= eff_inp_c;
                    exec_shifted       <= shf_val_c;
                    exec_b             <= b_op_c;
                    exec_prod          <= mul_res_c;
                    cur_madrs          <= madrs_rq;
                    if (yrl)  y_reg[cur_chip]   <= eff_inp_c;
                    if (frcl) frc_reg[cur_chip] <= (shf == 2'd3) ? {1'b0, shf_val_c[11:0]} : shf_val_c[23:11];
                    state <= ST_EXEC2;
                end

                ST_EXEC2: begin
                    // Commit ACC (26-bit wrapped); u_mems write happens via write mux on iwt
                    acc[cur_chip] <= {exec_prod[36], exec_prod[36:12]} + exec_b;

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
                        // No memory wait: fold ST_NEXT right into ST_EXEC2 (3 cyc/step!)
                        rwaddr[cur_chip] <= rw_final_addr;
                        if (!exec_is_nop) begin
                            if (mrd) read_pend[cur_chip] <= nofl ? 2'd2 : 2'd1;
                            if (mwt) begin
                                write_pend[cur_chip] <= 1'b1;
                                writeval[cur_chip]   <= nofl ? exec_shifted[23:8] : scsp_dsp_pack(exec_shifted);
                            end
                            if (adrl)
                                adrs_reg[cur_chip] <= (shf == 2'd3) ? exec_shifted[23:12]
                                                                    : {{4{exec_inputs[23]}}, exec_inputs[23:16]};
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
                        // Fold ST_NEXT update directly into mem ack cycle
                        rwaddr[cur_chip] <= rw_final_addr;
                        if (!exec_is_nop) begin
                            if (mrd) read_pend[cur_chip] <= nofl ? 2'd2 : 2'd1;
                            if (mwt) begin
                                write_pend[cur_chip] <= 1'b1;
                                writeval[cur_chip]   <= nofl ? exec_shifted[23:8] : scsp_dsp_pack(exec_shifted);
                            end
                            if (adrl)
                                adrs_reg[cur_chip] <= (shf == 2'd3) ? exec_shifted[23:12]
                                                                    : {{4{exec_inputs[23]}}, exec_inputs[23:16]};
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
                end

                ST_CLR_MIXS: begin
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
