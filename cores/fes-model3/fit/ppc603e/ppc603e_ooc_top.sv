// SPDX-License-Identifier: GPL-3.0-or-later
// Out-of-context Quartus wrapper for the standalone PowerPC 603e core.
// Registers every core input and output once so TimeQuest measures internal
// register-to-register paths cleanly. All ports except clk are virtual pins.

module ppc603e_ooc_top
    import ppc603e_pkg::*;
(
    input  logic        clk,
    input  logic        rst,
    input  logic        int_n,
    input  logic        smi_n,
    input  logic        mcp_n,
    input  logic        sreset_n,
    input  logic        tb_tick,
    input  logic        step15,
    output logic        checkstop,

    output logic        i_req,
    output logic        i_fill,
    output logic [31:2] i_addr,
    input  logic        i_ack,
    input  logic [31:0] i_rdata,

    output logic        d_req,
    output logic        d_fill,
    output logic        d_we,
    output logic [31:3] d_addr,
    output logic [7:0]  d_be,
    output logic [63:0] d_wdata,
    input  logic        d_ack,
    input  logic [63:0] d_rdata,

    output logic        dbg_retire,
    output logic [31:0] dbg_pc,
    output logic [31:0] dbg_inst,
    output logic        dbg_ic_hit,
    output logic        dbg_ic_miss,
    output logic        dbg_dc_hit,
    output logic        dbg_dc_miss
);

    logic        rst_q, int_n_q, smi_n_q, mcp_n_q, sreset_n_q, tb_tick_q, step15_q;
    logic        i_ack_q, d_ack_q;
    logic [31:0] i_rdata_q;
    logic [63:0] d_rdata_q;

    logic        checkstop_w;
    logic        i_req_w, i_fill_w, d_req_w, d_fill_w, d_we_w, dbg_retire_w;
    logic [31:2] i_addr_w;
    logic [31:3] d_addr_w;
    logic [7:0]  d_be_w;
    logic [63:0] d_wdata_w;
    logic [31:0] dbg_pc_w, dbg_inst_w;
    logic        dbg_ic_hit_w, dbg_ic_miss_w, dbg_dc_hit_w, dbg_dc_miss_w;

    always_ff @(posedge clk) begin
        rst_q      <= rst;
        int_n_q    <= int_n;
        smi_n_q    <= smi_n;
        mcp_n_q    <= mcp_n;
        sreset_n_q <= sreset_n;
        tb_tick_q  <= tb_tick;
        step15_q   <= step15;
        i_ack_q    <= i_ack;
        i_rdata_q  <= i_rdata;
        d_ack_q    <= d_ack;
        d_rdata_q  <= d_rdata;

        checkstop  <= checkstop_w;
        i_req      <= i_req_w;
        i_fill     <= i_fill_w;
        i_addr     <= i_addr_w;
        d_req      <= d_req_w;
        d_fill     <= d_fill_w;
        d_we       <= d_we_w;
        d_addr     <= d_addr_w;
        d_be       <= d_be_w;
        d_wdata    <= d_wdata_w;
        dbg_retire <= dbg_retire_w;
        dbg_pc      <= dbg_pc_w;
        dbg_inst    <= dbg_inst_w;
        dbg_ic_hit  <= dbg_ic_hit_w;
        dbg_ic_miss <= dbg_ic_miss_w;
        dbg_dc_hit  <= dbg_dc_hit_w;
        dbg_dc_miss <= dbg_dc_miss_w;
    end

    ppc603e u_cpu (
        .clk        (clk),
        .rst        (rst_q),
        .int_n      (int_n_q),
        .smi_n      (smi_n_q),
        .mcp_n      (mcp_n_q),
        .sreset_n   (sreset_n_q),
        .tb_tick    (tb_tick_q),
        .step15     (step15_q),
        .checkstop    (checkstop_w),
        .power_halted (),
        .dbg_lsu_stall (),
        .dbg_fpu_stall (),
        .dbg_if_wait (),
        .dbg_if_lsu (),
        .dbg_if_kill (),
        .dbg_victim2 (),
        .dbg_victim8 (),
        .dbg_d_fill (),
        .dbg_d_bread (),
        .dbg_d_bwrite (),
        .dbg_d_wt (),
        .i_req      (i_req_w),
        .i_fill     (i_fill_w),
        .i_addr     (i_addr_w),
        .i_ack      (i_ack_q),
        .i_rdata    (i_rdata_q),
        .d_req      (d_req_w),
        .d_fill     (d_fill_w),
        .d_we       (d_we_w),
        .d_addr     (d_addr_w),
        .d_be       (d_be_w),
        .d_wdata    (d_wdata_w),
        .d_ack       (d_ack_q),
        .d_rdata     (d_rdata_q),
        .snoop_inv_en  (1'b0),
        .snoop_inv_set (7'd0),
        .dbg_retire  (dbg_retire_w),
        .dbg_pc      (dbg_pc_w),
        .dbg_inst    (dbg_inst_w),
        .dbg_ic_hit  (dbg_ic_hit_w),
        .dbg_ic_miss (dbg_ic_miss_w),
        .dbg_dc_hit  (dbg_dc_hit_w),
        .dbg_dc_miss (dbg_dc_miss_w),
        .dbg_srr0    (),
        .dbg_srr1    (),
        .dbg_dar     (),
        .dbg_dsisr   (),
        .dbg_lr      ()
    );

endmodule
