// SPDX-License-Identifier: GPL-3.0-or-later
// Exception priority, vector base (MSR[IP]), SRR0/SRR1, and MSR update logic.

module ppc603e_except
    import ppc603e_pkg::*;
(
    input  exc_t        exc,
    input  logic [31:0] cur_pc,
    input  logic [31:0] alt_srr0,
    input  logic [31:0] msr,
    input  logic [31:0] srr1_extra,
    output logic [31:0] vec_pc,
    output logic [31:0] new_srr0,
    output logic [31:0] new_srr1,
    output logic [31:0] new_msr,
    output logic        set_dar_dsisr
);

    logic [31:0] vec_base;
    logic [31:0] offset;
    logic [31:0] srr1_cause;
    logic [31:0] next_pc;
    logic [31:0] msr_clear;
    logic [31:0] msr_set;

    assign vec_base = msr[MSR_IP] ? 32'hFFF0_0000 : 32'h0000_0000;
    assign next_pc  = cur_pc + 32'd4;

    always_comb begin
        offset        = 32'h0000_0700;
        srr1_cause    = 32'd0;
        new_srr0      = cur_pc;
        set_dar_dsisr = 1'b0;
        msr_clear     = MSR_EXC_CLEAR;
        msr_set       = 32'd0;

        unique case (exc)
            EXC_RESET, EXC_SRESET: begin
                offset   = 32'h0000_0100;
                new_srr0 = (exc == EXC_RESET) ? 32'd0 : cur_pc;
            end
            EXC_MCP: begin
                offset     = 32'h0000_0200;
                srr1_cause = SRR1_MCP;
                new_srr0   = cur_pc;
                msr_clear  = MSR_EXC_CLEAR | (32'd1 << MSR_ME);
            end
            EXC_DSI: begin
                offset        = 32'h0000_0300;
                new_srr0      = cur_pc;
                set_dar_dsisr = 1'b1;
            end
            EXC_ISI: begin
                offset     = 32'h0000_0400;
                srr1_cause = srr1_extra;
                new_srr0   = cur_pc;
            end
            EXC_EXT: begin
                offset   = 32'h0000_0500;
                new_srr0 = cur_pc;
            end
            EXC_ALIGN: begin
                offset        = 32'h0000_0600;
                new_srr0      = cur_pc;
                set_dar_dsisr = 1'b1;
            end
            EXC_PROG_ILL: begin
                offset     = 32'h0000_0700;
                srr1_cause = SRR1_PROG_ILL;
                new_srr0   = cur_pc;
            end
            EXC_PROG_PRV: begin
                offset     = 32'h0000_0700;
                srr1_cause = SRR1_PROG_PRIV;
                new_srr0   = cur_pc;
            end
            EXC_PROG_TRP: begin
                offset     = 32'h0000_0700;
                srr1_cause = SRR1_PROG_TRAP;
                new_srr0   = cur_pc;
            end
            EXC_PROG_FP: begin
                offset     = 32'h0000_0700;
                srr1_cause = SRR1_PROG_FP;
                new_srr0   = cur_pc;
            end
            EXC_FP_UNAV: begin
                offset   = 32'h0000_0800;
                new_srr0 = cur_pc;
            end
            EXC_DEC: begin
                offset   = 32'h0000_0900;
                new_srr0 = cur_pc;
            end
            EXC_SC: begin
                offset   = 32'h0000_0C00;
                new_srr0 = next_pc;
            end
            EXC_TRACE: begin
                offset   = 32'h0000_0D00;
                new_srr0 = alt_srr0;
            end
            EXC_ITLB: begin
                offset     = 32'h0000_1000;
                srr1_cause = srr1_extra;
                new_srr0   = cur_pc;
                msr_set    = 32'd1 << MSR_TGPR;
            end
            EXC_DTLB_L: begin
                offset     = 32'h0000_1100;
                srr1_cause = srr1_extra;
                new_srr0   = cur_pc;
                msr_set    = 32'd1 << MSR_TGPR;
            end
            EXC_DTLB_S: begin
                offset     = 32'h0000_1200;
                srr1_cause = srr1_extra;
                new_srr0   = cur_pc;
                msr_set    = 32'd1 << MSR_TGPR;
            end
            EXC_IABR: begin
                offset   = 32'h0000_1300;
                new_srr0 = cur_pc;
            end
            EXC_SMI: begin
                offset   = 32'h0000_1400;
                new_srr0 = cur_pc;
            end
            default: begin
                offset   = 32'h0000_0700;
                new_srr0 = cur_pc;
            end
        endcase
    end

    assign vec_pc   = vec_base | offset;
    assign new_srr1 = srr1_cause | (msr & MSR_SRR1_MASK);
    assign new_msr  = ((msr & ~msr_clear) | msr_set) & MSR_WRITE_MASK;

endmodule
