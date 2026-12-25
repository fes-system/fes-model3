// SPDX-License-Identifier: GPL-3.0-or-later
// 32x64-bit PowerPC 603e Floating-Point Register file.
// 3 registered read ports (frA, frB, frC / store) and 1 synchronous write port,
// implemented as three ppc603e_sdpram instances so all three banks map to M20K
// on Agilex 5 instead of falling back to flip-flops.
//
// No read-during-write bypass is needed: the core's FP scoreboard
// (fp_pipe_busy) stalls any FP reader in ID while an FPR writer (including an
// LSU FP load, which sets wr_fpr in id_ex) is in EX, MEM, or WB. fp_trap_wr_fpr
// coincides with a redirect (ex_redirect=1), which deasserts re, so an FP
// reader never captures in the same cycle as an FPR write.

module ppc603e_fpr (
    input  logic        clk,
    input  logic        re,

    input  logic [4:0]  ra_addr,
    output logic [63:0] ra_data,

    input  logic [4:0]  rb_addr,
    output logic [63:0] rb_data,

    input  logic [4:0]  rc_addr,
    output logic [63:0] rc_data,

    input  logic        we,
    input  logic [4:0]  waddr,
    input  logic [63:0] wdata
);

    ppc603e_sdpram #(.WIDTH(64), .DEPTH(32)) u_bank_a (
        .clk   (clk),
        .we    (we),
        .waddr (waddr),
        .wdata (wdata),
        .re    (re),
        .raddr (ra_addr),
        .rdata (ra_data)
    );

    ppc603e_sdpram #(.WIDTH(64), .DEPTH(32)) u_bank_b (
        .clk   (clk),
        .we    (we),
        .waddr (waddr),
        .wdata (wdata),
        .re    (re),
        .raddr (rb_addr),
        .rdata (rb_data)
    );

    ppc603e_sdpram #(.WIDTH(64), .DEPTH(32)) u_bank_c (
        .clk   (clk),
        .we    (we),
        .waddr (waddr),
        .wdata (wdata),
        .re    (re),
        .raddr (rc_addr),
        .rdata (rc_data)
    );

endmodule
