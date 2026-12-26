// SPDX-License-Identifier: GPL-3.0-or-later
// 32x64-bit PowerPC 603e Floating-Point Register file.
// 3 registered read ports (frA, frB, frC / store) and 1 synchronous write port,
// implemented as three ppc603e_sdpram instances so all three banks map to M20K
// on Agilex 5 instead of falling back to flip-flops.
//
// Forward a colliding write on each affected port. Suppress that RAM
// read to avoid mixed-port collisions and hold the bypass through any
// EX stall just as the M20K holds each non-conflicting read.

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

    logic [63:0] forwarded;
    logic [2:0] select_w;
    wire match_a = we && waddr == ra_addr;
    wire match_b = we && waddr == rb_addr;
    wire match_c = we && waddr == rc_addr;
    logic [63:0] a, b, c;
    always_ff @(posedge clk) begin
        if (re) begin
            select_w <= {match_a, match_b, match_c};
            forwarded <= wdata;
        end
    end
    assign ra_data = select_w[2] ? forwarded : a;
    assign rb_data = select_w[1] ? forwarded : b;
    assign rc_data = select_w[0] ? forwarded : c;

    ppc603e_sdpram #(.WIDTH(64), .DEPTH(32)) u_bank_a (
        .clk   (clk),
        .we    (we),
        .waddr (waddr),
        .wdata (wdata),
        .re    (re && !match_a),
        .raddr (ra_addr),
        .rdata (a)
    );

    ppc603e_sdpram #(.WIDTH(64), .DEPTH(32)) u_bank_b (
        .clk   (clk),
        .we    (we),
        .waddr (waddr),
        .wdata (wdata),
        .re    (re && !match_b),
        .raddr (rb_addr),
        .rdata (b)
    );

    ppc603e_sdpram #(.WIDTH(64), .DEPTH(32)) u_bank_c (
        .clk   (clk),
        .we    (we),
        .waddr (waddr),
        .wdata (wdata),
        .re    (re && !match_c),
        .raddr (rc_addr),
        .rdata (c)
    );

endmodule
