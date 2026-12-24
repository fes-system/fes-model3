// SPDX-License-Identifier: GPL-3.0-or-later
// 32x64-bit PowerPC 603e Floating-Point Register file.
// 3 combinational read ports (frA, frB, frC / store) and 1 synchronous write port.
// Replicated banks infer cleanly to MLAB/LUTRAM without reset overhead.

module ppc603e_fpr (
    input  logic        clk,
    input  logic        rst,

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

    logic [63:0] bank_a [0:31];
    logic [63:0] bank_b [0:31];
    logic [63:0] bank_c [0:31];

    always_ff @(posedge clk) begin
        if (!rst && we) begin
            bank_a[waddr] <= wdata;
            bank_b[waddr] <= wdata;
            bank_c[waddr] <= wdata;
        end
    end

    // Write-through bypass for same-cycle WB->ID reads.
    assign ra_data = (we && waddr == ra_addr) ? wdata : bank_a[ra_addr];
    assign rb_data = (we && waddr == rb_addr) ? wdata : bank_b[rb_addr];
    assign rc_data = (we && waddr == rc_addr) ? wdata : bank_c[rc_addr];

endmodule
