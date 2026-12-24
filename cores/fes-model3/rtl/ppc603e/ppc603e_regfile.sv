// SPDX-License-Identifier: GPL-3.0-or-later
// 32x32 PowerPC GPR file: 3 read ports, 1 write port.
// Replicated storage maps cleanly to LUT RAM / FFs on Agilex 5; no reset of contents.

module ppc603e_regfile (
    input  logic        clk,
    input  logic [4:0]  ra_addr,
    input  logic [4:0]  rb_addr,
    input  logic [4:0]  rs_addr,
    output logic [31:0] ra_data,
    output logic [31:0] rb_data,
    output logic [31:0] rs_data,
    input  logic        we,
    input  logic [4:0]  waddr,
    input  logic [31:0] wdata
);
    // Three replicated banks so synthesis can pick distributed RAM or registers.
    logic [31:0] gpr_a [0:31];
    logic [31:0] gpr_b [0:31];
    logic [31:0] gpr_s [0:31];

    always_ff @(posedge clk) begin
        if (we) begin
            gpr_a[waddr] <= wdata;
            gpr_b[waddr] <= wdata;
            gpr_s[waddr] <= wdata;
        end
    end

    // Write-through bypass for same-cycle WB->ID reads.
    assign ra_data = (we && waddr == ra_addr) ? wdata : gpr_a[ra_addr];
    assign rb_data = (we && waddr == rb_addr) ? wdata : gpr_b[rb_addr];
    assign rs_data = (we && waddr == rs_addr) ? wdata : gpr_s[rs_addr];

endmodule
