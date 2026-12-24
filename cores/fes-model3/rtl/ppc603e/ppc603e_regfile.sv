// SPDX-License-Identifier: GPL-3.0-or-later
// 32x32 PowerPC GPR file with 4 shadow TGPR entries (GPR0..3 when MSR[TGPR]=1).
// 3 read ports, 1 write port; replicated storage maps cleanly to MLAB / FFs on
// Agilex 5; no reset of contents.

module ppc603e_regfile (
    input  logic        clk,
    input  logic        tgpr,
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
    // Physical index: entries 32..35 shadow GPR0..3 when MSR[TGPR]=1.
    function automatic logic [5:0] phys_idx(input logic t, input logic [4:0] a);
        phys_idx = {t && (a[4:2] == 3'b000), a};
    endfunction

    logic [5:0] pa, pb, ps, pw;
    assign pa = phys_idx(tgpr, ra_addr);
    assign pb = phys_idx(tgpr, rb_addr);
    assign ps = phys_idx(tgpr, rs_addr);
    assign pw = phys_idx(tgpr, waddr);

    // Three replicated banks so synthesis can pick distributed RAM or registers.
    logic [31:0] gpr_a [0:63];
    logic [31:0] gpr_b [0:63];
    logic [31:0] gpr_s [0:63];

    always_ff @(posedge clk) begin
        if (we) begin
            gpr_a[pw] <= wdata;
            gpr_b[pw] <= wdata;
            gpr_s[pw] <= wdata;
        end
    end

    // Write-through bypass for same-cycle WB->ID reads.
    assign ra_data = (we && pw == pa) ? wdata : gpr_a[pa];
    assign rb_data = (we && pw == pb) ? wdata : gpr_b[pb];
    assign rs_data = (we && pw == ps) ? wdata : gpr_s[ps];

endmodule
