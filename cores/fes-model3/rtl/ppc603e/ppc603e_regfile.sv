// SPDX-License-Identifier: GPL-3.0-or-later
// 32x32 PowerPC GPR file with 4 shadow TGPR entries (GPR0..3 when MSR[TGPR]=1).
// 3 registered read ports, 1 write port; three ppc603e_sdpram banks map cleanly
// to M20K block RAM on Agilex 5 with no reset of contents.

module ppc603e_regfile (
    input  logic        clk,
    input  logic        tgpr,
    input  logic        re_ab,
    input  logic        re_s,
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

    logic [31:0] ram_ra_data, ram_rb_data, ram_rs_data;

    ppc603e_sdpram #(.WIDTH(32), .DEPTH(64)) u_gpr_a (
        .clk   (clk),
        .we    (we),
        .waddr (pw),
        .wdata (wdata),
        .re    (re_ab),
        .raddr (pa),
        .rdata (ram_ra_data)
    );

    ppc603e_sdpram #(.WIDTH(32), .DEPTH(64)) u_gpr_b (
        .clk   (clk),
        .we    (we),
        .waddr (pw),
        .wdata (wdata),
        .re    (re_ab),
        .raddr (pb),
        .rdata (ram_rb_data)
    );

    ppc603e_sdpram #(.WIDTH(32), .DEPTH(64)) u_gpr_s (
        .clk   (clk),
        .we    (we),
        .waddr (pw),
        .wdata (wdata),
        .re    (re_s),
        .raddr (ps),
        .rdata (ram_rs_data)
    );

    // Registered write-through bypass for same-cycle WB->ID reads.
    logic        byp_a, byp_b, byp_s;
    logic [31:0] byp_wdata_ab, byp_wdata_s;

    always_ff @(posedge clk) begin
        if (re_ab) begin
            byp_a        <= we && (pw == pa);
            byp_b        <= we && (pw == pb);
            byp_wdata_ab <= wdata;
        end
        if (re_s) begin
            byp_s       <= we && (pw == ps);
            byp_wdata_s <= wdata;
        end
    end

    assign ra_data = byp_a ? byp_wdata_ab : ram_ra_data;
    assign rb_data = byp_b ? byp_wdata_ab : ram_rb_data;
    assign rs_data = byp_s ? byp_wdata_s  : ram_rs_data;

endmodule
