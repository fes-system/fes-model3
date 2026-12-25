// SPDX-License-Identifier: GPL-3.0-or-later
// Common DE25-Nano reset synchronizer: asynchronous assertion, synchronous release.
module fes_de25_top_reset (
    input  wire clk,
    input  wire ninit_done,
    input  wire pll_locked,
    output wire reset_n
);
    wire async_reset_n = ~ninit_done & pll_locked;
    (* preserve, dont_merge *) reg [1:0] sync_regs;

    always @(posedge clk or negedge async_reset_n) begin
        if (!async_reset_n)
            sync_regs <= 2'b00;
        else
            sync_regs <= {sync_regs[0], 1'b1};
    end

    assign reset_n = sync_regs[1];
endmodule
