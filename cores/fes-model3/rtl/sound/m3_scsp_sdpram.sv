// SPDX-License-Identifier: GPL-3.0-or-later
// Standalone synchronous simple dual-port RAM for the Dual-SCSP engine.
// Zero external dependencies so cores/fes-model3/rtl/sound/ can move cleanly to fes-common.

module m3_scsp_sdpram #(
    parameter int ADDR_W = 8,
    parameter int DATA_W = 16,
    parameter string RAM_STYLE = "M20K, no_rw_check"
) (
    input  logic              clk,
    input  logic              we,
    input  logic [ADDR_W-1:0] waddr,
    input  logic [DATA_W-1:0] wdata,
    input  logic [ADDR_W-1:0] raddr,
    output logic [DATA_W-1:0] rdata
);
    (* ramstyle = RAM_STYLE *) logic [DATA_W-1:0] mem [0:(1 << ADDR_W) - 1];

    always_ff @(posedge clk) begin
        if (we) mem[waddr] <= wdata;
        rdata <= mem[raddr];
    end
endmodule
