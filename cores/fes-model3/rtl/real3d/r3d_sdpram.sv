// SPDX-License-Identifier: GPL-3.0-or-later
// Simple dual-port registered-read RAM primitive (infers Agilex 5 M20K).

module r3d_sdpram #(
    parameter int WIDTH = 32,
    parameter int DEPTH = 256
) (
    input  logic                       clk,
    input  logic                       we,
    input  logic [$clog2(DEPTH)-1:0]   waddr,
    input  logic [WIDTH-1:0]           wdata,
    input  logic                       re,
    input  logic [$clog2(DEPTH)-1:0]   raddr,
    output logic [WIDTH-1:0]           rdata
);

    (* ramstyle = "M20K" *) logic [WIDTH-1:0] mem [0:DEPTH-1];

    always_ff @(posedge clk) begin
        if (we)
            mem[waddr] <= wdata;
        if (re)
            rdata <= mem[raddr];
    end

endmodule
