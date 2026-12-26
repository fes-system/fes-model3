// SPDX-License-Identifier: GPL-3.0-or-later
// Pure 2-stage feed-forward IEEE-754 FP32 multiplier (1 DSP on Agilex 5).
// 2-cycle latency, 1 op/cycle throughput, FTZ subnormals, RNE rounding.

module r3d_fp32_mul_pipe (
    input  logic        clk,
    input  logic        rst,
    input  logic        in_valid,
    input  logic [31:0] a,
    input  logic [31:0] b,
    output logic        out_valid,
    output logic [31:0] res
);

    logic        s1_valid;
    logic [31:0] product;
    r3d_fp32_lane #(.MUL(1)) u_mul (.clk, .a, .b, .q(product));

    always_ff @(posedge clk) begin
        if (rst) begin
            s1_valid  <= 1'b0;
            out_valid <= 1'b0;
            res       <= 32'd0;
        end else begin
            s1_valid  <= in_valid;
            out_valid <= s1_valid;
            res       <= product;
        end
    end
endmodule
