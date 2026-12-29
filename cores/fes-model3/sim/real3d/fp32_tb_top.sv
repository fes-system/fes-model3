// SPDX-License-Identifier: GPL-3.0-or-later
// Compare scalar and streaming operations on the same input sequence.
module fp32_tb_top (
    input  logic clk, rst, start,
    input  r3d_pkg::r3d_fp32_op_t op,
    input  logic [31:0] a, b,
    output logic done,
    output logic [31:0] res, reciprocal, twice,
    output logic [3:0] cmp_flags
);
    logic busy, done_next;
    r3d_fp32 alu (.clk, .rst, .start, .op, .a, .b, .busy, .done, .done_next, .res, .cmp_flags);
    always_ff @(posedge clk) twice <= r3d_float::fp32_twice(a);
    r3d_rcp_pipe pipe_rcp (.clk, .a, .q(reciprocal));
endmodule
