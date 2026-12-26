// SPDX-License-Identifier: GPL-3.0-or-later
// PowerPC 32-bit rotate, mask, and shift unit.

module ppc603e_rotate
    import ppc603e_pkg::*;
(
    input  rot_op_t     op,
    input  logic [31:0] rs,
    input  logic [31:0] ra,
    input  logic [31:0] rb,
    input  logic [4:0]  sh_imm,
    input  logic [4:0]  mb,
    input  logic [4:0]  me,
    output logic [31:0] result,
    output logic        ca_out,
    output logic        wr_ca
);

    // One barrel for rotates and both directions of shifts. For a
    // right shift the bits discarded at the bottom rotate into the
    // masked-off top, so the carry test needs no second shifter.
    wire arithmetic = op == ROT_SRAW || op == ROT_SRAWI;
    wire right = arithmetic || op == ROT_SRW;
    wire shift = right || op == ROT_SLW;
    wire variable_count = op == ROT_RLWNM || op == ROT_SLW || op == ROT_SRAW || op == ROT_SRW;
    wire [4:0] amount = variable_count ? rb[4:0] : sh_imm;
    wire [4:0] index = right ? amount : -amount;
    wire [63:0] doubled = {rs, rs};
    wire [31:0] rotated = doubled[{1'b0, index} +: 32];

    // PowerPC bit zero is the MSB. A wrapped mask is the union
    // of the two ends of the word. Shifts never wrap their masks.
    wire [4:0] first = shift ? (right ? amount : 5'd0) : mb;
    wire [4:0] last = shift ? (right ? 5'd31 : ~amount) : me;
    wire empty = shift && variable_count && rb[5];
    logic [31:0] mask;
    always_comb begin
        for (int n = 0; n < 32; ++n) begin
            logic left_ok, right_ok;
            left_ok = n >= int'(first);
            right_ok = n <= int'(last);
            mask[31-n] = !empty &&
                (first <= last ? left_ok && right_ok : left_ok || right_ok);
        end
    end

    wire [31:0] fill = op == ROT_RLWIMI ? ra : {32{arithmetic && rs[31]}};
    assign result = (rotated & mask) | (fill & ~mask);
    assign ca_out = arithmetic && rs[31] && |(rotated & ~mask);
    assign wr_ca = arithmetic;
endmodule
