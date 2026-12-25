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

    // 32-bit rotate left by sh[4:0].
    logic [4:0]  rot_sh;
    logic [31:0] rotated;

    always_comb begin
        if (op == ROT_RLWNM)
            rot_sh = rb[4:0];
        else
            rot_sh = sh_imm;
        rotated = (rot_sh == 5'd0) ? rs : ((rs << rot_sh) | (rs >> (6'd32 - {1'b0, rot_sh})));
    end

    // PowerPC mask(MB, ME): PPC bit i is Verilog bit (31 - i).
    logic [31:0] mask;
    always_comb begin
        for (int ppc_bit = 0; ppc_bit < 32; ppc_bit++) begin
            if (mb <= me)
                mask[31 - ppc_bit] = (ppc_bit >= int'(mb)) && (ppc_bit <= int'(me));
            else
                mask[31 - ppc_bit] = (ppc_bit >= int'(mb)) || (ppc_bit <= int'(me));
        end
    end

    // Variable shifts (6-bit count: rb[5] == 1 means shift >= 32).
    logic [5:0]  sraw_sh;
    logic [31:0] sraw_val;
    logic        sraw_ca;
    logic [31:0] low_mask;

    always_comb begin
        low_mask = 32'd0;
        sraw_sh = (op == ROT_SRAWI) ? {1'b0, sh_imm} : rb[5:0];
        if (sraw_sh[5]) begin
            sraw_val = {32{rs[31]}};
            sraw_ca  = rs[31];
        end else if (sraw_sh[4:0] == 5'd0) begin
            sraw_val = rs;
            sraw_ca  = 1'b0;
        end else begin
            sraw_val = $unsigned($signed(rs) >>> sraw_sh[4:0]);
            low_mask = (32'd1 << sraw_sh[4:0]) - 32'd1;
            sraw_ca  = rs[31] && (|(rs & low_mask));
        end
    end

    always_comb begin
        result = 32'd0;
        ca_out = 1'b0;
        wr_ca  = 1'b0;

        unique case (op)
            ROT_RLWINM, ROT_RLWNM: result = rotated & mask;
            ROT_RLWIMI:            result = (rotated & mask) | (ra & ~mask);
            ROT_SLW:               result = rb[5] ? 32'd0 : (rs << rb[4:0]);
            ROT_SRW:               result = rb[5] ? 32'd0 : (rs >> rb[4:0]);
            ROT_SRAW, ROT_SRAWI: begin
                result = sraw_val;
                ca_out = sraw_ca;
                wr_ca  = 1'b1;
            end
            default: result = 32'd0;
        endcase
    end

endmodule
