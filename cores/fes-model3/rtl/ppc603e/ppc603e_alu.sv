// SPDX-License-Identifier: GPL-3.0-or-later
// Integer ALU, compare, trap, count-leading-zeros, and CR logical unit.

module ppc603e_alu
    import ppc603e_pkg::*;
(
    input  alu_op_t     op,
    input  logic [31:0] op_a,
    input  logic [31:0] op_b,
    input  logic        xer_ca,
    input  logic        xer_so,
    input  logic [4:0]  to,
    output logic [31:0] result,
    output logic        ca_out,
    output logic        ov_out,
    output logic [3:0]  cmp_cr,
    output logic        trap_hit
);

    logic [32:0] sum;
    logic [31:0] add_x, add_y;
    logic        add_cin;
    logic        is_add_family;

    always_comb begin
        add_x = op_a;
        add_y = op_b;
        add_cin = 1'b0;
        is_add_family = 1'b0;

        unique case (op)
            ALU_ADD, ALU_ADDC: begin
                add_x = op_a; add_y = op_b; add_cin = 1'b0; is_add_family = 1'b1;
            end
            ALU_ADDE: begin
                add_x = op_a; add_y = op_b; add_cin = xer_ca; is_add_family = 1'b1;
            end
            ALU_ADDME: begin
                add_x = op_a; add_y = 32'hFFFF_FFFF; add_cin = xer_ca; is_add_family = 1'b1;
            end
            ALU_ADDZE: begin
                add_x = op_a; add_y = 32'h0000_0000; add_cin = xer_ca; is_add_family = 1'b1;
            end
            ALU_SUBF, ALU_SUBFC: begin
                add_x = ~op_a; add_y = op_b; add_cin = 1'b1; is_add_family = 1'b1;
            end
            ALU_SUBFE: begin
                add_x = ~op_a; add_y = op_b; add_cin = xer_ca; is_add_family = 1'b1;
            end
            ALU_SUBFME: begin
                add_x = ~op_a; add_y = 32'hFFFF_FFFF; add_cin = xer_ca; is_add_family = 1'b1;
            end
            ALU_SUBFZE: begin
                add_x = ~op_a; add_y = 32'h0000_0000; add_cin = xer_ca; is_add_family = 1'b1;
            end
            ALU_NEG: begin
                add_x = ~op_a; add_y = 32'h0000_0000; add_cin = 1'b1; is_add_family = 1'b1;
            end
            default: begin
                add_x = op_a; add_y = op_b; add_cin = 1'b0; is_add_family = 1'b0;
            end
        endcase
    end

    assign sum = {1'b0, add_x} + {1'b0, add_y} + {32'd0, add_cin};

    // Signed overflow for two's-complement addition add_x + add_y + add_cin.
    logic add_ov;
    assign add_ov = (add_x[31] == add_y[31]) && (sum[31] != add_x[31]);

    // Count leading zeros (0..32).
    logic [5:0] clz;
    always_comb begin
        clz = 6'd32;
        for (int i = 0; i < 32; i++) begin
            if (op_a[i]) clz = 6'(31 - i);
        end
    end

    // Main result mux.
    always_comb begin
        result = sum[31:0];
        ca_out = sum[32];
        ov_out = is_add_family ? add_ov : 1'b0;

        unique case (op)
            ALU_ADD, ALU_ADDC, ALU_ADDE, ALU_ADDME, ALU_ADDZE,
            ALU_SUBF, ALU_SUBFC, ALU_SUBFE, ALU_SUBFME, ALU_SUBFZE,
            ALU_NEG: begin
                result = sum[31:0];
                ca_out = sum[32];
                ov_out = add_ov;
            end
            ALU_AND:    result = op_a & op_b;
            ALU_ANDC:   result = op_a & ~op_b;
            ALU_OR:     result = op_a | op_b;
            ALU_ORC:    result = op_a | ~op_b;
            ALU_XOR:    result = op_a ^ op_b;
            ALU_NAND:   result = ~(op_a & op_b);
            ALU_NOR:    result = ~(op_a | op_b);
            ALU_EQV:    result = ~(op_a ^ op_b);
            ALU_EXTSB:  result = {{24{op_a[7]}}, op_a[7:0]};
            ALU_EXTSH:  result = {{16{op_a[15]}}, op_a[15:0]};
            ALU_CNTLZW: result = {26'd0, clz};
            default:    result = sum[31:0];
        endcase
    end

    // Signed and unsigned comparisons for cmp/cmpi/cmpl/cmpli and tw/twi.
    logic s_lt, s_gt, u_lt, u_gt, eq;
    assign s_lt = ($signed(op_a) < $signed(op_b));
    assign s_gt = ($signed(op_a) > $signed(op_b));
    assign u_lt = (op_a < op_b);
    assign u_gt = (op_a > op_b);
    assign eq   = (op_a == op_b);

    always_comb begin
        if (op == ALU_CMPL)
            cmp_cr = {u_lt, u_gt, eq, xer_so};
        else
            cmp_cr = {s_lt, s_gt, eq, xer_so};
    end

    // Trap condition bits (TO[0..4] in PPC = to[4..0] in Verilog).
    assign trap_hit = (op == ALU_TRAP) && (
        (to[4] && s_lt) ||
        (to[3] && s_gt) ||
        (to[2] && eq)   ||
        (to[1] && u_lt) ||
        (to[0] && u_gt)
    );

endmodule
