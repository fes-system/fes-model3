// SPDX-License-Identifier: GPL-3.0-or-later
// Full 53 x 53 product. The four partial products fit the Agilex 5
// 27-bit multipliers. Keep the low 26 bits outside the final adder.
module ppc603e_fp_mul (
    input  logic         clk,
    input  logic [52:0]  a,
    input  logic [52:0]  b,
    output logic [53:0]  upper,
    output logic [105:0] product
);
    logic [51:0] ll;
    logic [52:0] hl, lh;
    logic [53:0] hh, mid;
    logic [105:0] outer;

    // When both low halves are zero the complete product is already
    // available after the first register (e.g. two values from lfs).
    assign upper = hh;

    always_ff @(posedge clk) begin
        ll <= a[25:0] * b[25:0];
        lh <= a[25:0] * b[52:26];
        hl <= a[52:26] * b[25:0];
        hh <= a[52:26] * b[52:26];

        mid <= {1'b0, hl} + {1'b0, lh};
        outer <= {hh, ll};

        product[25:0] <= outer[25:0];
        product[105:26] <= outer[105:26] + {26'd0, mid};
    end
endmodule
