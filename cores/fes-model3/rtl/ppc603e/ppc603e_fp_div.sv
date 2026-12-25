// SPDX-License-Identifier: GPL-3.0-or-later
// Iterative radix-2 restoring significand divider for the PPC 603e FPU.
// Shared by fdiv, fdivs, and fres (fres passes 1.0 / frB).
// Inputs a, b are normalized 53-bit significands (MSB = 1). Produces a 56-bit
// quotient q (q[55] is the integer bit 1 or 0) and a sticky nonzero remainder.

module ppc603e_fp_div (
    input  logic        clk,
    input  logic        rst,
    input  logic        start,
    input  logic [52:0] a,
    input  logic [52:0] b,
    output logic        busy,
    output logic        done,
    output logic [55:0] quot,
    output logic        rem_nz
);

    logic        running;
    logic [5:0]  cnt;
    logic [53:0] rem;
    logic [53:0] div_r;
    logic [55:0] q_r;
    logic [54:0] trial;

    assign busy   = running;
    assign quot   = q_r;
    assign rem_nz = (rem != 54'd0);

    always_comb begin
        trial = {1'b0, rem} - {1'b0, div_r};
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            running <= 1'b0;
            done    <= 1'b0;
            cnt     <= 6'd0;
            rem     <= 54'd0;
            div_r   <= 54'd0;
            q_r     <= 56'd0;
        end else begin
            done <= 1'b0;
            if (!running) begin
                if (start) begin
                    rem     <= {1'b0, a};
                    div_r   <= {1'b0, b};
                    q_r     <= 56'd0;
                    cnt     <= 6'd56;
                    running <= 1'b1;
                end
            end else begin
                if (!trial[54]) begin
                    rem <= {trial[52:0], 1'b0};
                    q_r <= {q_r[54:0], 1'b1};
                end else begin
                    rem <= {rem[52:0], 1'b0};
                    q_r <= {q_r[54:0], 1'b0};
                end
                if (cnt == 6'd1) begin
                    running <= 1'b0;
                    done    <= 1'b1;
                end else begin
                    cnt <= cnt - 6'd1;
                end
            end
        end
    end

endmodule
