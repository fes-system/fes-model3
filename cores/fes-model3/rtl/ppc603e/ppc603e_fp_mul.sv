// SPDX-License-Identifier: GPL-3.0-or-later
// Sequenced 53x53 -> 106-bit unsigned significand multiplier for the PPC 603e FPU.
// Uses a single 27x27 unsigned multiply per cycle (1 DSP block on Agilex 5)
// and accumulates into a 106-bit product register over 4 cycles.

module ppc603e_fp_mul (
    input  logic         clk,
    input  logic         rst,
    input  logic         start,
    input  logic [52:0]  a,
    input  logic [52:0]  b,
    output logic         busy,
    output logic         done,
    output logic [105:0] product
);

    typedef enum logic [2:0] {
        ST_IDLE = 3'd0,
        ST_LL   = 3'd1,
        ST_LH   = 3'd2,
        ST_HL   = 3'd3,
        ST_HH   = 3'd4,
        ST_SUM  = 3'd5
    } state_t;

    state_t      state;
    logic [26:0] a_hi, a_lo, b_hi, b_lo;
    logic [26:0] m_a, m_b;
    logic [53:0] m_prod;
    logic [53:0] p_ll, p_lh, p_hl, p_hh;
    logic [54:0] mid_sum;
    logic [105:0] prod_r;

    assign busy    = (state != ST_IDLE);
    assign product = prod_r;

    // Single 27x27 multiplier muxed across 4 phases.
    always_comb begin
        m_a = a_lo;
        m_b = b_lo;
        unique case (state)
            ST_LL: begin m_a = a_lo; m_b = b_lo; end
            ST_LH: begin m_a = a_lo; m_b = b_hi; end
            ST_HL: begin m_a = a_hi; m_b = b_lo; end
            ST_HH: begin m_a = a_hi; m_b = b_hi; end
            default: begin m_a = 27'd0; m_b = 27'd0; end
        endcase
        m_prod = {27'd0, m_a} * {27'd0, m_b};
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            state   <= ST_IDLE;
            done    <= 1'b0;
            a_hi    <= 27'd0;
            a_lo    <= 27'd0;
            b_hi    <= 27'd0;
            b_lo    <= 27'd0;
            p_ll    <= 54'd0;
            p_lh    <= 54'd0;
            p_hl    <= 54'd0;
            p_hh    <= 54'd0;
            mid_sum <= 55'd0;
            prod_r  <= 106'd0;
        end else begin
            done <= 1'b0;
            unique case (state)
                ST_IDLE: begin
                    if (start) begin
                        a_hi  <= a[52:26];
                        a_lo  <= {1'b0, a[25:0]};
                        b_hi  <= b[52:26];
                        b_lo  <= {1'b0, b[25:0]};
                        state <= ST_LL;
                    end
                end
                ST_LL: begin
                    p_ll  <= m_prod;
                    state <= ST_LH;
                end
                ST_LH: begin
                    p_lh  <= m_prod;
                    state <= ST_HL;
                end
                ST_HL: begin
                    p_hl  <= m_prod;
                    state <= ST_HH;
                end
                ST_HH: begin
                    p_hh    <= m_prod;
                    mid_sum <= {1'b0, p_lh} + {1'b0, p_hl};
                    state   <= ST_SUM;
                end
                ST_SUM: begin
                    prod_r <= {p_hh[53:0], 52'd0} + {25'd0, mid_sum, 26'd0} + {52'd0, p_ll};
                    done   <= 1'b1;
                    state  <= ST_IDLE;
                end
                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
