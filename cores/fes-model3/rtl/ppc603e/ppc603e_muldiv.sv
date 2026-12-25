// SPDX-License-Identifier: GPL-3.0-or-later
// Pipelined 32x32 multiplier (DSP-friendly, 3-cycle latency) and iterative
// radix-2 divider for PowerPC 603e integer instructions.

module ppc603e_muldiv
    import ppc603e_pkg::*;
(
    input  logic        clk,
    input  logic        rst,
    input  logic        flush,
    input  logic        start,
    input  md_op_t      op,
    input  logic [31:0] op_a,
    input  logic [31:0] op_b,
    output logic        busy,
    output logic        done,
    output logic [31:0] result,
    output logic        ov_out
);

    // -------------------------------------------------------------------------
    // Multiply path: 3-stage pipeline (register inputs -> mul -> register out)
    // -------------------------------------------------------------------------
    logic        mul_v1, mul_v2;
    md_op_t      mul_op1, mul_op2;
    logic signed [32:0] mul_a1, mul_b1;
    logic signed [65:0] mul_p2;

    logic is_mul;
    assign is_mul = (op == MD_MULLI) || (op == MD_MULLW) || (op == MD_MULHW) || (op == MD_MULHWU);

    // -------------------------------------------------------------------------
    // Divide path: iterative restoring radix-2 (32 iterations + setup/finish)
    // -------------------------------------------------------------------------
    typedef enum logic [1:0] {
        DIV_IDLE = 2'd0,
        DIV_RUN  = 2'd1,
        DIV_DONE = 2'd2
    } div_state_t;

    div_state_t  div_state;
    logic        div_signed;
    logic        div_neg_q;
    logic        div_ov;
    logic [5:0]  div_cnt;
    logic [31:0] div_rem;
    logic [31:0] div_quo;
    logic [31:0] div_den;

    logic [32:0] trial_sub;
    logic [31:0] shifted_rem;
    assign shifted_rem = {div_rem[30:0], div_quo[31]};
    assign trial_sub   = {1'b0, shifted_rem} - {1'b0, div_den};

    logic [31:0] mul_res;
    logic        mul_ov;
    always_comb begin
        mul_res = mul_p2[31:0];
        mul_ov  = 1'b0;
        unique case (mul_op2)
            MD_MULLI, MD_MULLW: begin
                mul_res = mul_p2[31:0];
                mul_ov  = (mul_op2 == MD_MULLW) && (mul_p2[63:32] != {32{mul_p2[31]}});
            end
            MD_MULHW, MD_MULHWU: begin
                mul_res = mul_p2[63:32];
                mul_ov  = 1'b0;
            end
            default: ;
        endcase
    end

    logic [31:0] div_res;
    assign div_res = div_ov ? 32'd0 : (div_neg_q ? (~div_quo + 32'd1) : div_quo);

    assign busy = mul_v1 || (div_state == DIV_RUN);
    assign done = mul_v2 || (div_state == DIV_DONE);

    always_comb begin
        if (div_state == DIV_DONE) begin
            result = div_res;
            ov_out = div_ov;
        end else begin
            result = mul_res;
            ov_out = mul_ov;
        end
    end

    always_ff @(posedge clk) begin
        if (rst || flush) begin
            mul_v1    <= 1'b0;
            mul_v2    <= 1'b0;
            mul_op1   <= MD_MULLW;
            mul_op2   <= MD_MULLW;
            mul_a1    <= 33'sd0;
            mul_b1    <= 33'sd0;
            mul_p2    <= 66'sd0;
            div_state <= DIV_IDLE;
            div_signed <= 1'b0;
            div_neg_q <= 1'b0;
            div_ov    <= 1'b0;
            div_cnt   <= 6'd0;
            div_rem   <= 32'd0;
            div_quo   <= 32'd0;
            div_den   <= 32'd0;
        end else begin
            // Multiply pipeline advance
            mul_v1 <= 1'b0;
            mul_v2 <= mul_v1;
            mul_op2 <= mul_op1;
            if (mul_v1)
                mul_p2 <= mul_a1 * mul_b1;

            if (start && is_mul) begin
                mul_v1  <= 1'b1;
                mul_op1 <= op;
                if (op == MD_MULHWU) begin
                    mul_a1 <= {1'b0, op_a};
                    mul_b1 <= {1'b0, op_b};
                end else begin
                    mul_a1 <= {op_a[31], op_a};
                    mul_b1 <= {op_b[31], op_b};
                end
            end

            // Divide state machine
            unique case (div_state)
                DIV_IDLE: begin
                    if (start && !is_mul) begin
                        div_signed <= (op == MD_DIVW);
                        div_rem    <= 32'd0;
                        div_cnt    <= 6'd32;
                        if (op_b == 32'd0 || (op == MD_DIVW && op_a == 32'h8000_0000 && op_b == 32'hFFFF_FFFF)) begin
                            div_ov    <= 1'b1;
                            div_neg_q <= 1'b0;
                            div_quo   <= 32'd0;
                            div_den   <= 32'd0;
                            div_state <= DIV_DONE;
                        end else begin
                            div_ov <= 1'b0;
                            if (op == MD_DIVW) begin
                                div_neg_q <= op_a[31] ^ op_b[31];
                                div_quo   <= op_a[31] ? (~op_a + 32'd1) : op_a;
                                div_den   <= op_b[31] ? (~op_b + 32'd1) : op_b;
                            end else begin
                                div_neg_q <= 1'b0;
                                div_quo   <= op_a;
                                div_den   <= op_b;
                            end
                            div_state <= DIV_RUN;
                        end
                    end
                end
                DIV_RUN: begin
                    if (!trial_sub[32]) begin
                        div_rem <= trial_sub[31:0];
                        div_quo <= {div_quo[30:0], 1'b1};
                    end else begin
                        div_rem <= shifted_rem;
                        div_quo <= {div_quo[30:0], 1'b0};
                    end
                    if (div_cnt == 6'd1)
                        div_state <= DIV_DONE;
                    else
                        div_cnt <= div_cnt - 6'd1;
                end
                DIV_DONE: begin
                    div_state <= DIV_IDLE;
                end
                default: div_state <= DIV_IDLE;
            endcase
        end
    end

endmodule
