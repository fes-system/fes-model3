// SPDX-License-Identifier: GPL-3.0-or-later
// Shared types and constants for the Sega Model 3 Step 1.0 Real3D renderer.

package r3d_pkg;

    localparam int R3D_SCREEN_W = 496;
    localparam int R3D_SCREEN_H = 384;
    localparam logic [31:0] R3D_NEAR_PLANE       = 32'h3a83126f; // 1e-3f
    localparam logic [31:0] R3D_LAYER_DEPTH_BIAS = 32'h3f804000; // 1.0 + 1/512

    // Memory sizes in 32-bit words (Step 1.0)
    localparam logic [23:0] R3D_CULL_LO_BASE = 24'h000000;
    localparam logic [23:0] R3D_CULL_HI_BASE = 24'h800000;
    localparam logic [23:0] R3D_VP_ROOT      = 24'h800000;

    // Area-folded FP32 ALU opcodes
    typedef enum logic [3:0] {
        FP32_ADD   = 4'd0,
        FP32_SUB   = 4'd1,
        FP32_MUL   = 4'd2,
        FP32_RCP   = 4'd3,
        FP32_RSQRT = 4'd4,
        FP32_LOG2  = 4'd5,
        FP32_ITOF  = 4'd6,
        FP32_FTOI  = 4'd7,
        FP32_PF16  = 4'd8,
        FP32_CMP   = 4'd9
    } r3d_fp32_op_t;

    // 16-bit unsigned Real3D ProFloat -> IEEE-754 FP32 (matches Supermodel R3DFloat.cpp):
    // ConvertProFloat(uint32(pf) << 15): sign=0, exp=pf[15:10], mant={pf[9:0], 13'd0}.
    function automatic logic [31:0] r3d_pf16_to_f32(input logic [15:0] pf);
        logic [5:0] pe;
        logic [7:0] exp;
        pe = pf[15:10];
        if (pe <= 6'd31) exp = 8'd127 + {2'b00, pe};
        else             exp = 8'd63  + {2'b00, pe}; // 127 - 64 + pe
        r3d_pf16_to_f32 = {1'b0, exp, pf[9:0], 13'd0};
    endfunction

endpackage
