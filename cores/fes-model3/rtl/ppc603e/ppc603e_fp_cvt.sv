// SPDX-License-Identifier: GPL-3.0-or-later
// Helper conversion and classification functions for the PPC 603e FPU.

package ppc603e_fp_pkg;

    // FPU operation selector.
    typedef enum logic [5:0] {
        FP_NONE   = 6'd0,
        FP_ADD    = 6'd1,
        FP_ADDS   = 6'd2,
        FP_SUB    = 6'd3,
        FP_SUBS   = 6'd4,
        FP_MUL    = 6'd5,
        FP_MULS   = 6'd6,
        FP_DIV    = 6'd7,
        FP_DIVS   = 6'd8,
        FP_MADD   = 6'd9,
        FP_MADDS  = 6'd10,
        FP_MSUB   = 6'd11,
        FP_MSUBS  = 6'd12,
        FP_NMADD  = 6'd13,
        FP_NMADDS = 6'd14,
        FP_NMSUB  = 6'd15,
        FP_NMSUBS = 6'd16,
        FP_RES    = 6'd17,
        FP_RSQRTE = 6'd18,
        FP_SEL    = 6'd19,
        FP_RSP    = 6'd20,
        FP_CTIW   = 6'd21,
        FP_CTIWZ  = 6'd22,
        FP_MR     = 6'd23,
        FP_NEG    = 6'd24,
        FP_ABS    = 6'd25,
        FP_NABS   = 6'd26,
        FP_CMPU   = 6'd27,
        FP_CMPO   = 6'd28,
        FP_MFFS   = 6'd29,
        FP_MTFSF  = 6'd30,
        FP_MTFSFI = 6'd31,
        FP_MTFSB0 = 6'd32,
        FP_MTFSB1 = 6'd33,
        FP_MCRFS  = 6'd34
    } fp_op_t;

    // FPSCR bit positions (Verilog bit index = 31 - PPC bit index).
    localparam int FPSCR_FX     = 31;
    localparam int FPSCR_FEX    = 30;
    localparam int FPSCR_VX     = 29;
    localparam int FPSCR_OX     = 28;
    localparam int FPSCR_UX     = 27;
    localparam int FPSCR_ZX     = 26;
    localparam int FPSCR_XX     = 25;
    localparam int FPSCR_VXSNAN = 24;
    localparam int FPSCR_VXISI  = 23;
    localparam int FPSCR_VXIDI  = 22;
    localparam int FPSCR_VXZDZ  = 21;
    localparam int FPSCR_VXIMZ  = 20;
    localparam int FPSCR_VXVC   = 19;
    localparam int FPSCR_FR     = 18;
    localparam int FPSCR_FI     = 17;
    // FPRF = bits [16:12]
    localparam int FPSCR_VXSOFT = 10;
    localparam int FPSCR_VXSQRT = 9;
    localparam int FPSCR_VXCVI  = 8;
    localparam int FPSCR_VE     = 7;
    localparam int FPSCR_OE     = 6;
    localparam int FPSCR_UE     = 5;
    localparam int FPSCR_ZE     = 4;
    localparam int FPSCR_XE     = 3;
    localparam int FPSCR_NI     = 2;
    // RN = bits [1:0]

    localparam logic [31:0] FPSCR_VX_MASK =
        32'h01F8_0700; // VXSNAN|VXISI|VXIDI|VXZDZ|VXIMZ|VXVC|VXSOFT|VXSQRT|VXCVI
    localparam logic [31:0] FPSCR_STICKY_EXC =
        32'h1FF8_0700; // OX|UX|ZX|XX|VX_MASK
    localparam logic [31:0] FPSCR_RESV_ZERO = 32'h0000_0800; // PPC bit 20

    localparam logic [63:0] FP_DEFAULT_QNAN = 64'h7FF8_0000_0000_0000;
    localparam logic [63:0] FP_POS_INF      = 64'h7FF0_0000_0000_0000;
    localparam logic [63:0] FP_NEG_INF      = 64'hFFF0_0000_0000_0000;
    localparam logic [63:0] FP_POS_ZERO     = 64'h0000_0000_0000_0000;
    localparam logic [63:0] FP_NEG_ZERO     = 64'h8000_0000_0000_0000;

    function automatic logic [31:0] fpscr_recompute(input logic [31:0] f);
        logic [31:0] r;
        logic        vx, fex;
        r   = f & ~FPSCR_RESV_ZERO;
        vx  = |(r & FPSCR_VX_MASK);
        fex = (vx & r[FPSCR_VE]) |
              (r[FPSCR_OX] & r[FPSCR_OE]) |
              (r[FPSCR_UX] & r[FPSCR_UE]) |
              (r[FPSCR_ZX] & r[FPSCR_ZE]) |
              (r[FPSCR_XX] & r[FPSCR_XE]);
        r[FPSCR_VX]  = vx;
        r[FPSCR_FEX] = fex;
        fpscr_recompute = r;
    endfunction

    // MPCFPE32B Table 2-5 FPRF (5 bits: C < > = ?)
    function automatic logic [4:0] fp_classify_fprf(input logic [63:0] b);
        logic        s;
        logic [10:0] e;
        logic [51:0] f;
        s = b[63];
        e = b[62:52];
        f = b[51:0];
        if (e == 11'h7FF) begin
            if (f != 52'd0) fp_classify_fprf = 5'b10001; // QNaN
            else            fp_classify_fprf = s ? 5'b01001 : 5'b00101;
        end else if (e == 11'd0) begin
            if (f == 52'd0) fp_classify_fprf = s ? 5'b10010 : 5'b00010;
            else            fp_classify_fprf = s ? 5'b11000 : 5'b10100;
        end else begin
            fp_classify_fprf = s ? 5'b01000 : 5'b00100;
        end
    endfunction

    // Architected stfs double->single store conversion (MPCFPE32B Appendix D.7).
    function automatic logic [31:0] fp_double_to_single_store(input logic [63:0] b);
        logic        s;
        logic [10:0] e;
        s = b[63];
        e = b[62:52];
        if (e > 11'd896) begin
            fp_double_to_single_store = {b[63:62], b[58:29]};
        end else if (e >= 11'd874) begin
            // The shift is 897-e (1..23) after discarding all the
            // fraction bits below the single-precision significand.
            logic [23:0] shifted_m;
            shifted_m = {1'b1, b[51:29]} >> (5'd1 - e[4:0]);
            fp_double_to_single_store = {s, 8'd0, shifted_m[22:0]};
        end else begin
            fp_double_to_single_store = {s, 31'd0};
        end
    endfunction

    // Architected lfs single->double load conversion (MPCFPE32B Appendix D.6).
    // Return the final shift and the upper 35 bits of the double.
    // The LSU applies the fine shift to the registered fraction.
    function automatic logic [37:0] fp_single_load_fields(input logic [31:0] w);
        logic        s, z0, z1, z2, z3, z4, z01, z0123, sh4, f_zero;
        logic [7:0]  e;
        logic [22:0] f, f_pre, s_hi;
        logic [1:0]  n0, n1, n2, n3, n4, n5, c_hi, lz_low;
        logic [4:0]  lz;
        logic [10:0] ed;

        s = w[31];
        e = w[30:23];
        f = w[22:0];

        z0 = (f[22:19] == 4'd0);
        z1 = (f[18:15] == 4'd0);
        z2 = (f[14:11] == 4'd0);
        z3 = (f[10:7]  == 4'd0);
        z4 = (f[6:3]   == 4'd0);

        n0 = f[22] ? 2'd0 : f[21] ? 2'd1 : f[20] ? 2'd2 : 2'd3;
        n1 = f[18] ? 2'd0 : f[17] ? 2'd1 : f[16] ? 2'd2 : 2'd3;
        n2 = f[14] ? 2'd0 : f[13] ? 2'd1 : f[12] ? 2'd2 : 2'd3;
        n3 = f[10] ? 2'd0 : f[9]  ? 2'd1 : f[8]  ? 2'd2 : 2'd3;
        n4 = f[6]  ? 2'd0 : f[5]  ? 2'd1 : f[4]  ? 2'd2 : 2'd3;
        n5 = f[2]  ? 2'd0 : f[1]  ? 2'd1 : 2'd2;

        z01    = z0 && z1;
        z0123  = z01 && z2 && z3;
        f_zero = z0123 && z4 && (f[2:0] == 3'd0);
        c_hi   = z0123 ? 2'd2 : (z01 ? 2'd1 : 2'd0);
        sh4    = z0123 ? z4   : (z01 ? z2   : z0);

        if (!z0)      lz_low = n0;
        else if (!z1) lz_low = n1;
        else if (!z2) lz_low = n2;
        else if (!z3) lz_low = n3;
        else if (!z4) lz_low = n4;
        else          lz_low = n5;

        lz    = {c_hi, sh4, lz_low};
        f_pre = {f[21:0], 1'b0};
        s_hi  = z0123 ? {f_pre[6:0], 16'd0} : (z01 ? {f_pre[14:0], 8'd0} : f_pre);

        if (e == 8'hFF) begin
            ed = 11'h7FF;
        end else if (e == 8'd0) begin
            ed = f_zero ? 11'd0 : ((lz == 5'd0) ? 11'd896 : {6'b011_011, (5'd0 - lz)});
        end else begin
            ed = {e[7], {3{~e[7]}}, e[6:0]};
        end
        fp_single_load_fields = (e == 8'd0) ? {sh4, lz_low, s, ed, s_hi} :
                                               {3'd0, s, ed, f};
    endfunction

endpackage
