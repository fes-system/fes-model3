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
        logic [51:0] f;
        logic [52:0] mant;
        logic [9:0]  sh;
        s = b[63];
        e = b[62:52];
        f = b[51:0];
        if (e > 11'd896 || (e == 11'd0 && f == 52'd0)) begin
            fp_double_to_single_store = {b[63:62], b[58:29]};
        end else if (e >= 11'd874) begin
            logic [52:0] shifted_m;
            mant      = {1'b1, f};
            sh        = (10'd897 - e[9:0]) + 10'd29;
            shifted_m = mant >> sh;
            fp_double_to_single_store = {s, 8'd0, shifted_m[22:0]};
        end else begin
            fp_double_to_single_store = {s, 31'd0};
        end
    endfunction

    // Architected lfs single->double load conversion (MPCFPE32B Appendix D.6).
    function automatic logic [63:0] fp_single_to_double_load(input logic [31:0] w);
        logic        s;
        logic [7:0]  e;
        logic [22:0] f;
        logic [22:0] fn;
        logic [4:0]  lz;
        logic [10:0] ed;
        int          i;
        s = w[31];
        e = w[30:23];
        f = w[22:0];
        if (e == 8'hFF) begin
            fp_single_to_double_load = {s, 11'h7FF, f, 29'd0};
        end else if (e == 8'd0) begin
            if (f == 23'd0) begin
                fp_single_to_double_load = {s, 63'd0};
            end else begin
                lz = 5'd22;
                for (i = 0; i < 23; i = i + 1) begin
                    if (f[i]) lz = 5'(22 - i);
                end
                fn = f << (lz + 5'd1);
                ed = 11'd896 - {6'd0, lz};
                fp_single_to_double_load = {s, ed, fn, 29'd0};
            end
        end else begin
            ed = {3'd0, e} + 11'd896;
            fp_single_to_double_load = {s, ed, f, 29'd0};
        end
    endfunction

    // Leading-zero count for 52-bit fraction (returns 0..52).
    function automatic logic [5:0] lzc52(input logic [51:0] v);
        logic [5:0] c;
        int i;
        c = 6'd52;
        for (i = 0; i < 52; i = i + 1) begin
            if (v[i]) c = 6'(51 - i);
        end
        lzc52 = c;
    endfunction

    // Leading-zero count for 112-bit accumulator (returns 0..112).
    function automatic logic [6:0] lzc112(input logic [111:0] v);
        logic [6:0] c;
        int i;
        c = 7'd112;
        for (i = 0; i < 112; i = i + 1) begin
            if (v[i]) c = 7'(111 - i);
        end
        lzc112 = c;
    endfunction

    // Trailing-zero count for 112-bit accumulator (returns 0..112).
    function automatic logic [6:0] tzc112(input logic [111:0] v);
        logic [6:0] c;
        int i;
        c = 7'd112;
        for (i = 111; i >= 0; i = i - 1) begin
            if (v[i]) c = 7'(i);
        end
        tzc112 = c;
    endfunction

endpackage
