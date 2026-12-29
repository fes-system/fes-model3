// SPDX-License-Identifier: GPL-3.0-or-later
// Area-folded, sequenced IEEE 754 FP64 FPU for the PowerPC 603e core.
//
// Datapath sharing for Agilex 5 area:
//   - Four parallel 27-bit partial products (ppc603e_fp_mul, 3 cycles)
//   - Single two-bit restoring divider (ppc603e_fp_div, shared by fdiv/fdivs/fres)
//   - Right shifts by 16, 8 or 1 for alignment and gradual underflow
//   - Left shifts by 16, 4 or 1 for cancellation and single-subnormal repack
//   - Two 112-bit accumulators (acc_a, acc_b) reused across all pipeline stages
//   - Single 113-bit adder/subtractor in ST_ADD (operands ordered hi >= lo during operand selection)
//   - Single apply_fpscr / fp_classify_fprf call in ST_FINISH
// Exact 112-bit fused multiply-add, full denormal handling, all 4 IEEE rounding
// modes, VE/OE/UE/ZE/XE enabled trap semantics, and MPCFPE32B FPSCR/FPRF rules.

module ppc603e_fpu
    import ppc603e_fp_pkg::*;
#(
    parameter bit FOLD_SINGLE = 1'b0
) (
    input  logic        clk,
    input  logic        rst,

    input  logic        start,
    input  logic        hold_result,
    input  fp_op_t      op,
    input  logic [63:0] fra,
    input  logic [63:0] frb,
    input  logic [63:0] frc,
    input  logic [31:0] fpscr_in,
    input  logic [7:0]  fm,
    input  logic [3:0]  imm4,
    input  logic [4:0]  crb_d,
    input  logic [2:0]  crf_s,
    input  logic [1:0]  fe_mode,

    output logic        busy,
    output logic        done,
    output logic        wr_fpr,
    output logic [63:0] fpr_res,
    output logic        wr_fpscr,
    output logic [31:0] fpscr_out,
    output logic        wr_crf,
    output logic [3:0]  crf_out,
    output logic        fp_trap
);

    typedef enum logic [3:0] {
        ST_IDLE        = 4'd0,
        ST_PRENORM     = 4'd1,
        ST_MUL_WAIT    = 4'd2,
        ST_DIV_WAIT    = 4'd3,
        ST_ISSUE       = 4'd4,
        ST_SHIFT_R     = 4'd5,
        ST_ADD         = 4'd6,
        ST_NORM        = 4'd7,
        ST_DENORM_DONE = 4'd8,
        ST_ROUND       = 4'd9,
        ST_PACK_SN     = 4'd10,
        ST_CTIW_DONE   = 4'd11,
        ST_FINISH      = 4'd12
    } state_t;

    state_t      state, sh_ret;
    fp_op_t      cur_op;
    logic [31:0] cur_fpscr;
    logic [1:0]  cur_fe;
    logic [7:0]  cur_fm;
    logic [3:0]  cur_imm4;
    logic [4:0]  cur_crb_d;
    logic [2:0]  cur_crf_s;
    logic        cur_single;
    logic        cur_has_a, cur_has_b, cur_has_c;
    logic        cur_is_fma, cur_is_mul, cur_is_div, cur_is_sub, cur_neg_all;
    logic        cur_is_fres, cur_is_frsp, cur_can_trap;

    // Unpacked operands
    logic               sa, sb, sc;
    logic [10:0]        raw_ea, raw_eb, raw_ec;
    logic signed [13:0] ea, eb, ec;
    logic [52:0]        ma, mb, mc;
    logic               a_zero, b_zero, c_zero;

    // Shared 112-bit accumulators (reused across align/add/norm/denorm/round/ctiw/pack_sn)
    logic               sign_a, sign_b;
    logic signed [13:0] exp_a, exp_b;
    logic [111:0]       acc_a, acc_b;
    logic               acc_sticky;
    logic               al_sub;
    logic [13:0]        sh_rem;

    // Round staging (sign=sign_a, exp=exp_a, sig derived from acc_a[109:57])
    logic               rnd_is_zero, rnd_zero_sign, rnd_tiny_before;
    logic               rnd_g, rnd_r, rnd_s;

    // Finish staging (single apply_fpscr / FPRF classifier)
    logic [63:0] fin_res;
    logic [31:0] fin_flags;
    logic        fin_fr, fin_fi, fin_upd_frfi, fin_upd_fprf;
    logic        fin_wr_fpr, fin_wr_crf, fin_is_cmp, fin_vz_trap;
    logic [3:0]  fin_crf_val;
    logic fin_move, fin_control, fin_fex;

    // Sub-unit interfaces
    // Both schedules accept normal single adds and subtracts here.
    // The 150 MHz path registers operands before the multiplier.
    // At 100 MHz a normal single multiply can start on entry.
    wire accepting = (state == ST_IDLE || state == ST_FINISH);
    wire [52:0] in_a = {|fra[62:52], fra[51:0]};
    wire [52:0] in_b = {|frb[62:52], frb[51:0]};
    wire [52:0] in_c = {|frc[62:52], frc[51:0]};
    logic [1:0] mul_wait;
    always_ff @(posedge clk) begin
        if (state != ST_MUL_WAIT) mul_wait <= 2'd2;
        else mul_wait <= mul_wait - 2'd1;
    end
    logic [105:0] full_product;
    logic [53:0] upper;
    wire short_product = (ma[25:0] == 0) && (mc[25:0] == 0);
    wire [105:0] mul_prod = short_product ? {upper, 52'd0} : full_product;
    ppc603e_fp_mul u_mul (
        .clk     (clk),
        .a       (FOLD_SINGLE && accepting ? in_a : ma),
        .b       (FOLD_SINGLE && accepting ? in_c : mc),
        .upper   (upper),
        .product (full_product)
    );

    logic        div_start, div_busy, div_done;
    logic [55:0] div_quot;
    logic        div_rem_nz;
    ppc603e_fp_div u_div (
        .clk    (clk),
        .rst    (rst),
        .start  (div_start),
        .single_prec(cur_single),
        .a      (cur_is_fres ? 53'h10_0000_0000_0000 : ma),
        .b      (mb),
        .busy   (div_busy),
        .done   (div_done),
        .quot   (div_quot),
        .rem_nz (div_rem_nz)
    );

    logic [11:0] rsq_frac;
    ppc603e_fp_rsqrte u_rsqrte (
        .exp_odd  (eb[0]),
        .frac_hi  (mb[51:47]),
        .est_frac (rsq_frac)
    );

    assign busy = state != ST_IDLE && !done;

    // Helpers
    function automatic logic [63:0] pick_qnan(
        input logic        an, input logic [63:0] av,
        input logic        bn, input logic [63:0] bv,
        input logic        cn, input logic [63:0] cv
    );
        if (an)      pick_qnan = {av[63:52], 1'b1, av[50:0]};
        else if (bn) pick_qnan = {bv[63:52], 1'b1, bv[50:0]};
        else if (cn) pick_qnan = {cv[63:52], 1'b1, cv[50:0]};
        else         pick_qnan = FP_DEFAULT_QNAN;
    endfunction

    function automatic logic [31:0] apply_fpscr(
        input logic [31:0] f_in,
        input logic [31:0] exc_flags,
        input logic        fr_bit,
        input logic        fi_bit,
        input logic [63:0] res_bits,
        input logic        upd_fprf,
        input logic        upd_frfi
    );
        logic [31:0] f;
        logic [31:0] added;
        f     = f_in;
        added = exc_flags & ~f_in & FPSCR_STICKY_EXC;
        f     = f | (exc_flags & FPSCR_STICKY_EXC);
        if (added != 32'd0)
            f[FPSCR_FX] = 1'b1;
        if (upd_frfi) begin
            f[FPSCR_FR] = fr_bit;
            f[FPSCR_FI] = fi_bit;
        end
        if (upd_fprf)
            f[16:12] = fp_classify_fprf(res_bits);
        apply_fpscr = fpscr_recompute(f);
    endfunction

    function automatic logic calc_fex(input logic [31:0] f_base, input logic [31:0] exc_flags);
        logic [31:0] m;
        m = f_base | (exc_flags & FPSCR_STICKY_EXC);
        calc_fex = ((|(m & FPSCR_VX_MASK)) && f_base[FPSCR_VE]) ||
                   (m[FPSCR_OX] && f_base[FPSCR_OE]) ||
                   (m[FPSCR_UX] && f_base[FPSCR_UE]) ||
                   (m[FPSCR_ZX] && f_base[FPSCR_ZE]) ||
                   (m[FPSCR_XX] && f_base[FPSCR_XE]);
    endfunction

    logic signed [13:0] norm_emin;
    assign norm_emin = cur_single ? -14'sd126 : -14'sd1022;

    // Combinational round & pack stage (runs in ST_ROUND only, from acc_a/exp_a/sign_a).
    logic [63:0] pack_res;
    logic [31:0] pack_flags;
    logic        pack_fr, pack_fi;
    logic        pack_need_sn;
    logic [51:0] pack_sn_frac;
    always_comb begin
        logic [1:0]         rn;
        logic               oe, ue;
        logic signed [13:0] emin, emax, adj;
        logic               inc, lsb_bit, inexact, to_inf, sig_zero;
        logic [52:0]        rnd_sig;
        logic [53:0]        q_inc;
        logic [52:0]        sig_f;
        logic signed [13:0] exp_f;
        logic [10:0]        b_exp;
        logic [51:0]        b_frac;

        rn      = cur_fpscr[1:0];
        oe      = cur_fpscr[FPSCR_OE];
        ue      = cur_fpscr[FPSCR_UE];
        emin    = norm_emin;
        emax    = cur_single ?  14'sd127 :  14'sd1023;
        adj     = cur_single ?  14'sd192 :  14'sd1536;
        rnd_sig = cur_single ? {acc_a[109:86], 29'd0} : acc_a[109:57];
        inexact = 1'b0;
        inc     = 1'b0;
        lsb_bit = 1'b0;
        sig_zero = 1'b0;
        q_inc   = 54'd0;
        sig_f   = 53'd0;
        exp_f   = 14'd0;
        to_inf  = 1'b0;
        b_exp   = 11'd0;
        b_frac  = 52'd0;

        pack_flags   = 32'd0;
        pack_fr      = 1'b0;
        pack_fi      = 1'b0;
        pack_res     = FP_POS_ZERO;
        pack_need_sn = 1'b0;
        pack_sn_frac = 52'd0;

        if (rnd_is_zero) begin
            pack_res = {rnd_zero_sign, 63'd0};
        end else begin
            inexact = rnd_g | rnd_r | rnd_s;
            lsb_bit = cur_single ? rnd_sig[29] : rnd_sig[0];
            unique case (rn)
                2'd0: inc = rnd_g && (rnd_r || rnd_s || lsb_bit);
                2'd1: inc = 1'b0;
                2'd2: inc = (!sign_a) && inexact;
                2'd3: inc = (sign_a)  && inexact;
            endcase
            if (inexact) begin
                pack_fi = 1'b1;
                pack_flags[FPSCR_XX] = 1'b1;
            end
            if (inc)
                pack_fr = 1'b1;

            q_inc    = {1'b0, rnd_sig} + (inc ? (cur_single ? (54'd1 << 29) : 54'd1) : 54'd0);
            sig_zero = (rnd_sig == 53'd0) && !inc;

            // Only ST_DENORM_DONE supplies a shifted significand. With
            // underflow enabled the exponent was adjusted in ST_NORM.
            // A wide input to a single operation can still be below
            // -126 after that adjustment and must round at full precision.
            if (rnd_tiny_before && !ue) begin
                exp_f = q_inc[52] ? emin : (emin - 14'sd1);
                sig_f = q_inc[52:0];
            end else if (q_inc[53]) begin
                exp_f = exp_a + 14'sd1;
                sig_f = q_inc[53:1];
            end else begin
                exp_f = exp_a;
                sig_f = q_inc[52:0];
            end

            if (rnd_tiny_before && (inexact || ue))
                pack_flags[FPSCR_UX] = 1'b1;

            if (exp_f > emax) begin
                pack_flags[FPSCR_OX] = 1'b1;
                pack_flags[FPSCR_XX] = 1'b1;
                pack_fi = 1'b1;
                if (oe) begin
                    b_exp    = 11'(exp_f - adj + 14'sd1023);
                    b_frac   = cur_single ? {sig_f[51:29], 29'd0} : sig_f[51:0];
                    pack_res = {sign_a, b_exp, b_frac};
                end else begin
                    to_inf = (rn == 2'd0) || (rn == 2'd2 && !sign_a) || (rn == 2'd3 && sign_a);
                    if (to_inf) begin
                        pack_fr  = 1'b1;
                        pack_res = {sign_a, 11'h7FF, 52'd0};
                    end else begin
                        pack_fr  = 1'b0;
                        b_exp    = 11'(emax + 14'sd1023);
                        b_frac   = cur_single ? {23'h7F_FFFF, 29'd0} : 52'hF_FFFF_FFFF_FFFF;
                        pack_res = {sign_a, b_exp, b_frac};
                    end
                end
            end else if (sig_zero) begin
                pack_res = {sign_a, 63'd0};
            end else if (rnd_tiny_before && !ue && !q_inc[52]) begin
                if (cur_single) begin
                    // Repack single-precision subnormal into double via ST_PACK_SN.
                    pack_need_sn = 1'b1;
                    pack_sn_frac = sig_f[51:0];
                end else begin
                    pack_res = {sign_a, 11'd0, sig_f[51:0]};
                end
            end else begin
                b_exp    = 11'(exp_f + 14'sd1023);
                b_frac   = cur_single ? {sig_f[51:29], 29'd0} : sig_f[51:0];
                pack_res = {sign_a, b_exp, b_frac};
            end
        end
    end

    // Select the source before the magnitude comparison and aligner.
    // The folded add can use two normal operands on the input edge.
    // A biased comparison is sufficient there. Both are positive exponents.
    // Subnormal operands arrive from ST_PRENORM and fused adds use the
    // unrounded product.
    wire signed [13:0] product_exp = ea + ec + 14'(mul_prod[105]);
    wire [109:0] product_mag = mul_prod[105] ? {mul_prod, 4'd0} : {mul_prod[104:0], 5'd0};
    wire issuing = state == ST_ISSUE;
    wire fusing = state == ST_MUL_WAIT;
    // On the direct path either exponent zero implies an exact zero.
    // Nonzero subnormals always take the normalization path.
    wire xzero = !accepting && (issuing ? !ma[52] : (a_zero || (fusing && c_zero)));
    wire yzero = !accepting && (issuing ? !mb[52] : b_zero);
    wire signed [13:0] staged_ex = fusing ? product_exp : ea;
    wire signed [13:0] ex = accepting ? $signed({3'd0, fra[62:52]}) : staged_ex;
    wire signed [13:0] ey = accepting ? $signed({3'd0, frb[62:52]}) : eb;
    wire [109:0] mx = xzero ? 110'd0 : fusing ? product_mag : {accepting ? in_a : ma, 57'd0};
    wire [109:0] my = yzero ? 110'd0 : {accepting ? in_b : mb, 57'd0};
    // Run the accepting (fra/frb) and staged (registered/product) compares in
    // parallel so bypassed FPU results do not traverse the 110-bit source muxes
    // before the 53-bit magnitude carry chain. When accepting && exp_eq,
    // in_a[52] == in_b[52], so in_a >= in_b reduces to fra[51:0] >= frb[51:0].
    wire accept_exp_gt = fra[62:52] > frb[62:52];
    wire accept_exp_eq = fra[62:52] == frb[62:52];
    wire accept_mag_ge = fra[51:0] >= frb[51:0];
    wire staged_exp_gt = staged_ex > eb;
    wire staged_exp_eq = staged_ex == eb;
    wire staged_mag_ge = (fusing ? product_mag[109:57] : ma) >= mb;
    wire exp_gt = accepting ? accept_exp_gt : staged_exp_gt;
    wire exp_eq = accepting ? accept_exp_eq : staged_exp_eq;
    wire mx_ge_my = accepting ? accept_mag_ge : staged_mag_ge;
    wire swap_neq = !xzero && (yzero || exp_gt);
    wire swap = swap_neq || (!xzero && exp_eq && mx_ge_my);
    wire [13:0] exp_diff_xy = accepting ? ({3'd0, fra[62:52]} - {3'd0, frb[62:52]}) : (staged_ex - eb);
    wire [13:0] exp_diff_yx = accepting ? ({3'd0, frb[62:52]} - {3'd0, fra[62:52]}) : (eb - staged_ex);
    wire [13:0] distance = (xzero || yzero || exp_eq) ? 14'd0 :
                           (exp_gt ? exp_diff_xy : exp_diff_yx);
    // Integer conversions share the alignment shifter with add/FMA.
    // The integer part has eb+1 bits, so shift the significand by
    // (31-eb) mod 8 here, then pick the byte boundary on the next edge.
    wire converting = issuing && (cur_op == FP_CTIW || cur_op == FP_CTIWZ);
    wire [109:0] pre_smaller = (converting || swap_neq) ? my : mx;
    wire [2:0] fine = converting ? ~ey[2:0] : distance[2:0];
    wire [109:0] shifted_smaller = pre_smaller >> fine;
    wire [109:0] eq_smaller = swap ? my : mx;
    wire [109:0] aligned = (!converting && exp_eq) ? eq_smaller : shifted_smaller;
    // The product has at least four trailing zeros and an addend
    // has 57, so only shifts of five to seven can lose low bits.
    task automatic align_terms(input logic sx, sy);
        begin
            sign_b     <= swap ? sx : sy;
            exp_b      <= (swap ? ex : ey) - (accepting ? 14'sd1023 : 14'sd0);
            acc_b      <= {2'd0, swap ? mx : my};
            acc_a      <= {2'd0, aligned};
            acc_sticky <= distance[2] &&
                ((|distance[1:0] && pre_smaller[4]) ||
                 (distance[1] && pre_smaller[5]) || (&distance[1:0] && pre_smaller[6]));
            al_sub     <= sx != sy;
            sh_rem     <= {distance[13:3], 3'b000};
            sh_ret     <= ST_ADD;
            state      <= distance < 14'd8 ? ST_ADD : ST_SHIFT_R;
        end
    endtask

    // The single result has 23 stored fraction bits. Add the round
    // increment to the fraction and biased exponent together. Callers
    // bound the exponent including carry, so neither exception edge
    // can require the full packer.
    task automatic finish_normal(
        input logic negative,
        input logic [10:0] biased_exp,
        input logic [23:0] fraction_guard,
        input logic tail
    );
        logic inexact, inc;
        logic [33:0] biased;
        begin
            inexact = fraction_guard[0] || tail;
            unique case (cur_fpscr[1:0])
                2'd0: inc = fraction_guard[0] && (fraction_guard[1] || tail);
                2'd1: inc = 1'b0;
                2'd2: inc = !negative && inexact;
                2'd3: inc = negative && inexact;
            endcase
            biased = {biased_exp, fraction_guard[23:1]} + 34'(inc);
            fin_res      <= {negative, biased, 29'd0};
            fin_flags    <= 32'(inexact) << FPSCR_XX;
            fin_fex      <= calc_fex(cur_fpscr, 32'(inexact) << FPSCR_XX);
            fin_fr       <= inc;
            fin_fi       <= inexact;
            fin_upd_frfi <= 1'b1;
            fin_upd_fprf <= 1'b1;
            fin_wr_fpr   <= 1'b1;
            fin_wr_crf   <= 1'b0;
            fin_is_cmp   <= 1'b0;
            state        <= ST_FINISH;
        end
    endtask

    // Place a leading bit from the upper five positions above the
    // retained fraction. All lower digits contribute to sticky.
    // Precompute the 5 biased exponents from base in parallel with add_sum.
    task automatic finish_sum(
        input logic negative,
        input logic signed [13:0] base,
        input logic [28:0] mag,
        input logic sticky
    );
        logic [27:0] bits;
        logic [10:0] b_p1, b_p0, b_m1, b_m2, b_m3, b_exp;
        begin
            b_p1 = 11'(base + 14'sd1024);
            b_p0 = 11'(base + 14'sd1023);
            b_m1 = 11'(base + 14'sd1022);
            b_m2 = 11'(base + 14'sd1021);
            b_m3 = 11'(base + 14'sd1020);
            unique casez (mag[28:24])
                5'b1????: begin bits = mag[27:0];         b_exp = b_p1; end
                5'b01???: begin bits = {mag[26:0], 1'd0}; b_exp = b_p0; end
                5'b001??: begin bits = {mag[25:0], 2'd0}; b_exp = b_m1; end
                5'b0001?: begin bits = {mag[24:0], 3'd0}; b_exp = b_m2; end
                default:  begin bits = {mag[23:0], 4'd0}; b_exp = b_m3; end
            endcase
            finish_normal(negative, b_exp, bits[27:4], sticky || |bits[3:0]);
        end
    endtask

    function automatic logic normal(input logic [10:0] exponent);
        return (|exponent) && !(&exponent);
    endfunction

    // The result and exception inputs are already registered. Use
    // them at the commit edge and accept a new operation on that
    // same edge. Moves leave FPSCR unchanged. Status instructions
    // supply the complete new FPSCR, including the MCRFS clears.
    always_comb begin
        done      = state == ST_FINISH && !hold_result;
        wr_fpr    = done && fin_wr_fpr;
        fpr_res   = fin_res;
        wr_crf    = done && fin_wr_crf;
        crf_out   = fin_crf_val;
        wr_fpscr  = done && !fin_move;
        fpscr_out = fin_control ? fin_flags :
            apply_fpscr(cur_fpscr, fin_flags, fin_fr, fin_fi, fin_res, fin_upd_fprf, fin_upd_frfi);
        if (fin_is_cmp) begin
            if (fin_vz_trap) begin
                fpscr_out[FPSCR_FR] = 1'b0;
                fpscr_out[FPSCR_FI] = 1'b0;
            end else begin
                fpscr_out[16:12] = {1'b0, fin_crf_val};
            end
        end
        fp_trap = wr_fpscr && cur_can_trap && fin_fex;
    end

    // Main sequential FSM
    always_ff @(posedge clk) begin
        if (rst) begin
            state        <= ST_IDLE;
            sh_ret       <= ST_ADD;
            fin_move     <= 1'b0;
            fin_control  <= 1'b0;
            fin_fex      <= 1'b0;
            cur_can_trap <= 1'b0;
            div_start    <= 1'b0;
            cur_op       <= FP_NONE;
            cur_fpscr    <= 32'd0;
            cur_fe       <= 2'b00;
            cur_fm       <= 8'd0;
            cur_imm4     <= 4'd0;
            cur_crb_d    <= 5'd0;
            cur_crf_s    <= 3'd0;
            cur_single   <= 1'b0;
            sh_rem       <= 14'd0;
            acc_sticky   <= 1'b0;
            fin_res      <= 64'd0;
            fin_flags    <= 32'd0;
            fin_fr       <= 1'b0;
            fin_fi       <= 1'b0;
            fin_upd_frfi <= 1'b0;
            fin_upd_fprf <= 1'b0;
            fin_wr_fpr   <= 1'b0;
            fin_wr_crf   <= 1'b0;
            fin_is_cmp   <= 1'b0;
            fin_vz_trap  <= 1'b0;
            fin_crf_val  <= 4'd0;
        end else begin
            // One short leading-digit selector and rounder for all
            // in-range single results. Keep full precision everywhere
            // until the operation has decided to use this exit.
            logic fast, fast_sign, fast_sticky;
            logic signed [13:0] fast_exp;
            logic [28:0] fast_mag;
            fast        = 1'b0;
            fast_sign   = 1'b0;
            fast_exp    = 14'd0;
            fast_mag    = 29'd0;
            fast_sticky = 1'b0;
            div_start <= 1'b0;

            unique case (state)
                ST_IDLE, ST_FINISH: begin
                    // Capture inputs unconditionally while idle or completing so
                    // start only controls the 4-bit state transition. Leave fin_*
                    // untouched here so fp_hold_write preserves the completed result.
                    if (state == ST_IDLE || done) begin
                        logic is_s, is_fma, is_mul, is_div, is_add, is_sub, neg_all, is_fres, is_frsp;
                        cur_op    <= op;
                        cur_fpscr <= fpscr_in;
                        cur_fe    <= fe_mode;
                        cur_can_trap <= (op != FP_MCRFS) && (|fe_mode);
                        cur_fm    <= fm;
                        cur_imm4  <= imm4;
                        cur_crb_d <= crb_d;
                        cur_crf_s <= crf_s;
                        sa <= fra[63]; sb <= frb[63]; sc <= frc[63];
                        raw_ea <= fra[62:52]; raw_eb <= frb[62:52]; raw_ec <= frc[62:52];
                        ea <= (fra[62:52] == 11'd0) ? -14'sd1022 : ({3'd0, fra[62:52]} - 14'sd1023);
                        eb <= (frb[62:52] == 11'd0) ? -14'sd1022 : ({3'd0, frb[62:52]} - 14'sd1023);
                        ec <= (frc[62:52] == 11'd0) ? -14'sd1022 : ({3'd0, frc[62:52]} - 14'sd1023);
                        ma <= in_a;
                        mb <= in_b;
                        mc <= in_c;

                        is_s = (op == FP_ADDS || op == FP_SUBS || op == FP_MULS || op == FP_DIVS ||
                                op == FP_MADDS || op == FP_MSUBS || op == FP_NMADDS || op == FP_NMSUBS ||
                                op == FP_RES || op == FP_RSP);
                        is_fma = (op == FP_MADD || op == FP_MADDS || op == FP_MSUB || op == FP_MSUBS ||
                                  op == FP_NMADD || op == FP_NMADDS || op == FP_NMSUB || op == FP_NMSUBS);
                        is_mul = (op == FP_MUL || op == FP_MULS);
                        is_div = (op == FP_DIV || op == FP_DIVS || op == FP_RES);
                        is_add = (op == FP_ADD || op == FP_ADDS);
                        is_sub = (op == FP_SUB || op == FP_SUBS || op == FP_MSUB || op == FP_MSUBS ||
                                  op == FP_NMSUB || op == FP_NMSUBS);
                        neg_all = (op == FP_NMADD || op == FP_NMADDS || op == FP_NMSUB || op == FP_NMSUBS);
                        is_fres = (op == FP_RES);
                        is_frsp = (op == FP_RSP);

                        cur_single  <= is_s;
                        cur_has_a   <= is_add || (op == FP_SUB || op == FP_SUBS) || is_mul || is_fma ||
                                       (op == FP_DIV || op == FP_DIVS);
                        cur_has_b   <= is_add || (op == FP_SUB || op == FP_SUBS) || is_fma || is_div || is_frsp ||
                                       (op == FP_CTIW || op == FP_CTIWZ || op == FP_RSQRTE);
                        cur_has_c   <= is_mul || is_fma;
                        cur_is_fma  <= is_fma;
                        cur_is_mul  <= is_mul;
                        cur_is_div  <= is_div;
                        cur_is_sub  <= is_sub;
                        cur_neg_all <= neg_all;
                        cur_is_fres <= is_fres;
                        cur_is_frsp <= is_frsp;

                        state <= start ? ST_ISSUE : ST_IDLE;
                        if (start && (op == FP_ADDS || op == FP_SUBS) &&
                            normal(fra[62:52]) && normal(frb[62:52])) begin
                            fin_move <= 1'b0;
                            fin_control <= 1'b0;
                            align_terms(fra[63], frb[63] ^ is_sub);
                        end else if (FOLD_SINGLE && start && is_s &&
                            (is_mul || is_fma) && normal(fra[62:52]) && normal(frc[62:52]) &&
                            (is_mul || normal(frb[62:52]) || frb[62:0] == 63'd0)) begin
                            a_zero <= 1'b0;
                            b_zero <= (frb[62:0] == 63'd0);
                            c_zero <= 1'b0;
                            fin_move <= 1'b0;
                            fin_control <= 1'b0;
                            state <= ST_MUL_WAIT;
                        end
                    end
                end

                ST_ISSUE: begin
                    logic [63:0] fra_q, frb_q, frc_q;
                    logic        az, bz, cz, ai, bi, ci, an, bn, cn, asn, bsn, csn;
                    logic        any_nan, any_snan;
                    logic [31:0] ef, nf;
                    logic [63:0] qn;

                    fra_q = {sa, raw_ea, ma[51:0]};
                    frb_q = {sb, raw_eb, mb[51:0]};
                    frc_q = {sc, raw_ec, mc[51:0]};

                    az  = !ma[52] && (ma[51:0] == 52'd0);
                    bz  = !mb[52] && (mb[51:0] == 52'd0);
                    cz  = !mc[52] && (mc[51:0] == 52'd0);
                    ai  = (raw_ea == 11'h7FF) && (ma[51:0] == 52'd0);
                    bi  = (raw_eb == 11'h7FF) && (mb[51:0] == 52'd0);
                    ci  = (raw_ec == 11'h7FF) && (mc[51:0] == 52'd0);
                    an  = (raw_ea == 11'h7FF) && (ma[51:0] != 52'd0);
                    bn  = (raw_eb == 11'h7FF) && (mb[51:0] != 52'd0);
                    cn  = (raw_ec == 11'h7FF) && (mc[51:0] != 52'd0);
                    asn = an && !ma[51];
                    bsn = bn && !mb[51];
                    csn = cn && !mc[51];

                    a_zero <= az; b_zero <= bz; c_zero <= cz;

                    // Stage alignment datapath unconditionally from registered operands.
                    sign_b     <= swap ? sa : (sb ^ cur_is_sub);
                    exp_b      <= swap ? ex : ey;
                    acc_b      <= {2'd0, swap ? mx : my};
                    acc_a      <= {2'd0, aligned};
                    acc_sticky <= distance[2] &&
                        ((|distance[1:0] && pre_smaller[4]) ||
                         (distance[1] && pre_smaller[5]) || (&distance[1:0] && pre_smaller[6]));
                    al_sub     <= sa != (sb ^ cur_is_sub);
                    sh_rem     <= {distance[13:3], 3'b000};
                    sh_ret     <= ST_ADD;

                    fin_move    <= 1'b0;
                    fin_control <= 1'b0;
                    fin_fex     <= 1'b0;
                    fin_wr_fpr  <= 1'b0;
                    fin_fr      <= 1'b0;
                    fin_fi      <= 1'b0;
                    fin_wr_crf  <= 1'b0;
                    fin_is_cmp  <= 1'b0;
                    fin_vz_trap <= 1'b0;
                    fin_crf_val <= 4'd0;

                    unique case (cur_op)
                        FP_MR, FP_NEG, FP_ABS, FP_NABS, FP_SEL, FP_MFFS: begin
                            fin_move   <= 1'b1;
                            fin_wr_fpr <= 1'b1;
                            case (cur_op)
                                FP_NEG:  fin_res <= {~frb_q[63], frb_q[62:0]};
                                FP_ABS:  fin_res <= {1'b0, frb_q[62:0]};
                                FP_NABS: fin_res <= {1'b1, frb_q[62:0]};
                                FP_SEL:  fin_res <= (!an && (!sa || az)) ? frc_q : frb_q;
                                FP_MFFS: fin_res <= {32'd0, cur_fpscr};
                                default: fin_res <= frb_q;
                            endcase
                            state <= ST_FINISH;
                        end
                        FP_MTFSF: begin
                            nf = cur_fpscr;
                            for (int k = 0; k < 8; k = k + 1) begin
                                if (cur_fm[7 - k])
                                    nf[31 - 4*k -: 4] = frb_q[31 - 4*k -: 4];
                            end
                            nf = fpscr_recompute(nf);
                            fin_control <= 1'b1;
                            fin_flags   <= nf;
                            fin_fex     <= nf[FPSCR_FEX];
                            state       <= ST_FINISH;
                        end
                        FP_MTFSFI: begin
                            nf = cur_fpscr;
                            nf[31 - 4*int'(cur_crb_d[4:2]) -: 4] = cur_imm4;
                            nf = fpscr_recompute(nf);
                            fin_control <= 1'b1;
                            fin_flags   <= nf;
                            fin_fex     <= nf[FPSCR_FEX];
                            state       <= ST_FINISH;
                        end
                        FP_MTFSB0: begin
                            nf = cur_fpscr;
                            if (cur_crb_d != 5'd1 && cur_crb_d != 5'd2 && cur_crb_d != 5'd20)
                                nf[31 - int'(cur_crb_d)] = 1'b0;
                            nf = fpscr_recompute(nf);
                            fin_control <= 1'b1;
                            fin_flags   <= nf;
                            fin_fex     <= nf[FPSCR_FEX];
                            state       <= ST_FINISH;
                        end
                        FP_MTFSB1: begin
                            nf = cur_fpscr;
                            if (cur_crb_d != 5'd1 && cur_crb_d != 5'd2 && cur_crb_d != 5'd20) begin
                                nf[31 - int'(cur_crb_d)] = 1'b1;
                                // MPCFPE32B §8-135: setting an exception bit sets FX if 0->1.
                                if (((32'd1 << (31 - int'(cur_crb_d))) & FPSCR_STICKY_EXC) != 32'd0 &&
                                    !cur_fpscr[31 - int'(cur_crb_d)])
                                    nf[FPSCR_FX] = 1'b1;
                            end
                            nf = fpscr_recompute(nf);
                            fin_control <= 1'b1;
                            fin_flags   <= nf;
                            fin_fex     <= nf[FPSCR_FEX];
                            state       <= ST_FINISH;
                        end
                        FP_MCRFS: begin
                            logic [3:0] nib;
                            nib = cur_fpscr[31 - 4*int'(cur_crf_s) -: 4];
                            nf  = cur_fpscr;
                            unique case (cur_crf_s)
                                3'd0: nf[31:28] = nib & 4'b0110;
                                3'd1: nf[27:24] = 4'b0000;
                                3'd2: nf[23:20] = 4'b0000;
                                3'd3: nf[19:16] = nib & 4'b0111;
                                3'd4: nf[15:12] = nib;
                                3'd5: nf[11:8]  = 4'b0000;
                                default: ;
                            endcase
                            nf = fpscr_recompute(nf);
                            fin_wr_crf  <= 1'b1;
                            fin_crf_val <= nib;
                            fin_control <= 1'b1;
                            fin_flags   <= nf;
                            fin_fex     <= nf[FPSCR_FEX];
                            state       <= ST_FINISH;
                        end
                        FP_CMPU, FP_CMPO: begin
                            logic [3:0] cc;
                            logic       lt, gt, eq, ve_trap;
                            ef = 32'd0;
                            if (an || bn) begin
                                cc = 4'b0001;
                                if (asn || bsn)
                                    ef[FPSCR_VXSNAN] = 1'b1;
                                if (cur_op == FP_CMPO && (!(asn || bsn) || !cur_fpscr[FPSCR_VE]))
                                    ef[FPSCR_VXVC] = 1'b1;
                            end else if (az && bz) begin
                                cc = 4'b0010;
                            end else if (sa != sb) begin
                                cc = sa ? 4'b1000 : 4'b0100;
                            end else begin
                                eq = (raw_ea == raw_eb) && (ma[51:0] == mb[51:0]);
                                lt = ({raw_ea, ma[51:0]} < {raw_eb, mb[51:0]});
                                gt = !eq && !lt;
                                if (eq) cc = 4'b0010;
                                else    cc = (sa ? gt : lt) ? 4'b1000 : 4'b0100;
                            end
                            ve_trap      = (|cur_fe) && (|(ef & FPSCR_VX_MASK)) && cur_fpscr[FPSCR_VE];
                            fin_res      <= 64'd0;
                            fin_flags    <= ef;
                            fin_fex      <= calc_fex(cur_fpscr, ef);
                            fin_upd_frfi <= 1'b0;
                            fin_upd_fprf <= 1'b0;
                            fin_wr_fpr   <= 1'b0;
                            fin_wr_crf   <= !ve_trap;
                            fin_crf_val  <= cc;
                            fin_is_cmp   <= 1'b1;
                            fin_vz_trap  <= ve_trap;
                            state        <= ST_FINISH;
                        end
                        default: begin
                            any_snan = (cur_has_a && asn) || (cur_has_b && bsn) || (cur_has_c && csn);
                            any_nan  = (cur_has_a && an)  || (cur_has_b && bn)  || (cur_has_c && cn);
                            ef = any_snan ? (32'd1 << FPSCR_VXSNAN) : 32'd0;
                            if (any_nan) begin
                                logic ve_trap;
                                if (cur_op == FP_CTIW || cur_op == FP_CTIWZ) begin
                                    ef[FPSCR_VXCVI] = 1'b1;
                                    ve_trap      = (|cur_fe) && cur_fpscr[FPSCR_VE];
                                    fin_res      <= 64'h0000_0000_8000_0000;
                                    fin_upd_fprf <= 1'b0;
                                end else begin
                                    qn           = pick_qnan(cur_has_a && an, fra_q, cur_has_b && bn, frb_q, cur_has_c && cn, frc_q);
                                    ve_trap      = (|cur_fe) && (|(ef & FPSCR_VX_MASK)) && cur_fpscr[FPSCR_VE];
                                    fin_res      <= qn;
                                    fin_upd_fprf <= !ve_trap;
                                end
                                fin_flags    <= ef;
                                fin_fex      <= calc_fex(cur_fpscr, ef);
                                fin_upd_frfi <= 1'b1;
                                fin_wr_fpr   <= !ve_trap;
                                state        <= ST_FINISH;
                            end else begin
                                logic        done_special, s_upd_fprf, vz_trap;
                                logic [63:0] sres;
                                done_special = 1'b0;
                                sres         = FP_POS_ZERO;
                                s_upd_fprf   = 1'b1;

                                if (cur_op == FP_RSQRTE) begin
                                    if (bz) begin
                                        ef[FPSCR_ZX] = 1'b1;
                                        sres = {sb, 11'h7FF, 52'd0};
                                        done_special = 1'b1;
                                    end else if (sb) begin
                                        ef[FPSCR_VXSQRT] = 1'b1;
                                        sres = FP_DEFAULT_QNAN;
                                        done_special = 1'b1;
                                    end else if (bi) begin
                                        sres = FP_POS_ZERO;
                                        done_special = 1'b1;
                                    end
                                end else if (cur_op == FP_CTIW || cur_op == FP_CTIWZ) begin
                                    s_upd_fprf = 1'b0;
                                    if (bi) begin
                                        ef[FPSCR_VXCVI] = 1'b1;
                                        sres = sb ? 64'h0000_0000_8000_0000 : 64'h0000_0000_7FFF_FFFF;
                                        done_special = 1'b1;
                                    end else if (bz) begin
                                        sres = 64'd0;
                                        done_special = 1'b1;
                                    end
                                end else if (cur_is_frsp) begin
                                    if (bi || bz) begin
                                        sres = frb_q;
                                        done_special = 1'b1;
                                    end
                                end else if (cur_op == FP_ADD || cur_op == FP_ADDS || cur_op == FP_SUB || cur_op == FP_SUBS) begin
                                    logic s_be;
                                    s_be = sb ^ cur_is_sub;
                                    if (ai && bi) begin
                                        if (sa != s_be) begin
                                            ef[FPSCR_VXISI] = 1'b1;
                                            sres = FP_DEFAULT_QNAN;
                                        end else sres = fra_q;
                                        done_special = 1'b1;
                                    end else if (ai) begin
                                        sres = fra_q; done_special = 1'b1;
                                    end else if (bi) begin
                                        sres = {s_be, frb_q[62:0]}; done_special = 1'b1;
                                    end else if (az && bz) begin
                                        sres = {(sa == s_be) ? sa : (cur_fpscr[1:0] == 2'd3), 63'd0};
                                        done_special = 1'b1;
                                    end
                                end else if (cur_is_mul) begin
                                    logic zs;
                                    zs = sa ^ sc;
                                    if ((ai && cz) || (az && ci)) begin
                                        ef[FPSCR_VXIMZ] = 1'b1;
                                        sres = FP_DEFAULT_QNAN;
                                    end else if (ai || ci) sres = {zs, 11'h7FF, 52'd0};
                                    else if (az || cz)     sres = {zs, 63'd0};
                                    if (ai || ci || az || cz) done_special = 1'b1;
                                end else if (cur_is_div) begin
                                    logic da_z, da_i, da_s, zs;
                                    da_z = cur_is_fres ? 1'b0 : az;
                                    da_i = cur_is_fres ? 1'b0 : ai;
                                    da_s = cur_is_fres ? 1'b0 : sa;
                                    zs   = da_s ^ sb;
                                    if (da_z && bz) begin
                                        ef[FPSCR_VXZDZ] = 1'b1;
                                        sres = FP_DEFAULT_QNAN;
                                        done_special = 1'b1;
                                    end else if (da_i && bi) begin
                                        ef[FPSCR_VXIDI] = 1'b1;
                                        sres = FP_DEFAULT_QNAN;
                                        done_special = 1'b1;
                                    end else if (bz) begin
                                        ef[FPSCR_ZX] = 1'b1;
                                        sres = {zs, 11'h7FF, 52'd0};
                                        done_special = 1'b1;
                                    end else if (bi || da_z) begin
                                        sres = {zs, 63'd0};
                                        done_special = 1'b1;
                                    end else if (da_i) begin
                                        sres = {zs, 11'h7FF, 52'd0};
                                        done_special = 1'b1;
                                    end
                                end else if (cur_is_fma) begin
                                    logic pi, pz, ps, bs;
                                    pi = ai || ci;
                                    pz = az || cz;
                                    ps = sa ^ sc;
                                    bs = sb ^ cur_is_sub;
                                    if ((ai && cz) || (az && ci)) begin
                                        ef[FPSCR_VXIMZ] = 1'b1;
                                        sres = FP_DEFAULT_QNAN;
                                        done_special = 1'b1;
                                    end else if (pi && bi && (ps != bs)) begin
                                        ef[FPSCR_VXISI] = 1'b1;
                                        sres = FP_DEFAULT_QNAN;
                                        done_special = 1'b1;
                                    end else if (pi) begin
                                        sres = {ps ^ cur_neg_all, 11'h7FF, 52'd0};
                                        done_special = 1'b1;
                                    end else if (bi) begin
                                        sres = {bs ^ cur_neg_all, 11'h7FF, 52'd0};
                                        done_special = 1'b1;
                                    end else if (pz && bz) begin
                                        logic rs;
                                        rs = (ps == bs) ? ps : (cur_fpscr[1:0] == 2'd3);
                                        sres = {rs ^ cur_neg_all, 63'd0};
                                        done_special = 1'b1;
                                    end
                                end

                                if (done_special) begin
                                    vz_trap = (|cur_fe) &&
                                              (((ef & FPSCR_VX_MASK) != 32'd0 && cur_fpscr[FPSCR_VE]) ||
                                               (ef[FPSCR_ZX] && cur_fpscr[FPSCR_ZE]));
                                    fin_res      <= sres;
                                    fin_flags    <= ef;
                                    fin_fex      <= calc_fex(cur_fpscr, ef);
                                    fin_upd_frfi <= 1'b1;
                                    fin_upd_fprf <= s_upd_fprf && !vz_trap;
                                    fin_wr_fpr   <= !vz_trap;
                                    state        <= ST_FINISH;
                                end else if (converting) begin
                                    // All nonzero subnormals round like any
                                    // nonzero magnitude below one half.
                                    state <= ST_CTIW_DONE;
                                end else begin
                                    if (cur_op == FP_RSQRTE && mb[52]) begin
                                        logic signed [13:0] re;
                                        re           = 14'sd1022 - (eb >>> 1);
                                        fin_res      <= {1'b0, re[10:0], rsq_frac, 40'd0};
                                        fin_flags    <= 32'd0;
                                        fin_fex      <= calc_fex(cur_fpscr, 32'd0);
                                        fin_fr       <= 1'b0;
                                        fin_fi       <= 1'b0;
                                        fin_upd_frfi <= 1'b1;
                                        fin_upd_fprf <= 1'b1;
                                        fin_wr_fpr   <= 1'b1;
                                        fin_wr_crf   <= 1'b0;
                                        fin_is_cmp   <= 1'b0;
                                        state        <= ST_FINISH;
                                    end else if (cur_is_frsp && mb[52]) begin
                                        sign_a     <= sb;
                                        exp_a      <= eb;
                                        acc_a      <= {2'b00, mb, 57'd0};
                                        acc_sticky <= 1'b0;
                                        state      <= ST_NORM;
                                    end else if (cur_is_div && (cur_is_fres || ma[52]) && mb[52]) begin
                                        div_start <= 1'b1;
                                        state     <= ST_DIV_WAIT;
                                    end else if ((cur_is_mul || cur_is_fma) && ma[52] && mc[52] &&
                                                 (!cur_is_fma || mb[52] || bz)) begin
                                        state <= ST_MUL_WAIT;
                                    end else if ((cur_op == FP_ADD || cur_op == FP_ADDS || cur_op == FP_SUB || cur_op == FP_SUBS) &&
                                                 (ma[52] || az) && (mb[52] || bz)) begin
                                        state <= distance < 14'd8 ? ST_ADD : ST_SHIFT_R;
                                    end else begin
                                        state <= ST_PRENORM;
                                    end
                                end
                            end
                        end
                    endcase
                end

                ST_PRENORM: begin
                    // Normalize only subnormal inputs. Shift each one by a
                    // single bit in parallel. Every active operand has a set
                    // bit, so even the smallest one needs at most 52 shifts.
                    logic shift_a, shift_b, shift_c;
                    shift_a = cur_has_a && !a_zero && !ma[52];
                    shift_b = cur_has_b && !b_zero && !mb[52];
                    shift_c = cur_has_c && !c_zero && !mc[52];
                    if (shift_a) begin
                        ma <= {ma[51:0], 1'b0};
                        ea <= ea - 14'sd1;
                    end
                    if (shift_b) begin
                        mb <= {mb[51:0], 1'b0};
                        eb <= eb - 14'sd1;
                    end
                    if (shift_c) begin
                        mc <= {mc[51:0], 1'b0};
                        ec <= ec - 14'sd1;
                    end
                    if (!(shift_a || shift_b || shift_c)) begin
                        if (cur_op == FP_RSQRTE) begin
                            logic signed [13:0] re;
                            re           = 14'sd1022 - (eb >>> 1);
                            fin_res      <= {1'b0, re[10:0], rsq_frac, 40'd0};
                            fin_flags    <= 32'd0;
                            fin_fex      <= calc_fex(cur_fpscr, 32'd0);
                            fin_fr       <= 1'b0;
                            fin_fi       <= 1'b0;
                            fin_upd_frfi <= 1'b1;
                            fin_upd_fprf <= 1'b1;
                            fin_wr_fpr   <= 1'b1;
                            fin_wr_crf   <= 1'b0;
                            fin_is_cmp   <= 1'b0;
                            state        <= ST_FINISH;
                        end else if (cur_is_frsp) begin
                            sign_a     <= sb;
                            exp_a      <= eb;
                            acc_a      <= {2'b00, mb, 57'd0};
                            acc_sticky <= 1'b0;
                            state      <= ST_NORM;
                        end else if (cur_is_div) begin
                            div_start <= 1'b1;
                            state     <= ST_DIV_WAIT;
                        end else if (cur_is_mul || cur_is_fma) begin
                            state     <= ST_MUL_WAIT;
                        end else begin
                            align_terms(sa, sb ^ cur_is_sub);
                        end
                    end
                end

                ST_MUL_WAIT: begin
                    if (short_product || mul_wait == 2'd0) begin
                        logic ps;
                        logic signed [13:0] pe;
                        logic [109:0] pm;
                        ps = sa ^ sc;
                        pe = product_exp;
                        pm = product_mag;
                        // A nonzero product plus signed zero needs just
                        // one rounding, including negated fused forms.
                        if (cur_is_mul || (b_zero && !a_zero && !c_zero)) begin
                            sign_a     <= ps ^ cur_neg_all;
                            exp_a      <= pe;
                            acc_a      <= {2'b00, pm};
                            acc_sticky <= 1'b0;
                            // Both significands were normalized before
                            // multiplication. Only underflow needs more
                            // shifting before rounding.
                            if (cur_single && pe >= -14'sd126 && pe < 14'sd127) begin
                                fast        = 1'b1;
                                fast_sign   = ps ^ cur_neg_all;
                                fast_exp    = pe;
                                fast_mag    = {1'b0, pm[109:82]};
                                fast_sticky = |pm[81:0];
                            end else if (pe >= norm_emin) begin
                                rnd_is_zero     <= 1'b0;
                                rnd_tiny_before <= 1'b0;
                                rnd_g <= cur_single ? pm[85] : pm[56];
                                rnd_r <= cur_single ? pm[84] : pm[55];
                                rnd_s <= cur_single ? |pm[83:0] : |pm[54:0];
                                state <= ST_ROUND;
                            end else state <= ST_NORM;
                        end else begin
                            align_terms(ps ^ cur_neg_all, sb ^ cur_is_sub ^ cur_neg_all);
                        end
                    end
                end

                ST_DIV_WAIT: begin
                    if (div_done) begin
                        logic ds;
                        logic signed [13:0] de;
                        logic [109:0] dm;
                        ds = (cur_is_fres ? 1'b0 : sa) ^ sb;
                        de = (cur_is_fres ? 14'sd0 : ea) - eb;
                        if (div_quot[55]) begin
                            dm = {div_quot[55:0], 54'd0};
                        end else begin
                            dm = {div_quot[54:0], 55'd0};
                            de = de - 14'sd1;
                        end
                        sign_a     <= ds;
                        exp_a      <= de;
                        acc_a      <= {2'b00, dm};
                        acc_sticky <= div_rem_nz;
                        state      <= ST_NORM;
                    end
                end

                ST_SHIFT_R: begin
                    if (sh_rem == 14'd0) begin
                        state <= sh_ret;
                    end else if (sh_rem >= 14'd112) begin
                        acc_sticky <= acc_sticky | (|acc_a);
                        acc_a      <= 112'd0;
                        sh_rem     <= 14'd0;
                        state      <= sh_ret;
                    end else if (sh_rem >= 14'd16) begin
                        acc_sticky <= acc_sticky | (|acc_a[15:0]);
                        acc_a      <= {16'd0, acc_a[111:16]};
                        sh_rem     <= sh_rem - 14'd16;
                        if (sh_rem == 14'd16) state <= sh_ret;
                    end else if (sh_rem >= 14'd8) begin
                        acc_sticky <= acc_sticky | (|acc_a[7:0]);
                        acc_a      <= {8'd0, acc_a[111:8]};
                        sh_rem     <= sh_rem - 14'd8;
                        if (sh_rem == 14'd8) state <= sh_ret;
                    end else begin
                        acc_sticky <= acc_sticky | acc_a[0];
                        acc_a      <= {1'b0, acc_a[111:1]};
                        sh_rem     <= sh_rem - 14'd1;
                        if (sh_rem == 14'd1) state <= sh_ret;
                    end
                end

                ST_ADD: begin
                    // Single 113-bit carry chain. Since align_terms guarantees hi >= lo:
                    //   add (al_sub=0):             hi + lo
                    //   sub, acc_sticky=0 (exact):  hi + ~lo + 1 = hi - lo
                    //   sub, acc_sticky=1 (borrow): hi + ~lo + 0 = hi - lo - 1
                    // Carry-free anticipation of |add_sum[81:0] and exact zero difference
                    // keeps the 82/112-bit reductions off the 113-bit carry chain at 150 MHz.
                    logic [112:0] add_sum;
                    logic         low82_nz, sub_exact_zero;
                    add_sum = {1'b0, acc_b} +
                              {1'b0, al_sub ? ~acc_a : acc_a} +
                              {112'd0, (al_sub && !acc_sticky)};
                    low82_nz = al_sub ? (acc_b[81:0] != acc_a[81:0]) :
                                        ((acc_b[81:0] ^ acc_a[81:0]) != {acc_b[80:0] | acc_a[80:0], 1'b0});
                    sub_exact_zero = al_sub && !acc_sticky && (acc_b == acc_a);
                    acc_a <= add_sum[111:0];
                    if (sub_exact_zero)
                        sign_a <= (cur_fpscr[1:0] == 2'd3) ^ cur_neg_all; // RM gives -0; fnm* negates
                    else
                        sign_a <= sign_b;
                    // Most sums need no leading-zero scan. Move a
                    // carry past bit 109 into the exponent here and
                    // keep the exact guard, round and sticky bits.
                    exp_a <= exp_b;
                    state <= ST_NORM;
                    if ((|add_sum[110:109]) && exp_b >= norm_emin) begin
                        logic [110:0] normalized;
                        normalized = add_sum[110] ? add_sum[111:1] : add_sum[110:0];
                        if (add_sum[110]) begin
                            exp_a <= exp_b + 14'sd1;
                            acc_a <= {1'b0, normalized};
                        end
                        rnd_is_zero     <= 1'b0;
                        rnd_tiny_before <= 1'b0;
                        rnd_g <= cur_single ? normalized[85] : normalized[56];
                        rnd_r <= cur_single ? normalized[84] : normalized[55];
                        rnd_s <= acc_sticky || add_sum[0] ||
                                 (cur_single ? |normalized[83:0] : |normalized[54:0]);
                        state <= ST_ROUND;
                    end
                    // Select the leading digit, plus guard and sticky, from
                    // the exact 113-bit sum. Large cancellations, overflow
                    // and gradual underflow use the general normalizer.
                    if (cur_single && exp_b >= -14'sd123 && exp_b < 14'sd126 &&
                        (|add_sum[110:106])) begin
                        fast        = 1'b1;
                        fast_sign   = sign_b;
                        fast_exp    = exp_b;
                        fast_mag    = add_sum[110:82];
                        fast_sticky = acc_sticky || low82_nz;
                    end else if (cur_single && sub_exact_zero) begin
                        finish_normal((cur_fpscr[1:0] == 2'd3) ^ cur_neg_all, 11'd0, 24'd0, 1'b0);
                    end
                end

                ST_NORM: begin
                    if (acc_a == 112'd0 && !acc_sticky) begin
                        rnd_is_zero     <= 1'b1;
                        rnd_zero_sign   <= sign_a;
                        rnd_tiny_before <= 1'b0;
                        rnd_g <= 1'b0; rnd_r <= 1'b0; rnd_s <= 1'b0;
                        state <= ST_ROUND;
                    end else if (acc_a[111] || acc_a[110]) begin
                        acc_sticky <= acc_sticky | acc_a[0];
                        acc_a      <= {1'b0, acc_a[111:1]};
                        exp_a      <= exp_a + 14'sd1;
                    end else if (cur_single && exp_a >= -14'sd111 && exp_a < 14'sd127 &&
                                 (|acc_a[109:94])) begin
                        logic [27:0] bits;
                        logic sticky;
                        logic [1:0] groups;
                        // After cancellation only the next 23 digits,
                        // guard and sticky remain relevant for rounding.
                        if (|acc_a[109:106]) begin
                            bits = acc_a[109:82]; sticky = |acc_a[81:0]; groups = 2'd0;
                        end else if (|acc_a[105:102]) begin
                            bits = acc_a[105:78]; sticky = |acc_a[77:0]; groups = 2'd1;
                        end else if (|acc_a[101:98]) begin
                            bits = acc_a[101:74]; sticky = |acc_a[73:0]; groups = 2'd2;
                        end else begin
                            bits = acc_a[97:70]; sticky = |acc_a[69:0]; groups = 2'd3;
                        end
                        fast        = 1'b1;
                        fast_sign   = sign_a;
                        fast_exp    = exp_a - $signed({10'd0, groups, 2'd0});
                        fast_mag    = {1'b0, bits};
                        fast_sticky = sticky || acc_sticky;
                    end else if (acc_a[109:94] == 16'd0) begin
                        acc_a <= {acc_a[95:0], 16'd0};
                        exp_a <= exp_a - 14'sd16;
                    end else if (acc_a[109:106] == 4'd0) begin
                        acc_a <= {acc_a[107:0], 4'd0};
                        exp_a <= exp_a - 14'sd4;
                    end else if (!acc_a[109]) begin
                        acc_a <= {acc_a[110:0], 1'd0};
                        exp_a <= exp_a - 14'sd1;
                    end else begin
                        logic tiny;
                        tiny = (exp_a < norm_emin);
                        if (tiny && !cur_fpscr[FPSCR_UE]) begin
                            sh_rem <= norm_emin - exp_a;
                            sh_ret <= ST_DENORM_DONE;
                            state  <= ST_SHIFT_R;
                        end else begin
                            rnd_is_zero     <= 1'b0;
                            rnd_tiny_before <= tiny;
                            if (tiny)
                                exp_a <= exp_a + (cur_single ? 14'sd192 : 14'sd1536);
                            if (cur_single) begin
                                rnd_g <= acc_a[85];
                                rnd_r <= acc_a[84];
                                rnd_s <= (|acc_a[83:0]) || acc_sticky;
                            end else begin
                                rnd_g <= acc_a[56];
                                rnd_r <= acc_a[55];
                                rnd_s <= (|acc_a[54:0]) || acc_sticky;
                            end
                            state <= ST_ROUND;
                        end
                    end
                end

                ST_DENORM_DONE: begin
                    rnd_is_zero     <= 1'b0;
                    rnd_tiny_before <= 1'b1;
                    exp_a           <= norm_emin - 14'sd1;
                    if (cur_single) begin
                        rnd_g <= acc_a[85];
                        rnd_r <= acc_a[84];
                        rnd_s <= (|acc_a[83:0]) || acc_sticky;
                    end else begin
                        rnd_g <= acc_a[56];
                        rnd_r <= acc_a[55];
                        rnd_s <= (|acc_a[54:0]) || acc_sticky;
                    end
                    state <= ST_ROUND;
                end

                ST_ROUND: begin
                    fin_res      <= pack_res;
                    fin_flags    <= pack_flags;
                    fin_fex      <= calc_fex(cur_fpscr, pack_flags);
                    fin_fr       <= pack_fr;
                    fin_fi       <= pack_fi;
                    fin_upd_frfi <= 1'b1;
                    fin_upd_fprf <= 1'b1;
                    fin_wr_fpr   <= 1'b1;
                    fin_wr_crf   <= 1'b0;
                    fin_is_cmp   <= 1'b0;
                    acc_a <= {pack_sn_frac, 60'd0};
                    exp_a <= 14'sd1022 - 14'sd126;
                    state <= pack_need_sn ? ST_PACK_SN : ST_FINISH;
                end

                ST_PACK_SN: begin
                    if (acc_a[111:96] == 16'd0) begin
                        acc_a <= {acc_a[95:0], 16'd0};
                        exp_a <= exp_a - 14'sd16;
                    end else if (acc_a[111:108] == 4'd0) begin
                        acc_a <= {acc_a[107:0], 4'd0};
                        exp_a <= exp_a - 14'sd4;
                    end else if (!acc_a[111]) begin
                        acc_a <= {acc_a[110:0], 1'd0};
                        exp_a <= exp_a - 14'sd1;
                    end else begin
                        fin_res <= {sign_a, exp_a[10:0], acc_a[110:88], 29'd0};
                        state   <= ST_FINISH;
                    end
                end

                ST_CTIW_DONE: begin
                    logic [1:0]         rm;
                    logic               g, r, s, inexact, inc, ve_trap;
                    logic [31:0]        whole;
                    logic               overflow;
                    logic [31:0]        ef, ires;
                    rm = (cur_op == FP_CTIWZ) ? 2'd1 : cur_fpscr[1:0];
                    ef = 32'd0;
                    if (eb > 14'sd31) begin
                        ef[FPSCR_VXCVI] = 1'b1;
                        ires    = sb ? 32'h8000_0000 : 32'h7FFF_FFFF;
                        inc     = 1'b0;
                        inexact = 1'b0;
                    end else if (eb < -14'sd1) begin
                        inexact      = 1'b1;
                        ef[FPSCR_XX] = 1'b1;
                        inc          = (rm == 2'd2 && !sb) || (rm == 2'd3 && sb);
                        ires         = inc ? (sb ? 32'hFFFF_FFFF : 32'd1) : 32'd0;
                    end else begin
                        // The remaining shift is 0, 8, 16, 24 or 32.
                        // Preserve all low bits through the sticky reduction.
                        if (eb == -14'sd1)
                            {whole,g,r,s} = {32'd0, acc_a[109:108], |acc_a[107:0]};
                        else unique case (eb[4:3])
                            2'd0: {whole,g,r,s} = {24'd0, acc_a[109:100], |acc_a[99:0]};
                            2'd1: {whole,g,r,s} = {16'd0, acc_a[109:92],  |acc_a[91:0]};
                            2'd2: {whole,g,r,s} = { 8'd0, acc_a[109:84],  |acc_a[83:0]};
                            2'd3: {whole,g,r,s} = {       acc_a[109:76],  |acc_a[75:0]};
                        endcase
                        inexact = g | r | s;
                        unique case (rm)
                            2'd0: inc = g && (r || s || whole[0]);
                            2'd1: inc = 1'b0;
                            2'd2: inc = !sb && inexact;
                            2'd3: inc = sb && inexact;
                        endcase
                        // A negative integer may have magnitude 2^31.
                        // Invert the rounding carry for two's complement.
                        overflow = sb ? (whole[31] && (|whole[30:0] || inc)) :
                                        (whole[31] || (&whole[30:0] && inc));
                        if (overflow) begin
                            ef[FPSCR_VXCVI] = 1'b1;
                            ires    = sb ? 32'h8000_0000 : 32'h7FFF_FFFF;
                            inc     = 1'b0;
                            inexact = 1'b0;
                        end else begin
                            ires = (whole ^ {32{sb}}) + 32'(sb ^ inc);
                            if (inexact) ef[FPSCR_XX] = 1'b1;
                        end
                    end
                    ve_trap      = (|cur_fe) && ef[FPSCR_VXCVI] && cur_fpscr[FPSCR_VE];
                    fin_res      <= {32'd0, ires};
                    fin_flags    <= ef;
                    fin_fex      <= calc_fex(cur_fpscr, ef);
                    fin_fr       <= inc;
                    fin_fi       <= inexact;
                    fin_upd_frfi <= 1'b1;
                    fin_upd_fprf <= 1'b0;
                    fin_wr_fpr   <= !ve_trap;
                    fin_wr_crf   <= 1'b0;
                    fin_is_cmp   <= 1'b0;
                    state        <= ST_FINISH;
                end

                default: state <= ST_IDLE;
            endcase
            if (fast)
                finish_sum(fast_sign, fast_exp, fast_mag, fast_sticky);
        end
    end

endmodule
