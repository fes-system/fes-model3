// SPDX-License-Identifier: GPL-3.0-or-later
// PowerPC 603e Load/Store Unit driving a 64-bit big-endian data port.
// Handles:
//   - single byte/half/word loads & stores (algebraic, byte-reverse, update)
//   - hardware splitting of misaligned single integer accesses
//   - microsequenced lmw/stmw (alignment exception if ea[1:0] != 0)
//   - microsequenced lswi/lswx/stswi/stswx (byte-granular, big-endian)
//   - dcbz (4 x 64-bit zero beats at 32-byte aligned line)
//   - lwarx/stwcx. single-core reservation

module ppc603e_lsu
    import ppc603e_pkg::*;
    import ppc603e_fp_pkg::*;
    import ppc603e_mmu_pkg::*;
(
    input  logic        clk,
    input  logic        rst,

    // Start command from core (pulsed when idle)
    input  logic        start,
    input  logic        hold_fault,
    input  lsu_op_t     op,
    input  logic [31:0] inst,       // faulting instruction word for alignment DSISR
    input  logic [31:0] ea,
    input  logic [1:0]  mem_size,   // 0=byte, 1=half, 2=word
    input  logic        mem_sign,
    input  logic        mem_rev,
    input  logic        is_ext,     // eciwx / ecowx
    input  logic        ear_en,     // EAR[E] (Verilog bit 31)
    input  logic        dr_en,      // MSR[DR]
    input  logic        pr_mode,    // MSR[PR]
    input  logic        dce,        // HID0[DCE]
    input  logic        dlock,      // HID0[DLOCK]
    input  logic        ci_en,
    input  logic [31:0] ci_base,
    input  logic [31:0] ci_mask,
    input  logic [31:0] sdr1,
    input  logic [3:0][31:0]  dbat_u,
    input  logic [3:0][31:0]  dbat_l,
    output logic [3:0]  sr_addr,
    input  logic [31:0] cur_sr,
    input  logic [15:0] sr_direct,

    // DTLB interface (external ppc603e_tlb instance)
    output logic [4:0]  dtlb_raddr,
    input  logic [63:0] dtlb_w0,
    input  logic [63:0] dtlb_w1,
    input  logic        dtlb_v0_q,
    input  logic        dtlb_v1_q,
    input  logic        dtlb_lru_q,
    output logic        dtlb_hit_upd,
    output logic        dtlb_hit_way,
    input  logic [4:0]  rd_start,   // rD/rS index
    input  logic [4:0]  ra_idx,     // rA index (for lmw skip rule)
    input  logic [4:0]  nb_field,   // lswi/stswi NB field
    input  logic [6:0]  xer_cnt,    // lswx/stswx byte count
    input  logic [31:0] store_val,  // single-word store data
    input  logic [63:0] fp_store_val, // FP store data (from FPR)

    // GPR read port for stmw/stsw* (registered read from core; drive next index)
    output logic [4:0]  rf_raddr,
    input  logic [31:0] rf_rdata,

    // GPR write port for load/lmw/lsw*
    output logic        rf_we,
    output logic [4:0]  rf_waddr,
    output logic [31:0] rf_wdata,

    // FPR write port for lfs/lfd
    output logic        fp_rf_we,
    output logic [4:0]  fp_rf_waddr,
    output logic [63:0] fp_rf_wdata,

    // Completion status
    output logic        busy,
    output logic        done,
    output logic        last_ack,
    output logic        align_exc,
    output logic        dsi_exc,
    output logic        dtlb_miss_exc,
    output logic        dtlb_miss_store,
    output logic [31:0] tlb_miss_ea,
    output logic        tlb_key,
    output logic        tlb_way,
    output logic [31:0] align_dar,
    output logic [31:0] align_dsisr,
    output logic        stwcx_ok,   // CR0.EQ for stwcx.
    output logic [3:0]  d_wimg,     // WIMG attributes for current access (Phase 4)

    // icbi interface to I-cache
    output logic        icbi_req,
    output logic [6:0]  icbi_vidx,
    output logic [19:0] icbi_ptag,
    input  logic        icbi_ack,

    // 64-bit big-endian data bus (to D-cache)
    output logic        d_req,
    output logic        d_we,
    output logic [2:0]  d_cmo,      // 0=normal, 1=dcbf, 2=dcbst, 3=dcbi, 4=dcbz
    output logic [31:3] d_vaddr,
    output logic [31:3] d_addr,
    output logic [7:0]  d_be,
    output logic [63:0] d_wdata,
    input  logic        d_ack,
    input  logic [63:0] d_rdata
);

    typedef enum logic [2:0] {
        ST_IDLE, ST_REQ, ST_STR_RD, ST_STR_WR, ST_DCBZ, ST_MULT, ST_XLATE, ST_CMO
    } state_t;

    state_t      state;
    state_t      xlate_ret;
    lsu_op_t     cur_op;
    always_comb begin
        unique case (cur_op)
            LSU_LMW, LSU_STMW:                       xlate_ret = ST_MULT;
            LSU_LSWI, LSU_LSWX:                      xlate_ret = ST_STR_RD;
            LSU_STSWI, LSU_STSWX:                    xlate_ret = ST_STR_WR;
            LSU_DCBZ:                                xlate_ret = ST_DCBZ;
            LSU_DCBF, LSU_DCBST, LSU_DCBI, LSU_ICBI: xlate_ret = ST_CMO;
            default:                                 xlate_ret = ST_REQ;
        endcase
    end
    logic [31:0] cur_ea;
    logic [31:0] cur_pa;
    logic [3:0]  d_wimg_r;
    logic        rexlating;
    logic [1:0]  cur_size;
    logic        cur_sign;
    logic        cur_rev;
    logic [4:0]  cur_reg;
    logic [4:0]  cur_ra;
    logic [6:0]  byte_idx;
    logic [6:0]  byte_total;
    logic [31:0] accum;
    logic [63:0] fp_accum;
    logic [31:0] cur_wdata;
    logic [63:0] cur_fp_wdata;
    logic [1:0]  dcbz_beat;
    logic [2:0]  byte_off;     // remaining bytes in single misaligned access
    logic        split_second; // second beat of split single access

    // Reservation for lwarx/stwcx.
    logic        res_valid;
    logic [31:2] res_addr;

    // Helpers for big-endian byte placement on 64-bit bus.
    function automatic logic [7:0] get_byte_be(input logic [63:0] w, input logic [2:0] off);
        get_byte_be = w[63 - 8*int'(off) -: 8];
    endfunction

    function automatic logic [31:0] bswap16(input logic [15:0] v);
        bswap16 = {16'd0, v[7:0], v[15:8]};
    endfunction

    function automatic logic [31:0] bswap32(input logic [31:0] v);
        bswap32 = {v[7:0], v[15:8], v[23:16], v[31:24]};
    endfunction

    // Combinational request builder.
    logic [31:0] single_wdata_raw;
    logic [31:0] nbytes_single;
    assign nbytes_single = (cur_size == 2'd0) ? 32'd1 :
                           (cur_size == 2'd1) ? 32'd2 :
                           (cur_size == 2'd2) ? 32'd4 : 32'd8;

    always_comb begin
        single_wdata_raw = cur_wdata;
        if (cur_op == LSU_FSTORE && cur_size == 2'd2)
            single_wdata_raw = fp_double_to_single_store(cur_fp_wdata);
        else if (cur_op == LSU_STFIWX)
            single_wdata_raw = cur_fp_wdata[31:0];
        else if (cur_rev) begin
            if (cur_size == 2'd1)      single_wdata_raw = bswap16(cur_wdata[15:0]);
            else if (cur_size == 2'd2) single_wdata_raw = bswap32(cur_wdata);
        end
    end


    // DBAT match for cur_ea (rexlating) and start-cycle ea (initial lookup)
    logic        dbat_hit;
    logic [31:0] dbat_pa;
    logic [3:0]  dbat_wimg;
    logic [1:0]  dbat_pp;
    ppc603e_bat_match u_dbat (
        .ea    (cur_ea),
        .pr    (pr_mode),
        .bat_u (dbat_u),
        .bat_l (dbat_l),
        .hit   (dbat_hit),
        .pa    (dbat_pa),
        .wimg  (dbat_wimg),
        .pp    (dbat_pp)
    );

    wire start_is_store = (op == LSU_STORE) || (op == LSU_STMW) ||
                          (op == LSU_STSWI) || (op == LSU_STSWX) ||
                          (op == LSU_DCBZ)  || (op == LSU_STWCX) ||
                          (op == LSU_FSTORE)|| (op == LSU_STFIWX)||
                          (op == LSU_DCBI);
    wire start_is_simple = (op == LSU_LOAD) || (op == LSU_STORE) ||
                           (op == LSU_FLOAD) || (op == LSU_FSTORE) ||
                           (op == LSU_STFIWX);

    logic              start_dbat_hit;
    logic [3:0]        start_m, start_ent_ok, start_ent_probe;
    logic [3:0][31:0]  start_ent_pa;
    always_comb begin
        for (int i = 0; i < 4; i++) begin
            logic [14:0] bepi, brpn;
            logic [10:0] bl;
            logic        v_ok, e_ok, e_ci;
            bepi = dbat_u[i][31:17];
            bl   = dbat_u[i][12:2];
            brpn = dbat_l[i][31:17];
            v_ok = (dbat_u[i][1] && !pr_mode) || (dbat_u[i][0] && pr_mode);
            e_ok = (dbat_l[i][1:0] == 2'b10) || (dbat_l[i][0] && !start_is_store);
            start_m[i]         = v_ok && (ea[31:28] == bepi[14:11]) &&
                                 (((ea[27:17] ^ bepi[10:0]) & ~bl) == 11'd0);
            start_ent_pa[i]    = {brpn[14:11], brpn[10:0] | (ea[27:17] & bl), ea[16:0]};
            e_ci               = ci_en && ((start_ent_pa[i] & ci_mask) == (ci_base & ci_mask));
            start_ent_ok[i]    = e_ok;
            start_ent_probe[i] = e_ok && !dbat_l[i][5] && !e_ci;
        end
    end
    assign start_dbat_hit  = |start_m;
    logic [31:17] bat_pa_q;
    logic [3:0]   bat_wimg_q;
    // Lower entries win even for overlapping BATs. Resolve two pairs
    // in parallel so the final address need only select between them.
    // On a miss the speculative data come from entry 3 as before. Both
    // permission and probe eligibility must then be false.
    wire first_pair = |start_m[1:0];
    wire [20:0] bat_01 = start_m[0] ?
        {start_ent_pa[0][31:17], dbat_l[0][6:3], start_ent_ok[0], start_ent_probe[0]} :
        {start_ent_pa[1][31:17], dbat_l[1][6:3], start_ent_ok[1], start_ent_probe[1]};
    wire [20:0] bat_23 = start_m[2] ?
        {start_ent_pa[2][31:17], dbat_l[2][6:3], start_ent_ok[2], start_ent_probe[2]} :
        {start_ent_pa[3][31:17], dbat_l[3][6:3], start_m[3] && start_ent_ok[3],
                                               start_m[3] && start_ent_probe[3]};
    wire [20:0] bat_pick = first_pair ? bat_01 : bat_23;
    always_ff @(posedge clk) begin
        bat_pa_q   <= bat_pick[20:6];
        bat_wimg_q <= bat_pick[5:2];
    end
    wire start_bat_ok = bat_pick[1];
    wire start_bat_probe_hit = bat_pick[0];
    wire start_single_beat = (mem_size == 2'd0) ||
                             (mem_size == 2'd1 && ea[2:0] != 3'd7) ||
                             (mem_size == 2'd2 && (!ea[2] || ea[1:0] == 2'b00)) ||
                             (ea[2:0] == 3'd0);
    wire start_ext_fault = is_ext && (!ear_en || ea[1:0] != 2'b00);
    wire start_bat_lookup = dr_en && dce && start_is_simple && !start_ext_fault &&
                            start_single_beat && start_bat_probe_hit;
    logic start_dbat_hit_q, start_bat_ok_q, bat_lookup_q;

    logic        cur_sr_t, cur_key;
    logic [23:0] cur_vsid;
    assign sr_addr  = cur_ea[31:28];
    assign cur_sr_t = cur_sr[31];
    assign cur_key  = pr_mode ? cur_sr[29] : cur_sr[30];
    assign cur_vsid = cur_sr[23:0];

    logic cur_is_store, cur_is_fp_mem, cur_is_larx_sc;
    assign cur_is_store   = (cur_op == LSU_STORE) || (cur_op == LSU_STMW) ||
                            (cur_op == LSU_STSWI) || (cur_op == LSU_STSWX) ||
                            (cur_op == LSU_DCBZ)  || (cur_op == LSU_STWCX) ||
                            (cur_op == LSU_FSTORE)|| (cur_op == LSU_STFIWX)||
                            (cur_op == LSU_DCBI);
    assign cur_is_fp_mem  = (cur_op == LSU_FLOAD) || (cur_op == LSU_FSTORE) || (cur_op == LSU_STFIWX);
    assign cur_is_larx_sc = (cur_op == LSU_LWARX) || (cur_op == LSU_STWCX);

    // Read the first DTLB set on issue, in parallel with the VIPT
    // probe. A translation within a transfer always advances one
    // 4 KiB page, including a wrap from set 31 to 0. Preselect that
    // set only on beats which cannot accept a new scalar instruction.
    wire [3:0] first_fit = 4'd8 - {1'b0, cur_ea[2:0]};
    logic       single_fit_q;
    logic [2:0] ld_rot_q;
    logic [7:0] accum_be_q;
    wire continuing = state == ST_MULT || state == ST_STR_RD || state == ST_STR_WR ||
                      (state == ST_REQ && !single_fit_q);
    assign dtlb_raddr = continuing ? cur_ea[16:12] + 5'd1 : ea[16:12];

    // BAT mappings and segment exceptions take precedence over a
    // matching TLB entry and must not update its replacement state.
    logic mixed_segments;
    always_comb begin
        logic [31:0] access_len, last_ea;
        if (cur_op == LSU_LMW || cur_op == LSU_STMW)
            access_len = {24'd0, (6'd32 - {1'b0, cur_reg}), 2'b00};
        else if (cur_op == LSU_LSWI || cur_op == LSU_STSWI || cur_op == LSU_LSWX || cur_op == LSU_STSWX)
            access_len = {25'd0, byte_total};
        else if (cur_op == LSU_DCBZ || cur_op == LSU_DCBF || cur_op == LSU_DCBST ||
                 cur_op == LSU_DCBI || cur_op == LSU_ICBI)
            access_len = 32'd1;
        else
            access_len = nbytes_single;
        last_ea = cur_ea + ((access_len == 32'd0) ? 32'd0 : (access_len - 32'd1));
        mixed_segments = !rexlating && (cur_ea[31:28] != last_ea[31:28]) &&
                         (cur_sr_t != sr_direct[last_ea[31:28]]);
    end

    // DTLB compare signals (valid during ST_XLATE)
    logic        dtlb_m0, dtlb_m1, dtlb_hit;
    logic [63:0] dtlb_ent;
    logic [19:0] dtlb_rpn;
    logic        dtlb_c;
    logic [3:0]  dtlb_wimg;
    logic [1:0]  dtlb_pp;
    assign dtlb_m0   = tlb_entry_match(dtlb_v0_q, dtlb_w0, cur_vsid, cur_ea[27:22], cur_ea[21:17]);
    assign dtlb_m1   = tlb_entry_match(dtlb_v1_q, dtlb_w1, cur_vsid, cur_ea[27:22], cur_ea[21:17]);
    assign dtlb_hit  = dtlb_m0 || dtlb_m1;
    assign dtlb_ent  = dtlb_m0 ? dtlb_w0 : dtlb_w1;
    assign dtlb_rpn  = dtlb_ent[26:7];
    assign dtlb_c    = dtlb_ent[6];
    assign dtlb_wimg = dtlb_ent[5:2];
    assign dtlb_pp   = dtlb_ent[1:0];

    assign dtlb_hit_way = dtlb_m1;
    assign dtlb_hit_upd = (state == ST_XLATE) && dr_en && !(rexlating ? dbat_hit : start_dbat_hit_q) &&
                          !mixed_segments && !cur_sr_t && dtlb_hit &&
                          !(cur_is_store ? !pte_can_write(cur_key, dtlb_pp) : !pte_can_read(cur_key, dtlb_pp)) &&
                          !(cur_is_store && !dtlb_c);

    // Separate 64-bit byte-rotators for ST_REQ store and load alignment so
    // d_rdata never shares mux/barrel logic with store data.
    logic        st_req_we;
    logic [3:0]  sent_bytes;
    logic [2:0]  st_rot_amt;
    logic [63:0] st_packed, st_rot_out, ld_rot_out;
    logic [7:0]  st_mask;
    logic [63:0] ld_word;
    logic [66:0] fp_load_q;
    logic [31:0] ld_int_raw, ld_int_fmt;

    assign st_req_we  = (cur_op == LSU_STORE) || (cur_op == LSU_STWCX) ||
                        (cur_op == LSU_FSTORE) || (cur_op == LSU_STFIWX);
    assign sent_bytes = nbytes_single[3:0] - {1'b0, byte_off};

    always_comb begin
        unique case (cur_size)
            2'd0: begin st_packed = {single_wdata_raw[7:0],  56'd0}; st_mask = 8'h80; end
            2'd1: begin st_packed = {single_wdata_raw[15:0], 48'd0}; st_mask = 8'hC0; end
            2'd2: begin st_packed = {single_wdata_raw,       32'd0}; st_mask = 8'hF0; end
            default: begin st_packed = cur_fp_wdata;                 st_mask = 8'hFF; end
        endcase
    end

    assign st_rot_amt = split_second ? 3'(4'd8 - sent_bytes) : cur_ea[2:0];
    wire [127:0] st_repeated_word = {st_packed, st_packed};
    assign st_rot_out = st_repeated_word[{1'b0, st_rot_amt, 3'b000} +: 64];

    wire [127:0] ld_repeated_word = {d_rdata, d_rdata};
    assign ld_rot_out = ld_repeated_word[{1'b0, ld_rot_q, 3'b000} +: 64];

    always_comb begin
        for (int i = 0; i < 8; i++)
            ld_word[63 - 8*i -: 8] = accum_be_q[7 - i] ? fp_accum[63 - 8*i -: 8] : ld_rot_out[63 - 8*i -: 8];
    end
    // Break the D-cache to writeback path at the last normalization
    // shift. Only a loaded subnormal can require a nonzero shift. Keep
    // it with the result for forwarding after the next operation starts.
    wire [66:0] fp_load = cur_size == 2'd3 ? {3'd0, ld_word} :
                          {fp_single_load_fields(ld_word[63:32]), 29'd0};
    assign fp_rf_wdata = {fp_load_q[63:52], fp_load_q[51:29] << fp_load_q[66:64],
                          fp_load_q[28:0]};

    assign ld_int_raw   = (cur_size == 2'd0) ? {24'd0, ld_word[63:56]} :
                          (cur_size == 2'd1) ? {16'd0, ld_word[63:48]} :
                                               ld_word[63:32];
    assign ld_int_fmt   = format_load(ld_int_raw, cur_size, cur_sign, cur_rev);

    logic dcbz_ci, dcbz_bad;
    assign dcbz_ci  = ci_en && ((cur_pa & ci_mask) == (ci_base & ci_mask));
    assign dcbz_bad = !dce || dlock || d_wimg_r[3] || d_wimg_r[2] || dcbz_ci;

    // Only permitted cacheable BAT translations can use a prior
    // virtual probe. All other accesses wait for a translated ST_REQ.
    // A probe never covers a split or reservation operation.
    wire bat_ok = (dbat_pp == 2'b10) || (dbat_pp[0] && !cur_is_store);
    assign d_wimg = bat_lookup_q ? bat_wimg_q : d_wimg_r;

    // Compute bus signals from current state.
    always_comb begin
        d_req     = 1'b0;
        d_we      = 1'b0;
        d_cmo     = 3'd0;
        d_vaddr   = cur_ea[31:3];
        // A BAT probe is registered only on entry to ST_XLATE and
        // clears on the next clock. Its address can feed the tag lookup
        // directly. Only the line operations below change the beat.
        d_addr    = {bat_lookup_q ? bat_pa_q : cur_pa[31:17], cur_pa[16:3]};
        d_be      = 8'd0;
        d_wdata   = 64'd0;
        icbi_req  = 1'b0;
        icbi_vidx = cur_ea[11:5];
        icbi_ptag = cur_pa[31:12];
        if (state == ST_IDLE && start)
            rf_raddr = rd_start;
        else if (state == ST_MULT && d_ack)
            rf_raddr = cur_reg + 5'd1;
        else if (state == ST_STR_WR && d_ack && byte_idx[1:0] == 2'b11)
            rf_raddr = cur_reg + 5'd1;
        else
            rf_raddr = cur_reg;

        unique case (state)
            ST_REQ, ST_XLATE: begin
                d_req   = (state == ST_REQ) || bat_lookup_q;
                d_we    = st_req_we;
                d_wdata = st_rot_out;
                d_be    = split_second ? (8'hFF << 3'(4'd8 - {1'b0, byte_off})) : (st_mask >> cur_ea[2:0]);
            end

            ST_MULT: begin
                d_req  = 1'b1;
                d_we   = (cur_op == LSU_STMW);
                if (cur_ea[2]) begin
                    d_be    = 8'h0F;
                    d_wdata = {32'd0, rf_rdata};
                end else begin
                    d_be    = 8'hF0;
                    d_wdata = {rf_rdata, 32'd0};
                end
            end

            ST_STR_RD: begin
                d_req  = 1'b1;
                d_we   = 1'b0;
                d_be   = 8'h01 << (3'd7 - cur_ea[2:0]);
            end

            ST_STR_WR: begin
                d_req   = 1'b1;
                d_we    = 1'b1;
                d_be    = 8'h01 << (3'd7 - cur_ea[2:0]);
                d_wdata = {8{rf_rdata[8*(3 - int'(byte_idx[1:0])) +: 8]}};
            end

            ST_DCBZ: begin
                if (!dcbz_bad) begin
                    d_req   = 1'b1;
                    d_we    = 1'b1;
                    d_cmo   = 3'd4;
                    d_addr[4:3] = 2'b00;
                    d_be    = 8'hFF;
                    d_wdata = 64'd0;
                end
            end

            ST_CMO: begin
                if (cur_op == LSU_ICBI) begin
                    icbi_req  = 1'b1;
                    icbi_vidx = cur_ea[11:5];
                    icbi_ptag = cur_pa[31:12];
                end else begin
                    d_req   = 1'b1;
                    d_cmo   = (cur_op == LSU_DCBF)  ? 3'd1 :
                              (cur_op == LSU_DCBST) ? 3'd2 : 3'd3;
                    d_addr[4:3] = 2'b00;
                end
            end

            default: ;
        endcase
    end

    // Helper: assemble bytes from first+second beat into final loaded word.
    function automatic logic [31:0] format_load(
        input logic [31:0] raw,
        input logic [1:0]  sz,
        input logic        sgn,
        input logic        rev
    );
        logic [31:0] v;
        v = raw;
        if (sz == 2'd0) begin
            format_load = {24'd0, v[7:0]};
        end else if (sz == 2'd1) begin
            if (rev)
                format_load = {16'd0, v[7:0], v[15:8]};
            else if (sgn)
                format_load = {{16{v[15]}}, v[15:0]};
            else
                format_load = {16'd0, v[15:0]};
        end else begin
            if (rev)
                format_load = bswap32(v);
            else
                format_load = v;
        end
    endfunction

    assign busy = (state != ST_IDLE);

    // On the last beat of a regular load/store only the registered
    // writeback remains. Permission checks are already complete.
    assign last_ack = ((state == ST_REQ) || bat_lookup_q) && d_ack && single_fit_q;

    task automatic finish_word();
        if (cur_op == LSU_FLOAD) begin
            fp_rf_we    <= 1'b1;
            fp_rf_waddr <= cur_reg;
            fp_load_q   <= fp_load;
        end else if (cur_op == LSU_LOAD || cur_op == LSU_LWARX) begin
            rf_we    <= 1'b1;
            rf_waddr <= cur_reg;
            rf_wdata <= ld_int_fmt;
        end else begin
            stwcx_ok <= (cur_op == LSU_STWCX);
        end
        done  <= 1'b1;
        state <= ST_IDLE;
    endtask

    always_ff @(posedge clk) begin
        if (rst) begin
            state        <= ST_IDLE;
            cur_op       <= LSU_LOAD;
            cur_ea       <= 32'd0;
            cur_pa           <= 32'd0;
            d_wimg_r         <= 4'b0011;
            start_dbat_hit_q <= 1'b0;
            start_bat_ok_q   <= 1'b0;
            bat_lookup_q     <= 1'b0;
            rexlating        <= 1'b0;
            cur_size     <= 2'd0;
            cur_sign     <= 1'b0;
            cur_rev      <= 1'b0;
            cur_reg      <= 5'd0;
            cur_ra       <= 5'd0;
            byte_idx     <= 7'd0;
            byte_total   <= 7'd0;
            accum        <= 32'd0;
            fp_accum     <= 64'd0;
            cur_wdata    <= 32'd0;
            cur_fp_wdata <= 64'd0;
            dcbz_beat    <= 2'd0;
            byte_off     <= 3'd0;
            split_second <= 1'b0;
            single_fit_q <= 1'b1;
            ld_rot_q     <= 3'd0;
            accum_be_q   <= 8'h00;
            res_valid    <= 1'b0;
            res_addr     <= 30'd0;
            rf_we        <= 1'b0;
            rf_waddr     <= 5'd0;
            fp_rf_we     <= 1'b0;
            fp_rf_waddr  <= 5'd0;
            done            <= 1'b0;
            align_exc       <= 1'b0;
            dsi_exc         <= 1'b0;
            dtlb_miss_exc   <= 1'b0;
            dtlb_miss_store <= 1'b0;
            tlb_miss_ea     <= 32'd0;
            tlb_key         <= 1'b0;
            tlb_way         <= 1'b0;
            align_dar       <= 32'd0;
            align_dsisr     <= 32'd0;
            stwcx_ok        <= 1'b0;
        end else begin
            rf_we           <= 1'b0;
            fp_rf_we        <= 1'b0;
            // A fault can arrive before an older non-trapping FP
            // operation has finished. Hold it until exception entry.
            if (!(hold_fault && (align_exc || dsi_exc || dtlb_miss_exc))) begin
                done            <= 1'b0;
                align_exc       <= 1'b0;
                dsi_exc         <= 1'b0;
                dtlb_miss_exc   <= 1'b0;
                dtlb_miss_store <= 1'b0;
            end
            stwcx_ok        <= 1'b0;

            if (start) begin
                // A second scalar operation can start on the final
                // acknowledgement. Keep the writeback of the first,
                // but no completion pulse for the new instruction.
                if (state != ST_IDLE) begin
                    finish_word();
                    done <= 1'b0;
                end
                cur_op           <= op;
                cur_ea           <= ea;
                cur_pa           <= ea;
                d_wimg_r         <= 4'b0011;
                start_dbat_hit_q <= start_dbat_hit;
                start_bat_ok_q   <= start_bat_ok;
                bat_lookup_q     <= start_bat_lookup;
                rexlating        <= 1'b0;
                cur_size     <= mem_size;
                cur_sign     <= mem_sign;
                cur_rev      <= mem_rev;
                cur_reg      <= rd_start;
                cur_ra       <= ra_idx;
                cur_wdata    <= store_val;
                cur_fp_wdata <= fp_store_val;
                accum        <= 32'd0;
                fp_accum     <= 64'd0;
                byte_idx     <= 7'd0;
                split_second <= 1'b0;
                single_fit_q <= start_single_beat;
                ld_rot_q     <= 3'(4'd8 - {1'b0, ea[2:0]});
                accum_be_q   <= 8'h00;
                byte_off     <= 3'd0;
                dcbz_beat    <= 2'd0;

                unique case (op)
                    LSU_LOAD, LSU_STORE, LSU_FLOAD, LSU_FSTORE, LSU_STFIWX: begin
                        if (is_ext && !ear_en) begin
                            dsi_exc     <= 1'b1;
                            align_dar   <= ea;
                            align_dsisr <= DSISR_EAR_DIS | ((op == LSU_STORE) ? DSISR_STORE : 32'd0);
                            done        <= 1'b1;
                        end else if (is_ext && ea[1:0] != 2'b00) begin
                            align_exc   <= 1'b1;
                            align_dar   <= ea;
                            align_dsisr <= align_dsisr_from_inst(inst);
                            done        <= 1'b1;
                        end else if (dr_en) begin
                            state     <= ST_XLATE;
                        end else begin
                            state <= ST_REQ;
                        end
                    end
                    LSU_LWARX: begin
                        if (ea[1:0] != 2'b00) begin
                            align_exc   <= 1'b1;
                            align_dar   <= ea + 32'd4;
                            align_dsisr <= align_dsisr_from_inst(inst);
                            done        <= 1'b1;
                        end else if (dr_en) begin
                            state     <= ST_XLATE;
                        end else begin
                            res_valid <= 1'b1;
                            res_addr  <= ea[31:2];
                            state     <= ST_REQ;
                        end
                    end
                    LSU_STWCX: begin
                        if (ea[1:0] != 2'b00) begin
                            align_exc   <= 1'b1;
                            align_dar   <= ea + 32'd4;
                            align_dsisr <= align_dsisr_from_inst(inst);
                            res_valid   <= 1'b0;
                            done        <= 1'b1;
                        end else begin
                            // Check 30-bit reservation against cur_pa/translated PA in ST_XLATE
                            // so the 32-bit EA carry + 30-bit compare stays off GPR -> ST_REQ.
                            state <= ST_XLATE;
                        end
                    end
                    LSU_LMW, LSU_STMW: begin
                        if (ea[1:0] != 2'b00) begin
                            align_exc   <= 1'b1;
                            align_dar   <= ea + 32'd4;
                            align_dsisr <= align_dsisr_from_inst(inst);
                            done        <= 1'b1;
                        end else if (dr_en) begin
                            state     <= ST_XLATE;
                        end else begin
                            state <= ST_MULT;
                        end
                    end
                    LSU_LSWI, LSU_STSWI: begin
                        byte_total <= (nb_field == 5'd0) ? 7'd32 : {2'd0, nb_field};
                        if (dr_en) begin
                            state     <= ST_XLATE;
                        end else begin
                            state <= (op == LSU_LSWI) ? ST_STR_RD : ST_STR_WR;
                        end
                    end
                    LSU_LSWX, LSU_STSWX: begin
                        if (xer_cnt == 7'd0) begin
                            done <= 1'b1;
                        end else begin
                            byte_total <= xer_cnt;
                            if (dr_en) begin
                                state     <= ST_XLATE;
                            end else begin
                                state <= (op == LSU_LSWX) ? ST_STR_RD : ST_STR_WR;
                            end
                        end
                    end
                    LSU_DCBZ: begin
                        if (dr_en) begin
                            state     <= ST_XLATE;
                        end else begin
                            state <= ST_DCBZ;
                        end
                    end
                    LSU_DCBF, LSU_DCBST, LSU_DCBI, LSU_ICBI: begin
                        if (dr_en) begin
                            state     <= ST_XLATE;
                        end else begin
                            state <= ST_CMO;
                        end
                    end
                    default: done <= 1'b1;
                endcase
            end else begin
                bat_lookup_q <= 1'b0;
                unique case (state)
                ST_IDLE: begin end

                ST_XLATE: begin
                    logic        xlate_bat_hit, xlate_bat_ok;
                    logic [31:0] xlate_bat_pa;
                    logic [3:0]  xlate_bat_wimg;
                    xlate_bat_hit  = rexlating ? dbat_hit  : start_dbat_hit_q;
                    xlate_bat_ok   = rexlating ? bat_ok    : start_bat_ok_q;
                    xlate_bat_pa   = rexlating ? dbat_pa   : {bat_pa_q, cur_ea[16:0]};
                    xlate_bat_wimg = rexlating ? dbat_wimg : bat_wimg_q;
                    if (!dr_en) begin
                        res_valid <= 1'b0;
                        if (res_valid && res_addr == cur_pa[31:2]) begin
                            state <= ST_REQ;
                        end else begin
                            stwcx_ok <= 1'b0;
                            done     <= 1'b1;
                            state    <= ST_IDLE;
                        end
                    end else if (xlate_bat_hit) begin
                        if (!xlate_bat_ok) begin
                            dsi_exc     <= 1'b1;
                            align_dar   <= cur_ea;
                            align_dsisr <= DSISR_PROT | (cur_is_store ? DSISR_STORE : 32'd0);
                            done        <= 1'b1;
                            state       <= ST_IDLE;
                        end else begin
                            cur_pa   <= xlate_bat_pa;
                            d_wimg_r <= xlate_bat_wimg;
                            if (bat_lookup_q && d_ack) begin
                                finish_word();
                            end else if (cur_op == LSU_LWARX && !rexlating) begin
                                res_valid <= 1'b1;
                                res_addr  <= xlate_bat_pa[31:2];
                                state     <= xlate_ret;
                            end else if (cur_op == LSU_STWCX && !rexlating) begin
                                res_valid <= 1'b0;
                                if (res_valid && res_addr == xlate_bat_pa[31:2]) begin
                                    state <= xlate_ret;
                                end else begin
                                    stwcx_ok <= 1'b0;
                                    done     <= 1'b1;
                                    state    <= ST_IDLE;
                                end
                            end else begin
                                state <= xlate_ret;
                            end
                        end
                    end else if (mixed_segments) begin
                        // Segment boundary crossing with T-bit change (MPC603EUM p180).
                        align_exc   <= 1'b1;
                        align_dar   <= cur_ea;
                        align_dsisr <= align_dsisr_from_inst(inst);
                        done        <= 1'b1;
                        state       <= ST_IDLE;
                    end else if (cur_sr_t) begin
                        if (cur_is_fp_mem) begin
                            // FP load/store to direct-store segment raises alignment (MPC603EUM p180).
                            align_exc   <= 1'b1;
                            align_dar   <= cur_ea;
                            align_dsisr <= align_dsisr_from_inst(inst);
                        end else begin
                            dsi_exc     <= 1'b1;
                            align_dar   <= cur_ea;
                            align_dsisr <= DSISR_DSTORE |
                                           (cur_is_larx_sc ? DSISR_LARX_DS : 32'd0) |
                                           (cur_is_store   ? DSISR_STORE   : 32'd0);
                        end
                        done  <= 1'b1;
                        state <= ST_IDLE;
                    end else if (!dtlb_hit || (cur_is_store && !dtlb_c && pte_can_write(cur_key, dtlb_pp))) begin
                        dtlb_miss_exc   <= 1'b1;
                        dtlb_miss_store <= cur_is_store;
                        tlb_miss_ea     <= cur_ea;
                        tlb_key         <= cur_key;
                        tlb_way         <= dtlb_lru_q;
                        done            <= 1'b1;
                        state           <= ST_IDLE;
                    end else if (cur_is_store ? !pte_can_write(cur_key, dtlb_pp) : !pte_can_read(cur_key, dtlb_pp)) begin
                        dsi_exc     <= 1'b1;
                        align_dar   <= cur_ea;
                        align_dsisr <= DSISR_PROT | (cur_is_store ? DSISR_STORE : 32'd0);
                        done        <= 1'b1;
                        state       <= ST_IDLE;
                    end else begin
                        cur_pa   <= {dtlb_rpn, cur_ea[11:0]};
                        d_wimg_r <= dtlb_wimg;
                        if (cur_op == LSU_LWARX && !rexlating) begin
                            res_valid <= 1'b1;
                            res_addr  <= {dtlb_rpn, cur_ea[11:2]};
                            state     <= xlate_ret;
                        end else if (cur_op == LSU_STWCX && !rexlating) begin
                            res_valid <= 1'b0;
                            if (res_valid && res_addr == {dtlb_rpn, cur_ea[11:2]}) begin
                                state <= xlate_ret;
                            end else begin
                                stwcx_ok <= 1'b0;
                                done     <= 1'b1;
                                state    <= ST_IDLE;
                            end
                        end else begin
                            state <= xlate_ret;
                        end
                    end
                end

                ST_REQ: begin
                    if (d_ack) begin
                        if (!split_second) begin
                            if (single_fit_q) begin
                                // Fits in one 64-bit beat.
                                finish_word();
                            end else begin
                                // Crosses 8-byte boundary: save left-aligned first beat.
                                logic [31:0] next_ea;
                                next_ea      = {cur_ea[31:3] + 29'd1, 3'b000};
                                fp_accum     <= ld_rot_out;
                                byte_off     <= 3'(int'(nbytes_single) - int'(first_fit));
                                cur_ea       <= next_ea;
                                split_second <= 1'b1;
                                single_fit_q <= 1'b1;
                                accum_be_q   <= 8'hFF << cur_ea[2:0];
                                if (dr_en && (next_ea[31:12] != cur_ea[31:12])) begin
                                    rexlating <= 1'b1;
                                    state     <= ST_XLATE;
                                end else begin
                                    cur_pa <= {cur_pa[31:3] + 29'd1, 3'b000};
                                end
                            end
                        end else begin
                            // Second beat completes the misaligned access.
                            if (cur_op == LSU_FLOAD) begin
                                fp_rf_we    <= 1'b1;
                                fp_rf_waddr <= cur_reg;
                                fp_load_q   <= fp_load;
                            end else if (cur_op == LSU_LOAD) begin
                                rf_we    <= 1'b1;
                                rf_waddr <= cur_reg;
                                rf_wdata <= ld_int_fmt;
                            end
                            done         <= 1'b1;
                            split_second <= 1'b0;
                            state        <= ST_IDLE;
                        end
                    end
                end

                ST_MULT: begin
                    if (d_ack) begin
                        if (cur_op == LSU_LMW) begin
                            // MPCFPE32B: rA is not overwritten when in range rD..r31 (unless rA==0).
                            if (cur_reg != cur_ra || cur_ra == 5'd0) begin
                                rf_we    <= 1'b1;
                                rf_waddr <= cur_reg;
                                rf_wdata <= cur_ea[2] ? d_rdata[31:0] : d_rdata[63:32];
                            end
                        end
                        if (cur_reg == 5'd31) begin
                            done  <= 1'b1;
                            state <= ST_IDLE;
                        end else begin
                            logic [31:0] next_ea;
                            next_ea = cur_ea + 32'd4;
                            cur_reg <= cur_reg + 5'd1;
                            cur_ea  <= next_ea;
                            if (dr_en && (next_ea[31:12] != cur_ea[31:12])) begin
                                rexlating <= 1'b1;
                                state     <= ST_XLATE;
                            end else begin
                                cur_pa <= cur_pa + 32'd4;
                            end
                        end
                    end
                end

                ST_STR_RD: begin
                    if (d_ack) begin
                        logic [7:0]  b;
                        logic [31:0] next_w;
                        b = get_byte_be(d_rdata, cur_ea[2:0]);
                        // Zero remaining bytes on first byte of a register word.
                        next_w = (byte_idx[1:0] == 2'b00) ? 32'd0 : accum;
                        next_w[8*(3 - int'(byte_idx[1:0])) +: 8] = b;

                        if (byte_idx[1:0] == 2'b11 || (byte_idx + 7'd1) == byte_total) begin
                            // Skip overwriting rA if lswi/lswx targets it (except last-check).
                            if (cur_reg != cur_ra || cur_ra == 5'd0) begin
                                rf_we    <= 1'b1;
                                rf_waddr <= cur_reg;
                                rf_wdata <= next_w;
                            end
                            accum   <= 32'd0;
                            cur_reg <= cur_reg + 5'd1;
                        end else begin
                            accum <= next_w;
                        end

                        if ((byte_idx + 7'd1) == byte_total) begin
                            done  <= 1'b1;
                            state <= ST_IDLE;
                        end else begin
                            logic [31:0] next_ea;
                            next_ea = cur_ea + 32'd1;
                            byte_idx <= byte_idx + 7'd1;
                            cur_ea   <= next_ea;
                            if (dr_en && (next_ea[31:12] != cur_ea[31:12])) begin
                                rexlating <= 1'b1;
                                state     <= ST_XLATE;
                            end else begin
                                cur_pa <= cur_pa + 32'd1;
                            end
                        end
                    end
                end

                ST_STR_WR: begin
                    if (d_ack) begin
                        if (byte_idx[1:0] == 2'b11)
                            cur_reg <= cur_reg + 5'd1;
                        if ((byte_idx + 7'd1) == byte_total) begin
                            done  <= 1'b1;
                            state <= ST_IDLE;
                        end else begin
                            logic [31:0] next_ea;
                            next_ea = cur_ea + 32'd1;
                            byte_idx <= byte_idx + 7'd1;
                            cur_ea   <= next_ea;
                            if (dr_en && (next_ea[31:12] != cur_ea[31:12])) begin
                                rexlating <= 1'b1;
                                state     <= ST_XLATE;
                            end else begin
                                cur_pa <= cur_pa + 32'd1;
                            end
                        end
                    end
                end

                ST_DCBZ: begin
                    if (dcbz_bad) begin
                        align_exc   <= 1'b1;
                        align_dar   <= cur_ea;
                        align_dsisr <= align_dsisr_from_inst(inst);
                        done        <= 1'b1;
                        state       <= ST_IDLE;
                    end else if (d_ack) begin
                        done  <= 1'b1;
                        state <= ST_IDLE;
                    end
                end

                ST_CMO: begin
                    if ((cur_op == LSU_ICBI) ? icbi_ack : d_ack) begin
                        done  <= 1'b1;
                        state <= ST_IDLE;
                    end
                end

                default: state <= ST_IDLE;
                endcase
            end
        end
    end

endmodule
