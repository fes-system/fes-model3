// SPDX-License-Identifier: GPL-3.0-or-later
// Standalone, reusable 32-bit PowerPC 603e integer core.
// 5-stage in-order pipeline (IF, ID, EX, MEM, WB) with full forwarding,
// pipelined 32x32 multiply, iterative radix-2 divide, hardware splitting of
// misaligned integer accesses, microsequenced lmw/stmw/lsw*/stsw*/dcbz, and
// precise exceptions. Target clock: 100 MHz on Agilex 5 (66 MHz on Model 3).

module ppc603e
    import ppc603e_pkg::*;
    import ppc603e_fp_pkg::*;
    import ppc603e_mmu_pkg::*;
#(
    parameter logic [31:0] PVR_VAL        = DEFAULT_PVR,
    parameter logic [31:0] STEP15_PVR_VAL = STEP15_PVR,
    parameter logic        CI_EN          = 1'b0,
    parameter logic [31:0] CI_BASE        = 32'h0000_0000,
    parameter logic [31:0] CI_MASK        = 32'h0000_0000,
    parameter bit          COHERENT_WT    = 1'b0,
    parameter bit          FOLD_SINGLE    = 1'b0
) (
    input  logic        clk,
    input  logic        rst,
    input  logic        int_n,    // active-low external interrupt level
    input  logic        smi_n,    // active-low system management interrupt level
    input  logic        mcp_n,    // active-low machine check input (falling-edge latched)
    input  logic        sreset_n, // active-low soft reset input (falling-edge latched)
    input  logic        tb_tick,  // timebase & decrementer tick (bus clk / 4)
    input  logic        step15,   // 0=Step 1.0 PVR, 1=Step 1.5 PVR (MPC603e 1.3)
    input  logic        step20 = 1'b0, // 1=Step 2.0 (PVR=PVR_VAL, default HID1=0x6000_0000)
    output logic        checkstop,    // asserted and held until rst on MCP with ME=0
    output logic        power_halted, // asserted while in DOZE/NAP/SLEEP halt (MSR[POW]=1)

    // Instruction fetch port (32-bit aligned, hold req until ack)
    output logic        i_req,
    output logic        i_fill,
    output logic [31:2] i_addr,
    input  logic        i_ack,
    input  logic [31:0] i_rdata,

    // Data port (64-bit big-endian, hold req until ack)
    output logic        d_req,
    output logic        d_fill,
    output logic        d_we,
    output logic [31:3] d_addr,
    output logic [7:0]  d_be,
    output logic [63:0] d_wdata,
    input  logic        d_ack,
    input  logic [63:0] d_rdata,
    input  logic        snoop_inv_en,
    input  logic [6:0]  snoop_inv_set,

    // Debug / trace outputs (one pulse per retired instruction)
    output logic        dbg_retire,
    output logic [31:0] dbg_pc,
    output logic [31:0] dbg_inst,
    output logic        dbg_ic_hit,
    output logic        dbg_ic_miss,
    output logic        dbg_dc_hit,
    output logic        dbg_dc_miss,
    output logic        dbg_lsu_stall,
    output logic        dbg_fpu_stall,
    output logic        dbg_if_wait,
    output logic        dbg_if_lsu,
    output logic        dbg_if_kill,
    output logic [31:0] dbg_srr0,
    output logic [31:0] dbg_srr1,
    output logic [31:0] dbg_dar,
    output logic [31:0] dbg_dsisr,
    output logic [31:0] dbg_lr
);

    // -------------------------------------------------------------------------
    // Architectural state signals (from ppc603e_spr)
    // -------------------------------------------------------------------------
    logic [31:0] msr, cr, xer, lr, ctr, srr0, srr1, dar, dsisr;
    assign dbg_srr0  = srr0;
    assign dbg_srr1  = srr1;
    assign dbg_dar   = dar;
    assign dbg_dsisr = dsisr;
    assign dbg_lr    = lr;
    logic [31:0] hid0, iabr, ear, rpa, sdr1, dcmp, icmp;
    logic [3:0][31:0]  ibat_u, ibat_l, dbat_u, dbat_l;
    logic [31:0] sr_move_q, d_lsu_sr;
    logic [23:0] sr_fault_vsid;
    logic mem_sr_move;
    logic [3:0] d_sr_idx;
    logic [15:0] sr_direct;
    logic        dec_pending;
    logic        icfi_pulse, dcfi_pulse;
    logic [31:0] spr_rdata, tb_rdata;

    // Async edge-latched interrupt flags, trace, power halt, checkstop.
    logic        prev_mcp_n, prev_sreset_n;
    logic        mcp_pend, sreset_pend;
    logic        trace_pending;
    logic        power_halt;
    logic        checkstop_r;
    assign checkstop    = checkstop_r;
    assign power_halted = power_halt;

    // -------------------------------------------------------------------------
    // Pipeline registers
    // -------------------------------------------------------------------------
    // Fetch buffer (1-entry) & kill tracking
    logic        i_active;      // request currently outstanding on i_*
    logic        i_kill;        // discard the response to the in-flight request
    logic [31:2] i_req_addr;   // physical fetch word address
    logic [31:2] i_req_vaddr;  // effective fetch word address
    logic [31:2] fetch_pc;     // next effective PC to issue
    logic        redir_pending;
    logic [31:2] redir_pc;
    logic        if_buf_valid;
    logic [31:0] if_buf_pc;
    logic [31:0] if_buf_inst;

    // 1-entry instruction micro-TLB & ITLB translation FSM (IR=1 only)
    logic        imtlb_valid, imtlb_bat;
    logic [31:12] imtlb_vpage, imtlb_ppage;
    logic [3:0]  imtlb_wimg;

    // Every BAT comparison and protection check ignores the low
    // 17 bits. Cache one such block even for larger BAT mappings.
    // Page table translations still cover just their 4 KiB page.
    function automatic logic translated(input logic [31:12] page);
        translated = imtlb_valid && imtlb_vpage[31:17] == page[31:17] &&
                     (imtlb_bat || imtlb_vpage[16:12] == page[16:12]);
    endfunction
    function automatic logic [31:2] fetch_pa(input logic [31:2] va);
        fetch_pa = {imtlb_ppage[31:17], imtlb_bat ? va[16:12] : imtlb_ppage[16:12], va[11:2]};
    endfunction
    logic [3:0]  i_wimg_r;
    logic        if_xlate_wait;
    logic        if_fault_hold;
    logic        if_fault_buf_valid;
    logic [31:0] if_fault_buf_pc;
    exc_t        if_fault_buf_exc;
    logic [1:0]  if_fault_buf_code; // 0=none, 1=ISI_PROT, 2=ISI_NOG
    logic        if_fault_buf_key, if_fault_buf_way;

    // IF/ID
    logic        if_id_valid;
    logic        if_buf_pred, if_id_pred, id_ex_pred;
    logic [15:0] branch_hint;
    logic [1:0]  confidence, if_buf_dir, if_id_dir, id_ex_dir, train_dir;
    logic        train;
    logic [31:0] if_id_pc;
    logic [31:0] if_id_inst;
    logic        if_id_fault;
    exc_t        if_id_fault_exc;
    logic [1:0]  if_id_fault_code;
    logic        if_id_fault_key, if_id_fault_way;

    // ID/EX
    logic        id_ex_valid;
    logic [31:0] id_ex_pc;
    logic [31:0] id_ex_inst;
    dec_t        id_ex_dec;
    logic        id_ex_lsu_zero_a;
    logic        id_ex_fault;
    exc_t        id_ex_fault_exc;
    logic [1:0]  id_ex_fault_code;
    logic        id_ex_fault_key, id_ex_fault_way;
    logic [31:0] id_ex_ra_val;
    logic [31:0] id_ex_rb_val;
    logic [31:0] id_ex_rs_val;
    logic        ex_hold_valid;
    logic [31:0] fpscr;

    // EX/MEM and MEM/WB commit/forwarding bundles
    typedef struct packed {
        logic        valid;
        logic [31:0] pc;
        logic [31:0] inst;
        logic        wr_rd;
        logic [4:0]  rd;
        logic [31:0] rd_val;
        logic        wr_cr;
        logic [31:0] cr_val;
        logic        wr_xer;
        logic [31:0] xer_val;
        logic        wr_lr;
        logic [31:0] lr_val;
        logic        wr_ctr;
        logic [31:0] ctr_val;
        logic        wr_msr;
        logic        wr_spr;
        logic [9:0]  spr_addr;
        logic        wr_sr;
        logic [3:0]  sr_addr;
    } pipe_wb_t;

    pipe_wb_t ex_mem, mem_wb;

    // -------------------------------------------------------------------------
    // Decode stage
    // -------------------------------------------------------------------------
    dec_t id_dec;
    ppc603e_decode u_decode (
        .inst                  (if_id_inst),
        .msr                   (msr),
        .spr_valid_mask_unused (32'd0),
        .dec                   (id_dec)
    );

    // -------------------------------------------------------------------------
    // Register file (3 read ports, 1 write port)
    // -------------------------------------------------------------------------
    logic [4:0]  rf_ra_addr, rf_rb_addr, rf_rs_addr;
    logic [31:0] rf_ra_data, rf_rb_data, rf_rs_data;
    logic        rf_we;
    logic [4:0]  rf_waddr;
    logic [31:0] rf_wdata;

    logic [4:0]  lsu_rf_raddr;
    logic        lsu_rf_we;
    logic [4:0]  lsu_rf_waddr;
    logic [31:0] lsu_rf_wdata;
    logic        lsu_busy, lsu_done, lsu_align_exc, lsu_dsi_exc, lsu_stwcx_ok;
    logic        lsu_dtlb_miss_exc, lsu_dtlb_miss_store;
    logic [31:0] lsu_tlb_miss_ea;
    logic        lsu_tlb_key, lsu_tlb_way;
    logic [31:0] lsu_align_dar, lsu_align_dsisr;
    logic [3:0]  d_wimg_cur;

    logic        lsu_start;
    logic        mem_ahead;
    logic        is_md, is_lsu, is_rfi, is_fpu;
    logic        id_stall, ex_stall;
    logic        ex_br_redir, ex_rfi_redir, ex_sync_redir;
    logic        ex_redirect;
    logic [31:0] br_target;
    logic [31:2] br_target_plus1;
    logic        prior_drained, simple_mem;

    // Internal cache-side buses
    logic        ic_cpu_req, ic_cpu_ack, ic_demand_return;
    logic [31:0] ic_cpu_rdata;
    logic        icbi_req, icbi_ack;
    logic [6:0]  icbi_vidx;
    logic [19:0] icbi_ptag;

    logic        dc_cpu_req, dc_cpu_we, dc_cpu_ack;
    logic [2:0]  dc_cpu_cmo;
    logic [31:3] dc_cpu_vaddr, dc_cpu_paddr;
    logic [7:0]  dc_cpu_be;
    logic [63:0] dc_cpu_wdata, dc_cpu_rdata;

    // Instruction/Data TLBs (64 entries each, 32 sets x 2 ways in ppc603e_sdpram)
    logic        tlbie_fire, tlbld_fire, tlbli_fire;
    logic [4:0]  itlb_raddr, dtlb_raddr;
    logic [63:0] itlb_w0, itlb_w1, dtlb_w0, dtlb_w1;
    logic        itlb_v0_q, itlb_v1_q, itlb_lru_q;
    logic        dtlb_v0_q, dtlb_v1_q, dtlb_lru_q;
    logic        itlb_hit_upd, itlb_hit_way;
    logic        dtlb_hit_upd, dtlb_hit_way;

    // IBAT match (single combinational instance for instruction fetch)
    logic        ibat_hit;
    logic [31:0] ibat_pa;
    logic [3:0]  ibat_wimg;
    logic [1:0]  ibat_pp;
    ppc603e_bat_match u_ibat (
        .ea    ({fetch_pc, 2'b00}),
        .pr    (msr[MSR_PR]),
        .bat_u (ibat_u),
        .bat_l (ibat_l),
        .hit   (ibat_hit),
        .pa    (ibat_pa),
        .wimg  (ibat_wimg),
        .pp    (ibat_pp)
    );

    logic [31:0] i_cur_sr;
    logic        i_cur_t, i_cur_n, i_cur_key;
    logic [23:0] i_cur_vsid;
    assign i_cur_t    = i_cur_sr[31];
    assign i_cur_n    = i_cur_sr[28];
    assign i_cur_key  = msr[MSR_PR] ? i_cur_sr[29] : i_cur_sr[30];
    assign i_cur_vsid = i_cur_sr[23:0];

    logic        itlb_m0, itlb_m1, itlb_hit;
    logic [63:0] itlb_ent;
    logic [19:0] itlb_rpn;
    logic [3:0]  itlb_wimg;
    logic [1:0]  itlb_pp;
    assign itlb_m0   = tlb_entry_match(itlb_v0_q, itlb_w0, i_cur_vsid, fetch_pc[27:22], fetch_pc[21:17]);
    assign itlb_m1   = tlb_entry_match(itlb_v1_q, itlb_w1, i_cur_vsid, fetch_pc[27:22], fetch_pc[21:17]);
    assign itlb_hit  = itlb_m0 || itlb_m1;
    assign itlb_ent  = itlb_m0 ? itlb_w0 : itlb_w1;
    assign itlb_rpn  = itlb_ent[26:7];
    assign itlb_wimg = itlb_ent[5:2];
    assign itlb_pp   = itlb_ent[1:0];
    assign itlb_raddr   = fetch_pc[16:12];
    assign itlb_hit_way = itlb_m1;
    assign itlb_hit_upd = if_xlate_wait && !ex_redirect && itlb_hit &&
                          !itlb_wimg[0] && pte_can_read(i_cur_key, itlb_pp);

    ppc603e_tlb u_itlb (
        .clk      (clk),
        .rst      (rst),
        .raddr    (itlb_raddr),
        .rdata_w0 (itlb_w0),
        .rdata_w1 (itlb_w1),
        .v0_q     (itlb_v0_q),
        .v1_q     (itlb_v1_q),
        .lru_q    (itlb_lru_q),
        .hit_upd  (itlb_hit_upd),
        .hit_way  (itlb_hit_way),
        .inv_en   (tlbie_fire),
        .inv_set  (ex_rb_fwd[16:12]),
        .wr_en    (tlbli_fire),
        .wr_way   (srr1[17]),
        .wr_set   (ex_rb_fwd[16:12]),
        .wr_data  (tlb_pack(icmp[30:7], icmp[5:0], ex_rb_fwd[21:17], rpa[31:12], rpa[7], rpa[6:3], rpa[1:0]))
    );

    ppc603e_tlb u_dtlb (
        .clk      (clk),
        .rst      (rst),
        .raddr    (dtlb_raddr),
        .rdata_w0 (dtlb_w0),
        .rdata_w1 (dtlb_w1),
        .v0_q     (dtlb_v0_q),
        .v1_q     (dtlb_v1_q),
        .lru_q    (dtlb_lru_q),
        .hit_upd  (dtlb_hit_upd),
        .hit_way  (dtlb_hit_way),
        .inv_en   (tlbie_fire),
        .inv_set  (ex_rb_fwd[16:12]),
        .wr_en    (tlbld_fire),
        .wr_way   (srr1[17]),
        .wr_set   (ex_rb_fwd[16:12]),
        .wr_data  (tlb_pack(dcmp[30:7], dcmp[5:0], ex_rb_fwd[21:17], rpa[31:12], rpa[7], rpa[6:3], rpa[1:0]))
    );
    logic        lsu_fp_rf_we;
    logic [4:0]  lsu_fp_rf_waddr;
    logic [63:0] lsu_fp_rf_wdata;

    // -------------------------------------------------------------------------
    // Floating-point register file (3 read ports, 1 write port)
    // -------------------------------------------------------------------------
    logic [63:0] fpr_ra_data, fpr_rb_data, fpr_rc_data;
    logic        fpr_we;
    logic [4:0]  fpr_waddr;
    logic [63:0] fpr_wdata;
    // Sequenced IEEE FP64 FPU
    logic        fpu_started, fpu_start, fpu_busy, fpu_done;
    logic        fpu_wr_fpr, fpu_wr_fpscr, fpu_wr_crf, fpu_fp_trap;
    logic [63:0] fpu_fpr_res;
    logic [31:0] fpu_fpscr_out;
    logic [3:0]  fpu_crf_out;

    // With FP traps and single-step disabled, an operation with no
    // CR effect can become irrevocable at dispatch. Track its destination
    // until the FPU writes back. Integer issue continues, but all users
    // of this result, exceptions and conflicting writers wait.
    logic fp_pending;
    logic [4:0] fp_dest;
    wire fpu_finish = (fpu_started || fp_pending) && fpu_done;
    assign fpr_we    = lsu_fp_rf_we || (fpu_finish && fpu_wr_fpr);
    assign fpr_waddr = lsu_fp_rf_we ? lsu_fp_rf_waddr : fp_dest;
    assign fpr_wdata = lsu_fp_rf_we ? lsu_fp_rf_wdata : fpu_fpr_res;

    // FP ops reading frC are primary opcodes 59 (111011) and 63 (111111), both
    // having inst[31] && inst[29]; FP stores (31 = 011111, 52..55 = 1101xx)
    // have !(inst[31] && inst[29]) and encode frS in inst[25:21].
    wire [4:0] id_frc = (if_id_inst[31] && if_id_inst[29]) ? if_id_inst[10:6] : if_id_inst[25:21];
    logic fpr_re;
    assign fpr_re = !ex_redirect && if_id_valid && !id_stall;

    ppc603e_fpr u_fpr (
        .clk     (clk),
        .re      (fpr_re),
        .ra_addr (id_dec.ra),
        .ra_data (fpr_ra_data),
        .rb_addr (id_dec.rb),
        .rb_data (fpr_rb_data),
        .rc_addr (id_frc),
        .rc_data (fpr_rc_data),
        .we      (fpr_we),
        .waddr   (fpr_waddr),
        .wdata   (fpr_wdata)
    );

    // FPU issue serializes naturally in EX. Forward a completed
    // older operation to the next one without a trip through the FPR
    // RAM. Check wr_fpr because an exception can suppress writeback.
    // If EX holds past completion, the result stays in the finish latch
    // through the next FPU start.
    logic fp_hold_write;
    wire fp_bypass = (fp_pending && fpu_wr_fpr) || fp_hold_write;
    always_ff @(posedge clk) begin
        if (rst || !ex_stall || fpu_start || lsu_start) fp_hold_write <= 1'b0;
        else if (fp_pending && fpu_wr_fpr && (is_fpu || is_lsu)) fp_hold_write <= 1'b1;
    end
    // A load presents its registered value in the first EX cycle
    // of a dependent operation. Keep it selected while another FPU
    // result or a pipeline drain holds the consumer. The LSU holds
    // its data and target until the next successful load. mem_issue
    // below keeps a second load from replacing a held operand.
    logic load_hold_write;
    wire load_bypass = lsu_fp_rf_we || load_hold_write;
    always_ff @(posedge clk) begin
        if (rst || !ex_stall || fpu_start || lsu_start) load_hold_write <= 1'b0;
        else if (lsu_fp_rf_we && (is_fpu || is_lsu)) load_hold_write <= 1'b1;
    end
    function automatic logic [63:0] fp_operand(
        input logic [4:0] reg_num, input logic [63:0] value);
        if (load_bypass && lsu_fp_rf_waddr == reg_num) fp_operand = lsu_fp_rf_wdata;
        else if (fp_bypass && fp_dest == reg_num)       fp_operand = fpu_fpr_res;
        else                                           fp_operand = value;
    endfunction
    ppc603e_fpu #(.FOLD_SINGLE(FOLD_SINGLE)) u_fpu (
        .clk       (clk),
        .rst       (rst),
        .start     (fpu_start),
        .hold_result (lsu_fp_rf_we),
        .op        (id_ex_dec.fp_op),
        .fra       (fp_operand(id_ex_dec.ra, fpr_ra_data)),
        .frb       (fp_operand(id_ex_dec.rb, fpr_rb_data)),
        .frc       (fp_operand(id_ex_dec.frc, fpr_rc_data)),
        .fpscr_in  (fpu_finish && fpu_wr_fpscr ? fpu_fpscr_out : fpscr),
        .fm        (id_ex_dec.crm),
        .imm4      (id_ex_dec.rb[4:1]),
        .crb_d     (id_ex_dec.rd),
        .crf_s     (id_ex_dec.crf_s),
        .fe_mode   ({msr[MSR_FE0], msr[MSR_FE1]}),
        .busy      (fpu_busy),
        .done      (fpu_done),
        .wr_fpr    (fpu_wr_fpr),
        .fpr_res   (fpu_fpr_res),
        .wr_fpscr  (fpu_wr_fpscr),
        .fpscr_out (fpu_fpscr_out),
        .wr_crf    (fpu_wr_crf),
        .crf_out   (fpu_crf_out),
        .fp_trap   (fpu_fp_trap)
    );

    // String and multiple transfers borrow the third read port.
    // A regular transfer takes store data from EX and leaves the port
    // free for the next instruction on its last beat.
    logic rf_re_ab, rf_re_s;
    assign rf_re_ab   = !ex_redirect && !ex_stall && if_id_valid && !id_stall;
    assign rf_re_s    = lsu_start || lsu_busy || rf_re_ab;
    assign rf_ra_addr = id_dec.ra;
    assign rf_rb_addr = id_dec.rb;
    assign rf_rs_addr = ((lsu_start || (lsu_busy && !mem_ahead)) && !simple_mem) ? lsu_rf_raddr : id_dec.rs;

    // Loads write their data through the LSU port. Address updates
    // and ordinary GPR results share the single pipeline destination.
    always_comb begin
        if (lsu_rf_we) begin
            rf_we    = 1'b1;
            rf_waddr = lsu_rf_waddr;
            rf_wdata = lsu_rf_wdata;
        end else if (mem_wb.valid && mem_wb.wr_rd) begin
            rf_we    = 1'b1;
            rf_waddr = mem_wb.rd;
            rf_wdata = mem_wb.rd_val;
        end else begin
            rf_we    = 1'b0;
            rf_waddr = 5'd0;
            rf_wdata = 32'd0;
        end
    end

    ppc603e_regfile u_rf (
        .clk     (clk),
        .tgpr    (msr[MSR_TGPR]),
        .re_ab   (rf_re_ab),
        .re_s    (rf_re_s),
        .ra_addr (rf_ra_addr),
        .rb_addr (rf_rb_addr),
        .rs_addr (rf_rs_addr),
        .ra_data (rf_ra_data),
        .rb_data (rf_rb_data),
        .rs_data (rf_rs_data),
        .we      (rf_we),
        .waddr   (rf_waddr),
        .wdata   (rf_wdata)
    );

    // -------------------------------------------------------------------------
    // Forwarding helpers into EX (ex_mem takes priority over mem_wb over regfile)
    // -------------------------------------------------------------------------
    function automatic logic [31:0] fwd_gpr(
        input logic [4:0]  idx,
        input logic [31:0] base_val,
        input pipe_wb_t    em,
        input pipe_wb_t    mw
    );
        fwd_gpr = base_val;
        if (mw.valid && mw.wr_rd && mw.rd == idx) fwd_gpr = mw.rd_val;
        // A load with a dependent instruction already in EX writes
        // through the direct LSU port this cycle. If EX has to wait,
        // ex_hold_valid preserves the forwarded operand as usual.
        if (lsu_rf_we && lsu_rf_waddr == idx) fwd_gpr = lsu_rf_wdata;
        if (em.valid && em.wr_rd && em.rd == idx) fwd_gpr = em.rd_val;
    endfunction

    logic [31:0] ex_ra_fwd, ex_rb_fwd, ex_rs_fwd;
    logic [31:0] ex_op_a, ex_op_b;
    logic [31:0] cr_fwd, xer_fwd, lr_fwd, ctr_fwd;

    assign ex_ra_fwd = fwd_gpr(id_ex_dec.ra, ex_hold_valid ? id_ex_ra_val : rf_ra_data, ex_mem, mem_wb);
    assign ex_rb_fwd = fwd_gpr(id_ex_dec.rb, ex_hold_valid ? id_ex_rb_val : rf_rb_data, ex_mem, mem_wb);
    assign ex_rs_fwd = fwd_gpr(id_ex_dec.rs, ex_hold_valid ? id_ex_rs_val : rf_rs_data, ex_mem, mem_wb);

    always_comb begin
        if (id_ex_dec.use_rs && !id_ex_dec.use_ra)
            ex_op_a = ex_rs_fwd;
        else if (id_ex_dec.ra_zero && id_ex_dec.ra == 5'd0)
            ex_op_a = 32'd0;
        else
            ex_op_a = ex_ra_fwd;

        if (id_ex_dec.use_imm)
            ex_op_b = id_ex_dec.imm;
        else
            ex_op_b = ex_rb_fwd;
    end

    always_comb begin
        cr_fwd  = cr;
        xer_fwd = xer;
        lr_fwd  = lr;
        ctr_fwd = ctr;
        if (mem_wb.valid && mem_wb.wr_cr)  cr_fwd  = mem_wb.cr_val;
        if (mem_wb.valid && mem_wb.wr_xer) xer_fwd = mem_wb.xer_val;
        if (mem_wb.valid && mem_wb.wr_lr)  lr_fwd  = mem_wb.lr_val;
        if (mem_wb.valid && mem_wb.wr_ctr) ctr_fwd = mem_wb.ctr_val;
        if (ex_mem.valid && ex_mem.wr_cr)  cr_fwd  = ex_mem.cr_val;
        if (ex_mem.valid && ex_mem.wr_xer) xer_fwd = ex_mem.xer_val;
        if (ex_mem.valid && ex_mem.wr_lr)  lr_fwd  = ex_mem.lr_val;
        if (ex_mem.valid && ex_mem.wr_ctr) ctr_fwd = ex_mem.ctr_val;
    end

    // -------------------------------------------------------------------------
    // Execution units
    // -------------------------------------------------------------------------
    // ALU
    logic [31:0] alu_res;
    logic        alu_ca, alu_ov, alu_trap;
    logic [3:0]  alu_cmp_cr;
    ppc603e_alu u_alu (
        .op       (id_ex_dec.alu_op),
        .op_a     (ex_op_a),
        .op_b     (ex_op_b),
        .xer_ca   (xer_fwd[29]),
        .xer_so   (xer_fwd[31]),
        .result   (alu_res),
        .ca_out   (alu_ca),
        .ov_out   (alu_ov),
        .cmp_cr   (alu_cmp_cr)
    );

    // 2-cycle registered trap evaluation (tw/twi) keeps the 32-bit compare
    // off the M20K RF -> ex_exc -> ex_redirect / lsu_start critical path.
    logic        is_alu_trap;
    logic        trap_eval_valid;
    logic [31:0] trap_op_a_q, trap_op_b_q;
    logic [4:0]  trap_to_q;

    assign is_alu_trap = id_ex_valid && (id_ex_dec.unit == UNIT_ALU) &&
                         (id_ex_dec.alu_op == ALU_TRAP);

    wire trap_s_lt = ($signed(trap_op_a_q) < $signed(trap_op_b_q));
    wire trap_s_gt = ($signed(trap_op_a_q) > $signed(trap_op_b_q));
    wire trap_u_lt = (trap_op_a_q < trap_op_b_q);
    wire trap_u_gt = (trap_op_a_q > trap_op_b_q);
    wire trap_eq   = (trap_op_a_q == trap_op_b_q);
    assign alu_trap = trap_eval_valid && (
        (trap_to_q[4] && trap_s_lt) ||
        (trap_to_q[3] && trap_s_gt) ||
        (trap_to_q[2] && trap_eq)   ||
        (trap_to_q[1] && trap_u_lt) ||
        (trap_to_q[0] && trap_u_gt)
    );

    always_ff @(posedge clk) begin
        if (!trap_eval_valid) begin
            trap_op_a_q <= ex_op_a;
            trap_op_b_q <= ex_op_b;
            trap_to_q   <= id_ex_dec.bo;
        end
        if (rst || ex_redirect || !ex_stall) begin
            trap_eval_valid <= 1'b0;
        end else if (is_alu_trap && !trap_eval_valid && !wait_mem && !mem_fault &&
                     !checkstop_r && !checkstop_enter && !(power_halt && !async_irq_ok) &&
                     !(at_exc_boundary && (async_irq_any || trace_pending)) && !iabr_hit) begin
            trap_eval_valid <= 1'b1;
        end
    end

    // Rotate / shift
    logic [31:0] rot_res;
    logic        rot_ca, rot_wr_ca;
    ppc603e_rotate u_rot (
        .op     (id_ex_dec.rot_op),
        .rs     (ex_rs_fwd),
        .ra     (ex_ra_fwd),
        .rb     (ex_rb_fwd),
        .sh_imm (id_ex_dec.sh),
        .mb     (id_ex_dec.mb),
        .me     (id_ex_dec.me),
        .result (rot_res),
        .ca_out (rot_ca),
        .wr_ca  (rot_wr_ca)
    );

    // Multiply / Divide
    logic        md_started;
    logic        md_start;
    logic        md_busy, md_done, md_ov;
    logic [31:0] md_res;

    ppc603e_muldiv u_muldiv (
        .clk    (clk),
        .rst    (rst),
        .flush  (1'b0),
        .start  (md_start),
        .op     (id_ex_dec.md_op),
        .op_a   (ex_ra_fwd),
        .op_b   (id_ex_dec.use_imm ? id_ex_dec.imm : ex_rb_fwd),
        .busy   (md_busy),
        .done   (md_done),
        .result (md_res),
        .ov_out (md_ov)
    );

    // LSU
    logic        lsu_started, lsu_last_ack;
    wire wait_mem = mem_ahead && !lsu_last_ack;
    wire mem_fault = mem_ahead && lsu_done &&
                     (lsu_dtlb_miss_exc || lsu_dsi_exc || lsu_align_exc);
    logic [31:0] lsu_ea;
    assign lsu_ea = (id_ex_lsu_zero_a ? 32'd0 : ex_ra_fwd) +
                    (id_ex_dec.use_imm ? id_ex_dec.imm : ex_rb_fwd);

    ppc603e_lsu u_lsu (
        .clk         (clk),
        .rst         (rst),
        .start       (lsu_start),
        .hold_fault  (!prior_drained),
        .op          (id_ex_dec.lsu_op),
        .inst        (mem_ahead ? ex_mem.inst : id_ex_inst),
        .ea          (lsu_ea),
        .mem_size    (id_ex_dec.mem_size),
        .mem_sign    (id_ex_dec.mem_sign),
        .mem_rev     (id_ex_dec.mem_rev),
        .is_ext      (id_ex_dec.is_ext),
        .ear_en      (ear[31]),
        .dr_en       (msr[MSR_DR]),
        .pr_mode     (msr[MSR_PR]),
        .dce         (hid0[HID0_DCE]),
        .dlock       (hid0[HID0_DLOCK]),
        .ci_en       (CI_EN),
        .ci_base     (CI_BASE),
        .ci_mask     (CI_MASK),
        .sdr1        (sdr1),
        .dbat_u      (dbat_u),
        .dbat_l      (dbat_l),
        .sr_addr     (d_sr_idx),
        .cur_sr      (d_lsu_sr),
        .sr_direct   (sr_direct),
        .dtlb_raddr  (dtlb_raddr),
        .dtlb_w0     (dtlb_w0),
        .dtlb_w1     (dtlb_w1),
        .dtlb_v0_q   (dtlb_v0_q),
        .dtlb_v1_q   (dtlb_v1_q),
        .dtlb_lru_q  (dtlb_lru_q),
        .dtlb_hit_upd(dtlb_hit_upd),
        .dtlb_hit_way(dtlb_hit_way),
        .rd_start    (id_ex_dec.rd),
        .ra_idx      (id_ex_dec.ra),
        .nb_field    (id_ex_dec.sh),
        .xer_cnt     (xer_fwd[6:0]),
        .store_val    (ex_rs_fwd),
        .fp_store_val (fp_operand(id_ex_dec.rs, fpr_rc_data)),
        .rf_raddr     (lsu_rf_raddr),
        .rf_rdata     (rf_rs_data),
        .rf_we        (lsu_rf_we),
        .rf_waddr     (lsu_rf_waddr),
        .rf_wdata     (lsu_rf_wdata),
        .fp_rf_we     (lsu_fp_rf_we),
        .fp_rf_waddr  (lsu_fp_rf_waddr),
        .fp_rf_wdata  (lsu_fp_rf_wdata),
        .busy        (lsu_busy),
        .done        (lsu_done),
        .last_ack    (lsu_last_ack),
        .align_exc       (lsu_align_exc),
        .dsi_exc         (lsu_dsi_exc),
        .dtlb_miss_exc   (lsu_dtlb_miss_exc),
        .dtlb_miss_store (lsu_dtlb_miss_store),
        .tlb_miss_ea     (lsu_tlb_miss_ea),
        .tlb_key         (lsu_tlb_key),
        .tlb_way         (lsu_tlb_way),
        .align_dar       (lsu_align_dar),
        .align_dsisr     (lsu_align_dsisr),
        .stwcx_ok        (lsu_stwcx_ok),
        .d_wimg          (d_wimg_cur),
        .icbi_req    (icbi_req),
        .icbi_vidx   (icbi_vidx),
        .icbi_ptag   (icbi_ptag),
        .icbi_ack    (icbi_ack),
        .d_req       (dc_cpu_req),
        .d_we        (dc_cpu_we),
        .d_cmo       (dc_cpu_cmo),
        .d_vaddr     (dc_cpu_vaddr),
        .d_addr      (dc_cpu_paddr),
        .d_be        (dc_cpu_be),
        .d_wdata     (dc_cpu_wdata),
        .d_ack       (dc_cpu_ack),
        .d_rdata     (dc_cpu_rdata)
    );

    // A cached blr can use LR when every older writer has resolved.
    // Forward a branch's link directly, but wait for an mtlr in EX.
    wire link_ex = id_ex_valid && id_ex_dec.wr_lr;
    wire [31:2] link_pc = link_ex ? id_ex_pc[31:2] + 30'd1 : lr_fwd[31:2];
    wire link_known = !if_buf_valid && !(if_id_valid && id_dec.wr_lr) &&
                      (!link_ex || id_ex_dec.unit == UNIT_BR) &&
                      link_pc[31:17] == i_req_vaddr[31:17] && !(&link_pc[11:2]);
    wire [15:0] link_hint = {link_known, i_req_vaddr[16:12] ^ link_pc[16:12],
                             link_pc[11:2]};

    ppc603e_icache u_icache (
        .clk       (clk),
        .rst       (rst),
        .ice       (hid0[HID0_ICE]),
        .ilock     (hid0[HID0_ILOCK]),
        .flash_inv (icfi_pulse),
        .ci_en     (CI_EN),
        .ci_base   (CI_BASE),
        .ci_mask   (CI_MASK),
        .cpu_req   (ic_cpu_req),
        .cpu_vaddr (i_req_vaddr),
        .cpu_paddr (i_req_addr),
        .cpu_wimg  (i_wimg_r),
        .next_index(ex_br_redir ? br_target[11:2] : fetch_pc[11:2]),
        .discard   (ex_br_redir),
        .cpu_ack   (ic_cpu_ack),
        .cpu_rdata (ic_cpu_rdata),
        .branch_hint, .link_hint, .confidence, .train,
        .train_pc  (id_ex_pc[13:2]),
        .train_value(train_dir),
        .icbi_req  (icbi_req),
        .icbi_vidx (icbi_vidx),
        .icbi_ptag (icbi_ptag),
        .icbi_ack  (icbi_ack),
        .mem_req   (i_req),
        .mem_fill  (i_fill),
        .mem_addr  (i_addr),
        .mem_ack   (i_ack),
        .mem_rdata (i_rdata),
        .stat_hit  (dbg_ic_hit),
        .stat_miss (dbg_ic_miss),
        .demand_return (ic_demand_return)
    );

    // VIPT data and tag lookup can run on the address-generation
    // edge. Only an aligned load can complete on the translation edge.
    wire probe_load = lsu_start && !id_ex_dec.is_ext &&
                      (id_ex_dec.lsu_op == LSU_LOAD || id_ex_dec.lsu_op == LSU_FLOAD) &&
                      !(|(lsu_ea[2:0] & ((3'd1 << id_ex_dec.mem_size) - 3'd1)));

    // On the coherent Model 3 bus only main RAM accepts posted
    // writes. Leave MMIO, reservations and microsequences synchronous.
    logic store_pending;
    wire post_ok = COHERENT_WT && dc_cpu_paddr[31:23] == 9'd0 &&
                   (mem_ahead || simple_mem);

    ppc603e_dcache #(
        .COHERENT_WT (COHERENT_WT)
    ) u_dcache (
        .clk           (clk),
        .rst           (rst),
        .dce           (hid0[HID0_DCE]),
        .dlock         (hid0[HID0_DLOCK]),
        .flash_inv     (dcfi_pulse),
        .ci_en         (CI_EN),
        .ci_base       (CI_BASE),
        .ci_mask       (CI_MASK),
        .snoop_inv_en  (snoop_inv_en),
        .snoop_inv_set (snoop_inv_set),
        .post_ok,
        .store_pending,
        .probe         (probe_load),
        .probe_index   (lsu_ea[11:3]),
        .cpu_req   (dc_cpu_req),
        .cpu_we    (dc_cpu_we),
        .cpu_cmo   (dc_cpu_cmo),
        .cpu_vaddr (dc_cpu_vaddr),
        .cpu_paddr (dc_cpu_paddr),
        .cpu_be    (dc_cpu_be),
        .cpu_wdata (dc_cpu_wdata),
        .cpu_wimg  (d_wimg_cur),
        .cpu_ack   (dc_cpu_ack),
        .cpu_rdata (dc_cpu_rdata),
        .mem_req   (d_req),
        .mem_fill  (d_fill),
        .mem_we    (d_we),
        .mem_addr  (d_addr),
        .mem_be    (d_be),
        .mem_wdata (d_wdata),
        .mem_ack   (d_ack),
        .mem_rdata (d_rdata),
        .stat_hit  (dbg_dc_hit),
        .stat_miss (dbg_dc_miss)
    );

    // -------------------------------------------------------------------------
    // Branch resolution in EX
    // -------------------------------------------------------------------------
    // A cross-page branch can reuse the hit's translation only in
    // real mode or inside the same instruction BAT block.
    wire [4:0] jump_mask = branch_hint[14:10];
    wire cross_page_ok = !msr[MSR_IR] ||
                         (imtlb_bat && imtlb_valid &&
                          imtlb_vpage[31:17] == i_req_vaddr[31:17]);
    wire predict = branch_hint[15] && (cross_page_ok || jump_mask == 5'd0);
    wire [31:12] jump_page = {i_req_vaddr[31:17], i_req_vaddr[16:12] ^ jump_mask};
    logic        br_ctr_dec;
    logic [31:0] br_ctr_next;
    logic        br_ctr_ok, br_cond_ok, br_taken;

    always_comb begin
        br_ctr_dec  = (id_ex_dec.br_op == BR_BC || id_ex_dec.br_op == BR_BCLR) && !id_ex_dec.bo[2];
        br_ctr_next = br_ctr_dec ? (ctr_fwd - 32'd1) : ctr_fwd;
        br_ctr_ok   = (id_ex_dec.br_op == BR_BCCTR) || id_ex_dec.bo[2] ||
                      ((br_ctr_next != 32'd0) ^ id_ex_dec.bo[1]);
        br_cond_ok  = id_ex_dec.bo[4] || (cr_fwd[31 - int'(id_ex_dec.bi)] == id_ex_dec.bo[3]);
        br_taken    = (id_ex_dec.br_op == BR_B) || (br_ctr_ok && br_cond_ok);
        unique case (id_ex_dec.br_op)
            BR_B, BR_BC: begin
                br_target       = id_ex_dec.aa ? id_ex_dec.imm : (id_ex_pc + id_ex_dec.imm);
                br_target_plus1 = (id_ex_dec.aa ? 30'd0 : id_ex_pc[31:2]) + id_ex_dec.imm[31:2] + 30'd1;
            end
            BR_BCLR: begin
                br_target       = {lr_fwd[31:2], 2'b00};
                br_target_plus1 = lr_fwd[31:2] + 30'd1;
            end
            BR_BCCTR: begin
                br_target       = {ctr_fwd[31:2], 2'b00};
                br_target_plus1 = ctr_fwd[31:2] + 30'd1;
            end
            default: begin
                br_target       = 32'd0;
                br_target_plus1 = 30'd1;
            end
        endcase
        // EX still decrements CTR, updates LR and tests the actual
        // condition. Correct a predicted branch to the fall-through.
        if (id_ex_pred) begin
            br_target       = id_ex_pc + 32'd4;
            br_target_plus1 = id_ex_pc[31:2] + 30'd2;
        end
    end

    // -------------------------------------------------------------------------
    // CR logical & field updates in EX
    // -------------------------------------------------------------------------
    logic        cr_bit_a, cr_bit_b, cr_bit_out;
    logic [31:0] cr_log_next;
    always_comb begin
        cr_bit_a = cr_fwd[31 - int'(id_ex_dec.bi)];
        cr_bit_b = cr_fwd[31 - int'(id_ex_dec.rb)];
        unique case (id_ex_dec.cr_op)
            CR_AND:  cr_bit_out = cr_bit_a & cr_bit_b;
            CR_ANDC: cr_bit_out = cr_bit_a & ~cr_bit_b;
            CR_OR:   cr_bit_out = cr_bit_a | cr_bit_b;
            CR_ORC:  cr_bit_out = cr_bit_a | ~cr_bit_b;
            CR_XOR:  cr_bit_out = cr_bit_a ^ cr_bit_b;
            CR_NAND: cr_bit_out = ~(cr_bit_a & cr_bit_b);
            CR_NOR:  cr_bit_out = ~(cr_bit_a | cr_bit_b);
            CR_EQV:  cr_bit_out = ~(cr_bit_a ^ cr_bit_b);
            default: cr_bit_out = 1'b0;
        endcase
        cr_log_next = cr_fwd;
        cr_log_next[31 - int'(id_ex_dec.bo)] = cr_bit_out;
    end

    function automatic logic [3:0] calc_cr0(input logic [31:0] v, input logic so);
        calc_cr0 = {v[31], (!v[31] && (v != 32'd0)), (v == 32'd0), so};
    endfunction

    // -------------------------------------------------------------------------
    // Exception & interrupt detection (strictly at clean boundary)
    // -------------------------------------------------------------------------
    logic pipe_drained;
    assign prior_drained = (!ex_mem.valid || mem_ahead) && !mem_wb.valid && !fp_pending && !store_pending;
    assign pipe_drained = prior_drained && !mem_ahead;

    wire mcp_request = mcp_pend && hid0[HID0_EMCP];
    wire mcp_irq_pend = mcp_request && msr[MSR_ME];
    logic checkstop_enter;
    assign checkstop_enter = id_ex_valid && pipe_drained && !lsu_started && !md_started && !fpu_started &&
                             !checkstop_r && !sreset_pend && mcp_request && !msr[MSR_ME];
    logic smi_irq_pend;
    assign smi_irq_pend = (!smi_n) && msr[MSR_EE];
    logic ext_irq_pend;
    assign ext_irq_pend = (!int_n) && msr[MSR_EE];
    logic dec_irq_pend;
    assign dec_irq_pend = dec_pending && msr[MSR_EE];

    // True asynchronous interrupts (also wake MSR[POW] halt).
    logic async_irq_any;
    assign async_irq_any = sreset_pend || mcp_irq_pend || smi_irq_pend || ext_irq_pend || dec_irq_pend;

    logic at_exc_boundary;
    assign at_exc_boundary = id_ex_valid && pipe_drained && !lsu_started && !md_started && !fpu_started && !checkstop_r;

    logic async_irq_ok;
    assign async_irq_ok = at_exc_boundary && async_irq_any;

    // IABR match (MPC603EUM Table 2-8: IABR[31:2] word addr, IABR[1] enable, IABR[0] reserved).
    logic iabr_hit;
    assign iabr_hit = id_ex_valid && !lsu_started && !md_started && !fpu_started &&
                      iabr[1] && (id_ex_pc[31:2] == iabr[31:2]);

    exc_t ex_exc;
    always_comb begin
        ex_exc = EXC_NONE;
        if (checkstop_r || checkstop_enter) begin
            ex_exc = EXC_NONE;
        end else if (mem_fault) begin
            if (lsu_dtlb_miss_exc) ex_exc = lsu_dtlb_miss_store ? EXC_DTLB_S : EXC_DTLB_L;
            else if (lsu_dsi_exc)  ex_exc = EXC_DSI;
            else                   ex_exc = EXC_ALIGN;
        end else if (at_exc_boundary && (async_irq_any || trace_pending)) begin
            if (sreset_pend)        ex_exc = EXC_SRESET;
            else if (mcp_irq_pend)  ex_exc = EXC_MCP;
            else if (trace_pending) ex_exc = EXC_TRACE;
            else if (smi_irq_pend)  ex_exc = EXC_SMI;
            else if (ext_irq_pend)  ex_exc = EXC_EXT;
            else                    ex_exc = EXC_DEC;
        end else if (id_ex_valid) begin
            if (iabr_hit)
                ex_exc = EXC_IABR;
            else if (id_ex_dec.unit == UNIT_EXC)
                ex_exc = id_ex_dec.dec_exc;
            else if (id_ex_dec.unit == UNIT_ALU && alu_trap)
                ex_exc = EXC_PROG_TRP;
            else if (fpu_started && fpu_done && fpu_fp_trap)
                ex_exc = EXC_PROG_FP;
            else if (lsu_started && lsu_done && lsu_dtlb_miss_exc)
                ex_exc = lsu_dtlb_miss_store ? EXC_DTLB_S : EXC_DTLB_L;
            else if (lsu_started && lsu_done && lsu_dsi_exc)
                ex_exc = EXC_DSI;
            else if (lsu_started && lsu_done && lsu_align_exc)
                ex_exc = EXC_ALIGN;
        end
    end

    logic        ex_take_exc;
    logic [31:0] exc_vec_pc, exc_srr0, exc_srr1, exc_msr;
    logic        exc_set_dar_dsisr;
    logic        exc_is_itlb, exc_is_dtlb, exc_set_tlb_spr;
    logic [31:0] exc_srr1_extra;
    logic [31:0] exc_tlb_ea, exc_tlb_cmp, exc_tlb_h1, exc_tlb_h2;
    logic [23:0] exc_tlb_vsid;

    assign exc_is_itlb     = (ex_exc == EXC_ITLB);
    assign exc_is_dtlb     = (ex_exc == EXC_DTLB_L) || (ex_exc == EXC_DTLB_S);
    assign exc_set_tlb_spr = ex_take_exc && (exc_is_itlb || exc_is_dtlb);
    assign exc_tlb_ea      = exc_is_itlb ? id_ex_pc : lsu_tlb_miss_ea;
    assign exc_tlb_cmp     = mmu_cmp(exc_tlb_vsid, exc_tlb_ea);
    assign exc_tlb_h1      = mmu_hash(sdr1, exc_tlb_vsid, exc_tlb_ea, 1'b0);
    assign exc_tlb_h2      = mmu_hash(sdr1, exc_tlb_vsid, exc_tlb_ea, 1'b1);

    always_comb begin
        exc_srr1_extra = 32'd0;
        if (ex_exc == EXC_ISI)
            exc_srr1_extra = (id_ex_fault_code == 2'd1) ? SRR1_ISI_PROT :
                             (id_ex_fault_code == 2'd2) ? SRR1_ISI_NOG  : 32'd0;
        else if (exc_is_itlb)
            exc_srr1_extra = {cr[31:28], 8'd0, id_ex_fault_key, 1'b1, id_ex_fault_way, 1'b0, 16'd0};
        else if (exc_is_dtlb)
            exc_srr1_extra = {cr[31:28], 8'd0, lsu_tlb_key, 1'b0, lsu_tlb_way, lsu_dtlb_miss_store, 16'd0};
    end

    // Wait for pipeline drain before taking sync exception so all older writes commit.
    assign ex_take_exc = (ex_exc != EXC_NONE) && (pipe_drained || (mem_fault && prior_drained)) &&
                         !checkstop_r;

    ppc603e_except u_except (
        .exc           (ex_exc),
        .cur_pc        (mem_ahead ? ex_mem.pc : id_ex_pc),
        .alt_srr0      (id_ex_pc),
        .msr           (msr),
        .srr1_extra    (exc_srr1_extra),
        .vec_pc        (exc_vec_pc),
        .new_srr0      (exc_srr0),
        .new_srr1      (exc_srr1),
        .new_msr       (exc_msr),
        .set_dar_dsisr (exc_set_dar_dsisr)
    );

    // -------------------------------------------------------------------------
    // SPR bank
    // -------------------------------------------------------------------------
    // A data miss holds cur_ea at the faulting transfer, including
    // the second part of a spanning access. An instruction miss uses
    // the faulting PC in EX, which may be different from fetch_pc.
    assign exc_tlb_vsid = exc_is_dtlb ? d_lsu_sr[23:0] : sr_fault_vsid;
    wire [3:0] sr_move_addr = id_ex_dec.sys_op == SYS_MFSRIN ? ex_rb_fwd[31:28] : id_ex_dec.sr;
`ifndef SYNTHESIS
    always_ff @(posedge clk) begin
        if (!rst && exc_set_tlb_spr && exc_is_dtlb && d_sr_idx != lsu_tlb_miss_ea[31:28])
            $fatal(1, "DTLB miss changed segment before exception entry");
        if (!rst && mem_sr_move && (id_ex_valid || wait_mem))
            $fatal(1, "Segment read overlapped another EX consumer");
    end
`endif

    ppc603e_spr #(
        .PVR_VAL        (PVR_VAL),
        .STEP15_PVR_VAL (STEP15_PVR_VAL)
    ) u_spr (
        .clk               (clk),
        .rst               (rst),
        .tb_tick           (tb_tick),
        .step15            (step15),
        .step20            (step20),
        .r_addr            (id_ex_dec.spr),
        .r_data            (spr_rdata),
        .tb_rdata          (tb_rdata),
        .msr_o             (msr),
        .cr_o              (cr),
        .xer_o             (xer),
        .lr_o              (lr),
        .ctr_o             (ctr),
        .srr0_o            (srr0),
        .srr1_o            (srr1),
        .dar_o             (dar),
        .dsisr_o           (dsisr),
        .hid0_o            (hid0),
        .iabr_o            (iabr),
        .ear_o             (ear),
        .rpa_o             (rpa),
        .sdr1_o            (sdr1),
        .dcmp_o            (dcmp),
        .icmp_o            (icmp),
        .ibat_u_o          (ibat_u),
        .ibat_l_o          (ibat_l),
        .dbat_u_o          (dbat_u),
        .dbat_l_o          (dbat_l),
        .sr_instr_addr     (fetch_pc[31:28]),
        .sr_instr          (i_cur_sr),
        .sr_fault_addr     (id_ex_pc[31:28]),
        .sr_fault_vsid     (sr_fault_vsid),
        .sr_move_addr      (sr_move_addr),
        .sr_move_q         (sr_move_q),
        .sr_lsu_addr       (d_sr_idx),
        .sr_lsu            (d_lsu_sr),
        .sr_direct         (sr_direct),
        .dec_pending_o     (dec_pending),
        .icfi_pulse_o      (icfi_pulse),
        .dcfi_pulse_o      (dcfi_pulse),
        .spr_we            (mem_wb.valid && mem_wb.wr_spr),
        .spr_waddr         (mem_wb.spr_addr),
        .spr_wdata         (mem_wb.rd_val),
        .msr_we            (mem_wb.valid && mem_wb.wr_msr),
        .msr_wdata         (mem_wb.rd_val),
        .cr_we             (mem_wb.valid && mem_wb.wr_cr),
        .cr_wdata          (mem_wb.cr_val),
        .xer_we            (mem_wb.valid && mem_wb.wr_xer),
        .xer_wdata         (mem_wb.xer_val),
        .lr_we             (mem_wb.valid && mem_wb.wr_lr),
        .lr_wdata          (mem_wb.lr_val),
        .ctr_we            (mem_wb.valid && mem_wb.wr_ctr),
        .ctr_wdata         (mem_wb.ctr_val),
        .sr_we             (mem_wb.valid && mem_wb.wr_sr),
        .sr_waddr          (mem_wb.sr_addr),
        .sr_wdata          (mem_wb.rd_val),
        .exc_take          (ex_take_exc),
        .exc_srr0          (exc_srr0),
        .exc_srr1          (exc_srr1),
        .exc_msr           (exc_msr),
        .exc_set_dar_dsisr (exc_set_dar_dsisr),
        .exc_dar           (lsu_align_dar),
        .exc_dsisr         (lsu_align_dsisr),
        .exc_clear_ice     (ex_take_exc && (ex_exc == EXC_SRESET)),
        .exc_set_tlb_spr   (exc_set_tlb_spr),
        .exc_tlb_miss_ea   (exc_tlb_ea),
        .exc_tlb_cmp       (exc_tlb_cmp),
        .exc_tlb_hash1     (exc_tlb_h1),
        .exc_tlb_hash2     (exc_tlb_h2),
        .exc_tlb_is_inst   (exc_is_itlb),
        .dec_ack           (ex_take_exc && (ex_exc == EXC_DEC))
    );

    // -------------------------------------------------------------------------
    // EX control: start multi-cycle units, stalls, redirects, next ex_mem
    // -------------------------------------------------------------------------
    assign is_md  = id_ex_valid && (id_ex_dec.unit == UNIT_MUL || id_ex_dec.unit == UNIT_DIV);
    assign is_lsu = id_ex_valid && (id_ex_dec.unit == UNIT_LSU);
    assign is_rfi = id_ex_valid && (id_ex_dec.unit == UNIT_SYS && id_ex_dec.sys_op == SYS_RFI);
    assign is_fpu = id_ex_valid && (id_ex_dec.unit == UNIT_FPU);

    // A regular LSU transaction cannot raise an exception or write
    // the register file before the cycle following its first request.
    // Forward its operands and use those two clocks to retire MEM and
    // WB. String and atomic ops can complete at launch, or need an
    // extra RF port. Keep them at the clean boundary. FP control ops
    // can trap at launch only with exceptions enabled.
    assign simple_mem = !id_ex_dec.is_ext &&
                        (id_ex_dec.lsu_op == LSU_LOAD || id_ex_dec.lsu_op == LSU_STORE ||
                         id_ex_dec.lsu_op == LSU_FLOAD || id_ex_dec.lsu_op == LSU_FSTORE ||
                         id_ex_dec.lsu_op == LSU_STFIWX);
    wire fp_may_trap = msr[MSR_FE0] || msr[MSR_FE1];
    logic ex_block_no_wmem, ex_block_exec;
    assign ex_block_no_wmem = mem_fault || async_irq_ok || trace_pending ||
                              iabr_hit || power_halt || checkstop_r || checkstop_enter ||
                              (!sreset_pend && mcp_request && !msr[MSR_ME]);
    assign ex_block_exec = wait_mem || ex_block_no_wmem;
    assign md_start  = is_md  && !md_started  && !ex_block_exec;
    wire store_wait = id_ex_dec.rd_fpr && fp_pending && !fpu_done && fp_dest == id_ex_dec.rs;
    assign lsu_start = is_lsu && !lsu_started && (pipe_drained || simple_mem) &&
                       !store_wait && !async_irq_any && !ex_block_exec;
    // A trapping operation may finish on the very next edge. Its
    // exception is a pulse, so launch only at a precise boundary,
    // including the last posted store.
    wire fpu_ready_no_wmem = is_fpu && !fpu_started && (!fp_pending || fpu_done) &&
                             (!fp_may_trap || pipe_drained) &&
                             !async_irq_any && !ex_block_no_wmem;
    assign fpu_start = fpu_ready_no_wmem && !wait_mem;

    wire fp_issue_no_wmem = fpu_ready_no_wmem && !fp_may_trap && !msr[MSR_SE] &&
                            id_ex_dec.wr_fpr && !id_ex_dec.wr_cr_fld && !id_ex_dec.rc;
    wire fp_issue = fp_issue_no_wmem && !wait_mem;
    wire lsu_fault = lsu_started && lsu_done &&
                     (lsu_dtlb_miss_exc || lsu_dsi_exc || lsu_align_exc);

    // A scalar transfer can leave EX before acknowledgement. Keep its
    // PC and opcode in MEM, including on translation faults. The next
    // instruction can execute on the acknowledgement cycle only when
    // it does not depend on the result. The following instruction
    // receives that result on the normal LSU forwarding path.
    // D-form offsets and destinations can alias rD without reading it.
    // FPR sources are a separate namespace and include the C operand.
    function automatic logic fast_is_serial_mfspr(input logic [9:0] s);
        unique case (s)
            SPR_DSISR, SPR_DAR, SPR_DEC, SPR_SDR1, SPR_SRR0, SPR_SRR1,
            SPR_SPRG0, SPR_SPRG1, SPR_SPRG2, SPR_SPRG3, SPR_PVR,
            SPR_IBAT0U, SPR_IBAT0L, SPR_IBAT1U, SPR_IBAT1L,
            SPR_IBAT2U, SPR_IBAT2L, SPR_IBAT3U, SPR_IBAT3L,
            SPR_DBAT0U, SPR_DBAT0L, SPR_DBAT1U, SPR_DBAT1L,
            SPR_DBAT2U, SPR_DBAT2L, SPR_DBAT3U, SPR_DBAT3L,
            SPR_EAR, SPR_DMISS, SPR_DCMP, SPR_HASH1, SPR_HASH2,
            SPR_IMISS, SPR_ICMP, SPR_RPA,
            SPR_HID0, SPR_HID1, SPR_IABR:
                fast_is_serial_mfspr = 1'b1;
            default:
                fast_is_serial_mfspr = 1'b0;
        endcase
    endfunction

    function automatic logic fast_is_serial_mtspr(input logic [9:0] s);
        unique case (s)
            SPR_DSISR, SPR_DAR, SPR_DEC, SPR_SDR1, SPR_SRR0, SPR_SRR1,
            SPR_SPRG0, SPR_SPRG1, SPR_SPRG2, SPR_SPRG3,
            SPR_TBL_W, SPR_TBU_W, SPR_TBL_R, SPR_TBU_R,
            SPR_IBAT0U, SPR_IBAT0L, SPR_IBAT1U, SPR_IBAT1L,
            SPR_IBAT2U, SPR_IBAT2L, SPR_IBAT3U, SPR_IBAT3L,
            SPR_DBAT0U, SPR_DBAT0L, SPR_DBAT1U, SPR_DBAT1L,
            SPR_DBAT2U, SPR_DBAT2L, SPR_DBAT3U, SPR_DBAT3L,
            SPR_EAR, SPR_DMISS, SPR_DCMP, SPR_HASH1, SPR_HASH2,
            SPR_IMISS, SPR_ICMP, SPR_RPA,
            SPR_HID0, SPR_HID1, SPR_IABR:
                fast_is_serial_mtspr = 1'b1;
            default:
                fast_is_serial_mtspr = 1'b0;
        endcase
    endfunction

    function automatic logic fast_id_is_serial(input logic [31:0] inst, input logic priv);
        logic [5:0] opcd;
        logic [9:0] xo10;
        logic [9:0] spr_n;
        opcd  = inst[31:26];
        xo10  = inst[10:1];
        spr_n = {inst[15:11], inst[20:16]};
        unique case (opcd)
            6'd46, 6'd47: fast_id_is_serial = 1'b1;
            6'd19:        fast_id_is_serial = (xo10 == 10'd150) || (!priv && xo10 == 10'd50);
            6'd31: begin
                unique case (xo10)
                    10'd20, 10'd54, 10'd86, 10'd150, 10'd310, 10'd438,
                    10'd533, 10'd597, 10'd598, 10'd661, 10'd725, 10'd854,
                    10'd982, 10'd1014:
                        fast_id_is_serial = 1'b1;
                    10'd83, 10'd146, 10'd210, 10'd242, 10'd306, 10'd470,
                    10'd566, 10'd595, 10'd659, 10'd978, 10'd1010:
                        fast_id_is_serial = !priv;
                    10'd371:
                        fast_id_is_serial = (spr_n == SPR_TBL_R || spr_n == SPR_TBU_R);
                    10'd339:
                        fast_id_is_serial = !(spr_n[4] && priv) && fast_is_serial_mfspr(spr_n);
                    10'd467:
                        fast_id_is_serial = !((spr_n[4] || spr_n == SPR_TBL_R || spr_n == SPR_TBU_R) && priv) &&
                                            fast_is_serial_mtspr(spr_n);
                    default:
                        fast_id_is_serial = 1'b0;
                endcase
            end
            default: fast_id_is_serial = 1'b0;
        endcase
    endfunction

    wire id_is_serial = fast_id_is_serial(if_id_inst, msr[MSR_PR]);
    wire id_is_fp_load = msr[MSR_FP] &&
                         ((if_id_inst[31:28] == 4'b1100) ||
                          (if_id_inst[31:26] == 6'd31 &&
                           if_id_inst[10:8] == 3'b100 &&
                           if_id_inst[5:1] == 5'b10111));
    wire id_ra_hit  = (if_id_inst[20:16] == id_ex_dec.rd);
    wire id_rb_hit  = (if_id_inst[15:11] == id_ex_dec.rd);
    wire id_rs_hit  = (if_id_inst[25:21] == id_ex_dec.rd);
    wire id_frc_hit = (if_id_inst[10:6]  == id_ex_dec.rd);

    function automatic logic fast_mem_issue_id(
        input logic [31:0] inst,
        input logic        fp_en,
        input logic        ex_int_ld,
        input logic        ex_fp_ld,
        input logic        ahead,
        input logic        ra_h,
        input logic        rb_h,
        input logic        rs_h,
        input logic        frc_h
    );
        logic [5:0] opcd;
        logic [9:0] xo10;
        logic [8:0] xo9;
        logic [4:0] op5;
        opcd = inst[31:26];
        xo10 = inst[10:1];
        xo9  = inst[9:1];
        op5  = inst[5:1];
        unique case (opcd)
            6'd19:
                fast_mem_issue_id = xo10 inside {10'd0, 10'd33, 10'd129, 10'd193,
                                                 10'd225, 10'd257, 10'd289, 10'd417, 10'd449};
            6'd3, 6'd7, 6'd8, 6'd10, 6'd11, 6'd12, 6'd13, 6'd14, 6'd15,
            6'd32, 6'd33, 6'd34, 6'd35, 6'd40, 6'd41, 6'd42, 6'd43:
                fast_mem_issue_id = !(ex_int_ld && ra_h);
            6'd24, 6'd25, 6'd26, 6'd27, 6'd28, 6'd29:
                fast_mem_issue_id = !(ex_int_ld && rs_h);
            6'd36, 6'd37, 6'd38, 6'd39, 6'd44, 6'd45:
                fast_mem_issue_id = !(ex_int_ld && (ra_h || rs_h));
            6'd48, 6'd49, 6'd50, 6'd51:
                fast_mem_issue_id = fp_en && !(ex_int_ld && ra_h);
            6'd52, 6'd53, 6'd54, 6'd55:
                fast_mem_issue_id = fp_en && !(ex_fp_ld && (ahead || rs_h)) && !(ex_int_ld && ra_h);
            6'd59:
                fast_mem_issue_id = fp_en &&
                                    (op5 inside {5'd18, 5'd20, 5'd21, 5'd24, 5'd25, 5'd28, 5'd29, 5'd30, 5'd31}) &&
                                    !(ex_fp_ld && (ahead || ra_h || rb_h || frc_h));
            6'd63: begin
                if (!fp_en) begin
                    fast_mem_issue_id = 1'b0;
                end else if ((op5 inside {5'd18, 5'd20, 5'd21, 5'd23, 5'd25, 5'd26, 5'd28, 5'd29, 5'd30, 5'd31}) ||
                             (xo10 inside {10'd0, 10'd12, 10'd14, 10'd15, 10'd32, 10'd40, 10'd72, 10'd136, 10'd264, 10'd711})) begin
                    fast_mem_issue_id = !(ex_fp_ld && (ahead || ra_h || rb_h || frc_h));
                end else if (xo10 inside {10'd38, 10'd64, 10'd70, 10'd134, 10'd583}) begin
                    fast_mem_issue_id = !(ex_fp_ld && (ra_h || rb_h || frc_h));
                end else begin
                    fast_mem_issue_id = 1'b0;
                end
            end
            6'd31: begin
                if (xo10 inside {10'd19, 10'd512}) begin
                    fast_mem_issue_id = 1'b1;
                end else if (xo10 inside {10'd26, 10'd144, 10'd922, 10'd954}) begin
                    fast_mem_issue_id = !(ex_int_ld && rs_h);
                end else if (xo10 inside {10'd28, 10'd60, 10'd124, 10'd284, 10'd316, 10'd412, 10'd444, 10'd476}) begin
                    fast_mem_issue_id = !(ex_int_ld && (rb_h || rs_h));
                end else if ((xo10 inside {10'd0, 10'd4, 10'd11, 10'd23, 10'd32, 10'd55, 10'd75, 10'd87,
                                           10'd119, 10'd279, 10'd311, 10'd343, 10'd375, 10'd534, 10'd790}) ||
                             (xo9 inside {9'd8, 9'd10, 9'd40, 9'd136, 9'd138, 9'd235, 9'd266, 9'd459, 9'd491})) begin
                    fast_mem_issue_id = !(ex_int_ld && (ra_h || rb_h));
                end else if (xo9 inside {9'd104, 9'd200, 9'd202, 9'd232, 9'd234}) begin
                    fast_mem_issue_id = !(ex_int_ld && ra_h);
                end else if (xo10 inside {10'd151, 10'd183, 10'd215, 10'd247, 10'd407, 10'd439, 10'd662, 10'd918}) begin
                    fast_mem_issue_id = !(ex_int_ld && (ra_h || rb_h || rs_h));
                end else if (xo10 inside {10'd535, 10'd567, 10'd599, 10'd631}) begin
                    fast_mem_issue_id = fp_en && !(ex_int_ld && (ra_h || rb_h));
                end else if (xo10 inside {10'd663, 10'd695, 10'd727, 10'd759, 10'd983}) begin
                    fast_mem_issue_id = fp_en && !(ex_fp_ld && (ahead || rs_h)) && !(ex_int_ld && (ra_h || rb_h));
                end else begin
                    fast_mem_issue_id = 1'b0;
                end
            end
            default:
                fast_mem_issue_id = 1'b0;
        endcase
    endfunction

    wire mem_issue = lsu_start && simple_mem &&
                     !msr[MSR_SE] && !id_ex_dec.is_serial &&
                     !(id_ex_dec.wr_ra && id_ex_dec.lsu_op == LSU_LOAD) &&
                     if_id_valid && !if_id_fault &&
                     fast_mem_issue_id(if_id_inst, msr[MSR_FP],
                                       id_ex_dec.lsu_op == LSU_LOAD,
                                       id_ex_dec.lsu_op == LSU_FLOAD,
                                       mem_ahead,
                                       id_ra_hit, id_rb_hit, id_rs_hit, id_frc_hit);
    always_ff @(posedge clk) begin
        if (rst || ex_take_exc) mem_ahead <= 1'b0;
        else if (mem_issue) mem_ahead <= 1'b1;
        else if (lsu_last_ack) mem_ahead <= 1'b0;
    end

    // Stall EX while waiting for sync exception drain, POW halt, trap eval, muldiv, FPU, or LSU completion.
    assign ex_stall = (id_ex_valid && !ex_take_exc) && (
        wait_mem || checkstop_r || checkstop_enter ||
        (power_halt && !async_irq_ok) ||
        (is_alu_trap && !trap_eval_valid) ||
        (((id_ex_dec.unit == UNIT_EXC) || (id_ex_dec.unit == UNIT_ALU && alu_trap) ||
          trace_pending || iabr_hit || lsu_fault) && !pipe_drained) ||
        (is_md  && !md_done) ||
        (is_fpu && !fp_issue_no_wmem && !(fpu_started && fpu_done)) ||
        (is_lsu && !mem_issue && !(lsu_started && (lsu_done || (simple_mem && lsu_last_ack))))
    );

    assign dbg_lsu_stall = (ex_stall && is_lsu) || wait_mem;

    // Stores wait in EX for their source. Keep a load to the pending
    // destination out of EX until the older result is irrevocable.
    // A colliding load gets the write port for one cycle.
    wire [4:0] fp_out = (fp_pending && !fpu_done) ? fp_dest : id_ex_dec.rd;
    wire fp_wait_no_wmem = (fp_issue_no_wmem || (fp_pending && !fpu_done)) &&
                           (id_is_serial || (id_is_fp_load && (if_id_inst[25:21] == fp_out)));
    wire fp_wait = (fp_issue || (fp_pending && !fpu_done)) &&
                   (id_is_serial || (id_is_fp_load && (if_id_inst[25:21] == fp_out)));

    assign dbg_fpu_stall = (ex_stall && is_fpu) || (!id_ex_valid && if_id_valid && fp_wait);

    // Serialising instructions wait in ID until EX, MEM, WB are all empty.
    // Also hold ID while an MSR/SPR write is still propagating through MEM/WB so
    // decode observes the updated MSR and DEC/SPR state immediately.
    // A cached integer loop can keep MEM or WB busy forever. Finish
    // older work, then allow one instruction into empty EX to supply
    // the precise resume PC. Leave operations already in flight alone.
    // Machine check also needs this boundary to enter checkstop with ME=0.
    wire irq_drain = (async_irq_any || mcp_request) && (id_ex_valid || !pipe_drained);
    assign id_stall = ex_stall || wait_mem || irq_drain ||
                      (ex_mem.valid && (ex_mem.wr_msr || ex_mem.wr_spr)) ||
                      (mem_wb.valid && (mem_wb.wr_msr || mem_wb.wr_spr)) ||
                      (if_id_valid && id_is_serial && (id_ex_valid || ex_mem.valid || mem_wb.valid || store_pending)) ||
                      (if_id_valid && fp_wait_no_wmem) ||
                      (id_ex_valid && id_ex_dec.is_serial);

    // Branch / rfi / exception redirects.
    logic [31:0] ex_redir_pc;

    // Train only resolved conditional branches. Carry the original
    // prediction state with the instruction through stalls and buffering.
    // Decouple UNIT_BR from ex_take_exc/ex_stall so unrelated unit cones
    // do not feed branch redirects or I-cache predictions.
    wire br_blocked = mem_ahead || checkstop_r || checkstop_enter ||
                      (power_halt && !async_irq_ok) ||
                      trace_pending || iabr_hit ||
                      (at_exc_boundary && async_irq_any);
    wire br_can_fire = id_ex_valid && (id_ex_dec.unit == UNIT_BR) && !br_blocked;

    assign train = br_can_fire &&
                   id_ex_dec.br_op == BR_BC && !id_ex_dec.aa;
    assign train_dir = br_taken != id_ex_inst[15] ?
                       (&id_ex_dir ? 2'd3 : id_ex_dir + 2'd1) :
                       (|id_ex_dir ? id_ex_dir - 2'd1 : 2'd0);

    wire serial_blocked = mem_ahead || checkstop_r || checkstop_enter ||
                          (power_halt && !async_irq_ok) ||
                          trace_pending || iabr_hit ||
                          (at_exc_boundary && async_irq_any);
    wire sys_serial_can_fire = id_ex_valid && (id_ex_dec.unit == UNIT_SYS) && !serial_blocked;
    wire icbi_blocked = mem_ahead || checkstop_r || checkstop_enter ||
                        (power_halt && !async_irq_ok) ||
                        (trace_pending && !pipe_drained);
    wire icbi_can_fire = id_ex_valid && (id_ex_dec.unit == UNIT_LSU) &&
                         (id_ex_dec.lsu_op == LSU_ICBI) && !icbi_blocked &&
                         lsu_started && lsu_done && !lsu_fault;

    assign ex_br_redir  = br_can_fire && (br_taken != id_ex_pred);
    assign ex_rfi_redir = is_rfi && !serial_blocked && pipe_drained;
    assign tlbie_fire   = sys_serial_can_fire && (id_ex_dec.sys_op == SYS_TLBIE);
    assign tlbld_fire   = sys_serial_can_fire && (id_ex_dec.sys_op == SYS_TLBLD);
    assign tlbli_fire   = sys_serial_can_fire && (id_ex_dec.sys_op == SYS_TLBLI);

    // Also flush speculative fetches after mtmsr/isync/tlb*/mtsr*/ibat/sdr1 so decoder/MMU sees updates immediately.
    assign ex_sync_redir = (sys_serial_can_fire &&
                            (id_ex_dec.sys_op == SYS_MTMSR || id_ex_dec.sys_op == SYS_SYNC ||
                             id_ex_dec.sys_op == SYS_TLBIE || id_ex_dec.sys_op == SYS_TLBLD ||
                             id_ex_dec.sys_op == SYS_TLBLI || id_ex_dec.sys_op == SYS_MTSR ||
                             id_ex_dec.sys_op == SYS_MTSRIN ||
                             (id_ex_dec.sys_op == SYS_MTSPR &&
                              (id_ex_dec.spr == SPR_SDR1 ||
                               id_ex_dec.spr == SPR_HID0 ||
                               (id_ex_dec.spr >= SPR_IBAT0U && id_ex_dec.spr <= SPR_IBAT3L))))) ||
                           icbi_can_fire;

    // Invalidate 1-entry instruction micro-TLB on any context/translation change.
    logic imtlb_inv;
    assign imtlb_inv = ex_take_exc || ex_rfi_redir || ex_sync_redir;

    assign ex_redirect = ex_take_exc || ex_br_redir || ex_rfi_redir || ex_sync_redir;

    logic [31:2] ex_redir_pc_plus1;
    wire [31:2] srr0_plus1 = srr0[31:2] + 30'd1;
    wire [31:2] sync_plus1 = id_ex_pc[31:2] + 30'd2;
    always_comb begin
        if (ex_take_exc) begin
            ex_redir_pc       = exc_vec_pc;
            ex_redir_pc_plus1 = {exc_vec_pc[31:3], 1'b1};
        end else if (ex_rfi_redir) begin
            ex_redir_pc       = {srr0[31:2], 2'b00};
            ex_redir_pc_plus1 = srr0_plus1;
        end else if (ex_br_redir) begin
            ex_redir_pc       = {br_target[31:2], 2'b00};
            ex_redir_pc_plus1 = br_target_plus1;
        end else begin
            ex_redir_pc       = {id_ex_pc[31:2] + 30'd1, 2'b00};
            ex_redir_pc_plus1 = sync_plus1;
        end
    end

    // Build next ex_mem bundle.
    pipe_wb_t ex_out;
    always_comb begin
        logic [31:0] xer_next;
        logic [31:0] cr_next;
        logic [3:0]  cr_field;
        logic        wr_cr_field;
        logic [31:0] res_val;
        logic        wr_xer_n, wr_cr_n;

        ex_out      = '0;
        ex_out.pc   = id_ex_pc;
        ex_out.inst = id_ex_inst;
        xer_next    = xer_fwd;
        cr_next     = cr_fwd;
        cr_field    = 4'd0;
        wr_cr_field = 1'b0;
        res_val     = 32'd0;
        wr_xer_n    = 1'b0;
        wr_cr_n     = 1'b0;

        if (id_ex_valid && !ex_stall && !ex_take_exc) begin
            ex_out.valid = 1'b1;

            unique case (id_ex_dec.unit)
                UNIT_NOP: ;

                UNIT_ALU: begin
                    res_val = alu_res;
                    if (id_ex_dec.wr_ca) begin
                        xer_next[29] = alu_ca;
                        wr_xer_n = 1'b1;
                    end
                    if (id_ex_dec.oe) begin
                        xer_next[30] = alu_ov;
                        xer_next[31] = xer_fwd[31] | alu_ov;
                        wr_xer_n = 1'b1;
                    end
                    if (id_ex_dec.wr_rd) begin
                        ex_out.wr_rd  = 1'b1;
                        ex_out.rd     = id_ex_dec.rd;
                        ex_out.rd_val = res_val;
                    end
                    if (id_ex_dec.wr_cr_fld) begin
                        cr_field    = alu_cmp_cr;
                        wr_cr_field = 1'b1;
                    end else if (id_ex_dec.rc) begin
                        cr_next[31:28] = calc_cr0(res_val, xer_next[31]);
                        wr_cr_n = 1'b1;
                    end
                end

                UNIT_ROT: begin
                    res_val = rot_res;
                    if (rot_wr_ca) begin
                        xer_next[29] = rot_ca;
                        wr_xer_n = 1'b1;
                    end
                    ex_out.wr_rd  = 1'b1;
                    ex_out.rd     = id_ex_dec.rd;
                    ex_out.rd_val = res_val;
                    if (id_ex_dec.rc) begin
                        cr_next[31:28] = calc_cr0(res_val, xer_next[31]);
                        wr_cr_n = 1'b1;
                    end
                end

                UNIT_MUL, UNIT_DIV: begin
                    res_val = md_res;
                    if (id_ex_dec.oe) begin
                        xer_next[30] = md_ov;
                        xer_next[31] = xer_fwd[31] | md_ov;
                        wr_xer_n = 1'b1;
                    end
                    ex_out.wr_rd  = 1'b1;
                    ex_out.rd     = id_ex_dec.rd;
                    ex_out.rd_val = res_val;
                    if (id_ex_dec.rc) begin
                        cr_next[31:28] = calc_cr0(res_val, xer_next[31]);
                        wr_cr_n = 1'b1;
                    end
                end

                UNIT_BR: begin
                    if (id_ex_dec.wr_lr) begin
                        ex_out.wr_lr  = 1'b1;
                        ex_out.lr_val = id_ex_pc + 32'd4;
                    end
                    if (br_ctr_dec) begin
                        ex_out.wr_ctr  = 1'b1;
                        ex_out.ctr_val = br_ctr_next;
                    end
                end

                UNIT_CR: begin
                    unique case (id_ex_dec.cr_op)
                        CR_MFCR: begin
                            ex_out.wr_rd  = 1'b1;
                            ex_out.rd     = id_ex_dec.rd;
                            ex_out.rd_val = cr_fwd;
                        end
                        CR_MTCRF: begin
                            for (int f = 0; f < 8; f++) begin
                                if (id_ex_dec.crm[7 - f])
                                    cr_next[31 - 4*f -: 4] = ex_rs_fwd[31 - 4*f -: 4];
                            end
                            wr_cr_n = 1'b1;
                        end
                        CR_MCRF: begin
                            cr_field    = cr_fwd[31 - 4*int'(id_ex_dec.crf_s) -: 4];
                            wr_cr_field = 1'b1;
                        end
                        CR_MCRXR: begin
                            cr_field    = xer_fwd[31:28];
                            wr_cr_field = 1'b1;
                            xer_next[31:28] = 4'b0000;
                            wr_xer_n = 1'b1;
                        end
                        default: begin
                            cr_next = cr_log_next;
                            wr_cr_n = 1'b1;
                        end
                    endcase
                end

                UNIT_SYS: begin
                    unique case (id_ex_dec.sys_op)
                        SYS_MFMSR: begin
                            ex_out.wr_rd  = 1'b1;
                            ex_out.rd     = id_ex_dec.rd;
                            ex_out.rd_val = msr;
                        end
                        SYS_MTMSR: begin
                            ex_out.wr_msr = 1'b1;
                            ex_out.rd_val = ex_rs_fwd;
                        end
                        SYS_MFSPR: begin
                            ex_out.wr_rd = 1'b1;
                            ex_out.rd    = id_ex_dec.rd;
                            unique case (id_ex_dec.spr)
                                SPR_XER: ex_out.rd_val = xer_fwd;
                                SPR_LR:  ex_out.rd_val = lr_fwd;
                                SPR_CTR: ex_out.rd_val = ctr_fwd;
                                default: ex_out.rd_val = spr_rdata;
                            endcase
                        end
                        SYS_MTSPR: begin
                            unique case (id_ex_dec.spr)
                                SPR_XER: begin
                                    xer_next = ex_rs_fwd & 32'hE000_007F;
                                    wr_xer_n = 1'b1;
                                end
                                SPR_LR: begin
                                    ex_out.wr_lr  = 1'b1;
                                    ex_out.lr_val = ex_rs_fwd;
                                end
                                SPR_CTR: begin
                                    ex_out.wr_ctr  = 1'b1;
                                    ex_out.ctr_val = ex_rs_fwd;
                                end
                                default: begin
                                    ex_out.wr_spr   = 1'b1;
                                    ex_out.spr_addr = id_ex_dec.spr;
                                    ex_out.rd_val   = ex_rs_fwd;
                                end
                            endcase
                        end
                        SYS_MFTB: begin
                            ex_out.wr_rd  = 1'b1;
                            ex_out.rd     = id_ex_dec.rd;
                            ex_out.rd_val = tb_rdata;
                        end
                        SYS_RFI: begin
                            ex_out.wr_msr = 1'b1;
                            // rfi always clears TGPR and POW (MPC603EUM p223: SRR1[14] is WAY).
                            ex_out.rd_val = (msr & ~(MSR_RFI_MASK | (32'd1 << MSR_TGPR) | (32'd1 << MSR_POW))) |
                                            (srr1 & MSR_RFI_MASK);
                        end
                        SYS_MFSR, SYS_MFSRIN: begin
                            ex_out.wr_rd  = 1'b1;
                            ex_out.rd     = id_ex_dec.rd;
                            // Registered segment result joins the write in MEM.
                        end
                        SYS_MTSR: begin
                            ex_out.wr_sr   = 1'b1;
                            ex_out.sr_addr = id_ex_dec.sr;
                            ex_out.rd_val  = ex_rs_fwd;
                        end
                        SYS_MTSRIN: begin
                            ex_out.wr_sr   = 1'b1;
                            ex_out.sr_addr = ex_rb_fwd[31:28];
                            ex_out.rd_val  = ex_rs_fwd;
                        end
                        default: ;
                    endcase
                end

                UNIT_LSU: begin
                    // Loads/lmw/lsw* write rD directly via lsu_rf_we.
                    // Update forms write EA to rA here (passes through MEM/WB).
                    if (id_ex_dec.wr_ra) begin
                        ex_out.wr_rd  = 1'b1;
                        ex_out.rd     = id_ex_dec.ra;
                        ex_out.rd_val = lsu_ea;
                    end
                    if (id_ex_dec.lsu_op == LSU_STWCX && id_ex_dec.rc) begin
                        cr_next[31:28] = {2'b00, lsu_stwcx_ok, xer_fwd[31]};
                        wr_cr_n = 1'b1;
                    end
                end

                UNIT_FPU: begin
                    logic [31:0] eff_fpscr;
                    eff_fpscr = fpu_wr_fpscr ? fpu_fpscr_out : fpscr;
                    if (fpu_wr_crf) begin
                        cr_field    = fpu_crf_out;
                        wr_cr_field = 1'b1;
                    end else if (id_ex_dec.rc) begin
                        // CR1 = FPSCR[0:3] = {FX, FEX, VX, OX}
                        cr_next[27:24] = eff_fpscr[31:28];
                        wr_cr_n = 1'b1;
                    end
                end

                default: ;
            endcase

            if (wr_xer_n) begin
                ex_out.wr_xer  = 1'b1;
                ex_out.xer_val = xer_next;
            end
            // Compare, move and FP instructions select a four-bit result
            // before a single destination decode. Other CR writes still
            // use their fixed field, bit or field mask.
            if (wr_cr_field) begin
                cr_next[31 - 4*int'(id_ex_dec.crf_d) -: 4] = cr_field;
                wr_cr_n = 1'b1;
            end
            if (wr_cr_n) begin
                ex_out.wr_cr  = 1'b1;
                ex_out.cr_val = cr_next;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Instruction fetch output signals (hold req/addr until ack)
    assign ic_cpu_req = i_active && !checkstop_r;

    // Passive samples, one CPU edge before the bridge counts them. A valid
    // ID instruction can advance on this edge. Count a missing replacement
    // only if neither buffer can supply it. Split off latency hidden by LSU.
    wire fetch_wait = ic_cpu_req && !ic_cpu_ack && !i_kill && !ex_redirect &&
                      !if_buf_valid && !if_fault_buf_valid;
    always_ff @(posedge clk) begin
        dbg_if_wait <= !rst && fetch_wait && !id_stall;
        dbg_if_lsu  <= !rst && fetch_wait && dbg_lsu_stall;
        dbg_if_kill <= !rst && ic_demand_return && (i_kill || ex_redirect);
    end

    // -------------------------------------------------------------------------
    // Pipeline sequential logic
    // -------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (rst) begin
            i_active      <= 1'b0;
            i_kill        <= 1'b0;
            i_req_addr    <= 30'h3FFC_0040; // 0xFFF0_0100 >> 2
            i_req_vaddr   <= 30'h3FFC_0040;
            fetch_pc      <= 30'h3FFC_0040;
            redir_pending <= 1'b0;
            redir_pc      <= 30'h3FFC_0040;
            if_buf_valid  <= 1'b0;
            if_buf_pc     <= 32'd0;
            if_buf_inst   <= 32'd0;
            imtlb_valid   <= 1'b0;
            imtlb_bat     <= 1'b0;
            imtlb_vpage   <= 20'd0;
            imtlb_ppage   <= 20'd0;
            imtlb_wimg    <= 4'b0001;
            i_wimg_r      <= 4'b0001;
            if_xlate_wait      <= 1'b0;
            if_fault_hold      <= 1'b0;
            if_fault_buf_valid <= 1'b0;
            if_id_valid   <= 1'b0;
            if_id_pred    <= 1'b0;
            id_ex_pred    <= 1'b0;
            if_id_pc      <= 32'd0;
            if_id_inst    <= 32'd0;
            if_id_fault      <= 1'b0;
            if_id_fault_exc  <= EXC_NONE;
            if_id_fault_code <= 2'd0;
            if_id_fault_key  <= 1'b0;
            if_id_fault_way  <= 1'b0;
            id_ex_valid   <= 1'b0;
            id_ex_pc      <= 32'd0;
            id_ex_inst    <= 32'd0;
            id_ex_dec        <= '0;
            id_ex_lsu_zero_a <= 1'b0;
            id_ex_fault      <= 1'b0;
            id_ex_fault_exc  <= EXC_NONE;
            id_ex_fault_code <= 2'd0;
            id_ex_fault_key  <= 1'b0;
            id_ex_fault_way  <= 1'b0;
            ex_hold_valid <= 1'b0;
            fpscr         <= 32'd0;
            ex_mem        <= '0;
            mem_wb        <= '0;
            mem_sr_move   <= 1'b0;
            md_started    <= 1'b0;
            lsu_started   <= 1'b0;
            fpu_started   <= 1'b0;
            fp_pending    <= 1'b0;
            fp_dest       <= '0;
            prev_mcp_n    <= 1'b1;
            prev_sreset_n <= 1'b1;
            mcp_pend      <= 1'b0;
            sreset_pend   <= 1'b0;
            trace_pending <= 1'b0;
            power_halt    <= 1'b0;
            checkstop_r   <= 1'b0;
            dbg_retire    <= 1'b0;
            dbg_pc        <= 32'd0;
            dbg_inst      <= 32'd0;
        end else if (checkstop_r) begin
            // Frozen in checkstop until hard reset.
            dbg_retire <= 1'b0;
        end else begin
            // Edge-detect mcp_n and sreset_n into sticky pending flags.
            prev_mcp_n    <= mcp_n;
            prev_sreset_n <= sreset_n;
            if (prev_mcp_n && !mcp_n && hid0[HID0_EMCP])
                mcp_pend <= 1'b1;
            if (prev_sreset_n && !sreset_n)
                sreset_pend <= 1'b1;

            if (checkstop_enter) begin
                checkstop_r <= 1'b1;
                mcp_pend    <= 1'b0;
                dbg_retire  <= 1'b0;
            end else begin
            if (ex_take_exc && ex_exc == EXC_MCP)
                mcp_pend <= 1'b0;
            if (ex_take_exc && ex_exc == EXC_SRESET)
                sreset_pend <= 1'b0;

            // Trace tracking: set after an instruction completes EX with SE=1 (or BE=1 on branch).
            if (ex_take_exc)
                trace_pending <= 1'b0;
            else if (ex_out.valid && !is_rfi && (msr[MSR_SE] || (msr[MSR_BE] && id_ex_dec.unit == UNIT_BR)))
                trace_pending <= 1'b1;

            // POW halt: arm when mtmsr commits POW=1 with HID0 DOZE/NAP/SLEEP set.
            if (ex_take_exc)
                power_halt <= 1'b0;
            else if (mem_wb.valid && mem_wb.wr_msr && mem_wb.rd_val[MSR_POW] &&
                     (hid0[HID0_DOZE] || hid0[HID0_NAP] || hid0[HID0_SLEEP]))
                power_halt <= 1'b1;

            // Retire trace from WB stage.
            dbg_retire <= mem_wb.valid;
            dbg_pc     <= mem_wb.pc;
            dbg_inst   <= mem_wb.inst;

            // Includes the architecturally required trap update.
            if (fpu_finish && fpu_wr_fpscr)
                fpscr <= fpu_fpscr_out;

            // Advance MEM -> WB and EX -> MEM.
            mem_wb <= ex_mem;
            // Both segment moves serialize. No younger EX instruction
            // needs MEM forwarding, and WB forwards the result as usual.
            if (mem_sr_move) mem_wb.rd_val <= sr_move_q;
            mem_sr_move <= ex_out.valid && id_ex_dec.unit == UNIT_SYS &&
                           (id_ex_dec.sys_op == SYS_MFSR || id_ex_dec.sys_op == SYS_MFSRIN);
            ex_mem <= ex_out;
            if (wait_mem) begin
                mem_wb.valid <= 1'b0;
                // Keep the address update with the faulting PC. It
                // forwards to EX but is discarded on any fault.
                ex_mem.pc     <= ex_mem.pc;
                ex_mem.inst   <= ex_mem.inst;
                ex_mem.rd     <= ex_mem.rd;
                ex_mem.rd_val <= ex_mem.rd_val;
                ex_mem.wr_rd  <= ex_mem.wr_rd;
                ex_mem.valid  <= !ex_take_exc;
            end

            // Multi-cycle start flags.
            if (md_start)  md_started  <= 1'b1;
            if (lsu_start) lsu_started <= 1'b1;
            if (fpu_start) begin
                fpu_started <= 1'b1;
                fp_dest <= id_ex_dec.rd;
            end
            if (fp_issue) fp_pending <= 1'b1;
            else if (fpu_done) fp_pending <= 1'b0;
            if (ex_take_exc || (!ex_stall && id_ex_valid)) begin
                md_started  <= 1'b0;
                lsu_started <= 1'b0;
                fpu_started <= 1'b0;
            end

            // ID -> EX.
            if (ex_redirect) begin
                id_ex_valid   <= 1'b0;
                id_ex_fault   <= 1'b0;
                ex_hold_valid <= 1'b0;
            end else if (!ex_stall) begin
                ex_hold_valid <= 1'b0;
                if (if_id_valid && !id_stall) begin
                    id_ex_valid      <= 1'b1;
                    id_ex_pc         <= if_id_pc;
                    id_ex_pred       <= if_id_pred;
                    id_ex_dir        <= if_id_dir;
                    id_ex_inst       <= if_id_fault ? 32'd0 : if_id_inst;
                    id_ex_fault      <= if_id_fault;
                    id_ex_fault_exc  <= if_id_fault_exc;
                    id_ex_fault_code <= if_id_fault_code;
                    id_ex_fault_key  <= if_id_fault_key;
                    id_ex_fault_way  <= if_id_fault_way;
                    if (if_id_fault) begin
                        id_ex_dec         <= '0;
                        id_ex_dec.unit    <= UNIT_EXC;
                        id_ex_dec.dec_exc <= if_id_fault_exc;
                        id_ex_lsu_zero_a  <= 1'b0;
                    end else begin
                        id_ex_dec        <= id_dec;
                        id_ex_lsu_zero_a <= id_dec.ra_zero && (id_dec.ra == 5'd0);
                    end
                end else begin
                    id_ex_valid <= 1'b0;
                    id_ex_fault <= 1'b0;
                end
            end else if (id_ex_valid) begin
                // Hold operand registers while EX waits (e.g. LSU drain) so values
                // retiring out of ex_mem/mem_wb are not lost.
                ex_hold_valid <= 1'b1;
            end

            if (imtlb_inv)
                imtlb_valid <= 1'b0;

            // Capture fetch-buffer payload without gating on ex_redirect/id_stall;
            // payload bits are ignored whenever if_buf_valid == 0.
            if (!if_buf_valid && i_active && ic_cpu_ack) begin
                if_buf_pc   <= {i_req_vaddr, 2'b00};
                if_buf_inst <= ic_cpu_rdata;
                if_buf_pred <= predict;
                if_buf_dir  <= confidence;
            end

            // Stage fault-buffer payload without gating on itlb_hit / ex_redirect / fed_id;
            // payload bits are ignored whenever if_fault_buf_valid == 0.
            if (!if_fault_buf_valid)
                if_fault_buf_pc <= {fetch_pc, 2'b00};
            if (!if_fault_buf_valid && !i_active) begin
                if (if_xlate_wait) begin
                    if_fault_buf_exc  <= !itlb_hit ? EXC_ITLB : EXC_ISI;
                    if_fault_buf_code <= !itlb_hit ? 2'd0 : (itlb_wimg[0] ? 2'd2 : 2'd1);
                    if_fault_buf_key  <= i_cur_key;
                    if_fault_buf_way  <= itlb_lru_q;
                end else begin
                    if_fault_buf_exc  <= EXC_ISI;
                    if_fault_buf_code <= ibat_hit ? 2'd1 : 2'd2;
                    if_fault_buf_key  <= ibat_hit ? 1'b0 : i_cur_key;
                    if_fault_buf_way  <= 1'b0;
                end
            end

            // IF / fetch buffer -> ID.
            if (ex_redirect) begin
                if_id_valid        <= 1'b0;
                if_id_fault        <= 1'b0;
                if_buf_valid       <= 1'b0;
                if_fault_buf_valid <= 1'b0;
                if_fault_hold      <= 1'b0;
                if_xlate_wait      <= 1'b0;

                if (i_active && !ic_cpu_ack) begin
                    // Keep i_req/i_addr stable until ack; discard response when it arrives.
                    i_kill        <= 1'b1;
                    redir_pending <= 1'b1;
                    redir_pc      <= ex_redir_pc[31:2];
                end else if (ex_br_redir && msr[MSR_IR] && translated(br_target[31:12])) begin
                    // Same translation and memory attributes.
                    i_active      <= 1'b1;
                    i_kill        <= 1'b0;
                    i_req_addr    <= fetch_pa(br_target[31:2]);
                    i_req_vaddr   <= br_target[31:2];
                    i_wimg_r      <= imtlb_wimg;
                    fetch_pc      <= br_target_plus1;
                    redir_pending <= 1'b0;
                end else if (!(ex_rfi_redir ? srr1[MSR_IR] :
                               ((ex_sync_redir && id_ex_dec.sys_op == SYS_MTMSR) ? ex_rs_fwd[MSR_IR] : msr[MSR_IR]))) begin
                    // Real mode (including rfi/mtmsr keeping IR=0): issue immediately (zero extra cycles).
                    i_active      <= 1'b1;
                    i_kill        <= 1'b0;
                    i_req_addr    <= ex_redir_pc[31:2];
                    i_req_vaddr   <= ex_redir_pc[31:2];
                    i_wimg_r      <= 4'b0001;
                    fetch_pc      <= ex_redir_pc_plus1;
                    redir_pending <= 1'b0;
                end else begin
                    // Virtual mode (or rfi/mtmsr entering IR=1): translate target on next cycle.
                    i_active      <= 1'b0;
                    i_kill        <= 1'b0;
                    fetch_pc      <= ex_redir_pc[31:2];
                    redir_pending <= 1'b0;
                end
            end else begin
                logic id_can_take;
                logic fed_id;
                id_can_take = !if_id_valid || !id_stall;
                fed_id      = 1'b0;
                if (id_can_take) if_id_pred <= 1'b0;

                // Drain 1-entry instruction buffer (or fault buffer) into ID first.
                if (if_buf_valid && id_can_take) begin
                    if_id_valid  <= 1'b1;
                    if_id_pc     <= if_buf_pc;
                    if_id_pred   <= if_buf_pred;
                    if_id_dir    <= if_buf_dir;
                    if_id_inst   <= if_buf_inst;
                    if_id_fault  <= 1'b0;
                    if_buf_valid <= 1'b0;
                    fed_id       = 1'b1;
                end else if (if_fault_buf_valid && id_can_take) begin
                    if_id_valid        <= 1'b1;
                    if_id_pc           <= if_fault_buf_pc;
                    if_id_inst         <= 32'd0;
                    if_id_fault        <= 1'b1;
                    if_id_fault_exc    <= if_fault_buf_exc;
                    if_id_fault_code   <= if_fault_buf_code;
                    if_id_fault_key    <= if_fault_buf_key;
                    if_id_fault_way    <= if_fault_buf_way;
                    if_fault_buf_valid <= 1'b0;
                    fed_id             = 1'b1;
                end else if (id_can_take && !id_stall && if_id_valid) begin
                    if_id_valid <= 1'b0;
                    if_id_fault <= 1'b0;
                end

                // Handle instruction bus handshake & virtual fetch translation.
                if (i_active) begin
                    if (ic_cpu_ack) begin
                        if (i_kill) begin
                            i_kill        <= 1'b0;
                            redir_pending <= 1'b0;
                            if (!msr[MSR_IR] &&
                                !(ex_mem.valid && ex_mem.wr_msr && ex_mem.rd_val[MSR_IR]) &&
                                !(mem_wb.valid && mem_wb.wr_msr && mem_wb.rd_val[MSR_IR])) begin
                                i_active    <= 1'b1;
                                i_req_addr  <= redir_pc;
                                i_req_vaddr <= redir_pc;
                                i_wimg_r    <= 4'b0001;
                                fetch_pc    <= redir_pc + 30'd1;
                            end else begin
                                i_active <= 1'b0;
                                fetch_pc <= redir_pc;
                            end
                        end else begin
                            logic can_issue_next;
                            can_issue_next = !msr[MSR_IR] || translated(fetch_pc[31:12]);
                            if (id_can_take && !fed_id) begin
                                if_id_valid <= 1'b1;
                                if_id_pc    <= {i_req_vaddr, 2'b00};
                                if_id_inst  <= ic_cpu_rdata;
                                if_id_dir   <= confidence;
                                if_id_fault <= 1'b0;
                                // Apply the target page XOR to both addresses.
                                // A BAT preserves the low 17 address bits.
                                if (can_issue_next && predict) begin
                                    if_id_pred  <= 1'b1;
                                    i_active    <= 1'b1;
                                    i_req_addr  <= {i_req_addr[31:17], i_req_addr[16:12] ^ jump_mask, branch_hint[9:0]};
                                    i_req_vaddr <= {jump_page, branch_hint[9:0]};
                                    fetch_pc    <= {jump_page, branch_hint[9:0] + 10'd1};
                                end else if (can_issue_next) begin
                                    i_active    <= 1'b1;
                                    i_req_addr  <= msr[MSR_IR] ? fetch_pa(fetch_pc) : fetch_pc;
                                    i_req_vaddr <= fetch_pc;
                                    i_wimg_r    <= msr[MSR_IR] ? imtlb_wimg : 4'b0001;
                                    fetch_pc    <= fetch_pc + 30'd1;
                                end else begin
                                    i_active <= 1'b0;
                                end
                            end else if (!if_buf_valid || fed_id) begin
                                if_buf_valid <= 1'b1;
                                // Keep the hint with a buffered branch and
                                // fetch the target when the stall lifts.
                                if (predict)
                                    fetch_pc <= {jump_page, branch_hint[9:0]};
                                i_active     <= 1'b0;
                            end
                        end
                    end
                end else if (if_xlate_wait) begin
                    // Cycle 2 of ITLB lookup: RAM output valid.
                    if_xlate_wait <= 1'b0;
                    if (!itlb_hit) begin
                        if_fault_hold      <= 1'b1;
                        if_fault_buf_valid <= 1'b1;
                    end else if (itlb_wimg[0]) begin
                        // Guarded instruction fetch raises ISI SRR1[3] (MPC603EUM p179).
                        if_fault_hold      <= 1'b1;
                        if_fault_buf_valid <= 1'b1;
                    end else if (!pte_can_read(i_cur_key, itlb_pp)) begin
                        if_fault_hold      <= 1'b1;
                        if_fault_buf_valid <= 1'b1;
                    end else begin
                        imtlb_valid <= 1'b1;
                        imtlb_vpage <= fetch_pc[31:12];
                        imtlb_bat   <= 1'b0;
                        imtlb_ppage <= itlb_rpn;
                        imtlb_wimg  <= itlb_wimg;
                        i_active    <= 1'b1;
                        i_kill      <= 1'b0;
                        i_req_addr  <= {itlb_rpn, fetch_pc[11:2]};
                        i_req_vaddr <= fetch_pc;
                        i_wimg_r    <= itlb_wimg;
                        fetch_pc    <= fetch_pc + 30'd1;
                    end
                end else if (!if_fault_hold && (!if_buf_valid || fed_id)) begin
                    if ((ex_mem.valid && ex_mem.wr_msr) ||
                        (mem_wb.valid && mem_wb.wr_msr)) begin
                        // Wait for pending rfi/mtmsr (IR/PR changes) to commit before translating.
                        i_active <= 1'b0;
                    end else if (!msr[MSR_IR]) begin
                        i_active    <= 1'b1;
                        i_kill      <= 1'b0;
                        i_req_addr  <= fetch_pc;
                        i_req_vaddr <= fetch_pc;
                        i_wimg_r    <= 4'b0001;
                        fetch_pc    <= fetch_pc + 30'd1;
                    end else if (translated(fetch_pc[31:12])) begin
                        i_active    <= 1'b1;
                        i_kill      <= 1'b0;
                        i_req_addr  <= fetch_pa(fetch_pc);
                        i_req_vaddr <= fetch_pc;
                        i_wimg_r    <= imtlb_wimg;
                        fetch_pc    <= fetch_pc + 30'd1;
                    end else if (ibat_hit) begin
                        if (ibat_pp == 2'b00) begin
                            if_fault_hold      <= 1'b1;
                            if_fault_buf_valid <= 1'b1;
                        end else begin
                            imtlb_valid <= 1'b1;
                            imtlb_vpage <= fetch_pc[31:12];
                            imtlb_bat   <= 1'b1;
                            imtlb_ppage <= ibat_pa[31:12];
                            imtlb_wimg  <= ibat_wimg;
                            i_active    <= 1'b1;
                            i_kill      <= 1'b0;
                            i_req_addr  <= ibat_pa[31:2];
                            i_req_vaddr <= fetch_pc;
                            i_wimg_r    <= ibat_wimg;
                            fetch_pc    <= fetch_pc + 30'd1;
                        end
                    end else if (i_cur_t || i_cur_n) begin
                        if_fault_hold      <= 1'b1;
                        if_fault_buf_valid <= 1'b1;
                    end else begin
                        // Start 2-cycle ITLB lookup (RAM reads fetch_pc[16:12] this edge).
                        if_xlate_wait <= 1'b1;
                    end
                end
            end
            end
        end
    end

    always_ff @(posedge clk) begin
        if (ex_stall) begin
            id_ex_ra_val <= ex_ra_fwd;
            id_ex_rb_val <= ex_rb_fwd;
            id_ex_rs_val <= ex_rs_fwd;
        end
    end

endmodule
