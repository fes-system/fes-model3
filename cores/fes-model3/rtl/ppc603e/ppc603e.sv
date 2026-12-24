// SPDX-License-Identifier: GPL-3.0-or-later
// Standalone, reusable 32-bit PowerPC 603e integer core.
// 5-stage in-order pipeline (IF, ID, EX, MEM, WB) with full forwarding,
// pipelined 32x32 multiply, iterative radix-2 divide, hardware splitting of
// misaligned integer accesses, microsequenced lmw/stmw/lsw*/stsw*/dcbz, and
// precise exceptions. Target clock: 100 MHz on Agilex 5 (66 MHz on Model 3).

module ppc603e
    import ppc603e_pkg::*;
    import ppc603e_fp_pkg::*;
#(
    parameter logic [31:0] PVR_VAL = DEFAULT_PVR
) (
    input  logic        clk,
    input  logic        rst,
    input  logic        int_n,    // active-low external interrupt level
    input  logic        smi_n,    // active-low system management interrupt level
    input  logic        mcp_n,    // active-low machine check input (falling-edge latched)
    input  logic        sreset_n, // active-low soft reset input (falling-edge latched)
    input  logic        tb_tick,  // timebase & decrementer tick (bus clk / 4)
    output logic        checkstop, // asserted and held until rst on MCP with ME=0

    // Instruction fetch port (32-bit aligned, hold req until ack)
    output logic        i_req,
    output logic [31:2] i_addr,
    input  logic        i_ack,
    input  logic [31:0] i_rdata,

    // Data port (64-bit big-endian, hold req until ack)
    output logic        d_req,
    output logic        d_we,
    output logic [31:3] d_addr,
    output logic [7:0]  d_be,
    output logic [63:0] d_wdata,
    input  logic        d_ack,
    input  logic [63:0] d_rdata,

    // Debug / trace outputs (one pulse per retired instruction)
    output logic        dbg_retire,
    output logic [31:0] dbg_pc,
    output logic [31:0] dbg_inst
);

    // -------------------------------------------------------------------------
    // Architectural state signals (from ppc603e_spr)
    // -------------------------------------------------------------------------
    logic [31:0] msr, cr, xer, lr, ctr, srr0, srr1;
    logic [31:0] hid0, iabr, ear, rpa;
    logic        dec_pending;
    logic [31:0] spr_rdata, tb_rdata, sr_rdata;

    // Async edge-latched interrupt flags, trace, power halt, checkstop.
    logic        prev_mcp_n, prev_sreset_n;
    logic        mcp_pend, sreset_pend;
    logic        trace_pending;
    logic        power_halt;
    logic        checkstop_r;
    assign checkstop = checkstop_r;

    // -------------------------------------------------------------------------
    // Pipeline registers
    // -------------------------------------------------------------------------
    // Fetch buffer (1-entry) & kill tracking
    logic        i_active;      // request currently outstanding on i_*
    logic        i_kill;        // discard the response to the in-flight request
    logic [31:2] i_req_addr;
    logic [31:2] fetch_pc;      // next PC to issue
    logic        redir_pending;
    logic [31:2] redir_pc;
    logic        if_buf_valid;
    logic [31:0] if_buf_pc;
    logic [31:0] if_buf_inst;

    // IF/ID
    logic        if_id_valid;
    logic [31:0] if_id_pc;
    logic [31:0] if_id_inst;

    // ID/EX
    logic        id_ex_valid;
    logic [31:0] id_ex_pc;
    logic [31:0] id_ex_inst;
    dec_t        id_ex_dec;
    logic [31:0] id_ex_ra_val;
    logic [31:0] id_ex_rb_val;
    logic [31:0] id_ex_rs_val;
    logic [63:0] id_ex_fra_val;
    logic [63:0] id_ex_frb_val;
    logic [63:0] id_ex_frc_val;
    logic [31:0] fpscr;

    // EX/MEM and MEM/WB commit/forwarding bundles
    typedef struct packed {
        logic        valid;
        logic [31:0] pc;
        logic [31:0] inst;
        logic        wr_rd;
        logic [4:0]  rd;
        logic [31:0] rd_val;
        logic        wr_ra;
        logic [4:0]  ra;
        logic [31:0] ra_val;
        logic        wr_cr;
        logic [31:0] cr_val;
        logic        wr_xer;
        logic [31:0] xer_val;
        logic        wr_lr;
        logic [31:0] lr_val;
        logic        wr_ctr;
        logic [31:0] ctr_val;
        logic        wr_msr;
        logic [31:0] msr_val;
        logic        wr_spr;
        logic [9:0]  spr_addr;
        logic [31:0] spr_val;
        logic        wr_sr;
        logic [3:0]  sr_addr;
        logic [31:0] sr_val;
        logic        wr_fpr;
        logic [4:0]  fpr_rd;
        logic [63:0] fpr_val;
        logic        wr_fpscr;
        logic [31:0] fpscr_val;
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
    logic [31:0] lsu_align_dar, lsu_align_dsisr;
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
    logic        fp_trap_wr_fpr;
    // On OE/UE/XE enabled traps, MPCFPE32B still writes the adjusted/rounded result to frD.
    assign fp_trap_wr_fpr = ex_take_exc && (ex_exc == EXC_PROG_FP) && fpu_wr_fpr;
    assign fpr_we    = lsu_fp_rf_we || fp_trap_wr_fpr || (mem_wb.valid && mem_wb.wr_fpr);
    assign fpr_waddr = lsu_fp_rf_we ? lsu_fp_rf_waddr : (fp_trap_wr_fpr ? id_ex_dec.rd : mem_wb.fpr_rd);
    assign fpr_wdata = lsu_fp_rf_we ? lsu_fp_rf_wdata : (fp_trap_wr_fpr ? fpu_fpr_res : mem_wb.fpr_val);

    // stf*/stfiwx encode frS in inst[25:21] (id_dec.rs); FP ops read frA/frB/frC.
    ppc603e_fpr u_fpr (
        .clk     (clk),
        .rst     (rst),
        .ra_addr (id_dec.ra),
        .ra_data (fpr_ra_data),
        .rb_addr (id_dec.rb),
        .rb_data (fpr_rb_data),
        .rc_addr ((id_dec.unit == UNIT_LSU) ? id_dec.rs : id_dec.frc),
        .rc_data (fpr_rc_data),
        .we      (fpr_we),
        .waddr   (fpr_waddr),
        .wdata   (fpr_wdata)
    );

    // Sequenced IEEE FP64 FPU
    logic        fpu_started, fpu_start, fpu_busy, fpu_done;
    logic        fpu_wr_fpr, fpu_wr_fpscr, fpu_wr_crf, fpu_fp_trap;
    logic [63:0] fpu_fpr_res;
    logic [31:0] fpu_fpscr_out;
    logic [3:0]  fpu_crf_out;

    ppc603e_fpu u_fpu (
        .clk       (clk),
        .rst       (rst),
        .start     (fpu_start),
        .op        (id_ex_dec.fp_op),
        .fra       (id_ex_fra_val),
        .frb       (id_ex_frb_val),
        .frc       (id_ex_frc_val),
        .fpscr_in  (fpscr),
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

    // Multiplex rs_addr with LSU read port when LSU is busy (serialised, so ID is stalled).
    assign rf_ra_addr = id_dec.ra;
    assign rf_rb_addr = id_dec.rb;
    assign rf_rs_addr = lsu_busy ? lsu_rf_raddr : id_dec.rs;

    // Single write port: LSU writes directly while serialised/stalled; else WB writes rd (or ra).
    // Note: if WB has both wr_rd and wr_ra (never happens for LSU here because LSU writes rd directly),
    // wr_ra wins if wr_rd==0, else wr_rd.
    logic wb_wr_rd, wb_wr_ra;
    assign wb_wr_rd = mem_wb.valid && mem_wb.wr_rd;
    assign wb_wr_ra = mem_wb.valid && mem_wb.wr_ra;

    always_comb begin
        if (lsu_rf_we) begin
            rf_we    = 1'b1;
            rf_waddr = lsu_rf_waddr;
            rf_wdata = lsu_rf_wdata;
        end else if (wb_wr_rd) begin
            rf_we    = 1'b1;
            rf_waddr = mem_wb.rd;
            rf_wdata = mem_wb.rd_val;
        end else if (wb_wr_ra) begin
            rf_we    = 1'b1;
            rf_waddr = mem_wb.ra;
            rf_wdata = mem_wb.ra_val;
        end else begin
            rf_we    = 1'b0;
            rf_waddr = 5'd0;
            rf_wdata = 32'd0;
        end
    end

    ppc603e_regfile u_rf (
        .clk     (clk),
        .tgpr    (msr[MSR_TGPR]),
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
        if (mw.valid && mw.wr_ra && mw.ra == idx) fwd_gpr = mw.ra_val;
        if (mw.valid && mw.wr_rd && mw.rd == idx) fwd_gpr = mw.rd_val;
        if (em.valid && em.wr_ra && em.ra == idx) fwd_gpr = em.ra_val;
        if (em.valid && em.wr_rd && em.rd == idx) fwd_gpr = em.rd_val;
    endfunction

    logic [31:0] ex_ra_fwd, ex_rb_fwd, ex_rs_fwd;
    logic [31:0] ex_op_a, ex_op_b;
    logic [31:0] cr_fwd, xer_fwd, lr_fwd, ctr_fwd;

    assign ex_ra_fwd = fwd_gpr(id_ex_dec.ra, id_ex_ra_val, ex_mem, mem_wb);
    assign ex_rb_fwd = fwd_gpr(id_ex_dec.rb, id_ex_rb_val, ex_mem, mem_wb);
    assign ex_rs_fwd = fwd_gpr(id_ex_dec.rs, id_ex_rs_val, ex_mem, mem_wb);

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
        .to       (id_ex_dec.bo),
        .result   (alu_res),
        .ca_out   (alu_ca),
        .ov_out   (alu_ov),
        .cmp_cr   (alu_cmp_cr),
        .trap_hit (alu_trap)
    );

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
    logic        lsu_started;
    logic        lsu_start;
    logic [31:0] lsu_ea;
    logic        lsu_no_offset;
    assign lsu_no_offset = (id_ex_dec.lsu_op == LSU_LSWI) || (id_ex_dec.lsu_op == LSU_STSWI);
    assign lsu_ea = (id_ex_dec.ra_zero && id_ex_dec.ra == 5'd0 ? 32'd0 : ex_ra_fwd) +
                    (lsu_no_offset ? 32'd0 : (id_ex_dec.use_imm ? id_ex_dec.imm : ex_rb_fwd));

    ppc603e_lsu u_lsu (
        .clk         (clk),
        .rst         (rst),
        .start       (lsu_start),
        .op          (id_ex_dec.lsu_op),
        .inst        (id_ex_inst),
        .ea          (lsu_ea),
        .mem_size    (id_ex_dec.mem_size),
        .mem_sign    (id_ex_dec.mem_sign),
        .mem_rev     (id_ex_dec.mem_rev),
        .is_ext      (id_ex_dec.is_ext),
        .ear_en      (ear[31]),
        .rd_start    (id_ex_dec.rd),
        .ra_idx      (id_ex_dec.ra),
        .nb_field    (id_ex_dec.sh),
        .xer_cnt     (xer_fwd[6:0]),
        .store_val    (ex_rs_fwd),
        .fp_store_val (id_ex_frc_val),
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
        .align_exc   (lsu_align_exc),
        .dsi_exc     (lsu_dsi_exc),
        .align_dar   (lsu_align_dar),
        .align_dsisr (lsu_align_dsisr),
        .stwcx_ok    (lsu_stwcx_ok),
        .d_req       (d_req),
        .d_we        (d_we),
        .d_addr      (d_addr),
        .d_be        (d_be),
        .d_wdata     (d_wdata),
        .d_ack       (d_ack),
        .d_rdata     (d_rdata)
    );

    // -------------------------------------------------------------------------
    // Branch resolution in EX
    // -------------------------------------------------------------------------
    logic        br_ctr_dec;
    logic [31:0] br_ctr_next;
    logic        br_ctr_ok, br_cond_ok, br_taken;
    logic [31:0] br_target;

    always_comb begin
        br_ctr_dec  = (id_ex_dec.br_op == BR_BC || id_ex_dec.br_op == BR_BCLR) && !id_ex_dec.bo[2];
        br_ctr_next = br_ctr_dec ? (ctr_fwd - 32'd1) : ctr_fwd;
        br_ctr_ok   = (id_ex_dec.br_op == BR_BCCTR) || id_ex_dec.bo[2] ||
                      ((br_ctr_next != 32'd0) ^ id_ex_dec.bo[1]);
        br_cond_ok  = id_ex_dec.bo[4] || (cr_fwd[31 - int'(id_ex_dec.bi)] == id_ex_dec.bo[3]);
        br_taken    = (id_ex_dec.br_op == BR_B) || (br_ctr_ok && br_cond_ok);
        unique case (id_ex_dec.br_op)
            BR_B, BR_BC: br_target = id_ex_dec.aa ? id_ex_dec.imm : (id_ex_pc + id_ex_dec.imm);
            BR_BCLR:     br_target = {lr_fwd[31:2], 2'b00};
            BR_BCCTR:    br_target = {ctr_fwd[31:2], 2'b00};
            default:     br_target = 32'd0;
        endcase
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
    assign pipe_drained = !ex_mem.valid && !mem_wb.valid;

    logic mcp_irq_pend;
    assign mcp_irq_pend = mcp_pend && hid0[HID0_EMCP] && msr[MSR_ME];
    logic checkstop_enter;
    assign checkstop_enter = id_ex_valid && pipe_drained && !lsu_started && !md_started && !fpu_started &&
                             !checkstop_r && !sreset_pend && mcp_pend && hid0[HID0_EMCP] && !msr[MSR_ME];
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
            else if (lsu_started && lsu_done && lsu_dsi_exc)
                ex_exc = EXC_DSI;
            else if (lsu_started && lsu_done && lsu_align_exc)
                ex_exc = EXC_ALIGN;
        end
    end

    logic        ex_take_exc;
    logic [31:0] exc_vec_pc, exc_srr0, exc_srr1, exc_msr;
    logic        exc_set_dar_dsisr;
    logic [31:0] exc_srr1_extra;
    assign exc_srr1_extra = 32'd0;

    // Wait for pipeline drain before taking sync exception so all older writes commit.
    assign ex_take_exc = (ex_exc != EXC_NONE) && pipe_drained && !checkstop_r;

    ppc603e_except u_except (
        .exc           (ex_exc),
        .cur_pc        (id_ex_pc),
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
    logic [3:0] sr_raddr;
    assign sr_raddr = (id_ex_dec.sys_op == SYS_MFSRIN) ? ex_rb_fwd[31:28] : id_ex_dec.sr;

    ppc603e_spr #(
        .PVR_VAL (PVR_VAL)
    ) u_spr (
        .clk               (clk),
        .rst               (rst),
        .tb_tick           (tb_tick),
        .r_addr            (id_ex_dec.spr),
        .r_data            (spr_rdata),
        .tb_rdata          (tb_rdata),
        .sr_raddr          (sr_raddr),
        .sr_rdata          (sr_rdata),
        .msr_o             (msr),
        .cr_o              (cr),
        .xer_o             (xer),
        .lr_o              (lr),
        .ctr_o             (ctr),
        .srr0_o            (srr0),
        .srr1_o            (srr1),
        .hid0_o            (hid0),
        .iabr_o            (iabr),
        .ear_o             (ear),
        .rpa_o             (rpa),
        .dec_pending_o     (dec_pending),
        .spr_we            (mem_wb.valid && mem_wb.wr_spr),
        .spr_waddr         (mem_wb.spr_addr),
        .spr_wdata         (mem_wb.spr_val),
        .msr_we            (mem_wb.valid && mem_wb.wr_msr),
        .msr_wdata         (mem_wb.msr_val),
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
        .sr_wdata          (mem_wb.sr_val),
        .exc_take          (ex_take_exc),
        .exc_srr0          (exc_srr0),
        .exc_srr1          (exc_srr1),
        .exc_msr           (exc_msr),
        .exc_set_dar_dsisr (exc_set_dar_dsisr),
        .exc_dar           (lsu_align_dar),
        .exc_dsisr         (lsu_align_dsisr),
        .exc_clear_ice     (ex_take_exc && (ex_exc == EXC_SRESET)),
        .exc_set_tlb_spr   (1'b0),
        .exc_tlb_miss_ea   (32'd0),
        .exc_tlb_cmp       (32'd0),
        .exc_tlb_hash1     (32'd0),
        .exc_tlb_hash2     (32'd0),
        .exc_tlb_is_inst   (1'b0),
        .dec_ack           (ex_take_exc && (ex_exc == EXC_DEC))
    );

    // -------------------------------------------------------------------------
    // EX control: start multi-cycle units, stalls, redirects, next ex_mem
    // -------------------------------------------------------------------------
    logic is_md, is_lsu, is_rfi, is_fpu;
    assign is_md  = id_ex_valid && (id_ex_dec.unit == UNIT_MUL || id_ex_dec.unit == UNIT_DIV);
    assign is_lsu = id_ex_valid && (id_ex_dec.unit == UNIT_LSU);
    assign is_rfi = id_ex_valid && (id_ex_dec.unit == UNIT_SYS && id_ex_dec.sys_op == SYS_RFI);
    assign is_fpu = id_ex_valid && (id_ex_dec.unit == UNIT_FPU);

    // Start LSU/FPU only when older pipeline stages are drained (avoids RF write-port conflict
    // and guarantees exact precise exceptions and clean FPSCR state).
    logic ex_block_exec;
    assign ex_block_exec = ex_take_exc || async_irq_ok || trace_pending ||
                           iabr_hit || power_halt || checkstop_r || checkstop_enter ||
                           (!sreset_pend && mcp_pend && hid0[HID0_EMCP] && !msr[MSR_ME]);
    assign md_start  = is_md  && !md_started  && !ex_block_exec;
    assign lsu_start = is_lsu && !lsu_started && pipe_drained && !ex_block_exec;
    assign fpu_start = is_fpu && !fpu_started && pipe_drained && !ex_block_exec;

    // Stall EX while waiting for sync exception drain, POW halt, muldiv, FPU, or LSU completion.
    logic ex_stall;
    assign ex_stall = (id_ex_valid && !ex_take_exc) && (
        checkstop_r || checkstop_enter ||
        (power_halt && !async_irq_ok) ||
        (((id_ex_dec.unit == UNIT_EXC) || (id_ex_dec.unit == UNIT_ALU && alu_trap) ||
          trace_pending || iabr_hit) && !pipe_drained) ||
        (is_md  && !md_done) ||
        (is_fpu && !(fpu_started && fpu_done)) ||
        (is_lsu && !(lsu_started && lsu_done))
    );

    // FPR/FPSCR/CR1 scoreboard in ID: stall any FP consumer/producer while an older
    // FPR/FPSCR writer is in EX, MEM, or WB (no FP forwarding).
    logic fp_pipe_busy;
    assign fp_pipe_busy =
        (id_ex_valid && (id_ex_dec.wr_fpr || id_ex_dec.wr_fpscr || id_ex_dec.unit == UNIT_FPU)) ||
        (ex_mem.valid && (ex_mem.wr_fpr || ex_mem.wr_fpscr)) ||
        (mem_wb.valid && (mem_wb.wr_fpr || mem_wb.wr_fpscr));

    // Serialising instructions wait in ID until EX, MEM, WB are all empty.
    // Also hold ID while an MSR/SPR write is still propagating through MEM/WB so
    // decode observes the updated MSR and DEC/SPR state immediately.
    logic id_stall;
    assign id_stall = ex_stall ||
                      (ex_mem.valid && (ex_mem.wr_msr || ex_mem.wr_spr)) ||
                      (mem_wb.valid && (mem_wb.wr_msr || mem_wb.wr_spr)) ||
                      (if_id_valid && id_dec.is_serial && (id_ex_valid || ex_mem.valid || mem_wb.valid)) ||
                      (if_id_valid && (id_dec.rd_fpr || id_dec.rd_fpscr || id_dec.is_fp) && fp_pipe_busy) ||
                      (id_ex_valid && id_ex_dec.is_serial);

    // Branch / rfi / exception redirects.
    logic        ex_br_redir, ex_rfi_redir, ex_sync_redir;
    logic        ex_redirect;
    logic [31:0] ex_redir_pc;

    assign ex_br_redir   = id_ex_valid && !ex_take_exc && !ex_stall && (id_ex_dec.unit == UNIT_BR) && br_taken;
    assign ex_rfi_redir  = is_rfi && !ex_take_exc && !ex_stall && pipe_drained;
    // Also flush speculative fetches after mtmsr/isync so decoder sees new MSR immediately.
    assign ex_sync_redir = id_ex_valid && !ex_take_exc && !ex_stall && (id_ex_dec.unit == UNIT_SYS) &&
                           (id_ex_dec.sys_op == SYS_MTMSR || id_ex_dec.sys_op == SYS_SYNC);

    assign ex_redirect = ex_take_exc || ex_br_redir || ex_rfi_redir || ex_sync_redir;

    always_comb begin
        if (ex_take_exc)       ex_redir_pc = exc_vec_pc;
        else if (ex_rfi_redir) ex_redir_pc = {srr0[31:2], 2'b00};
        else if (ex_br_redir)  ex_redir_pc = {br_target[31:2], 2'b00};
        else                   ex_redir_pc = id_ex_pc + 32'd4;
    end

    // Build next ex_mem bundle.
    pipe_wb_t ex_out;
    always_comb begin
        logic [31:0] xer_next;
        logic [31:0] cr_next;
        logic [31:0] res_val;
        logic        wr_xer_n, wr_cr_n;

        ex_out      = '0;
        ex_out.pc   = id_ex_pc;
        ex_out.inst = id_ex_inst;
        xer_next    = xer_fwd;
        cr_next     = cr_fwd;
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
                        cr_next[31 - 4*int'(id_ex_dec.crf_d) -: 4] = alu_cmp_cr;
                        wr_cr_n = 1'b1;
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
                            cr_next[31 - 4*int'(id_ex_dec.crf_d) -: 4] =
                                cr_fwd[31 - 4*int'(id_ex_dec.crf_s) -: 4];
                            wr_cr_n = 1'b1;
                        end
                        CR_MCRXR: begin
                            cr_next[31 - 4*int'(id_ex_dec.crf_d) -: 4] = xer_fwd[31:28];
                            xer_next[31:28] = 4'b0000;
                            wr_cr_n  = 1'b1;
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
                            ex_out.wr_msr  = 1'b1;
                            ex_out.msr_val = ex_rs_fwd;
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
                                    ex_out.spr_val  = ex_rs_fwd;
                                end
                            endcase
                        end
                        SYS_MFTB: begin
                            ex_out.wr_rd  = 1'b1;
                            ex_out.rd     = id_ex_dec.rd;
                            ex_out.rd_val = tb_rdata;
                        end
                        SYS_RFI: begin
                            ex_out.wr_msr  = 1'b1;
                            // rfi always clears TGPR and POW (MPC603EUM p223: SRR1[14] is WAY).
                            ex_out.msr_val = (msr & ~(MSR_RFI_MASK | (32'd1 << MSR_TGPR) | (32'd1 << MSR_POW))) |
                                             (srr1 & MSR_RFI_MASK);
                        end
                        SYS_MFSR, SYS_MFSRIN: begin
                            ex_out.wr_rd  = 1'b1;
                            ex_out.rd     = id_ex_dec.rd;
                            ex_out.rd_val = sr_rdata;
                        end
                        SYS_MTSR: begin
                            ex_out.wr_sr   = 1'b1;
                            ex_out.sr_addr = id_ex_dec.sr;
                            ex_out.sr_val  = ex_rs_fwd;
                        end
                        SYS_MTSRIN: begin
                            ex_out.wr_sr   = 1'b1;
                            ex_out.sr_addr = ex_rb_fwd[31:28];
                            ex_out.sr_val  = ex_rs_fwd;
                        end
                        default: ;
                    endcase
                end

                UNIT_LSU: begin
                    // Loads/lmw/lsw* write rD directly via lsu_rf_we.
                    // Update forms write EA to rA here (passes through MEM/WB).
                    if (id_ex_dec.wr_ra) begin
                        ex_out.wr_ra  = 1'b1;
                        ex_out.ra     = id_ex_dec.ra;
                        ex_out.ra_val = lsu_ea;
                    end
                    if (id_ex_dec.lsu_op == LSU_STWCX && id_ex_dec.rc) begin
                        cr_next[31:28] = {2'b00, lsu_stwcx_ok, xer_fwd[31]};
                        wr_cr_n = 1'b1;
                    end
                end

                UNIT_FPU: begin
                    logic [31:0] eff_fpscr;
                    eff_fpscr = fpu_wr_fpscr ? fpu_fpscr_out : fpscr;
                    if (fpu_wr_fpr) begin
                        ex_out.wr_fpr  = 1'b1;
                        ex_out.fpr_rd  = id_ex_dec.rd;
                        ex_out.fpr_val = fpu_fpr_res;
                    end
                    if (fpu_wr_fpscr) begin
                        ex_out.wr_fpscr  = 1'b1;
                        ex_out.fpscr_val = fpu_fpscr_out;
                    end
                    if (fpu_wr_crf) begin
                        cr_next[31 - 4*int'(id_ex_dec.crf_d) -: 4] = fpu_crf_out;
                        wr_cr_n = 1'b1;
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
            if (wr_cr_n) begin
                ex_out.wr_cr  = 1'b1;
                ex_out.cr_val = cr_next;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Instruction fetch output signals (hold req/addr until ack)
    // -------------------------------------------------------------------------
    assign i_req  = i_active && !checkstop_r;
    assign i_addr = i_req_addr;

    // -------------------------------------------------------------------------
    // Pipeline sequential logic
    // -------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (rst) begin
            i_active      <= 1'b0;
            i_kill        <= 1'b0;
            i_req_addr    <= 30'h3FFC_0040; // 0xFFF0_0100 >> 2
            fetch_pc      <= 30'h3FFC_0040;
            redir_pending <= 1'b0;
            redir_pc      <= 30'h3FFC_0040;
            if_buf_valid  <= 1'b0;
            if_buf_pc     <= 32'd0;
            if_buf_inst   <= 32'd0;
            if_id_valid   <= 1'b0;
            if_id_pc      <= 32'd0;
            if_id_inst    <= 32'd0;
            id_ex_valid   <= 1'b0;
            id_ex_pc      <= 32'd0;
            id_ex_inst    <= 32'd0;
            id_ex_dec     <= '0;
            id_ex_ra_val  <= 32'd0;
            id_ex_rb_val  <= 32'd0;
            id_ex_rs_val  <= 32'd0;
            id_ex_fra_val <= 64'd0;
            id_ex_frb_val <= 64'd0;
            id_ex_frc_val <= 64'd0;
            fpscr         <= 32'd0;
            ex_mem        <= '0;
            mem_wb        <= '0;
            md_started    <= 1'b0;
            lsu_started   <= 1'b0;
            fpu_started   <= 1'b0;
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
            else if (mem_wb.valid && mem_wb.wr_msr && mem_wb.msr_val[MSR_POW] &&
                     (hid0[HID0_DOZE] || hid0[HID0_NAP] || hid0[HID0_SLEEP]))
                power_halt <= 1'b1;

            // Retire trace from WB stage.
            dbg_retire <= mem_wb.valid;
            dbg_pc     <= mem_wb.pc;
            dbg_inst   <= mem_wb.inst;

            // Update FPSCR in WB, or immediately when an FP-enabled trap fires.
            if (ex_take_exc && ex_exc == EXC_PROG_FP && fpu_wr_fpscr)
                fpscr <= fpu_fpscr_out;
            else if (mem_wb.valid && mem_wb.wr_fpscr)
                fpscr <= mem_wb.fpscr_val;

            // Advance MEM -> WB and EX -> MEM.
            mem_wb <= ex_mem;
            ex_mem <= ex_out;

            // Multi-cycle start flags.
            if (md_start)  md_started  <= 1'b1;
            if (lsu_start) lsu_started <= 1'b1;
            if (fpu_start) fpu_started <= 1'b1;
            if (ex_take_exc || (!ex_stall && id_ex_valid)) begin
                md_started  <= 1'b0;
                lsu_started <= 1'b0;
                fpu_started <= 1'b0;
            end

            // ID -> EX.
            if (ex_redirect) begin
                id_ex_valid <= 1'b0;
            end else if (!ex_stall) begin
                if (if_id_valid && !id_stall) begin
                    id_ex_valid   <= 1'b1;
                    id_ex_pc      <= if_id_pc;
                    id_ex_inst    <= if_id_inst;
                    id_ex_dec     <= id_dec;
                    id_ex_ra_val  <= rf_ra_data;
                    id_ex_rb_val  <= rf_rb_data;
                    id_ex_rs_val  <= rf_rs_data;
                    id_ex_fra_val <= fpr_ra_data;
                    id_ex_frb_val <= fpr_rb_data;
                    id_ex_frc_val <= fpr_rc_data;
                end else begin
                    id_ex_valid <= 1'b0;
                end
            end else begin
                // Refresh operand registers while EX waits (e.g. LSU drain) so values
                // retiring out of ex_mem/mem_wb are not lost.
                id_ex_ra_val <= ex_ra_fwd;
                id_ex_rb_val <= ex_rb_fwd;
                id_ex_rs_val <= ex_rs_fwd;
            end

            // IF / fetch buffer -> ID.
            if (ex_redirect) begin
                if_id_valid  <= 1'b0;
                if_buf_valid <= 1'b0;

                if (i_active && !i_ack) begin
                    // Keep i_req/i_addr stable until ack; discard response when it arrives.
                    i_kill        <= 1'b1;
                    redir_pending <= 1'b1;
                    redir_pc      <= ex_redir_pc[31:2];
                end else begin
                    // Either idle or ack arrived this cycle: start fetching target next cycle.
                    i_active      <= 1'b1;
                    i_kill        <= 1'b0;
                    i_req_addr    <= ex_redir_pc[31:2];
                    fetch_pc      <= ex_redir_pc[31:2] + 30'd1;
                    redir_pending <= 1'b0;
                end
            end else begin
                logic id_can_take;
                logic fed_id;
                id_can_take = !if_id_valid || !id_stall;
                fed_id      = 1'b0;

                // Drain 1-entry buffer into ID first.
                if (if_buf_valid && id_can_take) begin
                    if_id_valid  <= 1'b1;
                    if_id_pc     <= if_buf_pc;
                    if_id_inst   <= if_buf_inst;
                    if_buf_valid <= 1'b0;
                    fed_id       = 1'b1;
                end else if (id_can_take && !id_stall && if_id_valid) begin
                    if_id_valid <= 1'b0;
                end

                // Handle instruction bus handshake.
                if (i_active) begin
                    if (i_ack) begin
                        if (i_kill) begin
                            // Discarded response to pre-redirect fetch; start redirected fetch now.
                            i_kill        <= 1'b0;
                            redir_pending <= 1'b0;
                            i_active      <= 1'b1;
                            i_req_addr    <= redir_pc;
                            fetch_pc      <= redir_pc + 30'd1;
                        end else begin
                            // Valid instruction arrived.
                            if (id_can_take && !fed_id) begin
                                if_id_valid <= 1'b1;
                                if_id_pc    <= {i_req_addr, 2'b00};
                                if_id_inst  <= i_rdata;
                                i_active    <= 1'b1;
                                i_req_addr  <= fetch_pc;
                                fetch_pc    <= fetch_pc + 30'd1;
                            end else if (!if_buf_valid || fed_id) begin
                                if_buf_valid <= 1'b1;
                                if_buf_pc    <= {i_req_addr, 2'b00};
                                if_buf_inst  <= i_rdata;
                                i_active     <= 1'b0;
                            end
                        end
                    end
                end else if (!if_buf_valid || fed_id) begin
                    i_active   <= 1'b1;
                    i_kill     <= 1'b0;
                    i_req_addr <= fetch_pc;
                    fetch_pc   <= fetch_pc + 30'd1;
                end
            end
            end
        end
    end

endmodule
