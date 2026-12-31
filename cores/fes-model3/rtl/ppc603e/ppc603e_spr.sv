// SPDX-License-Identifier: GPL-3.0-or-later
// PowerPC 603e SPR bank, timebase, decrementer, MSR, BAT/SR storage.

module ppc603e_spr
    import ppc603e_pkg::*;
#(
    parameter logic [31:0] PVR_VAL        = DEFAULT_PVR,
    parameter logic [31:0] STEP15_PVR_VAL = STEP15_PVR
) (
    input  logic        clk,
    input  logic        rst,
    input  logic        tb_tick,
    input  logic        step15,
    input  logic        step20 = 1'b0,

    // Read interface
    input  logic [9:0]  r_addr,
    output logic [31:0] r_data,
    output logic [31:0] tb_rdata,

    // Direct state outputs
    output logic [31:0] msr_o,
    output logic [31:0] cr_o,
    output logic [31:0] xer_o,
    output logic [31:0] lr_o,
    output logic [31:0] ctr_o,
    output logic [31:0] srr0_o,
    output logic [31:0] srr1_o,
    output logic [31:0] dar_o,
    output logic [31:0] dsisr_o,
    output logic [31:0] hid0_o,
    output logic [31:0] iabr_o,
    output logic [31:0] ear_o,
    output logic [31:0] rpa_o,
    output logic [31:0] sdr1_o,
    output logic [31:0] dcmp_o,
    output logic [31:0] icmp_o,
    output logic [3:0][31:0] ibat_u_o,
    output logic [3:0][31:0] ibat_l_o,
    output logic [3:0][31:0] dbat_u_o,
    output logic [3:0][31:0] dbat_l_o,
    input  logic [3:0]  sr_instr_addr,
    output logic [31:0] sr_instr,
    input  logic [3:0]  sr_fault_addr,
    output logic [23:0] sr_fault_vsid,
    input  logic [3:0]  sr_move_addr,
    output logic [31:0] sr_move_q,
    input  logic [3:0]  sr_lsu_addr,
    output logic [31:0] sr_lsu,
    output logic [15:0] sr_direct,
    output logic        dec_pending_o,
    output logic        icfi_pulse_o,
    output logic        dcfi_pulse_o,

    // Commit writes
    input  logic        spr_we,
    input  logic [9:0]  spr_waddr,
    input  logic [31:0] spr_wdata,

    input  logic        msr_we,
    input  logic [31:0] msr_wdata,

    input  logic        cr_we,
    input  logic [31:0] cr_wdata,

    input  logic        xer_we,
    input  logic [31:0] xer_wdata,

    input  logic        lr_we,
    input  logic [31:0] lr_wdata,

    input  logic        ctr_we,
    input  logic [31:0] ctr_wdata,

    input  logic        sr_we,
    input  logic [3:0]  sr_waddr,
    input  logic [31:0] sr_wdata,

    // Exception entry update
    input  logic        exc_take,
    input  logic [31:0] exc_srr0,
    input  logic [31:0] exc_srr1,
    input  logic [31:0] exc_msr,
    input  logic        exc_set_dar_dsisr,
    input  logic [31:0] exc_dar,
    input  logic [31:0] exc_dsisr,
    input  logic        exc_clear_ice,
    input  logic        exc_set_tlb_spr,
    input  logic [31:0] exc_tlb_miss_ea,
    input  logic [31:0] exc_tlb_cmp,
    input  logic [31:0] exc_tlb_hash1,
    input  logic [31:0] exc_tlb_hash2,
    input  logic        exc_tlb_is_inst,
    input  logic        dec_ack
);

    logic [31:0] msr, cr, xer, lr, ctr;
    logic [31:0] dsisr, dar, dec_reg, sdr1, srr0, srr1;
    logic        dec_pend;
    logic [31:0] tbl, tbu;
    logic [31:0] ibat_u [0:3], ibat_l [0:3];
    logic [31:0] dbat_u [0:3], dbat_l [0:3];
    logic [31:0] hid0;
    logic [31:0] dmiss, dcmp, hash1, hash2, imiss, icmp, rpa, iabr, ear;
    // Give each translator its own segment memory. Only the T bits are
    // needed for checking a second segment during a spanning access.
    // Mask stale memory contents on reset, including a warm reset.
    // MLABs cannot provide old data on a same-address read/write.
    // Delay the physical write by one cycle and forward that entry
    // on every read port for the whole write cycle. The architectural
    // value still changes at the original commit edge.
    logic [15:0] sr_valid;
    logic sr_commit;
    logic [3:0] sr_index;
    logic [31:0] sr_value;
    always_ff @(posedge clk) begin
        sr_commit <= !rst && sr_we;
        sr_index <= sr_waddr;
        sr_value <= sr_wdata;
    end

    wire [2:0][3:0] sr_number = {sr_lsu_addr, sr_fault_addr, sr_instr_addr};
    wire [2:0][31:0] segment;
    for (genvar i = 0; i < 3; ++i) begin : gen_segment
        (* ramstyle = "MLAB, no_rw_check" *) logic [31:0] sr [0:15];
        always_ff @(posedge clk) begin
            if (sr_commit) sr[sr_index] <= sr_value;
        end
        wire [3:0] number = sr_number[i];
        assign segment[i] = sr_commit && number == sr_index ? sr_value :
                            sr_valid[number] ? sr[number] : 32'd0;
    end
    assign sr_instr      = segment[0];
    assign sr_fault_vsid = segment[1][23:0];
    assign sr_lsu        = segment[2];

    // The full-width read for mfsr/mfsrin has a combinational address
    // from EX. Register its result for MEM so this copy can use an MLAB.
    (* ramstyle = "MLAB, no_rw_check" *) logic [31:0] sr_moves [0:15];
    always_ff @(posedge clk) begin
        if (sr_commit) sr_moves[sr_index] <= sr_value;
        if (sr_commit && sr_move_addr == sr_index) sr_move_q <= sr_value;
        else sr_move_q <= sr_valid[sr_move_addr] ? sr_moves[sr_move_addr] : 32'd0;
    end

    assign msr_o         = msr;
    assign cr_o          = cr;
    assign xer_o         = xer;
    assign lr_o          = lr;
    assign ctr_o         = ctr;
    assign srr0_o        = srr0;
    assign srr1_o        = srr1;
    assign dar_o         = dar;
    assign dsisr_o       = dsisr;
    assign hid0_o        = hid0;
    assign iabr_o        = iabr;
    assign ear_o         = ear;
    assign rpa_o         = rpa;
    assign sdr1_o        = sdr1;
    assign dcmp_o        = dcmp;
    assign icmp_o        = icmp;
    always_comb begin
        for (int i = 0; i < 4; i++) begin
            ibat_u_o[i] = ibat_u[i];
            ibat_l_o[i] = ibat_l[i];
            dbat_u_o[i] = dbat_u[i];
            dbat_l_o[i] = dbat_l[i];
        end
    end
    // MPC603EUM: decrementer exception is requested on 0->1 transition of DEC[0] (MSB).
    assign dec_pending_o = dec_pend;
    assign icfi_pulse_o  = spr_we && (spr_waddr == SPR_HID0) && spr_wdata[HID0_ICFI];
    assign dcfi_pulse_o  = spr_we && (spr_waddr == SPR_HID0) && spr_wdata[HID0_DCFI];

    assign tb_rdata = (r_addr == SPR_TBU_R) ? tbu : tbl;

    // Registers written only by mtspr share one readback port. Keep
    // the direct BAT and control outputs for parallel translation and
    // let synthesis omit bits only mfspr observes. SPRGs and HID1
    // need no other storage. Reset validity, including on warm reset.
    function automatic logic [5:0] readback_slot(input logic [9:0] n);
        if (n[9:4] == SPR_IBAT0U[9:4])
            readback_slot = {2'b10, n[3:0]};
        else case (n)
            SPR_SPRG0, SPR_SPRG1, SPR_SPRG2, SPR_SPRG3:
                       readback_slot = {4'b1100, n[1:0]};
            SPR_SDR1:  readback_slot = 6'd52;
            SPR_EAR:   readback_slot = 6'd53;
            SPR_RPA:   readback_slot = 6'd54;
            SPR_IABR:  readback_slot = 6'd55;
            SPR_HID1:  readback_slot = 6'd56;
            default:   readback_slot = 6'd0;
        endcase
    endfunction
    (* ramstyle = "MLAB, no_rw_check" *) logic [31:0] readback [0:31];
    logic [31:0] written;
    wire [5:0] wslot = readback_slot(spr_waddr);
    wire [5:0] rslot = readback_slot(r_addr);
    logic commit;
    logic [4:0] index_q;
    logic [31:0] value_q;
    always_ff @(posedge clk) begin
        if (rst) written <= '0;
        else if (spr_we && wslot[5]) written[wslot[4:0]] <= 1'b1;
        commit <= !rst && spr_we && wslot[5];
        index_q <= wslot[4:0];
        value_q <= spr_wdata;
        if (commit) readback[index_q] <= value_q;
    end
    wire [31:0] slot_value = commit && rslot[4:0] == index_q ? value_q : readback[rslot[4:0]];

    always_comb begin
        r_data = 32'd0;
        unique case (r_addr)
            SPR_XER:    r_data = xer;
            SPR_LR:     r_data = lr;
            SPR_CTR:    r_data = ctr;
            SPR_DSISR:  r_data = dsisr;
            SPR_DAR:    r_data = dar;
            SPR_DEC:    r_data = dec_reg;
            SPR_SRR0:   r_data = srr0;
            SPR_SRR1:   r_data = srr1;
            SPR_PVR:    r_data = (step15 && !step20) ? STEP15_PVR_VAL : PVR_VAL;
            SPR_HID1:   r_data = (rslot[5] && written[rslot[4:0]]) ? slot_value :
                                 (step20 ? 32'h6000_0000 :
                                  (step15 ? 32'hC000_0000 : 32'h0000_0000));
            SPR_DMISS:  r_data = dmiss;
            SPR_DCMP:   r_data = dcmp;
            SPR_HASH1:  r_data = hash1;
            SPR_HASH2:  r_data = hash2;
            SPR_IMISS:  r_data = imiss;
            SPR_ICMP:   r_data = icmp;
            SPR_HID0:   r_data = hid0;
            default:    r_data = rslot[5] && written[rslot[4:0]] ? slot_value : 32'd0;
        endcase
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            msr     <= MSR_RESET;
            cr      <= 32'd0;
            xer     <= 32'd0;
            lr      <= 32'd0;
            ctr     <= 32'd0;
            dsisr    <= 32'd0;
            dar      <= 32'd0;
            dec_reg  <= 32'h7FFF_FFFF; // undefined at reset per MPC603EUM; avoid immediate wrap
            dec_pend <= 1'b0;
            sdr1    <= 32'd0;
            srr0    <= 32'd0;
            srr1    <= 32'd0;
            tbl     <= 32'd0;
            tbu     <= 32'd0;
            hid0    <= 32'd0;
            dmiss   <= 32'd0;
            dcmp    <= 32'd0;
            hash1   <= 32'd0;
            hash2   <= 32'd0;
            imiss   <= 32'd0;
            icmp    <= 32'd0;
            rpa     <= 32'd0;
            iabr    <= 32'd0;
            ear     <= 32'd0;
            for (int i = 0; i < 4; i++) begin
                ibat_u[i] <= 32'd0;
                ibat_l[i] <= 32'd0;
                dbat_u[i] <= 32'd0;
                dbat_l[i] <= 32'd0;
            end
            sr_valid  <= '0;
            sr_direct <= '0;
        end else begin
            // Timebase & decrementer advance on tb_tick (writes below take priority).
            if (dec_ack) dec_pend <= 1'b0;
            if (tb_tick) begin
                logic [31:0] dec_next;
                dec_next = dec_reg - 32'd1;
                dec_reg <= dec_next;
                if (!dec_reg[31] && dec_next[31])
                    dec_pend <= 1'b1;
                if (tbl == 32'hFFFF_FFFF) begin
                    tbl <= 32'd0;
                    tbu <= tbu + 32'd1;
                end else begin
                    tbl <= tbl + 32'd1;
                end
            end

            if (cr_we)  cr  <= cr_wdata;
            if (xer_we) xer <= xer_wdata;
            if (lr_we)  lr  <= lr_wdata;
            if (ctr_we) ctr <= ctr_wdata;
            if (msr_we) msr <= (msr_wdata & MSR_WRITE_MASK);
            if (sr_we) begin
                sr_valid[sr_waddr]  <= 1'b1;
                sr_direct[sr_waddr] <= sr_wdata[31];
            end

            if (spr_we) begin
                unique case (spr_waddr)
                    SPR_XER:    xer       <= spr_wdata & 32'hE000_007F;
                    SPR_LR:     lr        <= spr_wdata;
                    SPR_CTR:    ctr       <= spr_wdata;
                    SPR_DSISR:  dsisr     <= spr_wdata;
                    SPR_DAR:    dar       <= spr_wdata;
                    SPR_DEC:    dec_reg   <= spr_wdata;
                    SPR_SDR1:   sdr1      <= spr_wdata;
                    SPR_SRR0:   srr0      <= spr_wdata;
                    SPR_SRR1:   srr1      <= spr_wdata;
                    SPR_TBL_W, SPR_TBL_R: tbl <= spr_wdata;
                    SPR_TBU_W, SPR_TBU_R: tbu <= spr_wdata;
                    SPR_IBAT0U: ibat_u[0] <= spr_wdata;
                    SPR_IBAT0L: ibat_l[0] <= spr_wdata;
                    SPR_IBAT1U: ibat_u[1] <= spr_wdata;
                    SPR_IBAT1L: ibat_l[1] <= spr_wdata;
                    SPR_IBAT2U: ibat_u[2] <= spr_wdata;
                    SPR_IBAT2L: ibat_l[2] <= spr_wdata;
                    SPR_IBAT3U: ibat_u[3] <= spr_wdata;
                    SPR_IBAT3L: ibat_l[3] <= spr_wdata;
                    SPR_DBAT0U: dbat_u[0] <= spr_wdata;
                    SPR_DBAT0L: dbat_l[0] <= spr_wdata;
                    SPR_DBAT1U: dbat_u[1] <= spr_wdata;
                    SPR_DBAT1L: dbat_l[1] <= spr_wdata;
                    SPR_DBAT2U: dbat_u[2] <= spr_wdata;
                    SPR_DBAT2L: dbat_l[2] <= spr_wdata;
                    SPR_DBAT3U: dbat_u[3] <= spr_wdata;
                    SPR_DBAT3L: dbat_l[3] <= spr_wdata;
                    SPR_EAR:    ear       <= spr_wdata;
                    SPR_RPA:    rpa       <= spr_wdata;
                    SPR_HID0:   hid0      <= spr_wdata;
                    SPR_IABR:   iabr      <= spr_wdata;
                    // DMISS/DCMP/HASH1/HASH2/IMISS/ICMP: mtspr accepted as no-op
                    // (MPC603EUM p224 says read-only; p84 says R/W).
                    default: ;
                endcase
            end

            if (exc_take) begin
                srr0 <= exc_srr0;
                srr1 <= exc_srr1;
                msr  <= exc_msr;
                if (exc_set_dar_dsisr) begin
                    dar   <= exc_dar;
                    dsisr <= exc_dsisr;
                end
                if (exc_clear_ice)
                    hid0[HID0_ICE] <= 1'b0;
                if (exc_set_tlb_spr) begin
                    hash1 <= exc_tlb_hash1;
                    hash2 <= exc_tlb_hash2;
                    if (exc_tlb_is_inst) begin
                        imiss <= exc_tlb_miss_ea;
                        icmp  <= exc_tlb_cmp;
                    end else begin
                        dmiss <= exc_tlb_miss_ea;
                        dcmp  <= exc_tlb_cmp;
                    end
                end
            end
        end
    end

endmodule
