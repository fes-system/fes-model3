// SPDX-License-Identifier: GPL-3.0-or-later
// Combinational decoder for the PowerPC 603e integer instruction set.

module ppc603e_decode
    import ppc603e_pkg::*;
    import ppc603e_fp_pkg::*;
(
    input  logic [31:0] inst,
    input  logic [31:0] msr,
    input  logic [31:0] spr_valid_mask_unused, // reserved for future extension
    output dec_t        dec
);

    logic [5:0] opcd;
    logic [4:0] rd, ra, rb;
    logic [9:0] xo10;
    logic [8:0] xo9;
    logic       oe, rc, lk, aa;
    logic [9:0] spr_num;
    logic       priv_mode;
    logic       fp_en;

    assign opcd      = inst[31:26];
    assign rd        = inst[25:21];
    assign ra        = inst[20:16];
    assign rb        = inst[15:11];
    assign xo10      = inst[10:1];
    assign xo9       = inst[9:1];
    assign oe        = inst[10];
    assign rc        = inst[0];
    assign lk        = inst[0];
    assign aa        = inst[1];
    assign spr_num   = {inst[15:11], inst[20:16]};
    assign priv_mode = msr[MSR_PR];
    assign fp_en     = msr[MSR_FP];

    // Supervisor SPRs have PPC spr[5] = 1 (Verilog bit 4 of decoded spr_num).
    logic spr_is_priv;
    assign spr_is_priv = spr_num[4];

    function automatic logic is_known_mfspr(input logic [9:0] s);
        unique case (s)
            SPR_XER, SPR_LR, SPR_CTR,
            SPR_DSISR, SPR_DAR, SPR_DEC, SPR_SDR1, SPR_SRR0, SPR_SRR1,
            SPR_SPRG0, SPR_SPRG1, SPR_SPRG2, SPR_SPRG3, SPR_PVR,
            SPR_IBAT0U, SPR_IBAT0L, SPR_IBAT1U, SPR_IBAT1L,
            SPR_IBAT2U, SPR_IBAT2L, SPR_IBAT3U, SPR_IBAT3L,
            SPR_DBAT0U, SPR_DBAT0L, SPR_DBAT1U, SPR_DBAT1L,
            SPR_DBAT2U, SPR_DBAT2L, SPR_DBAT3U, SPR_DBAT3L,
            SPR_EAR, SPR_DMISS, SPR_DCMP, SPR_HASH1, SPR_HASH2,
            SPR_IMISS, SPR_ICMP, SPR_RPA,
            SPR_HID0, SPR_HID1, SPR_IABR:
                is_known_mfspr = 1'b1;
            default:
                is_known_mfspr = 1'b0;
        endcase
    endfunction

    function automatic logic is_known_mtspr(input logic [9:0] s);
        unique case (s)
            SPR_XER, SPR_LR, SPR_CTR,
            SPR_DSISR, SPR_DAR, SPR_DEC, SPR_SDR1, SPR_SRR0, SPR_SRR1,
            SPR_SPRG0, SPR_SPRG1, SPR_SPRG2, SPR_SPRG3,
            // MPC603e/Supermodel quirk: Sega Bass Fishing Deluxe (bassdx)
            // writes TBL via SPR 268 (SPR_TBL_R).
            SPR_TBL_W, SPR_TBU_W, SPR_TBL_R, SPR_TBU_R,
            SPR_IBAT0U, SPR_IBAT0L, SPR_IBAT1U, SPR_IBAT1L,
            SPR_IBAT2U, SPR_IBAT2L, SPR_IBAT3U, SPR_IBAT3L,
            SPR_DBAT0U, SPR_DBAT0L, SPR_DBAT1U, SPR_DBAT1L,
            SPR_DBAT2U, SPR_DBAT2L, SPR_DBAT3U, SPR_DBAT3L,
            SPR_EAR, SPR_DMISS, SPR_DCMP, SPR_HASH1, SPR_HASH2,
            SPR_IMISS, SPR_ICMP, SPR_RPA,
            SPR_HID0, SPR_HID1, SPR_IABR:
                is_known_mtspr = 1'b1;
            default:
                is_known_mtspr = 1'b0;
        endcase
    endfunction

    always_comb begin
        dec = '0;
        dec.unit    = UNIT_EXC;
        dec.dec_exc = EXC_PROG_ILL;
        dec.rd      = rd;
        dec.rs      = rd;
        dec.ra      = ra;
        dec.rb      = rb;
        dec.sh      = inst[15:11];
        dec.mb      = inst[10:6];
        dec.me      = inst[5:1];
        dec.bo      = inst[25:21];
        dec.bi      = inst[20:16];
        dec.crf_d   = inst[25:23];
        dec.crf_s   = inst[20:18];
        dec.crm     = inst[19:12];
        dec.spr     = spr_num;
        dec.sr      = inst[19:16];
        dec.frc     = inst[10:6];
        dec.imm     = {{16{inst[15]}}, inst[15:0]};

        unique case (opcd)
            // twi TO, rA, SIMM
            6'd3: begin
                dec.unit    = UNIT_ALU;
                dec.dec_exc = EXC_NONE;
                dec.alu_op  = ALU_TRAP;
                dec.use_ra  = 1'b1;
                dec.use_imm = 1'b1;
            end

            // mulli rD, rA, SIMM
            6'd7: begin
                dec.unit    = UNIT_MUL;
                dec.dec_exc = EXC_NONE;
                dec.md_op   = MD_MULLI;
                dec.use_ra  = 1'b1;
                dec.use_imm = 1'b1;
                dec.wr_rd   = 1'b1;
            end

            // subfic rD, rA, SIMM
            6'd8: begin
                dec.unit    = UNIT_ALU;
                dec.dec_exc = EXC_NONE;
                dec.alu_op  = ALU_SUBFC;
                dec.use_ra  = 1'b1;
                dec.use_imm = 1'b1;
                dec.wr_rd   = 1'b1;
                dec.wr_ca   = 1'b1;
            end

            // cmpli crfD, L, rA, UIMM (L=0 for 32-bit; L=1 illegal on 32-bit PPC)
            6'd10: begin
                if (inst[21] == 1'b0) begin
                    dec.unit      = UNIT_ALU;
                    dec.dec_exc   = EXC_NONE;
                    dec.alu_op    = ALU_CMPL;
                    dec.imm       = {16'd0, inst[15:0]};
                    dec.use_ra    = 1'b1;
                    dec.use_imm   = 1'b1;
                    dec.wr_cr_fld = 1'b1;
                    dec.rd_xer    = 1'b1;
                end
            end

            // cmpi crfD, L, rA, SIMM
            6'd11: begin
                if (inst[21] == 1'b0) begin
                    dec.unit      = UNIT_ALU;
                    dec.dec_exc   = EXC_NONE;
                    dec.alu_op    = ALU_CMP;
                    dec.use_ra    = 1'b1;
                    dec.use_imm   = 1'b1;
                    dec.wr_cr_fld = 1'b1;
                    dec.rd_xer    = 1'b1;
                end
            end

            // addic / addic. rD, rA, SIMM
            6'd12, 6'd13: begin
                dec.unit    = UNIT_ALU;
                dec.dec_exc = EXC_NONE;
                dec.alu_op  = ALU_ADDC;
                dec.use_ra  = 1'b1;
                dec.use_imm = 1'b1;
                dec.wr_rd   = 1'b1;
                dec.wr_ca   = 1'b1;
                dec.rc      = (opcd == 6'd13);
                dec.rd_xer  = (opcd == 6'd13);
            end

            // addi rD, rA, SIMM
            6'd14: begin
                dec.unit    = UNIT_ALU;
                dec.dec_exc = EXC_NONE;
                dec.alu_op  = ALU_ADD;
                dec.use_ra  = 1'b1;
                dec.ra_zero = 1'b1;
                dec.use_imm = 1'b1;
                dec.wr_rd   = 1'b1;
            end

            // addis rD, rA, SIMM
            6'd15: begin
                dec.unit    = UNIT_ALU;
                dec.dec_exc = EXC_NONE;
                dec.alu_op  = ALU_ADD;
                dec.imm     = {inst[15:0], 16'd0};
                dec.use_ra  = 1'b1;
                dec.ra_zero = 1'b1;
                dec.use_imm = 1'b1;
                dec.wr_rd   = 1'b1;
            end

            // bc BO, BI, target
            6'd16: begin
                dec.unit    = UNIT_BR;
                dec.dec_exc = EXC_NONE;
                dec.br_op   = BR_BC;
                dec.imm     = {{16{inst[15]}}, inst[15:2], 2'b00};
                dec.aa      = aa;
                dec.lk      = lk;
                dec.wr_lr   = lk;
                dec.rd_cr   = !inst[25]; // !BO[0]
                dec.rd_ctr  = !inst[23]; // !BO[2]
                dec.wr_ctr  = !inst[23];
            end

            // sc
            6'd17: begin
                if (inst[1]) begin
                    dec.unit    = UNIT_EXC;
                    dec.dec_exc = EXC_SC;
                end
            end

            // b target
            6'd18: begin
                dec.unit    = UNIT_BR;
                dec.dec_exc = EXC_NONE;
                dec.br_op   = BR_B;
                dec.imm     = {{6{inst[25]}}, inst[25:2], 2'b00};
                dec.aa      = aa;
                dec.lk      = lk;
                dec.wr_lr   = lk;
            end

            // Group 19: CR logical, mcrf, bclr, bcctr, rfi, isync
            6'd19: begin
                unique case (xo10)
                    10'd0: begin // mcrf
                        dec.unit      = UNIT_CR;
                        dec.dec_exc   = EXC_NONE;
                        dec.cr_op     = CR_MCRF;
                        dec.wr_cr_fld = 1'b1;
                        dec.rd_cr     = 1'b1;
                    end
                    10'd16: begin // bclr
                        dec.unit    = UNIT_BR;
                        dec.dec_exc = EXC_NONE;
                        dec.br_op   = BR_BCLR;
                        dec.lk      = lk;
                        dec.wr_lr   = lk;
                        dec.rd_lr   = 1'b1;
                        dec.rd_cr   = !inst[25];
                        dec.rd_ctr  = !inst[23];
                        dec.wr_ctr  = !inst[23];
                    end
                    10'd528: begin // bcctr
                        dec.unit    = UNIT_BR;
                        dec.dec_exc = EXC_NONE;
                        dec.br_op   = BR_BCCTR;
                        dec.lk      = lk;
                        dec.wr_lr   = lk;
                        dec.rd_ctr  = 1'b1;
                        dec.rd_cr   = !inst[25];
                    end
                    10'd50: begin // rfi
                        if (priv_mode) begin
                            dec.unit    = UNIT_EXC;
                            dec.dec_exc = EXC_PROG_PRV;
                        end else begin
                            dec.unit      = UNIT_SYS;
                            dec.dec_exc   = EXC_NONE;
                            dec.sys_op    = SYS_RFI;
                            dec.is_serial = 1'b1;
                        end
                    end
                    10'd150: begin // isync
                        dec.unit      = UNIT_SYS;
                        dec.dec_exc   = EXC_NONE;
                        dec.sys_op    = SYS_SYNC;
                        dec.is_serial = 1'b1;
                    end
                    10'd33:  begin dec.unit = UNIT_CR; dec.dec_exc = EXC_NONE; dec.cr_op = CR_NOR;  dec.wr_cr_bit = 1'b1; dec.rd_cr = 1'b1; end
                    10'd129: begin dec.unit = UNIT_CR; dec.dec_exc = EXC_NONE; dec.cr_op = CR_ANDC; dec.wr_cr_bit = 1'b1; dec.rd_cr = 1'b1; end
                    10'd193: begin dec.unit = UNIT_CR; dec.dec_exc = EXC_NONE; dec.cr_op = CR_XOR;  dec.wr_cr_bit = 1'b1; dec.rd_cr = 1'b1; end
                    10'd225: begin dec.unit = UNIT_CR; dec.dec_exc = EXC_NONE; dec.cr_op = CR_NAND; dec.wr_cr_bit = 1'b1; dec.rd_cr = 1'b1; end
                    10'd257: begin dec.unit = UNIT_CR; dec.dec_exc = EXC_NONE; dec.cr_op = CR_AND;  dec.wr_cr_bit = 1'b1; dec.rd_cr = 1'b1; end
                    10'd289: begin dec.unit = UNIT_CR; dec.dec_exc = EXC_NONE; dec.cr_op = CR_EQV;  dec.wr_cr_bit = 1'b1; dec.rd_cr = 1'b1; end
                    10'd417: begin dec.unit = UNIT_CR; dec.dec_exc = EXC_NONE; dec.cr_op = CR_ORC;  dec.wr_cr_bit = 1'b1; dec.rd_cr = 1'b1; end
                    10'd449: begin dec.unit = UNIT_CR; dec.dec_exc = EXC_NONE; dec.cr_op = CR_OR;   dec.wr_cr_bit = 1'b1; dec.rd_cr = 1'b1; end
                    default: ;
                endcase
            end

            // rlwimi rA, rS, SH, MB, ME
            6'd20: begin
                dec.unit    = UNIT_ROT;
                dec.dec_exc = EXC_NONE;
                dec.rot_op  = ROT_RLWIMI;
                dec.rd      = ra;      // destination is rA
                dec.use_rs  = 1'b1;
                dec.use_ra  = 1'b1;
                dec.wr_rd   = 1'b1;
                dec.rc      = rc;
                dec.rd_xer  = rc;
            end

            // rlwinm rA, rS, SH, MB, ME
            6'd21: begin
                dec.unit    = UNIT_ROT;
                dec.dec_exc = EXC_NONE;
                dec.rot_op  = ROT_RLWINM;
                dec.rd      = ra;
                dec.use_rs  = 1'b1;
                dec.wr_rd   = 1'b1;
                dec.rc      = rc;
                dec.rd_xer  = rc;
            end

            // rlwnm rA, rS, rB, MB, ME
            6'd23: begin
                dec.unit    = UNIT_ROT;
                dec.dec_exc = EXC_NONE;
                dec.rot_op  = ROT_RLWNM;
                dec.rd      = ra;
                dec.use_rs  = 1'b1;
                dec.use_rb  = 1'b1;
                dec.wr_rd   = 1'b1;
                dec.rc      = rc;
                dec.rd_xer  = rc;
            end

            // ori, oris, xori, xoris, andi., andis.
            6'd24, 6'd25, 6'd26, 6'd27, 6'd28, 6'd29: begin
                dec.unit    = UNIT_ALU;
                dec.dec_exc = EXC_NONE;
                dec.rd      = ra;      // destination is rA
                dec.use_rs  = 1'b1;
                dec.use_imm = 1'b1;
                dec.wr_rd   = 1'b1;
                if (opcd == 6'd25 || opcd == 6'd27 || opcd == 6'd29)
                    dec.imm = {inst[15:0], 16'd0};
                else
                    dec.imm = {16'd0, inst[15:0]};
                unique case (opcd)
                    6'd24, 6'd25: dec.alu_op = ALU_OR;
                    6'd26, 6'd27: dec.alu_op = ALU_XOR;
                    default: begin
                        dec.alu_op = ALU_AND;
                        dec.rc     = 1'b1;
                        dec.rd_xer = 1'b1;
                    end
                endcase
            end

            // Primary 31: extended integer, LSU indexed, SPR, CR, cache, sync
            6'd31: begin
                unique case (xo10)
                    10'd0: begin // cmp
                        if (inst[21] == 1'b0) begin
                            dec.unit      = UNIT_ALU;
                            dec.dec_exc   = EXC_NONE;
                            dec.alu_op    = ALU_CMP;
                            dec.use_ra    = 1'b1;
                            dec.use_rb    = 1'b1;
                            dec.wr_cr_fld = 1'b1;
                            dec.rd_xer    = 1'b1;
                        end
                    end
                    10'd32: begin // cmpl
                        if (inst[21] == 1'b0) begin
                            dec.unit      = UNIT_ALU;
                            dec.dec_exc   = EXC_NONE;
                            dec.alu_op    = ALU_CMPL;
                            dec.use_ra    = 1'b1;
                            dec.use_rb    = 1'b1;
                            dec.wr_cr_fld = 1'b1;
                            dec.rd_xer    = 1'b1;
                        end
                    end
                    10'd4: begin // tw
                        dec.unit    = UNIT_ALU;
                        dec.dec_exc = EXC_NONE;
                        dec.alu_op  = ALU_TRAP;
                        dec.use_ra  = 1'b1;
                        dec.use_rb  = 1'b1;
                    end
                    10'd11: begin // mulhwu
                        dec.unit    = UNIT_MUL;
                        dec.dec_exc = EXC_NONE;
                        dec.md_op   = MD_MULHWU;
                        dec.use_ra  = 1'b1;
                        dec.use_rb  = 1'b1;
                        dec.wr_rd   = 1'b1;
                        dec.rc      = rc;
                        dec.rd_xer  = rc;
                    end
                    10'd75: begin // mulhw
                        dec.unit    = UNIT_MUL;
                        dec.dec_exc = EXC_NONE;
                        dec.md_op   = MD_MULHW;
                        dec.use_ra  = 1'b1;
                        dec.use_rb  = 1'b1;
                        dec.wr_rd   = 1'b1;
                        dec.rc      = rc;
                        dec.rd_xer  = rc;
                    end
                    10'd19: begin // mfcr
                        dec.unit    = UNIT_CR;
                        dec.dec_exc = EXC_NONE;
                        dec.cr_op   = CR_MFCR;
                        dec.wr_rd   = 1'b1;
                        dec.rd_cr   = 1'b1;
                    end
                    10'd144: begin // mtcrf
                        dec.unit      = UNIT_CR;
                        dec.dec_exc   = EXC_NONE;
                        dec.cr_op     = CR_MTCRF;
                        dec.use_rs    = 1'b1;
                        dec.wr_cr_all = 1'b1;
                        dec.rd_cr     = 1'b1;
                    end
                    10'd512: begin // mcrxr
                        dec.unit      = UNIT_CR;
                        dec.dec_exc   = EXC_NONE;
                        dec.cr_op     = CR_MCRXR;
                        dec.wr_cr_fld = 1'b1;
                        dec.rd_xer    = 1'b1;
                    end
                    10'd83: begin // mfmsr
                        if (priv_mode) begin
                            dec.unit = UNIT_EXC; dec.dec_exc = EXC_PROG_PRV;
                        end else begin
                            dec.unit = UNIT_SYS; dec.dec_exc = EXC_NONE;
                            dec.sys_op = SYS_MFMSR; dec.wr_rd = 1'b1; dec.is_serial = 1'b1;
                        end
                    end
                    10'd146: begin // mtmsr
                        if (priv_mode) begin
                            dec.unit = UNIT_EXC; dec.dec_exc = EXC_PROG_PRV;
                        end else begin
                            dec.unit = UNIT_SYS; dec.dec_exc = EXC_NONE;
                            dec.sys_op = SYS_MTMSR; dec.use_rs = 1'b1; dec.is_serial = 1'b1;
                        end
                    end
                    10'd339: begin // mfspr
                        if (!is_known_mfspr(spr_num)) begin
                            dec.unit = UNIT_EXC; dec.dec_exc = EXC_PROG_ILL;
                        end else if (spr_is_priv && priv_mode) begin
                            dec.unit = UNIT_EXC; dec.dec_exc = EXC_PROG_PRV;
                        end else begin
                            dec.unit      = UNIT_SYS;
                            dec.dec_exc   = EXC_NONE;
                            dec.sys_op    = SYS_MFSPR;
                            dec.wr_rd     = 1'b1;
                            dec.rd_xer    = (spr_num == SPR_XER);
                            dec.rd_lr     = (spr_num == SPR_LR);
                            dec.rd_ctr    = (spr_num == SPR_CTR);
                            dec.is_serial = (spr_num != SPR_XER && spr_num != SPR_LR && spr_num != SPR_CTR);
                        end
                    end
                    10'd467: begin // mtspr
                        if (!is_known_mtspr(spr_num)) begin
                            dec.unit = UNIT_EXC; dec.dec_exc = EXC_PROG_ILL;
                        end else if ((spr_is_priv || spr_num == SPR_TBL_R || spr_num == SPR_TBU_R) && priv_mode) begin
                            dec.unit = UNIT_EXC; dec.dec_exc = EXC_PROG_PRV;
                        end else begin
                            dec.unit      = UNIT_SYS;
                            dec.dec_exc   = EXC_NONE;
                            dec.sys_op    = SYS_MTSPR;
                            dec.use_rs    = 1'b1;
                            dec.wr_lr     = (spr_num == SPR_LR);
                            dec.wr_ctr    = (spr_num == SPR_CTR);
                            dec.is_serial = (spr_num != SPR_XER && spr_num != SPR_LR && spr_num != SPR_CTR);
                        end
                    end
                    10'd371: begin // mftb
                        if (spr_num == SPR_TBL_R || spr_num == SPR_TBU_R) begin
                            dec.unit      = UNIT_SYS;
                            dec.dec_exc   = EXC_NONE;
                            dec.sys_op    = SYS_MFTB;
                            dec.wr_rd     = 1'b1;
                            dec.is_serial = 1'b1;
                        end
                    end
                    10'd595: begin // mfsr
                        if (priv_mode) begin dec.unit = UNIT_EXC; dec.dec_exc = EXC_PROG_PRV; end
                        else begin dec.unit = UNIT_SYS; dec.dec_exc = EXC_NONE; dec.sys_op = SYS_MFSR; dec.wr_rd = 1'b1; dec.is_serial = 1'b1; end
                    end
                    10'd210: begin // mtsr
                        if (priv_mode) begin dec.unit = UNIT_EXC; dec.dec_exc = EXC_PROG_PRV; end
                        else begin dec.unit = UNIT_SYS; dec.dec_exc = EXC_NONE; dec.sys_op = SYS_MTSR; dec.use_rs = 1'b1; dec.is_serial = 1'b1; end
                    end
                    10'd659: begin // mfsrin
                        if (priv_mode) begin dec.unit = UNIT_EXC; dec.dec_exc = EXC_PROG_PRV; end
                        else begin dec.unit = UNIT_SYS; dec.dec_exc = EXC_NONE; dec.sys_op = SYS_MFSRIN; dec.use_rb = 1'b1; dec.wr_rd = 1'b1; dec.is_serial = 1'b1; end
                    end
                    10'd242: begin // mtsrin
                        if (priv_mode) begin dec.unit = UNIT_EXC; dec.dec_exc = EXC_PROG_PRV; end
                        else begin dec.unit = UNIT_SYS; dec.dec_exc = EXC_NONE; dec.sys_op = SYS_MTSRIN; dec.use_rs = 1'b1; dec.use_rb = 1'b1; dec.is_serial = 1'b1; end
                    end
                    10'd306: begin // tlbie rB
                        if (priv_mode) begin
                            dec.unit = UNIT_EXC; dec.dec_exc = EXC_PROG_PRV;
                        end else begin
                            dec.unit      = UNIT_SYS;
                            dec.dec_exc   = EXC_NONE;
                            dec.sys_op    = SYS_TLBIE;
                            dec.use_rb    = 1'b1;
                            dec.is_serial = 1'b1;
                        end
                    end
                    10'd566: begin // tlbsync
                        if (priv_mode) begin
                            dec.unit = UNIT_EXC; dec.dec_exc = EXC_PROG_PRV;
                        end else begin
                            dec.unit      = UNIT_SYS;
                            dec.dec_exc   = EXC_NONE;
                            dec.sys_op    = SYS_SYNC;
                            dec.is_serial = 1'b1;
                        end
                    end
                    10'd978: begin // tlbld rB
                        if (priv_mode) begin
                            dec.unit = UNIT_EXC; dec.dec_exc = EXC_PROG_PRV;
                        end else begin
                            dec.unit      = UNIT_SYS;
                            dec.dec_exc   = EXC_NONE;
                            dec.sys_op    = SYS_TLBLD;
                            dec.use_rb    = 1'b1;
                            dec.is_serial = 1'b1;
                        end
                    end
                    10'd1010: begin // tlbli rB
                        if (priv_mode) begin
                            dec.unit = UNIT_EXC; dec.dec_exc = EXC_PROG_PRV;
                        end else begin
                            dec.unit      = UNIT_SYS;
                            dec.dec_exc   = EXC_NONE;
                            dec.sys_op    = SYS_TLBLI;
                            dec.use_rb    = 1'b1;
                            dec.is_serial = 1'b1;
                        end
                    end
                    10'd310: begin // eciwx rD, rA, rB
                        dec.unit      = UNIT_LSU;
                        dec.dec_exc   = EXC_NONE;
                        dec.lsu_op    = LSU_LOAD;
                        dec.mem_size  = 2'd2;
                        dec.use_ra    = 1'b1;
                        dec.ra_zero   = 1'b1;
                        dec.use_rb    = 1'b1;
                        dec.wr_rd     = 1'b1;
                        dec.is_ext    = 1'b1;
                        dec.is_serial = 1'b1;
                    end
                    10'd438: begin // ecowx rS, rA, rB
                        dec.unit      = UNIT_LSU;
                        dec.dec_exc   = EXC_NONE;
                        dec.lsu_op    = LSU_STORE;
                        dec.mem_size  = 2'd2;
                        dec.use_ra    = 1'b1;
                        dec.ra_zero   = 1'b1;
                        dec.use_rb    = 1'b1;
                        dec.use_rs    = 1'b1;
                        dec.is_ext    = 1'b1;
                        dec.is_serial = 1'b1;
                    end
                    10'd598, 10'd854: begin // sync, eieio
                        dec.unit      = UNIT_SYS;
                        dec.dec_exc   = EXC_NONE;
                        dec.sys_op    = SYS_SYNC;
                        dec.is_serial = 1'b1;
                    end
                    // Cache management hints (dcbt, dcbtst) stay no-ops.
                    10'd246, 10'd278: begin
                        dec.unit    = UNIT_NOP;
                        dec.dec_exc = EXC_NONE;
                    end
                    10'd54: begin // dcbst
                        dec.unit      = UNIT_LSU;
                        dec.dec_exc   = EXC_NONE;
                        dec.lsu_op    = LSU_DCBST;
                        dec.use_ra    = 1'b1;
                        dec.ra_zero   = 1'b1;
                        dec.use_rb    = 1'b1;
                        dec.is_serial = 1'b1;
                    end
                    10'd86: begin // dcbf
                        dec.unit      = UNIT_LSU;
                        dec.dec_exc   = EXC_NONE;
                        dec.lsu_op    = LSU_DCBF;
                        dec.use_ra    = 1'b1;
                        dec.ra_zero   = 1'b1;
                        dec.use_rb    = 1'b1;
                        dec.is_serial = 1'b1;
                    end
                    10'd982: begin // icbi
                        dec.unit      = UNIT_LSU;
                        dec.dec_exc   = EXC_NONE;
                        dec.lsu_op    = LSU_ICBI;
                        dec.use_ra    = 1'b1;
                        dec.ra_zero   = 1'b1;
                        dec.use_rb    = 1'b1;
                        dec.is_serial = 1'b1;
                    end
                    10'd470: begin // dcbi
                        if (priv_mode) begin
                            dec.unit = UNIT_EXC; dec.dec_exc = EXC_PROG_PRV;
                        end else begin
                            dec.unit      = UNIT_LSU;
                            dec.dec_exc   = EXC_NONE;
                            dec.lsu_op    = LSU_DCBI;
                            dec.use_ra    = 1'b1;
                            dec.ra_zero   = 1'b1;
                            dec.use_rb    = 1'b1;
                            dec.is_serial = 1'b1;
                        end
                    end
                    10'd1014: begin // dcbz
                        dec.unit      = UNIT_LSU;
                        dec.dec_exc   = EXC_NONE;
                        dec.lsu_op    = LSU_DCBZ;
                        dec.use_ra    = 1'b1;
                        dec.ra_zero   = 1'b1;
                        dec.use_rb    = 1'b1;
                        dec.is_serial = 1'b1;
                    end

                    // Logical (destination is rA, source is rS in rd field).
                    10'd28:  begin dec.unit = UNIT_ALU; dec.dec_exc = EXC_NONE; dec.alu_op = ALU_AND;    dec.rd = ra; dec.use_rs = 1'b1; dec.use_rb = 1'b1; dec.wr_rd = 1'b1; dec.rc = rc; dec.rd_xer = rc; end
                    10'd60:  begin dec.unit = UNIT_ALU; dec.dec_exc = EXC_NONE; dec.alu_op = ALU_ANDC;   dec.rd = ra; dec.use_rs = 1'b1; dec.use_rb = 1'b1; dec.wr_rd = 1'b1; dec.rc = rc; dec.rd_xer = rc; end
                    10'd444: begin dec.unit = UNIT_ALU; dec.dec_exc = EXC_NONE; dec.alu_op = ALU_OR;     dec.rd = ra; dec.use_rs = 1'b1; dec.use_rb = 1'b1; dec.wr_rd = 1'b1; dec.rc = rc; dec.rd_xer = rc; end
                    10'd412: begin dec.unit = UNIT_ALU; dec.dec_exc = EXC_NONE; dec.alu_op = ALU_ORC;    dec.rd = ra; dec.use_rs = 1'b1; dec.use_rb = 1'b1; dec.wr_rd = 1'b1; dec.rc = rc; dec.rd_xer = rc; end
                    10'd316: begin dec.unit = UNIT_ALU; dec.dec_exc = EXC_NONE; dec.alu_op = ALU_XOR;    dec.rd = ra; dec.use_rs = 1'b1; dec.use_rb = 1'b1; dec.wr_rd = 1'b1; dec.rc = rc; dec.rd_xer = rc; end
                    10'd476: begin dec.unit = UNIT_ALU; dec.dec_exc = EXC_NONE; dec.alu_op = ALU_NAND;   dec.rd = ra; dec.use_rs = 1'b1; dec.use_rb = 1'b1; dec.wr_rd = 1'b1; dec.rc = rc; dec.rd_xer = rc; end
                    10'd124: begin dec.unit = UNIT_ALU; dec.dec_exc = EXC_NONE; dec.alu_op = ALU_NOR;    dec.rd = ra; dec.use_rs = 1'b1; dec.use_rb = 1'b1; dec.wr_rd = 1'b1; dec.rc = rc; dec.rd_xer = rc; end
                    10'd284: begin dec.unit = UNIT_ALU; dec.dec_exc = EXC_NONE; dec.alu_op = ALU_EQV;    dec.rd = ra; dec.use_rs = 1'b1; dec.use_rb = 1'b1; dec.wr_rd = 1'b1; dec.rc = rc; dec.rd_xer = rc; end
                    10'd954: begin dec.unit = UNIT_ALU; dec.dec_exc = EXC_NONE; dec.alu_op = ALU_EXTSB;  dec.rd = ra; dec.use_rs = 1'b1; dec.wr_rd = 1'b1; dec.rc = rc; dec.rd_xer = rc; end
                    10'd922: begin dec.unit = UNIT_ALU; dec.dec_exc = EXC_NONE; dec.alu_op = ALU_EXTSH;  dec.rd = ra; dec.use_rs = 1'b1; dec.wr_rd = 1'b1; dec.rc = rc; dec.rd_xer = rc; end
                    10'd26:  begin dec.unit = UNIT_ALU; dec.dec_exc = EXC_NONE; dec.alu_op = ALU_CNTLZW; dec.rd = ra; dec.use_rs = 1'b1; dec.wr_rd = 1'b1; dec.rc = rc; dec.rd_xer = rc; end

                    // Shifts
                    10'd24:  begin dec.unit = UNIT_ROT; dec.dec_exc = EXC_NONE; dec.rot_op = ROT_SLW;   dec.rd = ra; dec.use_rs = 1'b1; dec.use_rb = 1'b1; dec.wr_rd = 1'b1; dec.rc = rc; dec.rd_xer = rc; end
                    10'd536: begin dec.unit = UNIT_ROT; dec.dec_exc = EXC_NONE; dec.rot_op = ROT_SRW;   dec.rd = ra; dec.use_rs = 1'b1; dec.use_rb = 1'b1; dec.wr_rd = 1'b1; dec.rc = rc; dec.rd_xer = rc; end
                    10'd792: begin dec.unit = UNIT_ROT; dec.dec_exc = EXC_NONE; dec.rot_op = ROT_SRAW;  dec.rd = ra; dec.use_rs = 1'b1; dec.use_rb = 1'b1; dec.wr_rd = 1'b1; dec.rc = rc; dec.wr_ca = 1'b1; dec.rd_xer = rc; end
                    10'd824: begin dec.unit = UNIT_ROT; dec.dec_exc = EXC_NONE; dec.rot_op = ROT_SRAWI; dec.rd = ra; dec.use_rs = 1'b1; dec.wr_rd = 1'b1; dec.rc = rc; dec.wr_ca = 1'b1; dec.rd_xer = rc; end

                    // Indexed loads & stores
                    10'd87:  begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_LOAD;  dec.mem_size = 2'd0; dec.use_ra = 1'b1; dec.ra_zero = 1'b1; dec.use_rb = 1'b1; dec.wr_rd = 1'b1; end // lbzx
                    10'd119: begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_LOAD;  dec.mem_size = 2'd0; dec.mem_upd = 1'b1; dec.use_ra = 1'b1; dec.use_rb = 1'b1; dec.wr_rd = 1'b1; dec.wr_ra = 1'b1; end // lbzux
                    10'd279: begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_LOAD;  dec.mem_size = 2'd1; dec.use_ra = 1'b1; dec.ra_zero = 1'b1; dec.use_rb = 1'b1; dec.wr_rd = 1'b1; end // lhzx
                    10'd311: begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_LOAD;  dec.mem_size = 2'd1; dec.mem_upd = 1'b1; dec.use_ra = 1'b1; dec.use_rb = 1'b1; dec.wr_rd = 1'b1; dec.wr_ra = 1'b1; end // lhzux
                    10'd343: begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_LOAD;  dec.mem_size = 2'd1; dec.mem_sign = 1'b1; dec.use_ra = 1'b1; dec.ra_zero = 1'b1; dec.use_rb = 1'b1; dec.wr_rd = 1'b1; end // lhax
                    10'd375: begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_LOAD;  dec.mem_size = 2'd1; dec.mem_sign = 1'b1; dec.mem_upd = 1'b1; dec.use_ra = 1'b1; dec.use_rb = 1'b1; dec.wr_rd = 1'b1; dec.wr_ra = 1'b1; end // lhaux
                    10'd23:  begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_LOAD;  dec.mem_size = 2'd2; dec.use_ra = 1'b1; dec.ra_zero = 1'b1; dec.use_rb = 1'b1; dec.wr_rd = 1'b1; end // lwzx
                    10'd55:  begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_LOAD;  dec.mem_size = 2'd2; dec.mem_upd = 1'b1; dec.use_ra = 1'b1; dec.use_rb = 1'b1; dec.wr_rd = 1'b1; dec.wr_ra = 1'b1; end // lwzux
                    10'd790: begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_LOAD;  dec.mem_size = 2'd1; dec.mem_rev = 1'b1; dec.use_ra = 1'b1; dec.ra_zero = 1'b1; dec.use_rb = 1'b1; dec.wr_rd = 1'b1; end // lhbrx
                    10'd534: begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_LOAD;  dec.mem_size = 2'd2; dec.mem_rev = 1'b1; dec.use_ra = 1'b1; dec.ra_zero = 1'b1; dec.use_rb = 1'b1; dec.wr_rd = 1'b1; end // lwbrx
                    10'd215: begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_STORE; dec.mem_size = 2'd0; dec.use_ra = 1'b1; dec.ra_zero = 1'b1; dec.use_rb = 1'b1; dec.use_rs = 1'b1; end // stbx
                    10'd247: begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_STORE; dec.mem_size = 2'd0; dec.mem_upd = 1'b1; dec.use_ra = 1'b1; dec.use_rb = 1'b1; dec.use_rs = 1'b1; dec.wr_ra = 1'b1; end // stbux
                    10'd407: begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_STORE; dec.mem_size = 2'd1; dec.use_ra = 1'b1; dec.ra_zero = 1'b1; dec.use_rb = 1'b1; dec.use_rs = 1'b1; end // sthx
                    10'd439: begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_STORE; dec.mem_size = 2'd1; dec.mem_upd = 1'b1; dec.use_ra = 1'b1; dec.use_rb = 1'b1; dec.use_rs = 1'b1; dec.wr_ra = 1'b1; end // sthux
                    10'd151: begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_STORE; dec.mem_size = 2'd2; dec.use_ra = 1'b1; dec.ra_zero = 1'b1; dec.use_rb = 1'b1; dec.use_rs = 1'b1; end // stwx
                    10'd183: begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_STORE; dec.mem_size = 2'd2; dec.mem_upd = 1'b1; dec.use_ra = 1'b1; dec.use_rb = 1'b1; dec.use_rs = 1'b1; dec.wr_ra = 1'b1; end // stwux
                    10'd918: begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_STORE; dec.mem_size = 2'd1; dec.mem_rev = 1'b1; dec.use_ra = 1'b1; dec.ra_zero = 1'b1; dec.use_rb = 1'b1; dec.use_rs = 1'b1; end // sthbrx
                    10'd662: begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_STORE; dec.mem_size = 2'd2; dec.mem_rev = 1'b1; dec.use_ra = 1'b1; dec.ra_zero = 1'b1; dec.use_rb = 1'b1; dec.use_rs = 1'b1; end // stwbrx
                    10'd20:  begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_LWARX; dec.mem_size = 2'd2; dec.use_ra = 1'b1; dec.ra_zero = 1'b1; dec.use_rb = 1'b1; dec.wr_rd = 1'b1; dec.is_serial = 1'b1; end
                    10'd150: begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_STWCX; dec.mem_size = 2'd2; dec.use_ra = 1'b1; dec.ra_zero = 1'b1; dec.use_rb = 1'b1; dec.use_rs = 1'b1; dec.rc = rc; dec.rd_xer = rc; dec.is_serial = 1'b1; end
                    10'd533: begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_LSWX;  dec.use_ra = 1'b1; dec.ra_zero = 1'b1; dec.use_rb = 1'b1; dec.rd_xer = 1'b1; dec.is_serial = 1'b1; end
                    10'd597: begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_LSWI;  dec.use_ra = 1'b1; dec.ra_zero = 1'b1; dec.use_imm = 1'b1; dec.imm = 32'd0; dec.is_serial = 1'b1; end
                    10'd661: begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_STSWX; dec.use_ra = 1'b1; dec.ra_zero = 1'b1; dec.use_rb = 1'b1; dec.rd_xer = 1'b1; dec.is_serial = 1'b1; end
                    10'd725: begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_STSWI; dec.use_ra = 1'b1; dec.ra_zero = 1'b1; dec.use_imm = 1'b1; dec.imm = 32'd0; dec.is_serial = 1'b1; end

                    // Indexed floating-point loads/stores (FP unavailable when MSR[FP]=0).
                    10'd535, 10'd567, 10'd599, 10'd631,
                    10'd663, 10'd695, 10'd727, 10'd759,
                    10'd983: begin
                        dec.is_fp = 1'b1;
                        if (!fp_en) begin
                            dec.unit    = UNIT_EXC;
                            dec.dec_exc = EXC_FP_UNAV;
                        end else begin
                            dec.unit    = UNIT_LSU;
                            dec.dec_exc = EXC_NONE;
                            dec.use_ra  = 1'b1;
                            dec.use_rb  = 1'b1;
                            unique case (xo10)
                                10'd535: begin dec.lsu_op = LSU_FLOAD;  dec.mem_size = 2'd2; dec.ra_zero = 1'b1; dec.wr_fpr = 1'b1; end // lfsx
                                10'd567: begin dec.lsu_op = LSU_FLOAD;  dec.mem_size = 2'd2; dec.mem_upd = 1'b1; dec.wr_ra = 1'b1; dec.wr_fpr = 1'b1; end // lfsux
                                10'd599: begin dec.lsu_op = LSU_FLOAD;  dec.mem_size = 2'd3; dec.ra_zero = 1'b1; dec.wr_fpr = 1'b1; end // lfdx
                                10'd631: begin dec.lsu_op = LSU_FLOAD;  dec.mem_size = 2'd3; dec.mem_upd = 1'b1; dec.wr_ra = 1'b1; dec.wr_fpr = 1'b1; end // lfdux
                                10'd663: begin dec.lsu_op = LSU_FSTORE; dec.mem_size = 2'd2; dec.ra_zero = 1'b1; dec.rd_fpr = 1'b1; end // stfsx
                                10'd695: begin dec.lsu_op = LSU_FSTORE; dec.mem_size = 2'd2; dec.mem_upd = 1'b1; dec.wr_ra = 1'b1; dec.rd_fpr = 1'b1; end // stfsux
                                10'd727: begin dec.lsu_op = LSU_FSTORE; dec.mem_size = 2'd3; dec.ra_zero = 1'b1; dec.rd_fpr = 1'b1; end // stfdx
                                10'd759: begin dec.lsu_op = LSU_FSTORE; dec.mem_size = 2'd3; dec.mem_upd = 1'b1; dec.wr_ra = 1'b1; dec.rd_fpr = 1'b1; end // stfdux
                                default: begin dec.lsu_op = LSU_STFIWX; dec.mem_size = 2'd2; dec.ra_zero = 1'b1; dec.rd_fpr = 1'b1; end // stfiwx
                            endcase
                        end
                    end

                    // XO-form arithmetic/multiply/divide (9-bit XO, OE in bit 10).
                    default: begin
                        unique case (xo9)
                            9'd8:   begin dec.unit = UNIT_ALU; dec.dec_exc = EXC_NONE; dec.alu_op = ALU_SUBFC;  dec.use_ra = 1'b1; dec.use_rb = 1'b1; dec.wr_rd = 1'b1; dec.oe = oe; dec.rc = rc; dec.wr_ca = 1'b1; dec.rd_xer = rc; end
                            9'd10:  begin dec.unit = UNIT_ALU; dec.dec_exc = EXC_NONE; dec.alu_op = ALU_ADDC;   dec.use_ra = 1'b1; dec.use_rb = 1'b1; dec.wr_rd = 1'b1; dec.oe = oe; dec.rc = rc; dec.wr_ca = 1'b1; dec.rd_xer = rc; end
                            9'd40:  begin dec.unit = UNIT_ALU; dec.dec_exc = EXC_NONE; dec.alu_op = ALU_SUBF;   dec.use_ra = 1'b1; dec.use_rb = 1'b1; dec.wr_rd = 1'b1; dec.oe = oe; dec.rc = rc; dec.rd_xer = rc; end
                            9'd104: begin dec.unit = UNIT_ALU; dec.dec_exc = EXC_NONE; dec.alu_op = ALU_NEG;    dec.use_ra = 1'b1; dec.wr_rd = 1'b1; dec.oe = oe; dec.rc = rc; dec.rd_xer = rc; end
                            9'd136: begin dec.unit = UNIT_ALU; dec.dec_exc = EXC_NONE; dec.alu_op = ALU_SUBFE;  dec.use_ra = 1'b1; dec.use_rb = 1'b1; dec.wr_rd = 1'b1; dec.oe = oe; dec.rc = rc; dec.wr_ca = 1'b1; dec.rd_xer = 1'b1; end
                            9'd138: begin dec.unit = UNIT_ALU; dec.dec_exc = EXC_NONE; dec.alu_op = ALU_ADDE;   dec.use_ra = 1'b1; dec.use_rb = 1'b1; dec.wr_rd = 1'b1; dec.oe = oe; dec.rc = rc; dec.wr_ca = 1'b1; dec.rd_xer = 1'b1; end
                            9'd200: begin dec.unit = UNIT_ALU; dec.dec_exc = EXC_NONE; dec.alu_op = ALU_SUBFZE; dec.use_ra = 1'b1; dec.wr_rd = 1'b1; dec.oe = oe; dec.rc = rc; dec.wr_ca = 1'b1; dec.rd_xer = 1'b1; end
                            9'd202: begin dec.unit = UNIT_ALU; dec.dec_exc = EXC_NONE; dec.alu_op = ALU_ADDZE;  dec.use_ra = 1'b1; dec.wr_rd = 1'b1; dec.oe = oe; dec.rc = rc; dec.wr_ca = 1'b1; dec.rd_xer = 1'b1; end
                            9'd232: begin dec.unit = UNIT_ALU; dec.dec_exc = EXC_NONE; dec.alu_op = ALU_SUBFME; dec.use_ra = 1'b1; dec.wr_rd = 1'b1; dec.oe = oe; dec.rc = rc; dec.wr_ca = 1'b1; dec.rd_xer = 1'b1; end
                            9'd234: begin dec.unit = UNIT_ALU; dec.dec_exc = EXC_NONE; dec.alu_op = ALU_ADDME;  dec.use_ra = 1'b1; dec.wr_rd = 1'b1; dec.oe = oe; dec.rc = rc; dec.wr_ca = 1'b1; dec.rd_xer = 1'b1; end
                            9'd235: begin dec.unit = UNIT_MUL; dec.dec_exc = EXC_NONE; dec.md_op  = MD_MULLW;   dec.use_ra = 1'b1; dec.use_rb = 1'b1; dec.wr_rd = 1'b1; dec.oe = oe; dec.rc = rc; dec.rd_xer = rc; end
                            9'd266: begin dec.unit = UNIT_ALU; dec.dec_exc = EXC_NONE; dec.alu_op = ALU_ADD;    dec.use_ra = 1'b1; dec.use_rb = 1'b1; dec.wr_rd = 1'b1; dec.oe = oe; dec.rc = rc; dec.rd_xer = rc; end
                            9'd459: begin dec.unit = UNIT_DIV; dec.dec_exc = EXC_NONE; dec.md_op  = MD_DIVWU;   dec.use_ra = 1'b1; dec.use_rb = 1'b1; dec.wr_rd = 1'b1; dec.oe = oe; dec.rc = rc; dec.rd_xer = rc; end
                            9'd491: begin dec.unit = UNIT_DIV; dec.dec_exc = EXC_NONE; dec.md_op  = MD_DIVW;    dec.use_ra = 1'b1; dec.use_rb = 1'b1; dec.wr_rd = 1'b1; dec.oe = oe; dec.rc = rc; dec.rd_xer = rc; end
                            default: ;
                        endcase
                    end
                endcase
            end

            // D-form loads & stores
            6'd32: begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_LOAD;  dec.mem_size = 2'd2; dec.use_ra = 1'b1; dec.ra_zero = 1'b1; dec.use_imm = 1'b1; dec.wr_rd = 1'b1; end // lwz
            6'd33: begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_LOAD;  dec.mem_size = 2'd2; dec.mem_upd = 1'b1; dec.use_ra = 1'b1; dec.use_imm = 1'b1; dec.wr_rd = 1'b1; dec.wr_ra = 1'b1; end // lwzu
            6'd34: begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_LOAD;  dec.mem_size = 2'd0; dec.use_ra = 1'b1; dec.ra_zero = 1'b1; dec.use_imm = 1'b1; dec.wr_rd = 1'b1; end // lbz
            6'd35: begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_LOAD;  dec.mem_size = 2'd0; dec.mem_upd = 1'b1; dec.use_ra = 1'b1; dec.use_imm = 1'b1; dec.wr_rd = 1'b1; dec.wr_ra = 1'b1; end // lbzu
            6'd36: begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_STORE; dec.mem_size = 2'd2; dec.use_ra = 1'b1; dec.ra_zero = 1'b1; dec.use_imm = 1'b1; dec.use_rs = 1'b1; end // stw
            6'd37: begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_STORE; dec.mem_size = 2'd2; dec.mem_upd = 1'b1; dec.use_ra = 1'b1; dec.use_imm = 1'b1; dec.use_rs = 1'b1; dec.wr_ra = 1'b1; end // stwu
            6'd38: begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_STORE; dec.mem_size = 2'd0; dec.use_ra = 1'b1; dec.ra_zero = 1'b1; dec.use_imm = 1'b1; dec.use_rs = 1'b1; end // stb
            6'd39: begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_STORE; dec.mem_size = 2'd0; dec.mem_upd = 1'b1; dec.use_ra = 1'b1; dec.use_imm = 1'b1; dec.use_rs = 1'b1; dec.wr_ra = 1'b1; end // stbu
            6'd40: begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_LOAD;  dec.mem_size = 2'd1; dec.use_ra = 1'b1; dec.ra_zero = 1'b1; dec.use_imm = 1'b1; dec.wr_rd = 1'b1; end // lhz
            6'd41: begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_LOAD;  dec.mem_size = 2'd1; dec.mem_upd = 1'b1; dec.use_ra = 1'b1; dec.use_imm = 1'b1; dec.wr_rd = 1'b1; dec.wr_ra = 1'b1; end // lhzu
            6'd42: begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_LOAD;  dec.mem_size = 2'd1; dec.mem_sign = 1'b1; dec.use_ra = 1'b1; dec.ra_zero = 1'b1; dec.use_imm = 1'b1; dec.wr_rd = 1'b1; end // lha
            6'd43: begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_LOAD;  dec.mem_size = 2'd1; dec.mem_sign = 1'b1; dec.mem_upd = 1'b1; dec.use_ra = 1'b1; dec.use_imm = 1'b1; dec.wr_rd = 1'b1; dec.wr_ra = 1'b1; end // lhau
            6'd44: begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_STORE; dec.mem_size = 2'd1; dec.use_ra = 1'b1; dec.ra_zero = 1'b1; dec.use_imm = 1'b1; dec.use_rs = 1'b1; end // sth
            6'd45: begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_STORE; dec.mem_size = 2'd1; dec.mem_upd = 1'b1; dec.use_ra = 1'b1; dec.use_imm = 1'b1; dec.use_rs = 1'b1; dec.wr_ra = 1'b1; end // sthu
            6'd46: begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_LMW;   dec.mem_size = 2'd2; dec.use_ra = 1'b1; dec.ra_zero = 1'b1; dec.use_imm = 1'b1; dec.is_serial = 1'b1; end // lmw
            6'd47: begin dec.unit = UNIT_LSU; dec.dec_exc = EXC_NONE; dec.lsu_op = LSU_STMW;  dec.mem_size = 2'd2; dec.use_ra = 1'b1; dec.ra_zero = 1'b1; dec.use_imm = 1'b1; dec.is_serial = 1'b1; end // stmw

            // Floating-point D-form loads/stores (opcd 48..55)
            6'd48, 6'd49, 6'd50, 6'd51,
            6'd52, 6'd53, 6'd54, 6'd55: begin
                dec.is_fp = 1'b1;
                if (!fp_en) begin
                    dec.unit    = UNIT_EXC;
                    dec.dec_exc = EXC_FP_UNAV;
                end else begin
                    dec.unit    = UNIT_LSU;
                    dec.dec_exc = EXC_NONE;
                    dec.use_ra  = 1'b1;
                    dec.use_imm = 1'b1;
                    unique case (opcd)
                        6'd48: begin dec.lsu_op = LSU_FLOAD;  dec.mem_size = 2'd2; dec.ra_zero = 1'b1; dec.wr_fpr = 1'b1; end // lfs
                        6'd49: begin dec.lsu_op = LSU_FLOAD;  dec.mem_size = 2'd2; dec.mem_upd = 1'b1; dec.wr_ra = 1'b1; dec.wr_fpr = 1'b1; end // lfsu
                        6'd50: begin dec.lsu_op = LSU_FLOAD;  dec.mem_size = 2'd3; dec.ra_zero = 1'b1; dec.wr_fpr = 1'b1; end // lfd
                        6'd51: begin dec.lsu_op = LSU_FLOAD;  dec.mem_size = 2'd3; dec.mem_upd = 1'b1; dec.wr_ra = 1'b1; dec.wr_fpr = 1'b1; end // lfdu
                        6'd52: begin dec.lsu_op = LSU_FSTORE; dec.mem_size = 2'd2; dec.ra_zero = 1'b1; dec.rd_fpr = 1'b1; end // stfs
                        6'd53: begin dec.lsu_op = LSU_FSTORE; dec.mem_size = 2'd2; dec.mem_upd = 1'b1; dec.wr_ra = 1'b1; dec.rd_fpr = 1'b1; end // stfsu
                        6'd54: begin dec.lsu_op = LSU_FSTORE; dec.mem_size = 2'd3; dec.ra_zero = 1'b1; dec.rd_fpr = 1'b1; end // stfd
                        default: begin dec.lsu_op = LSU_FSTORE; dec.mem_size = 2'd3; dec.mem_upd = 1'b1; dec.wr_ra = 1'b1; dec.rd_fpr = 1'b1; end // stfdu
                    endcase
                end
            end

            // Floating-point single-precision (primary 59)
            6'd59: begin
                dec.is_fp = 1'b1;
                if (!fp_en) begin
                    dec.unit    = UNIT_EXC;
                    dec.dec_exc = EXC_FP_UNAV;
                end else begin
                    unique case (inst[5:1])
                        5'd18: begin dec.unit = UNIT_FPU; dec.dec_exc = EXC_NONE; dec.fp_op = FP_DIVS;   dec.rd_fpr = 1'b1; dec.wr_fpr = 1'b1; dec.rd_fpscr = 1'b1; dec.wr_fpscr = 1'b1; dec.rc = rc; end
                        5'd20: begin dec.unit = UNIT_FPU; dec.dec_exc = EXC_NONE; dec.fp_op = FP_SUBS;   dec.rd_fpr = 1'b1; dec.wr_fpr = 1'b1; dec.rd_fpscr = 1'b1; dec.wr_fpscr = 1'b1; dec.rc = rc; end
                        5'd21: begin dec.unit = UNIT_FPU; dec.dec_exc = EXC_NONE; dec.fp_op = FP_ADDS;   dec.rd_fpr = 1'b1; dec.wr_fpr = 1'b1; dec.rd_fpscr = 1'b1; dec.wr_fpscr = 1'b1; dec.rc = rc; end
                        5'd24: begin dec.unit = UNIT_FPU; dec.dec_exc = EXC_NONE; dec.fp_op = FP_RES;    dec.rd_fpr = 1'b1; dec.wr_fpr = 1'b1; dec.rd_fpscr = 1'b1; dec.wr_fpscr = 1'b1; dec.rc = rc; end
                        5'd25: begin dec.unit = UNIT_FPU; dec.dec_exc = EXC_NONE; dec.fp_op = FP_MULS;   dec.rd_fpr = 1'b1; dec.wr_fpr = 1'b1; dec.rd_fpscr = 1'b1; dec.wr_fpscr = 1'b1; dec.rc = rc; end
                        5'd28: begin dec.unit = UNIT_FPU; dec.dec_exc = EXC_NONE; dec.fp_op = FP_MSUBS;  dec.rd_fpr = 1'b1; dec.wr_fpr = 1'b1; dec.rd_fpscr = 1'b1; dec.wr_fpscr = 1'b1; dec.rc = rc; end
                        5'd29: begin dec.unit = UNIT_FPU; dec.dec_exc = EXC_NONE; dec.fp_op = FP_MADDS;  dec.rd_fpr = 1'b1; dec.wr_fpr = 1'b1; dec.rd_fpscr = 1'b1; dec.wr_fpscr = 1'b1; dec.rc = rc; end
                        5'd30: begin dec.unit = UNIT_FPU; dec.dec_exc = EXC_NONE; dec.fp_op = FP_NMSUBS; dec.rd_fpr = 1'b1; dec.wr_fpr = 1'b1; dec.rd_fpscr = 1'b1; dec.wr_fpscr = 1'b1; dec.rc = rc; end
                        5'd31: begin dec.unit = UNIT_FPU; dec.dec_exc = EXC_NONE; dec.fp_op = FP_NMADDS; dec.rd_fpr = 1'b1; dec.wr_fpr = 1'b1; dec.rd_fpscr = 1'b1; dec.wr_fpscr = 1'b1; dec.rc = rc; end
                        default: ;
                    endcase
                end
            end

            // Floating-point double-precision, move, compare, FPSCR (primary 63)
            6'd63: begin
                dec.is_fp = 1'b1;
                if (!fp_en) begin
                    dec.unit    = UNIT_EXC;
                    dec.dec_exc = EXC_FP_UNAV;
                end else begin
                    unique case (inst[5:1])
                        5'd18: begin dec.unit = UNIT_FPU; dec.dec_exc = EXC_NONE; dec.fp_op = FP_DIV;    dec.rd_fpr = 1'b1; dec.wr_fpr = 1'b1; dec.rd_fpscr = 1'b1; dec.wr_fpscr = 1'b1; dec.rc = rc; end
                        5'd20: begin dec.unit = UNIT_FPU; dec.dec_exc = EXC_NONE; dec.fp_op = FP_SUB;    dec.rd_fpr = 1'b1; dec.wr_fpr = 1'b1; dec.rd_fpscr = 1'b1; dec.wr_fpscr = 1'b1; dec.rc = rc; end
                        5'd21: begin dec.unit = UNIT_FPU; dec.dec_exc = EXC_NONE; dec.fp_op = FP_ADD;    dec.rd_fpr = 1'b1; dec.wr_fpr = 1'b1; dec.rd_fpscr = 1'b1; dec.wr_fpscr = 1'b1; dec.rc = rc; end
                        5'd23: begin dec.unit = UNIT_FPU; dec.dec_exc = EXC_NONE; dec.fp_op = FP_SEL;    dec.rd_fpr = 1'b1; dec.wr_fpr = 1'b1; dec.rc = rc; end
                        5'd25: begin dec.unit = UNIT_FPU; dec.dec_exc = EXC_NONE; dec.fp_op = FP_MUL;    dec.rd_fpr = 1'b1; dec.wr_fpr = 1'b1; dec.rd_fpscr = 1'b1; dec.wr_fpscr = 1'b1; dec.rc = rc; end
                        5'd26: begin dec.unit = UNIT_FPU; dec.dec_exc = EXC_NONE; dec.fp_op = FP_RSQRTE; dec.rd_fpr = 1'b1; dec.wr_fpr = 1'b1; dec.rd_fpscr = 1'b1; dec.wr_fpscr = 1'b1; dec.rc = rc; end
                        5'd28: begin dec.unit = UNIT_FPU; dec.dec_exc = EXC_NONE; dec.fp_op = FP_MSUB;   dec.rd_fpr = 1'b1; dec.wr_fpr = 1'b1; dec.rd_fpscr = 1'b1; dec.wr_fpscr = 1'b1; dec.rc = rc; end
                        5'd29: begin dec.unit = UNIT_FPU; dec.dec_exc = EXC_NONE; dec.fp_op = FP_MADD;   dec.rd_fpr = 1'b1; dec.wr_fpr = 1'b1; dec.rd_fpscr = 1'b1; dec.wr_fpscr = 1'b1; dec.rc = rc; end
                        5'd30: begin dec.unit = UNIT_FPU; dec.dec_exc = EXC_NONE; dec.fp_op = FP_NMSUB;  dec.rd_fpr = 1'b1; dec.wr_fpr = 1'b1; dec.rd_fpscr = 1'b1; dec.wr_fpscr = 1'b1; dec.rc = rc; end
                        5'd31: begin dec.unit = UNIT_FPU; dec.dec_exc = EXC_NONE; dec.fp_op = FP_NMADD;  dec.rd_fpr = 1'b1; dec.wr_fpr = 1'b1; dec.rd_fpscr = 1'b1; dec.wr_fpscr = 1'b1; dec.rc = rc; end
                        default: begin
                            unique case (xo10)
                                10'd0:   begin dec.unit = UNIT_FPU; dec.dec_exc = EXC_NONE; dec.fp_op = FP_CMPU;   dec.rd_fpr = 1'b1; dec.rd_fpscr = 1'b1; dec.wr_fpscr = 1'b1; dec.wr_cr_fld = 1'b1; end
                                10'd12:  begin dec.unit = UNIT_FPU; dec.dec_exc = EXC_NONE; dec.fp_op = FP_RSP;    dec.rd_fpr = 1'b1; dec.wr_fpr = 1'b1; dec.rd_fpscr = 1'b1; dec.wr_fpscr = 1'b1; dec.rc = rc; end
                                10'd14:  begin dec.unit = UNIT_FPU; dec.dec_exc = EXC_NONE; dec.fp_op = FP_CTIW;   dec.rd_fpr = 1'b1; dec.wr_fpr = 1'b1; dec.rd_fpscr = 1'b1; dec.wr_fpscr = 1'b1; dec.rc = rc; end
                                10'd15:  begin dec.unit = UNIT_FPU; dec.dec_exc = EXC_NONE; dec.fp_op = FP_CTIWZ;  dec.rd_fpr = 1'b1; dec.wr_fpr = 1'b1; dec.rd_fpscr = 1'b1; dec.wr_fpscr = 1'b1; dec.rc = rc; end
                                10'd32:  begin dec.unit = UNIT_FPU; dec.dec_exc = EXC_NONE; dec.fp_op = FP_CMPO;   dec.rd_fpr = 1'b1; dec.rd_fpscr = 1'b1; dec.wr_fpscr = 1'b1; dec.wr_cr_fld = 1'b1; end
                                10'd38:  begin dec.unit = UNIT_FPU; dec.dec_exc = EXC_NONE; dec.fp_op = FP_MTFSB1; dec.rd_fpscr = 1'b1; dec.wr_fpscr = 1'b1; dec.rc = rc; end
                                10'd40:  begin dec.unit = UNIT_FPU; dec.dec_exc = EXC_NONE; dec.fp_op = FP_NEG;    dec.rd_fpr = 1'b1; dec.wr_fpr = 1'b1; dec.rc = rc; end
                                10'd64:  begin dec.unit = UNIT_FPU; dec.dec_exc = EXC_NONE; dec.fp_op = FP_MCRFS;  dec.rd_fpscr = 1'b1; dec.wr_fpscr = 1'b1; dec.wr_cr_fld = 1'b1; end
                                10'd70:  begin dec.unit = UNIT_FPU; dec.dec_exc = EXC_NONE; dec.fp_op = FP_MTFSB0; dec.rd_fpscr = 1'b1; dec.wr_fpscr = 1'b1; dec.rc = rc; end
                                10'd72:  begin dec.unit = UNIT_FPU; dec.dec_exc = EXC_NONE; dec.fp_op = FP_MR;     dec.rd_fpr = 1'b1; dec.wr_fpr = 1'b1; dec.rc = rc; end
                                10'd134: begin dec.unit = UNIT_FPU; dec.dec_exc = EXC_NONE; dec.fp_op = FP_MTFSFI; dec.rd_fpscr = 1'b1; dec.wr_fpscr = 1'b1; dec.rc = rc; end
                                10'd136: begin dec.unit = UNIT_FPU; dec.dec_exc = EXC_NONE; dec.fp_op = FP_NABS;   dec.rd_fpr = 1'b1; dec.wr_fpr = 1'b1; dec.rc = rc; end
                                10'd264: begin dec.unit = UNIT_FPU; dec.dec_exc = EXC_NONE; dec.fp_op = FP_ABS;    dec.rd_fpr = 1'b1; dec.wr_fpr = 1'b1; dec.rc = rc; end
                                10'd583: begin dec.unit = UNIT_FPU; dec.dec_exc = EXC_NONE; dec.fp_op = FP_MFFS;   dec.rd_fpscr = 1'b1; dec.wr_fpr = 1'b1; dec.rc = rc; end
                                10'd711: begin dec.unit = UNIT_FPU; dec.dec_exc = EXC_NONE; dec.fp_op = FP_MTFSF;  dec.rd_fpr = 1'b1; dec.rd_fpscr = 1'b1; dec.wr_fpscr = 1'b1; dec.crm = inst[24:17]; dec.rc = rc; end
                                default: ;
                            endcase
                        end
                    endcase
                end
            end

            default: ;
        endcase
    end

endmodule
