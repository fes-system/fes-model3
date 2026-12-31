// SPDX-License-Identifier: GPL-3.0-or-later
// Shared types, constants, and op encodings for the FES PowerPC 603e core.

package ppc603e_pkg;

    import ppc603e_fp_pkg::fp_op_t;

    // Default PVR: MPC603r / "Goldeneye" 2.1 (Model 3 Step 1.0 uses this in Supermodel).
    // MPC603e / "Stretch" 1.3 is 32'h0006_0103.
    localparam logic [31:0] DEFAULT_PVR = 32'h0007_1202;
    localparam logic [31:0] STEP15_PVR  = 32'h0006_0103;

    // MSR bit positions (Verilog bit index = 31 - PPC bit index).
    localparam int MSR_POW = 18; // PPC bit 13
    localparam int MSR_TGPR = 17; // PPC bit 14 (603e temp GPRs)
    localparam int MSR_ILE = 16; // PPC bit 15
    localparam int MSR_EE  = 15; // PPC bit 16
    localparam int MSR_PR  = 14; // PPC bit 17
    localparam int MSR_FP  = 13; // PPC bit 18
    localparam int MSR_ME  = 12; // PPC bit 19
    localparam int MSR_FE0 = 11; // PPC bit 20
    localparam int MSR_SE  = 10; // PPC bit 21
    localparam int MSR_BE  = 9;  // PPC bit 22
    localparam int MSR_FE1 = 8;  // PPC bit 23
    localparam int MSR_IP  = 6;  // PPC bit 25
    localparam int MSR_IR  = 5;  // PPC bit 26
    localparam int MSR_DR  = 4;  // PPC bit 27
    localparam int MSR_RI  = 1;  // PPC bit 30
    localparam int MSR_LE  = 0;  // PPC bit 31

    // Writable MSR bits (POW, TGPR, ILE, EE, PR, FP, ME, FE0, SE, BE, FE1, IP, IR, DR, RI; ignores LE).
    localparam logic [31:0] MSR_WRITE_MASK = 32'h0007_FF72;
    // Bits saved from MSR into SRR1[15:0] on exceptions (MPC603EUM Table 4-4).
    localparam logic [31:0] MSR_SRR1_MASK  = 32'h0000_FFFF;
    // Bits cleared in MSR on exception entry (POW, TGPR, EE, PR, FP, FE0, SE, BE, FE1, IR, DR, RI).
    localparam logic [31:0] MSR_EXC_CLEAR  = 32'h0006_EF32;
    // Bits restored by rfi from SRR1 (MPCFPE32B: bits 16..23, 25..27, 30..31 -> masked by writable).
    localparam logic [31:0] MSR_RFI_MASK   = 32'h0000_FF72;
    // Reset MSR value: IP=1 (vectors at 0xFFF0_0000), everything else 0.
    localparam logic [31:0] MSR_RESET      = 32'h0000_0040;

    // HID0 bit positions (Verilog bit index = 31 - PPC bit index; MPC603EUM Table 2-3).
    localparam int HID0_EMCP  = 31; // PPC bit 0: enable machine check pin
    localparam int HID0_DOZE  = 23; // PPC bit 8: doze mode enable
    localparam int HID0_NAP   = 22; // PPC bit 9: nap mode enable
    localparam int HID0_SLEEP = 21; // PPC bit 10: sleep mode enable
    localparam int HID0_ICE   = 15; // PPC bit 16: instruction cache enable
    localparam int HID0_DCE   = 14; // PPC bit 17: data cache enable
    localparam int HID0_ILOCK = 13; // PPC bit 18: instruction cache lock
    localparam int HID0_DLOCK = 12; // PPC bit 19: data cache lock
    localparam int HID0_ICFI  = 11; // PPC bit 20: instruction cache flash invalidate
    localparam int HID0_DCFI  = 10; // PPC bit 21: data cache flash invalidate

    // SRR1 cause bits (Verilog bit index = 31 - PPC bit index).
    localparam logic [31:0] SRR1_MCP       = 32'h0008_0000; // PPC bit 12 (Table 4-11)
    localparam logic [31:0] SRR1_ISI_PROT  = 32'h0800_0000; // PPC bit 4
    localparam logic [31:0] SRR1_ISI_NOG   = 32'h1000_0000; // PPC bit 3 (N=1, T=1, or G=1)
    localparam logic [31:0] SRR1_ISI_PFLT  = 32'h4000_0000; // PPC bit 1 (page fault, SW)

    // DSISR cause bits (MPC603EUM Table 4-12 + PEM for eciwx/ecowx).
    localparam logic [31:0] DSISR_DSTORE   = 32'h8000_0000; // PPC bit 0
    localparam logic [31:0] DSISR_PROT     = 32'h0800_0000; // PPC bit 4
    localparam logic [31:0] DSISR_LARX_DS  = 32'h0400_0000; // PPC bit 5
    localparam logic [31:0] DSISR_STORE    = 32'h0200_0000; // PPC bit 6
    localparam logic [31:0] DSISR_EAR_DIS  = 32'h0010_0000; // PPC bit 11 (eciwx/ecowx, EAR[E]=0)

    // SRR1 program-exception cause bits (PPC bits 11..14 -> Verilog 20..17).
    localparam logic [31:0] SRR1_PROG_FP   = 32'h0010_0000;
    localparam logic [31:0] SRR1_PROG_ILL  = 32'h0008_0000;
    localparam logic [31:0] SRR1_PROG_PRIV = 32'h0004_0000;
    localparam logic [31:0] SRR1_PROG_TRAP = 32'h0002_0000;

    // Encode DSISR for alignment exceptions from the faulting instruction
    // (MPC603EUM Table 4-14 / MPCFPE32B Table 6-12; 32-bit D-form and X-form).
    function automatic logic [31:0] align_dsisr_from_inst(input logic [31:0] raw_inst);
        if (raw_inst[31:26] == 6'd31) begin
            // X-form (e.g., lwarx, stwcx.): bits 15:16=inst[29:30], 17=inst[25],
            // 18:21=inst[21:24], 22:26=inst[6:10], 27:31=inst[11:15].
            align_dsisr_from_inst = {
                15'd0,
                raw_inst[2:1],
                raw_inst[6],
                raw_inst[10:7],
                raw_inst[25:21],
                raw_inst[20:16]
            };
        end else begin
            // D-form (e.g., lmw, stmw): bits 15:16=0, 17=inst[5],
            // 18:21=inst[1:4], 22:26=inst[6:10], 27:31=inst[11:15].
            align_dsisr_from_inst = {
                17'd0,
                raw_inst[26],
                raw_inst[30:27],
                raw_inst[25:21],
                raw_inst[20:16]
            };
        end
    endfunction

    // SPR numbers (decoded: {inst[15:11], inst[20:16]}).
    localparam logic [9:0] SPR_XER    = 10'd1;
    localparam logic [9:0] SPR_LR     = 10'd8;
    localparam logic [9:0] SPR_CTR    = 10'd9;
    localparam logic [9:0] SPR_DSISR  = 10'd18;
    localparam logic [9:0] SPR_DAR    = 10'd19;
    localparam logic [9:0] SPR_DEC    = 10'd22;
    localparam logic [9:0] SPR_SDR1   = 10'd25;
    localparam logic [9:0] SPR_SRR0   = 10'd26;
    localparam logic [9:0] SPR_SRR1   = 10'd27;
    localparam logic [9:0] SPR_TBL_R  = 10'd268;
    localparam logic [9:0] SPR_TBU_R  = 10'd269;
    localparam logic [9:0] SPR_SPRG0  = 10'd272;
    localparam logic [9:0] SPR_SPRG1  = 10'd273;
    localparam logic [9:0] SPR_SPRG2  = 10'd274;
    localparam logic [9:0] SPR_SPRG3  = 10'd275;
    localparam logic [9:0] SPR_EAR    = 10'd282;
    localparam logic [9:0] SPR_TBL_W  = 10'd284;
    localparam logic [9:0] SPR_TBU_W  = 10'd285;
    localparam logic [9:0] SPR_PVR    = 10'd287;
    localparam logic [9:0] SPR_IBAT0U = 10'd528;
    localparam logic [9:0] SPR_IBAT0L = 10'd529;
    localparam logic [9:0] SPR_IBAT1U = 10'd530;
    localparam logic [9:0] SPR_IBAT1L = 10'd531;
    localparam logic [9:0] SPR_IBAT2U = 10'd532;
    localparam logic [9:0] SPR_IBAT2L = 10'd533;
    localparam logic [9:0] SPR_IBAT3U = 10'd534;
    localparam logic [9:0] SPR_IBAT3L = 10'd535;
    localparam logic [9:0] SPR_DBAT0U = 10'd536;
    localparam logic [9:0] SPR_DBAT0L = 10'd537;
    localparam logic [9:0] SPR_DBAT1U = 10'd538;
    localparam logic [9:0] SPR_DBAT1L = 10'd539;
    localparam logic [9:0] SPR_DBAT2U = 10'd540;
    localparam logic [9:0] SPR_DBAT2L = 10'd541;
    localparam logic [9:0] SPR_DBAT3U = 10'd542;
    localparam logic [9:0] SPR_DBAT3L = 10'd543;
    localparam logic [9:0] SPR_DMISS  = 10'd976;
    localparam logic [9:0] SPR_DCMP   = 10'd977;
    localparam logic [9:0] SPR_HASH1  = 10'd978;
    localparam logic [9:0] SPR_HASH2  = 10'd979;
    localparam logic [9:0] SPR_IMISS  = 10'd980;
    localparam logic [9:0] SPR_ICMP   = 10'd981;
    localparam logic [9:0] SPR_RPA    = 10'd982;
    localparam logic [9:0] SPR_HID0   = 10'd1008;
    localparam logic [9:0] SPR_HID1   = 10'd1009;
    localparam logic [9:0] SPR_IABR   = 10'd1010;

    // Exception types (priority order handled in ppc603e_except / core).
    typedef enum logic [4:0] {
        EXC_NONE     = 5'd0,
        EXC_RESET    = 5'd1,
        EXC_ALIGN    = 5'd2,
        EXC_PROG_ILL = 5'd3,
        EXC_PROG_PRV = 5'd4,
        EXC_PROG_TRP = 5'd5,
        EXC_FP_UNAV  = 5'd6,
        EXC_SC       = 5'd7,
        EXC_EXT      = 5'd8,
        EXC_DEC      = 5'd9,
        EXC_PROG_FP  = 5'd10,
        EXC_DSI      = 5'd11,
        EXC_ISI      = 5'd12,
        EXC_ITLB     = 5'd13,
        EXC_DTLB_L   = 5'd14,
        EXC_DTLB_S   = 5'd15,
        EXC_TRACE    = 5'd16,
        EXC_IABR     = 5'd17,
        EXC_SMI      = 5'd18,
        EXC_MCP      = 5'd19,
        EXC_SRESET   = 5'd20
    } exc_t;

    // Instruction execution unit / class.
    typedef enum logic [3:0] {
        UNIT_NOP    = 4'd0,
        UNIT_ALU    = 4'd1,
        UNIT_ROT    = 4'd2,
        UNIT_MUL    = 4'd3,
        UNIT_DIV    = 4'd4,
        UNIT_BR     = 4'd5,
        UNIT_LSU    = 4'd6,
        UNIT_CR     = 4'd7,
        UNIT_SYS    = 4'd8,
        UNIT_EXC    = 4'd9,
        UNIT_FPU    = 4'd10
    } unit_t;

    // ALU operations.
    typedef enum logic [4:0] {
        ALU_ADD     = 5'd0,  // a + b
        ALU_ADDC    = 5'd1,  // a + b, set CA
        ALU_ADDE    = 5'd2,  // a + b + CA, set CA
        ALU_ADDME   = 5'd3,  // a - 1 + CA, set CA
        ALU_ADDZE   = 5'd4,  // a + CA, set CA
        ALU_SUBF    = 5'd5,  // b - a
        ALU_SUBFC   = 5'd6,  // b + ~a + 1, set CA
        ALU_SUBFE   = 5'd7,  // b + ~a + CA, set CA
        ALU_SUBFME  = 5'd8,  // ~a - 1 + CA, set CA
        ALU_SUBFZE  = 5'd9,  // ~a + CA, set CA
        ALU_NEG     = 5'd10, // -a
        ALU_AND     = 5'd11,
        ALU_ANDC    = 5'd12,
        ALU_OR      = 5'd13,
        ALU_ORC     = 5'd14,
        ALU_XOR     = 5'd15,
        ALU_NAND    = 5'd16,
        ALU_NOR     = 5'd17,
        ALU_EQV     = 5'd18,
        ALU_EXTSB   = 5'd19,
        ALU_EXTSH   = 5'd20,
        ALU_CNTLZW  = 5'd21,
        ALU_CMP     = 5'd22,
        ALU_CMPL    = 5'd23,
        ALU_TRAP    = 5'd24,
        ALU_MULLI   = 5'd25  // handled via UNIT_MUL, kept unused here
    } alu_op_t;

    // Rotate / shift operations.
    typedef enum logic [2:0] {
        ROT_RLWINM  = 3'd0,
        ROT_RLWIMI  = 3'd1,
        ROT_RLWNM   = 3'd2,
        ROT_SLW     = 3'd3,
        ROT_SRW     = 3'd4,
        ROT_SRAW    = 3'd5,
        ROT_SRAWI   = 3'd6
    } rot_op_t;

    // Multiply / divide operations.
    typedef enum logic [2:0] {
        MD_MULLI    = 3'd0,
        MD_MULLW    = 3'd1,
        MD_MULHW    = 3'd2,
        MD_MULHWU   = 3'd3,
        MD_DIVW     = 3'd4,
        MD_DIVWU    = 3'd5
    } md_op_t;

    // Branch operations.
    typedef enum logic [1:0] {
        BR_B        = 2'd0,
        BR_BC       = 2'd1,
        BR_BCLR     = 2'd2,
        BR_BCCTR    = 2'd3
    } br_op_t;

    // Condition register operations.
    typedef enum logic [3:0] {
        CR_AND      = 4'd0,
        CR_ANDC     = 4'd1,
        CR_OR       = 4'd2,
        CR_ORC      = 4'd3,
        CR_XOR      = 4'd4,
        CR_NAND     = 4'd5,
        CR_NOR      = 4'd6,
        CR_EQV      = 4'd7,
        CR_MCRF     = 4'd8,
        CR_MCRXR    = 4'd9,
        CR_MFCR     = 4'd10,
        CR_MTCRF    = 4'd11
    } cr_op_t;

    // System operations.
    typedef enum logic [3:0] {
        SYS_MFMSR   = 4'd0,
        SYS_MTMSR   = 4'd1,
        SYS_MFSPR   = 4'd2,
        SYS_MTSPR   = 4'd3,
        SYS_MFTB    = 4'd4,
        SYS_RFI     = 4'd5,
        SYS_SYNC    = 4'd6, // sync, isync, eieio
        SYS_MFSR    = 4'd7,
        SYS_MTSR    = 4'd8,
        SYS_MFSRIN  = 4'd9,
        SYS_MTSRIN  = 4'd10,
        SYS_TLBIE   = 4'd11,
        SYS_TLBLD   = 4'd12,
        SYS_TLBLI   = 4'd13
    } sys_op_t;

    // Load/Store operations.
    typedef enum logic [4:0] {
        LSU_LOAD    = 5'd0,
        LSU_STORE   = 5'd1,
        LSU_LMW     = 5'd2,
        LSU_STMW    = 5'd3,
        LSU_LSWI    = 5'd4,
        LSU_LSWX    = 5'd5,
        LSU_STSWI   = 5'd6,
        LSU_STSWX   = 5'd7,
        LSU_DCBZ    = 5'd8,
        LSU_LWARX   = 5'd9,
        LSU_STWCX   = 5'd10,
        LSU_FLOAD   = 5'd11,
        LSU_FSTORE  = 5'd12,
        LSU_STFIWX  = 5'd13,
        LSU_DCBF    = 5'd14,
        LSU_DCBST   = 5'd15,
        LSU_DCBI    = 5'd16,
        LSU_ICBI    = 5'd17
    } lsu_op_t;

    // Decoded instruction bundle (passed from ID to EX).
    typedef struct packed {
        unit_t       unit;
        alu_op_t     alu_op;
        rot_op_t     rot_op;
        md_op_t      md_op;
        br_op_t      br_op;
        cr_op_t      cr_op;
        sys_op_t     sys_op;
        lsu_op_t     lsu_op;
        logic [4:0]  rd;         // rD destination (or rA when dest is rA)
        logic [4:0]  rs;         // rS source (always inst[25:21])
        logic [4:0]  ra;         // rA
        logic [4:0]  rb;         // rB
        logic [4:0]  sh;         // shift/NB/SH field
        logic [4:0]  mb;         // MB field
        logic [4:0]  me;         // ME field
        logic [4:0]  bo;         // BO or TO field
        logic [4:0]  bi;         // BI field
        logic [2:0]  crf_d;      // CR destination field (0..7)
        logic [2:0]  crf_s;      // CR source field (0..7)
        logic [7:0]  crm;        // mtcrf CRM mask
        logic [9:0]  spr;        // decoded SPR/TBR number
        logic [3:0]  sr;         // segment register index
        logic [31:0] imm;        // sign/zero-extended immediate or branch offset
        logic        use_ra;     // instruction reads rA (0 means literal 0 if ra==0 for ra_or_zero)
        logic        ra_zero;    // when ra==0, operand A is 0 (loads/stores, addi, addis)
        logic        use_rb;     // instruction reads rB
        logic        use_rs;     // instruction reads rS (encoded in rd field)
        logic        use_imm;    // operand B is imm instead of rB
        logic        wr_rd;      // writes GPR[rd]
        logic        wr_ra;      // update form writes EA to GPR[ra]
        logic        rc;         // record bit (updates CR0)
        logic        oe;         // overflow enable (updates XER[OV,SO])
        logic        lk;         // link bit (branch writes LR)
        logic        aa;         // absolute address bit (branch)
        logic [1:0]  mem_size;   // 0=byte, 1=half, 2=word
        logic        mem_sign;   // algebraic (sign-extend halfword)
        logic        mem_rev;    // byte-reversed load/store
        logic        mem_upd;    // update form
        logic        is_serial;  // drain pipeline before executing
        logic        is_fp;      // floating-point instruction
        logic        is_ext;     // eciwx / ecowx external control op
        exc_t        dec_exc;    // decode-time exception (illegal / priv / fp_unavail / sc)
        logic        wr_cr_bit;  // CR logical writes a single bit
        logic        wr_cr_fld;  // cmp/mcrf/mcrxr writes a 4-bit CR field
        logic        wr_cr_all;  // mtcrf writes selected fields
        logic        wr_ca;      // updates XER[CA]
        logic        rd_cr;      // instruction reads CR
        logic        rd_xer;     // instruction reads XER
        logic        rd_lr;      // instruction reads LR
        logic        rd_ctr;     // instruction reads CTR
        logic        wr_lr;      // instruction writes LR
        logic        wr_ctr;     // instruction writes CTR
        fp_op_t      fp_op;      // FPU operation
        logic [4:0]  frc;        // third FPR index (frC or store source frS)
        logic        rd_fpr;     // reads FPR/FPSCR/CR1 (scoreboard)
        logic        wr_fpr;     // writes FPR
        logic        rd_fpscr;   // reads FPSCR
        logic        wr_fpscr;   // writes FPSCR
    } dec_t;

endpackage
