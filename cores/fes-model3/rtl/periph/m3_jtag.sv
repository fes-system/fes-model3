// SPDX-License-Identifier: GPL-3.0-or-later
// Clean-room IEEE 1149.1 JTAG TAP & 10/17-device Real3D daisy chain for
// Sega Model 3 Step 1.0 / 1.5 / 2.x (driven via system registers 0xF010000C / 0xF0100010).
//
// Chain order (TDI -> dev[0] -> ... -> dev[N-1] -> TDO, LSB shifted out first):
//   0: Jupiter  (5b IR, IDCODE 0x116C7057/0x316C7057/0x416C7057)
//   1: Mercury  (5b IR, IDCODE 0x216C3057/0x316C3057/0x416C3057, modeword IR=0x08 b2=block_culling, IR=0x09=57b cfg)
//   2: Venus    (5b IR, IDCODE 0x116C4057/0x216C4057/0x316C4057)
//   3: Earth0   (5b IR, IDCODE 0x216C5057/0x316C5057/0x416C5057)
//   4: 3D-RAM 0 (4b IR, reset BYPASS 0x0F)
//   5: Mars00   (5b IR, IDCODE 0x116C6057/0x216C6057/0x316C6057, modeword IR=0x08 b18=~sun_clamp_en)
//   6: Mars01   (5b IR, IDCODE 0x116C6057/0x216C6057/0x316C6057)
//   7: 3D-RAM 1 (4b IR, reset BYPASS 0x0F)
//   8: 3D-RAM 2 (4b IR, reset BYPASS 0x0F)
//   9: 3D-RAM 3 (4b IR, reset BYPASS 0x0F)
//   -- Step 2.x appends devices 10..16 --
//  10: Earth1   (5b IR, IDCODE 0x416C5057)
//  11: 3D-RAM 4 (4b IR, reset BYPASS 0x0F)
//  12: Mars10   (5b IR, IDCODE 0x316C6057)
//  13: Mars11   (5b IR, IDCODE 0x316C6057)
//  14: 3D-RAM 5 (4b IR, reset BYPASS 0x0F)
//  15: 3D-RAM 6 (4b IR, reset BYPASS 0x0F)
//  16: 3D-RAM 7 (4b IR, reset BYPASS 0x0F)

module m3_jtag (
    input  logic        clk,
    input  logic        rst,
    input  logic        step15,
    input  logic        step20 = 1'b0,
    input  logic        step21 = 1'b0,

    // TAP pins from m3_sys_regs
    input  logic        trst_n,
    input  logic        tck,
    input  logic        tdi,
    input  logic        tms,
    output logic        tdo,

    // Decoded Real3D mode outputs
    output logic        block_culling,
    output logic        sun_clamp_en,
    output logic [56:0] upd_mem_cfg
);

    localparam logic [31:0] ID_JUPITER_10 = 32'h116C_7057;
    localparam logic [31:0] ID_MERCURY_10 = 32'h216C_3057;
    localparam logic [31:0] ID_VENUS_10   = 32'h116C_4057;
    localparam logic [31:0] ID_EARTH0_10  = 32'h216C_5057;
    localparam logic [31:0] ID_MARS_10    = 32'h116C_6057;

    localparam logic [31:0] ID_JUPITER_15 = 32'h316C_7057;
    localparam logic [31:0] ID_MERCURY_15 = 32'h316C_3057;
    localparam logic [31:0] ID_VENUS_15   = 32'h216C_4057;
    localparam logic [31:0] ID_EARTH0_15  = 32'h316C_5057;
    localparam logic [31:0] ID_MARS_15    = 32'h216C_6057;

    localparam logic [31:0] ID_JUPITER_20 = 32'h416C_7057;
    localparam logic [31:0] ID_MERCURY_20 = 32'h416C_3057;
    localparam logic [31:0] ID_VENUS_20   = 32'h316C_4057;
    localparam logic [31:0] ID_EARTH0_20  = 32'h416C_5057;
    localparam logic [31:0] ID_MARS_20    = 32'h316C_6057;

    localparam logic [31:0] ID_JUPITER_21 = 32'h516C_7057;
    localparam logic [31:0] ID_EARTH0_21  = 32'h516C_5057;

    wire step2x = step20 || step21;
    wire [31:0] id_jupiter = step21 ? ID_JUPITER_21 : (step20 ? ID_JUPITER_20 : (step15 ? ID_JUPITER_15 : ID_JUPITER_10));
    wire [31:0] id_mercury = step2x ? ID_MERCURY_20 : (step15 ? ID_MERCURY_15 : ID_MERCURY_10);
    wire [31:0] id_venus   = step2x ? ID_VENUS_20   : (step15 ? ID_VENUS_15   : ID_VENUS_10);
    wire [31:0] id_earth0  = step21 ? ID_EARTH0_21  : (step20 ? ID_EARTH0_20  : (step15 ? ID_EARTH0_15  : ID_EARTH0_10));
    wire [31:0] id_mars    = step2x ? ID_MARS_20    : (step15 ? ID_MARS_15    : ID_MARS_10);

    localparam logic [4:0] IR_IDCODE   = 5'h03;
    localparam logic [4:0] IR_MODEWORD = 5'h08;
    localparam logic [4:0] IR_MER_CFG  = 5'h09;

    // IEEE 1149.1 16-state TAP FSM
    typedef enum logic [3:0] {
        TAP_TLR        = 4'd0,
        TAP_RTI        = 4'd1,
        TAP_SEL_DR     = 4'd2,
        TAP_CAP_DR     = 4'd3,
        TAP_SHIFT_DR   = 4'd4,
        TAP_EXIT1_DR   = 4'd5,
        TAP_PAUSE_DR   = 4'd6,
        TAP_EXIT2_DR   = 4'd7,
        TAP_UPDATE_DR  = 4'd8,
        TAP_SEL_IR     = 4'd9,
        TAP_CAP_IR     = 4'd10,
        TAP_SHIFT_IR   = 4'd11,
        TAP_EXIT1_IR   = 4'd12,
        TAP_PAUSE_IR   = 4'd13,
        TAP_EXIT2_IR   = 4'd14,
        TAP_UPDATE_IR  = 4'd15
    } tap_state_t;

    tap_state_t tap_state;
    logic prev_tck;

    // IR shift and latched registers
    logic [4:0] ir_sr0, ir_sr1, ir_sr2, ir_sr3, ir_sr5, ir_sr6;
    logic [4:0] ir_sr10, ir_sr12, ir_sr13;
    logic [3:0] ir_sr4, ir_sr7, ir_sr8, ir_sr9;
    logic [3:0] ir_sr11, ir_sr14, ir_sr15, ir_sr16;
    logic [4:0] ir_lat0, ir_lat1, ir_lat2, ir_lat3, ir_lat5, ir_lat6;
    logic [4:0] ir_lat10, ir_lat12, ir_lat13;

    // DR shift registers (ASICs: 32b except Mercury 57b for IR=0x09; 3DRAMs: 1b)
    logic [31:0] dr_sr0, dr_sr2, dr_sr3, dr_sr5, dr_sr6;
    logic [31:0] dr_sr10, dr_sr12, dr_sr13;
    logic [56:0] dr_sr1;
    logic        dr_sr4, dr_sr7, dr_sr8, dr_sr9;
    logic        dr_sr11, dr_sr14, dr_sr15, dr_sr16;

    // Latched ASIC modewords
    logic [31:0] mw_jup, mw_mer, mw_ven, mw_ear, mw_m0, mw_m1;
    logic [31:0] mw_ear1, mw_m10, mw_m11;

    assign block_culling = mw_mer[2];
    assign sun_clamp_en  = ~mw_m0[18];

    function automatic tap_state_t next_tap(input tap_state_t s, input logic tms_i);
        case (s)
            TAP_TLR:       next_tap = tms_i ? TAP_TLR       : TAP_RTI;
            TAP_RTI:       next_tap = tms_i ? TAP_SEL_DR    : TAP_RTI;
            TAP_SEL_DR:    next_tap = tms_i ? TAP_SEL_IR    : TAP_CAP_DR;
            TAP_CAP_DR:    next_tap = tms_i ? TAP_EXIT1_DR  : TAP_SHIFT_DR;
            TAP_SHIFT_DR:  next_tap = tms_i ? TAP_EXIT1_DR  : TAP_SHIFT_DR;
            TAP_EXIT1_DR:  next_tap = tms_i ? TAP_UPDATE_DR : TAP_PAUSE_DR;
            TAP_PAUSE_DR:  next_tap = tms_i ? TAP_EXIT2_DR  : TAP_PAUSE_DR;
            TAP_EXIT2_DR:  next_tap = tms_i ? TAP_UPDATE_DR : TAP_SHIFT_DR;
            TAP_UPDATE_DR: next_tap = tms_i ? TAP_SEL_DR    : TAP_RTI;
            TAP_SEL_IR:    next_tap = tms_i ? TAP_TLR       : TAP_CAP_IR;
            TAP_CAP_IR:    next_tap = tms_i ? TAP_EXIT1_IR  : TAP_SHIFT_IR;
            TAP_SHIFT_IR:  next_tap = tms_i ? TAP_EXIT1_IR  : TAP_SHIFT_IR;
            TAP_EXIT1_IR:  next_tap = tms_i ? TAP_UPDATE_IR : TAP_PAUSE_IR;
            TAP_PAUSE_IR:  next_tap = tms_i ? TAP_EXIT2_IR  : TAP_PAUSE_IR;
            TAP_EXIT2_IR:  next_tap = tms_i ? TAP_UPDATE_IR : TAP_SHIFT_IR;
            TAP_UPDATE_IR: next_tap = tms_i ? TAP_SEL_DR    : TAP_RTI;
            default:       next_tap = TAP_TLR;
        endcase
    endfunction

    function automatic logic is_32b_ir(input logic [4:0] ir);
        is_32b_ir = (ir == IR_IDCODE) || (ir == IR_MODEWORD);
    endfunction

    wire tck_rise =  tck && !prev_tck;
    wire tck_fall = !tck &&  prev_tck;

    // Reset helper task
    task automatic reset_devices();
        ir_lat0 <= IR_IDCODE;
        ir_lat1 <= IR_IDCODE;
        ir_lat2 <= IR_IDCODE;
        ir_lat3 <= IR_IDCODE;
        ir_lat5 <= IR_IDCODE;
        ir_lat6 <= IR_IDCODE;
        ir_lat10 <= IR_IDCODE;
        ir_lat12 <= IR_IDCODE;
        ir_lat13 <= IR_IDCODE;
        mw_jup  <= 32'd0;
        mw_mer  <= 32'd0;
        mw_ven  <= 32'd0;
        mw_ear  <= 32'd0;
        mw_m0   <= 32'd0;
        mw_m1   <= 32'd0;
        mw_ear1 <= 32'd0;
        mw_m10  <= 32'd0;
        mw_m11  <= 32'd0;
        upd_mem_cfg <= 57'd0;
    endtask

    always_ff @(posedge clk) begin
        if (rst) begin
            tap_state <= TAP_TLR;
            prev_tck  <= 1'b0;
            tdo       <= 1'b0;
            ir_sr0 <= 5'd0; ir_sr1 <= 5'd0; ir_sr2 <= 5'd0; ir_sr3 <= 5'd0; ir_sr5 <= 5'd0; ir_sr6 <= 5'd0;
            ir_sr10 <= 5'd0; ir_sr12 <= 5'd0; ir_sr13 <= 5'd0;
            ir_sr4 <= 4'd0; ir_sr7 <= 4'd0; ir_sr8 <= 4'd0; ir_sr9 <= 4'd0;
            ir_sr11 <= 4'd0; ir_sr14 <= 4'd0; ir_sr15 <= 4'd0; ir_sr16 <= 4'd0;
            dr_sr0 <= 32'd0; dr_sr1 <= 57'd0; dr_sr2 <= 32'd0; dr_sr3 <= 32'd0; dr_sr5 <= 32'd0; dr_sr6 <= 32'd0;
            dr_sr10 <= 32'd0; dr_sr12 <= 32'd0; dr_sr13 <= 32'd0;
            dr_sr4 <= 1'b0; dr_sr7 <= 1'b0; dr_sr8 <= 1'b0; dr_sr9 <= 1'b0;
            dr_sr11 <= 1'b0; dr_sr14 <= 1'b0; dr_sr15 <= 1'b0; dr_sr16 <= 1'b0;
            reset_devices();
        end else if (!trst_n) begin
            tap_state <= TAP_TLR;
            prev_tck  <= tck;
            tdo       <= 1'b0;
            reset_devices();
        end else begin
            prev_tck <= tck;

            if (tck_rise) begin
                case (tap_state)
                    TAP_TLR: reset_devices();

                    TAP_CAP_IR: begin
                        ir_sr0 <= 5'b00001; ir_sr1 <= 5'b00001; ir_sr2 <= 5'b00001;
                        ir_sr3 <= 5'b00001; ir_sr4 <= 4'b1001;  ir_sr5 <= 5'b00001;
                        ir_sr6 <= 5'b00001; ir_sr7 <= 4'b1001;  ir_sr8 <= 4'b1001;
                        ir_sr9 <= 4'b1001;
                        ir_sr10 <= 5'b00001; ir_sr11 <= 4'b1001; ir_sr12 <= 5'b00001;
                        ir_sr13 <= 5'b00001; ir_sr14 <= 4'b1001; ir_sr15 <= 4'b1001;
                        ir_sr16 <= 4'b1001;
                    end

                    TAP_SHIFT_IR: begin
                        ir_sr0  <= {tdi,        ir_sr0[4:1]};
                        ir_sr1  <= {ir_sr0[0],  ir_sr1[4:1]};
                        ir_sr2  <= {ir_sr1[0],  ir_sr2[4:1]};
                        ir_sr3  <= {ir_sr2[0],  ir_sr3[4:1]};
                        ir_sr4  <= {ir_sr3[0],  ir_sr4[3:1]};
                        ir_sr5  <= {ir_sr4[0],  ir_sr5[4:1]};
                        ir_sr6  <= {ir_sr5[0],  ir_sr6[4:1]};
                        ir_sr7  <= {ir_sr6[0],  ir_sr7[3:1]};
                        ir_sr8  <= {ir_sr7[0],  ir_sr8[3:1]};
                        ir_sr9  <= {ir_sr8[0],  ir_sr9[3:1]};
                        ir_sr10 <= {ir_sr9[0],  ir_sr10[4:1]};
                        ir_sr11 <= {ir_sr10[0], ir_sr11[3:1]};
                        ir_sr12 <= {ir_sr11[0], ir_sr12[4:1]};
                        ir_sr13 <= {ir_sr12[0], ir_sr13[4:1]};
                        ir_sr14 <= {ir_sr13[0], ir_sr14[3:1]};
                        ir_sr15 <= {ir_sr14[0], ir_sr15[3:1]};
                        ir_sr16 <= {ir_sr15[0], ir_sr16[3:1]};
                    end

                    TAP_CAP_DR: begin
                        dr_sr0  <= (ir_lat0 == IR_IDCODE) ? id_jupiter : ((ir_lat0 == IR_MODEWORD) ? mw_jup : 32'd0);
                        dr_sr1  <= (ir_lat1 == IR_IDCODE) ? {25'd0, id_mercury} :
                                   (ir_lat1 == IR_MODEWORD) ? {25'd0, mw_mer} :
                                   (ir_lat1 == IR_MER_CFG)  ? upd_mem_cfg : 57'd0;
                        dr_sr2  <= (ir_lat2 == IR_IDCODE) ? id_venus  : ((ir_lat2 == IR_MODEWORD) ? mw_ven : 32'd0);
                        dr_sr3  <= (ir_lat3 == IR_IDCODE) ? id_earth0 : ((ir_lat3 == IR_MODEWORD) ? mw_ear : 32'd0);
                        dr_sr4  <= 1'b0;
                        dr_sr5  <= (ir_lat5 == IR_IDCODE) ? id_mars   : ((ir_lat5 == IR_MODEWORD) ? mw_m0  : 32'd0);
                        dr_sr6  <= (ir_lat6 == IR_IDCODE) ? id_mars   : ((ir_lat6 == IR_MODEWORD) ? mw_m1  : 32'd0);
                        dr_sr7  <= 1'b0;
                        dr_sr8  <= 1'b0;
                        dr_sr9  <= 1'b0;
                        dr_sr10 <= (ir_lat10 == IR_IDCODE) ? id_earth0 : ((ir_lat10 == IR_MODEWORD) ? mw_ear1 : 32'd0);
                        dr_sr11 <= 1'b0;
                        dr_sr12 <= (ir_lat12 == IR_IDCODE) ? id_mars   : ((ir_lat12 == IR_MODEWORD) ? mw_m10  : 32'd0);
                        dr_sr13 <= (ir_lat13 == IR_IDCODE) ? id_mars   : ((ir_lat13 == IR_MODEWORD) ? mw_m11  : 32'd0);
                        dr_sr14 <= 1'b0;
                        dr_sr15 <= 1'b0;
                        dr_sr16 <= 1'b0;
                    end

                    TAP_SHIFT_DR: begin
                        if (is_32b_ir(ir_lat0)) dr_sr0 <= {tdi, dr_sr0[31:1]};
                        else                    dr_sr0 <= {31'd0, tdi};

                        if (ir_lat1 == IR_MER_CFG)      dr_sr1 <= {dr_sr0[0], dr_sr1[56:1]};
                        else if (is_32b_ir(ir_lat1))    dr_sr1 <= {25'd0, dr_sr0[0], dr_sr1[31:1]};
                        else                            dr_sr1 <= {56'd0, dr_sr0[0]};

                        if (is_32b_ir(ir_lat2)) dr_sr2 <= {dr_sr1[0], dr_sr2[31:1]};
                        else                    dr_sr2 <= {31'd0, dr_sr1[0]};

                        if (is_32b_ir(ir_lat3)) dr_sr3 <= {dr_sr2[0], dr_sr3[31:1]};
                        else                    dr_sr3 <= {31'd0, dr_sr2[0]};

                        dr_sr4 <= dr_sr3[0];

                        if (is_32b_ir(ir_lat5)) dr_sr5 <= {dr_sr4, dr_sr5[31:1]};
                        else                    dr_sr5 <= {31'd0, dr_sr4};

                        if (is_32b_ir(ir_lat6)) dr_sr6 <= {dr_sr5[0], dr_sr6[31:1]};
                        else                    dr_sr6 <= {31'd0, dr_sr5[0]};

                        dr_sr7 <= dr_sr6[0];
                        dr_sr8 <= dr_sr7;
                        dr_sr9 <= dr_sr8;

                        if (is_32b_ir(ir_lat10)) dr_sr10 <= {dr_sr9, dr_sr10[31:1]};
                        else                     dr_sr10 <= {31'd0, dr_sr9};

                        dr_sr11 <= dr_sr10[0];

                        if (is_32b_ir(ir_lat12)) dr_sr12 <= {dr_sr11, dr_sr12[31:1]};
                        else                     dr_sr12 <= {31'd0, dr_sr11};

                        if (is_32b_ir(ir_lat13)) dr_sr13 <= {dr_sr12[0], dr_sr13[31:1]};
                        else                     dr_sr13 <= {31'd0, dr_sr12[0]};

                        dr_sr14 <= dr_sr13[0];
                        dr_sr15 <= dr_sr14;
                        dr_sr16 <= dr_sr15;
                    end

                    default: ;
                endcase
                tap_state <= next_tap(tap_state, tms);
            end else if (tck_fall) begin
                case (tap_state)
                    TAP_SHIFT_IR: tdo <= step2x ? ir_sr16[0] : ir_sr9[0];
                    TAP_SHIFT_DR: tdo <= step2x ? dr_sr16    : dr_sr9;
                    TAP_UPDATE_IR: begin
                        ir_lat0  <= ir_sr0;
                        ir_lat1  <= ir_sr1;
                        ir_lat2  <= ir_sr2;
                        ir_lat3  <= ir_sr3;
                        ir_lat5  <= ir_sr5;
                        ir_lat6  <= ir_sr6;
                        ir_lat10 <= ir_sr10;
                        ir_lat12 <= ir_sr12;
                        ir_lat13 <= ir_sr13;
                    end
                    TAP_UPDATE_DR: begin
                        if (ir_lat0 == IR_MODEWORD)  mw_jup  <= dr_sr0;
                        if (ir_lat1 == IR_MODEWORD)  mw_mer  <= dr_sr1[31:0];
                        if (ir_lat1 == IR_MER_CFG)   upd_mem_cfg <= dr_sr1;
                        if (ir_lat2 == IR_MODEWORD)  mw_ven  <= dr_sr2;
                        if (ir_lat3 == IR_MODEWORD)  mw_ear  <= dr_sr3;
                        if (ir_lat5 == IR_MODEWORD)  mw_m0   <= dr_sr5;
                        if (ir_lat6 == IR_MODEWORD)  mw_m1   <= dr_sr6;
                        if (ir_lat10 == IR_MODEWORD) mw_ear1 <= dr_sr10;
                        if (ir_lat12 == IR_MODEWORD) mw_m10  <= dr_sr12;
                        if (ir_lat13 == IR_MODEWORD) mw_m11  <= dr_sr13;
                    end
                    default: ;
                endcase
            end
        end
    end

endmodule
