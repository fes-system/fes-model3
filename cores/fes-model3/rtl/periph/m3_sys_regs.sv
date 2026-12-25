// SPDX-License-Identifier: GPL-3.0-or-later
// Clean-room Mainboard System Registers & IRQ controller for Sega Model 3 Step 1.0
// (0xF0100000..0xF010003F, mirrored at 0xFE100000, byte lane 0, stride 4).
//
// Offset map (word index = addr[5:2]):
//   0x08 (2): CROM bank select (active-low 4-bit, reset 0xFF -> bank 0)
//   0x0C (3): JTAG TAP control write ({TRST#=b7, TCK=b6, TDI=b5, TMS=b2})
//   0x10 (4): JTAG TAP TDO read (bit 5)
//   0x14 (5): IRQ enable (8-bit, immediate effect on ppc_int_n)
//   0x18 (6): IRQ pending read / W1C ack (bit 6 = live USART level IRQ)
//   0x1C (7): LED / status strobe (reads 0xFF)
//
// 53C810 PCI INTA# (scsi_irq) bypasses the 8-bit board mask and ORs straight
// into PPC external interrupt (int_n).

module m3_sys_regs (
    input  logic       clk,
    input  logic       rst,

    // Register interface (byte lane 0)
    input  logic       reg_req,
    input  logic       reg_we,
    input  logic [3:0] reg_addr, // word offset (addr[5:2])
    input  logic [7:0] reg_wdata,
    output logic [7:0] reg_rdata,

    // CROM bank output (active-high bank index 0..15)
    output logic [3:0] crom_bank,

    // JTAG TAP pins
    output logic       jtag_trst_n,
    output logic       jtag_tck,
    output logic       jtag_tdi,
    output logic       jtag_tms,
    input  logic       jtag_tdo,

    // Interrupt sources & Tilegen ack
    input  logic       irq_vblank_end,   // asserts 0x0D (VD0|VDP|VGP)
    input  logic       irq_vbl,          // asserts 0x02 (VBL)
    input  logic       usart_irq,        // live level-sensitive bit 6 (0x40)
    input  logic       scsi_irq,         // unmasked 53C810 PCI INTA#
    input  logic       tg_irq_ack_valid,
    input  logic [7:0] tg_irq_ack_mask,

    // Output to PPC 603e external interrupt pin (active-low)
    output logic       ppc_int_n,

    // Debug latch of last write to 0xF010001C (board LEDs; reads back 0xFF)
    output logic [7:0] dbg_led
);

    logic [7:0] crom_bank_reg;
    logic [7:0] jtag_ctrl;
    logic [7:0] irq_en;
    logic [7:0] irq_pend_lat; // latched bits 7, 5:0; bit 6 is live usart_irq
    logic [7:0] led_reg;

    wire [7:0] irq_pend = {irq_pend_lat[7], usart_irq, irq_pend_lat[5:0]};

    assign crom_bank   = ~crom_bank_reg[3:0];
    assign jtag_trst_n = jtag_ctrl[7];
    assign jtag_tck    = jtag_ctrl[6];
    assign jtag_tdi    = jtag_ctrl[5];
    assign jtag_tms    = jtag_ctrl[2];
    assign ppc_int_n   = !((((irq_pend & irq_en) != 8'd0) || scsi_irq));
    assign dbg_led     = led_reg;

    always_comb begin
        case (reg_addr)
            4'h2:    reg_rdata = crom_bank_reg;
            4'h4:    reg_rdata = {2'b00, jtag_tdo, 5'b00000};
            4'h5:    reg_rdata = irq_en;
            4'h6:    reg_rdata = irq_pend;
            4'h7:    reg_rdata = 8'hFF;
            default: reg_rdata = 8'hFF;
        endcase
    end

    wire [7:0] cpu_ack = (reg_req && reg_we && reg_addr == 4'h6) ? reg_wdata : 8'd0;
    wire [7:0] tg_ack  = tg_irq_ack_valid ? tg_irq_ack_mask : 8'd0;
    wire [7:0] irq_set = (irq_vblank_end ? 8'h0D : 8'h00) | (irq_vbl ? 8'h02 : 8'h00);

    always_ff @(posedge clk) begin
        if (rst) begin
            crom_bank_reg <= 8'hFF; // selects bank 0
            jtag_ctrl     <= 8'h80; // TRST# high (not in reset)
            irq_en        <= 8'h00;
            irq_pend_lat  <= 8'h00;
            led_reg       <= 8'hFF;
        end else begin
            irq_pend_lat <= ((irq_pend_lat & ~(cpu_ack | tg_ack)) | irq_set) & 8'hBF;

            if (reg_req && reg_we) begin
                case (reg_addr)
                    4'h2: crom_bank_reg <= reg_wdata;
                    4'h3: jtag_ctrl     <= reg_wdata;
                    4'h5: irq_en        <= reg_wdata;
                    4'h7: led_reg       <= reg_wdata;
                    default: ;
                endcase
            end
        end
    end

endmodule
