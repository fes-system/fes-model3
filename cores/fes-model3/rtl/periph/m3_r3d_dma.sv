// SPDX-License-Identifier: GPL-3.0-or-later
// Clean-room Real3D DMA controller & command register interface (0xC200_0000..0xC200_00FF)
// for Sega Model 3 Step 1.x / Step 2.x.
//
// Register map (byte offset from 0xC200_0000, big-endian PPC bus / LE internal words):
//   0x00 (W, LE32) : dma_src    (word-aligned source address)
//   0x04 (W, LE32) : dma_dst    (word-aligned destination address)
//   0x08 (W, LE32) : dma_len    (transfer count in 32-bit words; triggers copy)
//   0x0C (R, byte) : dma_status ({busy, 6'd0, irq_pend})
//   0x0D (W, byte) : dma_irqack (bit 0 clears irq_pend)
//   0x0E (RW,byte) : dma_cfg    (bit 7: byte-reverse 32-bit words; bit 0: IRQ enable)
//   0x10 (W, LE32) : dma_cmd    (bit 29: DMA ID -> 0x16C3_11DB; bit 31: read status reg w_le[5:2])
//   0x14 (RW,LE32) : dma_data   (R: command result LE32 on BE bus; W: sets 0xFFFF_FFFF)

module m3_r3d_dma (
    input  logic        clk,
    input  logic        rst,

    // 32-bit big-endian register port (be[3]=addr+0, be[0]=addr+3)
    input  logic        reg_req,
    input  logic        reg_we,
    input  logic [3:0]  reg_addr,       // word index (addr[5:2])
    input  logic [3:0]  reg_be,
    input  logic [31:0] reg_wdata,
    input  logic [31:0] r3d_stat_rdata, // LE32 word from m3_r3d_host (pre-addressed by w_le[5:2])
    output logic [31:0] reg_rdata,      // BE32 word

    // 32-bit byte-invariant DMA master port (be[3]=addr+0, be[0]=addr+3)
    output logic        dma_req,
    output logic        dma_we,
    output logic [31:2] dma_addr,
    output logic [3:0]  dma_be,
    output logic [31:0] dma_wdata,
    input  logic        dma_ack,
    input  logic [31:0] dma_rdata,

    // Interrupt & busy status
    output logic        irq_out,
    output logic        busy
);

    localparam logic [31:0] REAL3D_DMA_PCI_ID = 32'h16C3_11DB;

    function automatic logic [31:0] bswap32(input logic [31:0] x);
        bswap32 = {x[7:0], x[15:8], x[23:16], x[31:24]};
    endfunction

    function automatic logic [31:0] apply_be(
        input logic [31:0] old_v,
        input logic [31:0] new_v,
        input logic [3:0]  be
    );
        apply_be = {
            be[3] ? new_v[31:24] : old_v[31:24],
            be[2] ? new_v[23:16] : old_v[23:16],
            be[1] ? new_v[15:8]  : old_v[15:8],
            be[0] ? new_v[7:0]   : old_v[7:0]
        };
    endfunction

    typedef enum logic [1:0] {
        ST_IDLE = 2'd0,
        ST_RD   = 2'd1,
        ST_WR   = 2'd2
    } state_t;

    state_t      state;
    logic [31:0] dma_src, dma_dst, dma_len, dma_data, rd_buf;
    logic [7:0]  dma_cfg;
    logic        irq_pend;

    assign busy    = (state != ST_IDLE);
    assign irq_out = irq_pend;

    assign dma_req   = (state == ST_RD) || (state == ST_WR);
    assign dma_we    = (state == ST_WR);
    assign dma_addr  = (state == ST_WR) ? dma_dst[31:2] : dma_src[31:2];
    assign dma_be    = 4'hF;
    assign dma_wdata = rd_buf;

    // Combinational big-endian register readback
    always_comb begin
        unique case (reg_addr)
            4'h3:    reg_rdata = {{busy, 6'd0, irq_pend}, 8'h00, dma_cfg, 8'h00};
            4'h5:    reg_rdata = bswap32(dma_data);
            default: reg_rdata = 32'd0;
        endcase
    end

    wire [31:0] w_le  = bswap32(reg_wdata);
    wire [3:0]  be_le = {reg_be[0], reg_be[1], reg_be[2], reg_be[3]};

    always_ff @(posedge clk) begin
        if (rst) begin
            state    <= ST_IDLE;
            dma_src  <= 32'd0;
            dma_dst  <= 32'd0;
            dma_len  <= 32'd0;
            dma_data <= 32'd0;
            rd_buf   <= 32'd0;
            dma_cfg  <= 8'd0;
            irq_pend <= 1'b0;
        end else begin
            // DMA copy FSM
            unique case (state)
                ST_RD: begin
                    if (dma_ack) begin
                        rd_buf <= dma_cfg[7] ? bswap32(dma_rdata) : dma_rdata;
                        state  <= ST_WR;
                    end
                end
                ST_WR: begin
                    if (dma_ack) begin
                        dma_src <= dma_src + 32'd4;
                        dma_dst <= dma_dst + 32'd4;
                        dma_len <= dma_len - 32'd1;
                        if (dma_len == 32'd1) begin
                            state <= ST_IDLE;
                            if (dma_cfg[0]) irq_pend <= 1'b1;
                        end else begin
                            state <= ST_RD;
                        end
                    end
                end
                default: ;
            endcase

            // Host register writes (priority for explicit IRQ ack/config/data updates)
            if (reg_req && reg_we) begin
                unique case (reg_addr)
                    4'h0: dma_src <= apply_be(dma_src, w_le, be_le);
                    4'h1: dma_dst <= apply_be(dma_dst, w_le, be_le);
                    4'h2: begin
                        logic [31:0] next_len;
                        next_len = apply_be(dma_len, w_le, be_le);
                        dma_len <= next_len;
                        if (next_len == 32'd0) begin
                            if (dma_cfg[0]) irq_pend <= 1'b1;
                        end else begin
                            state <= ST_RD;
                        end
                    end
                    4'h3: begin
                        if (reg_be[2] && reg_wdata[16]) irq_pend <= 1'b0;
                        if (reg_be[1]) dma_cfg <= reg_wdata[15:8];
                    end
                    4'h4: begin
                        if (w_le[29])      dma_data <= REAL3D_DMA_PCI_ID;
                        else if (w_le[31]) dma_data <= r3d_stat_rdata;
                    end
                    4'h5: dma_data <= 32'hFFFF_FFFF;
                    default: ;
                endcase
            end
        end
    end

endmodule
