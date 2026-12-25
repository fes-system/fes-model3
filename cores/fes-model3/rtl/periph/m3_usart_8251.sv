// SPDX-License-Identifier: GPL-3.0-or-later
// Clean-room NEC uPD71051 / Intel 8251 MIDI USART for Sega Model 3 Step 1.0
// (0xF0080000 Data, 0xF0080004 Control/Status).
// Writing Data immediately clears TxRDY (IRQ 0x40) and holds it clear for
// TX_CYCLES (~320 us @ 66 MHz) while queueing bytes into a 16-byte TX FIFO.

module m3_usart_8251 #(
    parameter int TX_CYCLES = 21120
) (
    input  logic       clk,
    input  logic       rst,

    // Register port (reg_addr=0: Data, reg_addr=1: Control/Status)
    input  logic       reg_req,
    input  logic       reg_we,
    input  logic       reg_addr,
    input  logic [7:0] reg_wdata,
    output logic [7:0] reg_rdata,

    // Sound-board MIDI TX stream
    output logic       midi_tx_valid,
    output logic [7:0] midi_tx_data,
    input  logic       midi_tx_ready,

    // Optional sound-board MIDI RX input
    input  logic       midi_rx_valid,
    input  logic [7:0] midi_rx_data,

    // Level-sensitive IRQ output (drives board IRQ bit 6 = 0x40)
    output logic       irq_out
);

    logic        in_mode;
    logic [7:0]  mode_reg, cmd_reg;
    logic        tx_rdy, rx_rdy;
    logic [7:0]  rx_buf;
    logic [15:0] tx_cnt;

    // 16-byte TX FIFO so burst writes with IRQ masked are never lost
    logic [7:0] tx_fifo [0:15];
    logic [3:0] fifo_rd, fifo_wr;
    logic [4:0] fifo_cnt;

    wire tx_en    = cmd_reg[0];
    wire rx_en    = cmd_reg[2];
    wire tx_empty = (tx_cnt == 16'd0) && (fifo_cnt == 5'd0);

    assign midi_tx_valid = (fifo_cnt != 5'd0);
    assign midi_tx_data  = tx_fifo[fifo_rd];
    assign irq_out       = (tx_en && tx_rdy) || (rx_en && rx_rdy);

    wire [7:0] status_byte = {1'b1 /*DSR*/, 1'b0, 3'b000, tx_empty, rx_rdy, tx_rdy};

    always_comb begin
        if (reg_addr) reg_rdata = status_byte;
        else          reg_rdata = rx_buf;
    end

    wire fifo_push = reg_req && reg_we && !reg_addr && (fifo_cnt < 5'd16);
    wire fifo_pop  = midi_tx_valid && midi_tx_ready;
    wire rx_read   = reg_req && !reg_we && !reg_addr;

    always_ff @(posedge clk) begin
        if (rst) begin
            in_mode  <= 1'b1;
            mode_reg <= 8'd0;
            cmd_reg  <= 8'd0;
            tx_rdy   <= 1'b1;
            rx_rdy   <= 1'b0;
            rx_buf   <= 8'd0;
            tx_cnt   <= 16'd0;
            fifo_rd  <= 4'd0;
            fifo_wr  <= 4'd0;
            fifo_cnt <= 5'd0;
            for (int i = 0; i < 16; i++) tx_fifo[i] <= 8'd0;
        end else begin
            // Transmit hold-clear timer
            if (tx_cnt > 16'd0) begin
                if (tx_cnt == 16'd1) begin
                    tx_cnt <= 16'd0;
                    tx_rdy <= 1'b1;
                end else begin
                    tx_cnt <= tx_cnt - 16'd1;
                end
            end

            // FIFO push/pop
            if (fifo_push) begin
                tx_fifo[fifo_wr] <= reg_wdata;
                fifo_wr          <= fifo_wr + 4'd1;
            end
            if (fifo_pop) begin
                fifo_rd <= fifo_rd + 4'd1;
            end
            case ({fifo_push, fifo_pop})
                2'b10:   fifo_cnt <= fifo_cnt + 5'd1;
                2'b01:   fifo_cnt <= fifo_cnt - 5'd1;
                default: ;
            endcase

            // Optional RX
            if (rx_read)
                rx_rdy <= 1'b0;
            if (midi_rx_valid) begin
                rx_buf <= midi_rx_data;
                rx_rdy <= 1'b1;
            end

            // CPU register writes
            if (reg_req && reg_we) begin
                if (!reg_addr) begin
                    tx_rdy <= 1'b0;
                    tx_cnt <= (TX_CYCLES > 0) ? 16'(TX_CYCLES) : 16'd0;
                    if (TX_CYCLES <= 0) tx_rdy <= 1'b1;
                end else begin
                    if (in_mode) begin
                        mode_reg <= reg_wdata;
                        in_mode  <= 1'b0;
                    end else if (reg_wdata[6]) begin
                        // Internal reset returns state machine to Mode byte
                        in_mode  <= 1'b1;
                        cmd_reg  <= 8'd0;
                        tx_rdy   <= 1'b1;
                        rx_rdy   <= 1'b0;
                        tx_cnt   <= 16'd0;
                        fifo_rd  <= 4'd0;
                        fifo_wr  <= 4'd0;
                        fifo_cnt <= 5'd0;
                    end else begin
                        cmd_reg <= reg_wdata;
                    end
                end
            end
        end
    end

endmodule
