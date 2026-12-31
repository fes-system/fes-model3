// SPDX-License-Identifier: GPL-3.0-or-later
// Clean-room 64-byte HPS LWH2F Avalon-MM cursor bridge to m3_de25_loader.
// Connected behind Qsys mm_ccb at pb_cpu_0 offset 0x10440 (HPS 0x2001_0440).
//
// Register map (byte offset, 32-bit word accesses):
//   0x00 (R)  : ID            = 32'h4D33_4831 ("M3H1")
//   0x04 (RW) : ADDR          = {2'b0, cursor[29:0]} (29:28: 00=Bank B low, 01=M3L1 regs, 10=Bank B hi VROM)
//   0x08 (RW) : DATA          = 32-bit R/W at cursor; auto-increments cursor+=4 when !cursor[28]
//   0x0C (RW) : DATA_NOINC    = 32-bit R/W at cursor without auto-increment
//   0x10 (R)  : BRIDGE_STATUS = {26'd0, timed_out, exec_hold, busy, grant_valid_mon, memory_ready_mon, running_mon}

module m3_hps_loader_bridge #(
    parameter int TIMEOUT_CYCLES = 65535
) (
    input  logic        clk,
    input  logic        rst,

    // 64-byte Avalon-MM slave (from Qsys mm_ccb m0 in machine_clk)
    input  logic [5:0]  avs_address,
    input  logic        avs_read,
    input  logic        avs_write,
    input  logic [3:0]  avs_byteenable,
    input  logic [31:0] avs_writedata,
    output logic [31:0] avs_readdata,
    output logic        avs_readdatavalid,
    output logic        avs_writeresponsevalid,
    output logic [1:0]  avs_response,
    output logic        avs_waitrequest,

    // Status monitors from managed shell / m3_de25_system
    input  logic        exec_hold,
    input  logic        grant_valid_mon,
    input  logic        memory_ready_mon,
    input  logic        running_mon,

    // 30-bit Avalon-MM master to m3_de25_system host_* port
    output logic [29:0] host_address,
    output logic [3:0]  host_byteenable,
    output logic        host_read,
    output logic        host_write,
    output logic [31:0] host_writedata,
    input  logic        host_waitrequest,
    input  logic        host_readdatavalid,
    input  logic [31:0] host_readdata
);

    localparam logic [31:0] BRIDGE_ID   = 32'h4D33_4831; // "M3H1"
    localparam logic [31:0] TIMEOUT_VAL = 32'hDEAD_BAAD;

    typedef enum logic [1:0] {
        ST_IDLE    = 2'd0,
        ST_WR_WAIT = 2'd1,
        ST_RD_REQ  = 2'd2,
        ST_RD_WAIT = 2'd3
    } state_t;

    state_t      state;
    logic [29:0] cursor;
    logic        auto_inc;
    logic [31:0] wr_data_lat;
    logic [3:0]  wr_be_lat;
    logic [15:0] to_cnt;
    logic        timed_out;

    wire [3:0] reg_idx    = avs_address[5:2];
    wire       is_data    = (reg_idx == 4'h2) || (reg_idx == 4'h3);
    wire       do_inc     = (reg_idx == 4'h2) && !cursor[28];
    wire       busy       = (state != ST_IDLE);

    assign avs_response    = 2'b00;
    assign avs_waitrequest = rst || busy;

    assign host_address    = cursor;
    assign host_byteenable = (state == ST_WR_WAIT) ? wr_be_lat : 4'hF;
    assign host_writedata  = wr_data_lat;
    assign host_write      = (state == ST_WR_WAIT);
    assign host_read       = (state == ST_RD_REQ);

    always_ff @(posedge clk) begin
        avs_readdatavalid      <= 1'b0;
        avs_writeresponsevalid <= 1'b0;

        if (rst) begin
            state        <= ST_IDLE;
            cursor       <= 30'd0;
            auto_inc     <= 1'b0;
            wr_data_lat  <= 32'd0;
            wr_be_lat    <= 4'hF;
            to_cnt       <= 16'd0;
            timed_out    <= 1'b0;
            avs_readdata <= 32'd0;
        end else begin
            unique case (state)
                ST_IDLE: begin
                    to_cnt <= 16'd0;
                    if (avs_write) begin
                        if (is_data) begin
                            wr_data_lat <= avs_writedata;
                            wr_be_lat   <= avs_byteenable;
                            auto_inc    <= do_inc;
                            state       <= ST_WR_WAIT;
                        end else begin
                            if (reg_idx == 4'h1) begin
                                cursor    <= {avs_writedata[29:2], 2'b00};
                                timed_out <= 1'b0;
                            end
                            avs_writeresponsevalid <= 1'b1;
                        end
                    end else if (avs_read) begin
                        if (is_data) begin
                            auto_inc <= do_inc;
                            state    <= ST_RD_REQ;
                        end else begin
                            unique case (reg_idx)
                                4'h0:    avs_readdata <= BRIDGE_ID;
                                4'h1:    avs_readdata <= {2'd0, cursor};
                                4'h4:    avs_readdata <= {26'd0, timed_out, exec_hold, busy, grant_valid_mon, memory_ready_mon, running_mon};
                                default: avs_readdata <= 32'd0;
                            endcase
                            avs_readdatavalid <= 1'b1;
                        end
                    end
                end

                ST_WR_WAIT: begin
                    if (!host_waitrequest) begin
                        if (auto_inc) cursor <= cursor + 30'd4;
                        to_cnt                 <= 16'd0;
                        avs_writeresponsevalid <= 1'b1;
                        state                  <= ST_IDLE;
                    end else if (to_cnt >= 16'(TIMEOUT_CYCLES)) begin
                        // Complete HPS bus write on timeout so a stuck Bank B cannot wedge the ARM bridge.
                        timed_out              <= 1'b1;
                        to_cnt                 <= 16'd0;
                        avs_writeresponsevalid <= 1'b1;
                        state                  <= ST_IDLE;
                    end else begin
                        to_cnt <= to_cnt + 16'd1;
                    end
                end

                ST_RD_REQ: begin
                    if (!host_waitrequest) begin
                        to_cnt <= 16'd0;
                        state  <= ST_RD_WAIT;
                    end else if (to_cnt >= 16'(TIMEOUT_CYCLES)) begin
                        timed_out         <= 1'b1;
                        to_cnt            <= 16'd0;
                        avs_readdata      <= TIMEOUT_VAL;
                        avs_readdatavalid <= 1'b1;
                        state             <= ST_IDLE;
                    end else begin
                        to_cnt <= to_cnt + 16'd1;
                    end
                end

                ST_RD_WAIT: begin
                    if (host_readdatavalid) begin
                        avs_readdata      <= host_readdata;
                        if (auto_inc) cursor <= cursor + 30'd4;
                        to_cnt            <= 16'd0;
                        avs_readdatavalid <= 1'b1;
                        state             <= ST_IDLE;
                    end else if (to_cnt >= 16'(TIMEOUT_CYCLES)) begin
                        timed_out         <= 1'b1;
                        to_cnt            <= 16'd0;
                        avs_readdata      <= TIMEOUT_VAL;
                        avs_readdatavalid <= 1'b1;
                        state             <= ST_IDLE;
                    end else begin
                        to_cnt <= to_cnt + 16'd1;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
