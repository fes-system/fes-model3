// SPDX-License-Identifier: GPL-3.0-or-later
// Clean-room Motorola MPC105 / MPC106 PCI bridge for Sega Model 3 Step 1.x / 2.x.
//   Step 1.x (MPC105): 0xF0800CF8 (W) CONFIG_ADDR, 0xF0C00CF8 (RW) CONFIG_DATA, 0xF8FFF000 (W) dir
//   Step 2.x (MPC106): 0xFEC00000..FEDFFFFF (W) CONFIG_ADDR, 0xFEE00000..FEEFFFFF (RW) CONFIG_DATA
//
// Bus 0 devices:
//   Dev 0  (0x00): MPC105 (0x00011057) / MPC106 (0x00021057) — 256B config backed by 1 M20K
//   Dev 13 (0x0D): Real3D Merc (0x16C311DB Step 1.x / 0x178611DB Step 2.x) — Command + BAR0
//   Dev 14 (0x0E): NCR 53C810A (0x00011000) — Command + BAR0 + BAR1 (reset 0xC0000000)
//   Dev 16 (0x10): Step 2.x unknown device (0x182711DB)

module m3_mpc105 (
    input  logic        clk,
    input  logic        rst,
    input  logic        step20 = 1'b0,

    // CONFIG_ADDR write (LE32 value)
    input  logic        cfg_addr_we,
    input  logic [31:0] cfg_addr_wdata,

    // CONFIG_DATA access (LE32 word + LE byte enables: be[0] = offset +0)
    input  logic        cfg_data_req,
    input  logic        cfg_data_we,
    input  logic [3:0]  cfg_data_be,
    input  logic [31:0] cfg_data_wdata,
    output logic        cfg_data_ack,
    output logic [31:0] cfg_data_rdata,

    // Direct MPC105 internal register byte write (0xF8FFF000..0xF8FFF0FF)
    input  logic        dir_we,
    input  logic [7:0]  dir_addr,
    input  logic [7:0]  dir_wdata,

    // Decoded PCI BAR/command outputs
    output logic [15:0] r3d_cmd,
    output logic [31:0] r3d_bar0,
    output logic [15:0] scsi_cmd,
    output logic [31:0] scsi_bar0,
    output logic [31:0] scsi_bar1
);

    logic [31:0] cfg_addr;
    wire         cfg_en  = cfg_addr[31];
    wire [7:0]   cfg_bus = cfg_addr[23:16];
    wire [4:0]   cfg_dev = cfg_addr[15:11];
    wire [2:0]   cfg_fn  = cfg_addr[10:8];
    wire [5:0]   cfg_idx = cfg_addr[7:2];

    // Dev 0 (MPC105) 64 x 32-bit config space in 1 M20K + 64-bit written mask
    logic [63:0] dev0_written;
    logic        ram_we, ram_re;
    logic [5:0]  ram_waddr, ram_raddr;
    logic [31:0] ram_wdata, ram_rdata;

    m3_sdpram #(.WIDTH(32), .DEPTH(64)) u_dev0_cfg (
        .clk   (clk),
        .we    (ram_we),
        .waddr (ram_waddr),
        .wdata (ram_wdata),
        .re    (ram_re),
        .raddr (ram_raddr),
        .rdata (ram_rdata)
    );

    function automatic logic [31:0] dev0_reset_val(input logic [5:0] idx);
        case (idx)
            6'h00:   dev0_reset_val = step20 ? 32'h0002_1057 : 32'h0001_1057; // Vendor 0x1057, Device 0x0001/0x0002
            6'h01:   dev0_reset_val = 32'h0080_0006; // Cmd/Status (0x04)
            6'h02:   dev0_reset_val = 32'h0006_0000; // Class/Rev  (0x08)
            6'h03:   dev0_reset_val = step20 ? 32'h0000_0800 : 32'h0000_0000; // Cache Line (0x0C, MPC106)
            6'h1C:   dev0_reset_val = step20 ? 32'h00CD_0000 : 32'h0000_0000; // Output Drv (0x70, MPC106)
            6'h2A:   dev0_reset_val = 32'h0010_FF00; // PICR1      (0xA8)
            6'h2B:   dev0_reset_val = 32'h060C_000C; // PICR2      (0xAC)
            6'h2E:   dev0_reset_val = 32'h0400_0000; //            (0xB8)
            6'h30:   dev0_reset_val = step20 ? 32'h0000_0100 : 32'h0000_0000; // Err En 1   (0xC0, MPC106)
            6'h38:   dev0_reset_val = step20 ? 32'h0042_0FFF : 32'h0000_0000; // Emu Cfg 1  (0xE0, MPC106)
            6'h3A:   dev0_reset_val = step20 ? 32'h0020_0000 : 32'h0000_0000; // Emu Cfg 2  (0xE8, MPC106)
            6'h3C:   dev0_reset_val = 32'h0000_FF02; // MCCR1      (0xF0)
            6'h3D:   dev0_reset_val = 32'h0003_0000; // MCCR2      (0xF4)
            6'h3F:   dev0_reset_val = 32'h0000_0010; // MCCR4      (0xFC)
            default: dev0_reset_val = 32'h0000_0000;
        endcase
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
    logic        pend_we, pend_dir;
    logic [5:0]  pend_idx;
    logic [3:0]  pend_be;
    logic [31:0] pend_wdata;

    wire is_dev0  = cfg_en && (cfg_bus == 8'd0) && (cfg_fn == 3'd0) && (cfg_dev == 5'd0);
    wire is_r3d   = cfg_en && (cfg_bus == 8'd0) && (cfg_fn == 3'd0) && (cfg_dev == 5'd13);
    wire is_scsi  = cfg_en && (cfg_bus == 8'd0) && (cfg_fn == 3'd0) && (cfg_dev == 5'd14);
    wire is_dev16 = step20 && cfg_en && (cfg_bus == 8'd0) && (cfg_fn == 3'd0) && (cfg_dev == 5'd16);

    // Combinational RAM control so read/write commit with zero wasted hazard
    always_comb begin
        logic [31:0] cur_v;
        cur_v     = 32'd0;
        ram_we    = 1'b0;
        ram_waddr = pend_idx;
        ram_wdata = 32'd0;
        ram_re    = 1'b0;
        ram_raddr = cfg_idx;

        if (state == ST_IDLE) begin
            if (dir_we) begin
                ram_re    = 1'b1;
                ram_raddr = dir_addr[7:2];
            end else if (cfg_data_req && is_dev0) begin
                ram_re    = 1'b1;
                ram_raddr = cfg_idx;
            end
        end else if (state == ST_WR) begin
            cur_v     = dev0_written[pend_idx] ? ram_rdata : dev0_reset_val(pend_idx);
            ram_we    = 1'b1;
            ram_waddr = pend_idx;
            ram_wdata = apply_be(cur_v, pend_wdata, pend_be);
        end
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            cfg_addr       <= 32'd0;
            dev0_written   <= 64'd0;
            state          <= ST_IDLE;
            pend_we        <= 1'b0;
            pend_dir       <= 1'b0;
            pend_idx       <= 6'd0;
            pend_be        <= 4'd0;
            pend_wdata     <= 32'd0;
            cfg_data_ack   <= 1'b0;
            cfg_data_rdata <= 32'd0;
            r3d_cmd        <= 16'd0;
            r3d_bar0       <= 32'h8000_0000;
            scsi_cmd       <= 16'd0;
            scsi_bar0      <= 32'd0;
            scsi_bar1      <= 32'hC000_0000;
        end else begin
            cfg_data_ack <= 1'b0;
            if (cfg_addr_we) cfg_addr <= cfg_addr_wdata;

            unique case (state)
                ST_IDLE: begin
                    if (dir_we) begin
                        pend_dir   <= 1'b1;
                        pend_we    <= 1'b1;
                        pend_idx   <= dir_addr[7:2];
                        pend_be    <= 4'b0001 << dir_addr[1:0];
                        pend_wdata <= {4{dir_wdata}};
                        state      <= ST_WR;
                    end else if (cfg_data_req) begin
                        if (is_dev0) begin
                            pend_dir   <= 1'b0;
                            pend_we    <= cfg_data_we;
                            pend_idx   <= cfg_idx;
                            pend_be    <= cfg_data_be;
                            pend_wdata <= cfg_data_wdata;
                            state      <= cfg_data_we ? ST_WR : ST_RD;
                        end else if (is_r3d) begin
                            if (cfg_data_we) begin
                                logic [31:0] tmp;
                                case (cfg_idx)
                                    6'h01: begin tmp = apply_be({16'd0, r3d_cmd}, cfg_data_wdata, cfg_data_be); r3d_cmd <= tmp[15:0]; end
                                    6'h04: r3d_bar0 <= apply_be(r3d_bar0, cfg_data_wdata, cfg_data_be);
                                    default: ;
                                endcase
                            end else begin
                                case (cfg_idx)
                                    6'h00:   cfg_data_rdata <= step20 ? 32'h1786_11DB : 32'h16C3_11DB;
                                    6'h01:   cfg_data_rdata <= {16'd0, r3d_cmd};
                                    6'h04:   cfg_data_rdata <= r3d_bar0;
                                    default: cfg_data_rdata <= 32'd0;
                                endcase
                            end
                            cfg_data_ack <= 1'b1;
                        end else if (is_scsi) begin
                            if (cfg_data_we) begin
                                logic [31:0] tmp;
                                case (cfg_idx)
                                    6'h01: begin tmp = apply_be({16'd0, scsi_cmd}, cfg_data_wdata, cfg_data_be); scsi_cmd <= tmp[15:0]; end
                                    6'h04: scsi_bar0 <= apply_be(scsi_bar0, cfg_data_wdata, cfg_data_be);
                                    6'h05: scsi_bar1 <= apply_be(scsi_bar1, cfg_data_wdata, cfg_data_be);
                                    default: ;
                                endcase
                            end else begin
                                case (cfg_idx)
                                    6'h00:   cfg_data_rdata <= 32'h0001_1000;
                                    6'h01:   cfg_data_rdata <= {16'd0, scsi_cmd};
                                    6'h04:   cfg_data_rdata <= scsi_bar0;
                                    6'h05:   cfg_data_rdata <= scsi_bar1;
                                    default: cfg_data_rdata <= 32'd0;
                                endcase
                            end
                            cfg_data_ack <= 1'b1;
                        end else if (is_dev16) begin
                            if (!cfg_data_we)
                                cfg_data_rdata <= (cfg_idx == 6'h00) ? 32'h1827_11DB : 32'd0;
                            cfg_data_ack <= 1'b1;
                        end else begin
                            cfg_data_rdata <= 32'hFFFF_FFFF;
                            cfg_data_ack   <= 1'b1;
                        end
                    end
                end

                ST_RD: begin
                    cfg_data_rdata <= dev0_written[pend_idx] ? ram_rdata : dev0_reset_val(pend_idx);
                    cfg_data_ack   <= 1'b1;
                    state          <= ST_IDLE;
                end

                ST_WR: begin
                    dev0_written[pend_idx] <= 1'b1;
                    if (!pend_dir) cfg_data_ack <= 1'b1;
                    state <= ST_IDLE;
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
