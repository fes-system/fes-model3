// SPDX-License-Identifier: GPL-3.0-or-later
// Clean-room Sega 315-5649 I/O controller + 93C46 64x16 serial EEPROM for
// Model 3 Step 1.0 (0xF0040000..0xF004003F, mirrored at 0xFE040000, stride 4).
//
// Digital inputs are active-low (1 = released, 0 = pressed).
// 93C46 EEPROM DO is active-high on Port B bit 5 when Port A bit 0 == 1.

module m3_io_5649 #(
    parameter int SKI_FRAME_CLKS = 1_666_667
) (
    input  logic        clk,
    input  logic        rst,
    input  logic        cfg_ski = 1'b0,

    // Register interface (reg_addr = addr[5:2], byte lane 0)
    input  logic        reg_req,
    input  logic        reg_we,
    input  logic [3:0]  reg_addr,
    input  logic [7:0]  reg_wdata,
    output logic [7:0]  reg_rdata,

    // Active-low board/player inputs
    input  logic [7:0]  in_sys_b0, // b0=Coin1, b1=Coin2, b2=TestA, b3=SvcA, b4=Start1, b5=Start2
    input  logic [7:0]  in_sys_b1, // b7=TestB, b6=SvcB (b5 replaced by EEPROM DO)
    input  logic [7:0]  in_p1,     // b0=P, b1=K, b2=G, b3=E, b4=D, b5=U, b6=R, b7=L
    input  logic [7:0]  in_p2,
    input  logic [7:0]  in_dsw,
    input  logic [63:0] in_adc, // 8 x 8-bit ADC channels (ch0=[7:0]..ch7=[63:56])

    // Output latches
    output logic [7:0]  out_port_e, // billboard / drive board
    output logic [7:0]  out_port_f, // lamps

    // Optional host EEPROM preload / readback port (active when eep_host_en=1)
    input  logic        eep_host_en,
    input  logic        eep_host_we,
    input  logic [5:0]  eep_host_addr,
    input  logic [15:0] eep_host_wdata,
    output logic [15:0] eep_host_rdata
);

    logic [7:0] port_a, dir_reg, mode_reg;
    logic [2:0] adc_ch;

    // Simulated Ski Champ drive board (CSkiBoard) status state when cfg_ski=1.
    // Returns 0xCF->0xCE->0xCD->0xCC over 20 frames, 0x80 once after ready,
    // then responds to 0xD0..0xDF read-mode selects on port E (reg 4).
    logic [20:0] ski_div;
    logic [4:0]  ski_init_frames;
    logic        ski_init_done;
    logic [2:0]  ski_read_mode;
    logic [7:0]  ski_status_flags;
    logic [7:0]  ski_rdata;

    // -------------------------------------------------------------------------
    // 93C46 64x16 Serial EEPROM backed by 1 M20K + 64-bit written mask
    // -------------------------------------------------------------------------
    logic [63:0] eep_written;
    logic        eep_we, eep_re;
    logic [5:0]  eep_waddr, eep_raddr;
    logic [15:0] eep_wdata, eep_rdata;

    m3_sdpram #(.WIDTH(16), .DEPTH(64)) u_eeprom (
        .clk   (clk),
        .we    (eep_we),
        .waddr (eep_waddr),
        .wdata (eep_wdata),
        .re    (eep_re),
        .raddr (eep_raddr),
        .rdata (eep_rdata)
    );

    assign eep_host_rdata = eep_written[eep_host_addr] ? eep_rdata : 16'hFFFF;

    typedef enum logic [2:0] {
        ES_CMD       = 3'd0,
        ES_READ_WAIT = 3'd1,
        ES_READ_OUT  = 3'd2,
        ES_WR_DATA   = 3'd3,
        ES_WR_EXEC   = 3'd4,
        ES_WRALL     = 3'd5
    } eep_state_t;

    eep_state_t  eep_state;
    logic        eep_locked, eep_do, prev_clk;
    logic        eep_prog_done;
    logic [2:0]  eep_busy_reads;
    logic [8:0]  eep_cmd_sr;
    logic [4:0]  eep_cnt;
    logic [5:0]  eep_addr;
    logic [15:0] eep_data_sr;
    logic [5:0]  eep_wrall_idx;

    wire eep_di  = port_a[5];
    wire eep_cs  = port_a[6];
    wire eep_clk = port_a[7];
    wire eep_clk_rise = eep_clk && !prev_clk;

    // Port A write triggers next-cycle edge detection via prev_clk
    wire [7:0] port_b_val = port_a[0]
                          ? {in_sys_b1[7:6], eep_do, in_sys_b1[4:0]}
                          : in_sys_b0;

    always_comb begin
        if (!ski_init_done) begin
            if      (ski_init_frames < 5'd5)  ski_rdata = 8'hCF;
            else if (ski_init_frames < 5'd10) ski_rdata = 8'hCE;
            else if (ski_init_frames < 5'd15) ski_rdata = 8'hCD;
            else if (ski_init_frames < 5'd20) ski_rdata = 8'hCC;
            else                              ski_rdata = 8'h80;
        end else begin
            case (ski_read_mode)
                3'd0:    ski_rdata = ski_status_flags;
                3'd1:    ski_rdata = 8'hCF;
                default: ski_rdata = 8'hFF;
            endcase
        end
    end

    always_comb begin
        case (reg_addr)
            4'h0:    reg_rdata = port_a;
            4'h1:    reg_rdata = port_b_val;
            4'h2:    reg_rdata = in_p1;
            4'h3:    reg_rdata = cfg_ski ? ski_rdata : in_p2;
            4'h4:    reg_rdata = out_port_e;
            4'h5:    reg_rdata = out_port_f;
            4'h6:    reg_rdata = in_dsw;
            4'h8:    reg_rdata = dir_reg;
            4'hD:    reg_rdata = 8'h0C; // RS-422 stub ready
            4'hE:    reg_rdata = mode_reg;
            4'hF:    reg_rdata = in_adc[{adc_ch, 3'b000} +: 8];
            default: reg_rdata = 8'hFF;
        endcase
    end

    // Combinational RAM port mux
    always_comb begin
        eep_we    = 1'b0;
        eep_waddr = eep_addr;
        eep_wdata = eep_data_sr;
        eep_re    = 1'b0;
        eep_raddr = eep_addr;

        if (eep_host_en) begin
            eep_we    = eep_host_we;
            eep_waddr = eep_host_addr;
            eep_wdata = eep_host_wdata;
            eep_re    = !eep_host_we;
            eep_raddr = eep_host_addr;
        end else begin
            if (eep_state == ES_READ_WAIT) begin
                eep_re    = 1'b1;
                eep_raddr = eep_addr;
            end else if (eep_state == ES_WR_EXEC) begin
                eep_we    = !eep_locked;
                eep_waddr = eep_addr;
                eep_wdata = eep_data_sr;
            end else if (eep_state == ES_WRALL) begin
                eep_we    = !eep_locked;
                eep_waddr = eep_wrall_idx;
                eep_wdata = eep_data_sr;
            end
        end
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            port_a        <= 8'd0;
            out_port_e    <= 8'd0;
            out_port_f    <= 8'd0;
            dir_reg       <= 8'hFF;
            mode_reg      <= 8'd0;
            adc_ch        <= 3'd0;
            eep_written   <= 64'd0;
            eep_state     <= ES_CMD;
            eep_locked     <= 1'b1;
            eep_do         <= 1'b1;
            prev_clk       <= 1'b0;
            eep_prog_done  <= 1'b0;
            eep_busy_reads <= 3'd0;
            eep_cmd_sr     <= 9'd0;
            eep_cnt       <= 5'd0;
            eep_addr      <= 6'd0;
            eep_data_sr      <= 16'd0;
            eep_wrall_idx    <= 6'd0;
            ski_div          <= 21'd0;
            ski_init_frames  <= 5'd0;
            ski_init_done    <= 1'b0;
            ski_read_mode    <= 3'd0;
            ski_status_flags <= 8'd0;
        end else begin
            prev_clk <= eep_clk;

            // Host preload tracking
            if (eep_host_en && eep_host_we) begin
                eep_written[eep_host_addr] <= 1'b1;
            end

            // CPU register writes
            if (reg_req && reg_we) begin
                case (reg_addr)
                    4'h0: port_a     <= reg_wdata;
                    4'h4: begin
                        out_port_e <= reg_wdata;
                        if (cfg_ski && reg_wdata[7:4] == 4'hD) begin
                            ski_read_mode <= reg_wdata[2:0];
                        end
                    end
                    4'h5: out_port_f <= reg_wdata;
                    4'h8: dir_reg    <= reg_wdata;
                    4'hE: mode_reg   <= reg_wdata;
                    4'hF: adc_ch     <= reg_wdata[2:0];
                    default: ;
                endcase
            end else if (reg_req && !reg_we && reg_addr == 4'hF) begin
                adc_ch <= adc_ch + 3'd1;
            end

            // Simulated Ski Champ drive board timing & read-side effects
            if (cfg_ski) begin
                if (!ski_init_done && ski_init_frames < 5'd20) begin
                    if (ski_div == 21'(SKI_FRAME_CLKS - 1)) begin
                        ski_div         <= 21'd0;
                        ski_init_frames <= ski_init_frames + 5'd1;
                    end else begin
                        ski_div <= ski_div + 21'd1;
                    end
                end
                if (reg_req && !reg_we && reg_addr == 4'h3) begin
                    if (!ski_init_done) begin
                        if (ski_init_frames == 5'd20) ski_init_done <= 1'b1;
                    end else if (ski_read_mode == 3'd0) begin
                        ski_status_flags <= ski_status_flags + 8'd1;
                    end
                end
            end else begin
                ski_div          <= 21'd0;
                ski_init_frames  <= 5'd0;
                ski_init_done    <= 1'b0;
                ski_read_mode    <= 3'd0;
                ski_status_flags <= 8'd0;
            end

            // 93C46 FSM
            if (eep_state == ES_WR_EXEC) begin
                if (!eep_locked) begin
                    eep_written[eep_addr] <= 1'b1;
                    eep_prog_done         <= 1'b1;
                end
                eep_do    <= 1'b1;
                eep_state <= ES_CMD;
                eep_cnt   <= 5'd0;
            end else if (eep_state == ES_WRALL) begin
                if (!eep_locked) eep_written[eep_wrall_idx] <= 1'b1;
                if (eep_wrall_idx == 6'd63) begin
                    if (!eep_locked) eep_prog_done <= 1'b1;
                    eep_do    <= 1'b1;
                    eep_state <= ES_CMD;
                    eep_cnt   <= 5'd0;
                end else begin
                    eep_wrall_idx <= eep_wrall_idx + 6'd1;
                end
            end else if (!eep_cs) begin
                eep_state  <= ES_CMD;
                eep_cnt    <= 5'd0;
                eep_cmd_sr <= 9'd0;
                if (eep_prog_done) begin
                    eep_prog_done  <= 1'b0;
                    eep_busy_reads <= 3'd4;
                    eep_do         <= 1'b0;
                end else if (eep_busy_reads == 3'd0) begin
                    eep_do <= 1'b1;
                end
            end else if (eep_state == ES_READ_WAIT) begin
                // Wait 1 clock for registered M20K read; hold dummy 0 on DO
                eep_state   <= ES_READ_OUT;
                eep_cnt     <= 5'd16;
                eep_data_sr <= 16'd0;
            end else if (eep_clk_rise) begin
                case (eep_state)
                    ES_CMD: begin
                        if (eep_cnt == 5'd0 && !eep_di) begin
                            // Ignore leading zeros before start bit '1'
                        end else begin
                            logic [8:0] nxt_cmd;
                            if (eep_cnt == 5'd0) begin
                                eep_busy_reads <= 3'd0;
                                eep_do         <= 1'b1;
                            end
                            nxt_cmd = {eep_cmd_sr[7:0], eep_di};
                            eep_cmd_sr <= nxt_cmd;
                            if (eep_cnt == 5'd8) begin
                                eep_cnt <= 5'd0;
                                case (nxt_cmd[7:6])
                                    2'b10: begin // READ
                                        eep_addr  <= nxt_cmd[5:0];
                                        eep_do    <= 1'b0; // dummy 0
                                        eep_state <= ES_READ_WAIT;
                                    end
                                    2'b01: begin // WRITE
                                        eep_addr    <= nxt_cmd[5:0];
                                        eep_data_sr <= 16'd0;
                                        eep_state   <= ES_WR_DATA;
                                    end
                                    2'b11: begin // ERASE
                                        eep_addr    <= nxt_cmd[5:0];
                                        eep_data_sr <= 16'hFFFF;
                                        eep_do      <= 1'b0;
                                        eep_state   <= ES_WR_EXEC;
                                    end
                                    2'b00: begin
                                        case (nxt_cmd[5:4])
                                            2'b00: eep_locked <= 1'b1; // EWDS
                                            2'b11: eep_locked <= 1'b0; // EWEN
                                            2'b10: begin               // ERAL
                                                if (!eep_locked) eep_written <= 64'd0;
                                                eep_do <= 1'b1;
                                            end
                                            2'b01: begin               // WRAL
                                                eep_data_sr <= 16'd0;
                                                eep_state   <= ES_WR_DATA;
                                                eep_addr    <= 6'd63;
                                                eep_cmd_sr  <= 9'h110; // tag WRAL
                                            end
                                        endcase
                                    end
                                endcase
                            end else begin
                                eep_cnt <= eep_cnt + 5'd1;
                            end
                        end
                    end

                    ES_READ_OUT: begin
                        logic [15:0] cur_w;
                        if (eep_cnt == 5'd16) begin
                            cur_w       = eep_written[eep_addr] ? eep_rdata : 16'hFFFF;
                            eep_do      <= cur_w[15];
                            eep_data_sr <= {cur_w[14:0], 1'b0};
                            eep_cnt     <= 5'd15;
                        end else if (eep_cnt == 5'd1) begin
                            eep_do    <= eep_data_sr[15];
                            eep_addr  <= eep_addr + 6'd1;
                            eep_state <= ES_READ_WAIT;
                        end else begin
                            eep_do      <= eep_data_sr[15];
                            eep_data_sr <= {eep_data_sr[14:0], 1'b0};
                            eep_cnt     <= eep_cnt - 5'd1;
                        end
                    end

                    ES_WR_DATA: begin
                        logic [15:0] nxt_d;
                        nxt_d = {eep_data_sr[14:0], eep_di};
                        eep_data_sr <= nxt_d;
                        if (eep_cnt == 5'd15) begin
                            eep_cnt <= 5'd0;
                            eep_do  <= 1'b0;
                            if (eep_cmd_sr[7:4] == 4'b0001) begin
                                eep_wrall_idx <= 6'd0;
                                eep_state     <= ES_WRALL;
                            end else begin
                                eep_state <= ES_WR_EXEC;
                            end
                        end else begin
                            eep_cnt <= eep_cnt + 5'd1;
                        end
                    end

                    default: eep_state <= ES_CMD;
                endcase
            end else if (eep_state == ES_CMD && eep_cnt == 5'd0 &&
                         reg_req && !reg_we && reg_addr == 4'h1 && port_a[0] &&
                         eep_busy_reads != 3'd0) begin
                // Model 93C46 RY/BY#: stay low briefly after WRITE/WRAL so
                // Step 1.5 firmware polling DO==0 then DO==1 exits both loops.
                eep_busy_reads <= eep_busy_reads - 3'd1;
                if (eep_busy_reads == 3'd1) begin
                    eep_do <= 1'b1;
                end
            end
        end
    end

endmodule
