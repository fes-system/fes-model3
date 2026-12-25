// SPDX-License-Identifier: GPL-3.0-or-later
// Clean-room Epson RTC-72421 real-time clock for Sega Model 3 Step 1.0
// (0xF0140000..0xF014003F, mirrored at 0xFE140000).
// 16 x 4-bit BCD registers at 4-byte stride; byte +1 returns 0x03 (battery OK).

module m3_rtc_72421 (
    input  logic        clk,
    input  logic        rst,
    input  logic        tick_1hz,

    input  logic        reg_we,
    input  logic [3:0]  reg_addr,
    input  logic [3:0]  reg_wdata,
    output logic [3:0]  reg_rdata,
    output logic [31:0] word_rdata // Big-endian word: {4'd0, nibble, 8'h03, 16'h0000}
);

    logic [3:0] regs [0:15];

    assign reg_rdata  = regs[reg_addr];
    assign word_rdata = {4'd0, regs[reg_addr], 8'h03, 16'h0000};

    // Days in current month (BCD tens/ones)
    function automatic logic [7:0] days_in_month(input logic [7:0] mon, input logic [7:0] yr);
        logic leap;
        // Year 00..99 leap check: divisible by 4 (tens even & ones in {0,4,8}, or tens odd & ones in {2,6})
        leap = (!yr[4] && (yr[3:0] == 4'd0 || yr[3:0] == 4'd4 || yr[3:0] == 4'd8)) ||
               ( yr[4] && (yr[3:0] == 4'd2 || yr[3:0] == 4'd6));
        case (mon)
            8'h02:   days_in_month = leap ? 8'h29 : 8'h28;
            8'h04,
            8'h06,
            8'h09,
            8'h11:   days_in_month = 8'h30;
            default: days_in_month = 8'h31;
        endcase
    endfunction

    always_ff @(posedge clk) begin
        if (rst) begin
            // Default: 2026-12-25 00:00:00 Fri, 24-hour mode
            regs[0]  <= 4'd0; // sec ones
            regs[1]  <= 4'd0; // sec tens
            regs[2]  <= 4'd0; // min ones
            regs[3]  <= 4'd0; // min tens
            regs[4]  <= 4'd0; // hour ones
            regs[5]  <= 4'd0; // hour tens
            regs[6]  <= 4'd5; // day ones
            regs[7]  <= 4'd2; // day tens
            regs[8]  <= 4'd2; // month ones
            regs[9]  <= 4'd1; // month tens
            regs[10] <= 4'd6; // year ones
            regs[11] <= 4'd2; // year tens
            regs[12] <= 4'd5; // day of week (0..6)
            regs[13] <= 4'd0; // CD
            regs[14] <= 4'd0; // CE
            regs[15] <= 4'd4; // CF (bit 2 = 24h mode)
        end else begin
            if (reg_we) begin
                regs[reg_addr] <= reg_wdata;
            end else if (tick_1hz) begin
                if (regs[0] < 4'd9) begin
                    regs[0] <= regs[0] + 4'd1;
                end else begin
                    regs[0] <= 4'd0;
                    if (regs[1] < 4'd5) begin
                        regs[1] <= regs[1] + 4'd1;
                    end else begin
                        regs[1] <= 4'd0;
                        if (regs[2] < 4'd9) begin
                            regs[2] <= regs[2] + 4'd1;
                        end else begin
                            regs[2] <= 4'd0;
                            if (regs[3] < 4'd5) begin
                                regs[3] <= regs[3] + 4'd1;
                            end else begin
                                regs[3] <= 4'd0;
                                if ({regs[5][2:0], regs[4]} < 7'h23) begin
                                    if (regs[4] < 4'd9) begin
                                        regs[4] <= regs[4] + 4'd1;
                                    end else begin
                                        regs[4] <= 4'd0;
                                        regs[5] <= {1'b0, regs[5][2:0] + 3'd1};
                                    end
                                end else begin
                                    logic [7:0] dom_max;
                                    regs[4] <= 4'd0;
                                    regs[5] <= 4'd0;
                                    regs[12] <= (regs[12] >= 4'd6) ? 4'd0 : (regs[12] + 4'd1);
                                    dom_max = days_in_month({regs[9], regs[8]}, {regs[11], regs[10]});
                                    if ({regs[7], regs[6]} < dom_max) begin
                                        if (regs[6] < 4'd9) begin
                                            regs[6] <= regs[6] + 4'd1;
                                        end else begin
                                            regs[6] <= 4'd0;
                                            regs[7] <= regs[7] + 4'd1;
                                        end
                                    end else begin
                                        regs[6] <= 4'd1;
                                        regs[7] <= 4'd0;
                                        if ({regs[9], regs[8]} < 8'h12) begin
                                            if (regs[8] < 4'd9) begin
                                                regs[8] <= regs[8] + 4'd1;
                                            end else begin
                                                regs[8] <= 4'd0;
                                                regs[9] <= 4'd1;
                                            end
                                        end else begin
                                            regs[8] <= 4'd1;
                                            regs[9] <= 4'd0;
                                            if (regs[10] < 4'd9) begin
                                                regs[10] <= regs[10] + 4'd1;
                                            end else begin
                                                regs[10] <= 4'd0;
                                                regs[11] <= (regs[11] >= 4'd9) ? 4'd0 : (regs[11] + 4'd1);
                                            end
                                        end
                                    end
                                end
                            end
                        end
                    end
                end
            end
        end
    end

endmodule
