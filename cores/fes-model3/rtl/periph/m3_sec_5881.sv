// SPDX-License-Identifier: GPL-3.0-or-later
// Clean-room Sega 315-5881 security board engine for Model 3 Step 2.0 / 2.1.
// Mapped at 0xF01A_0000..0xF01A_003F (mirror 0xFE1A_0000..0xFE1A_003F), reading
// 128 KiB Security RAM (0xF018_0000..0xF019_FFFF, word32[31:16] per 4-byte step).
//
// Resource footprint (machine_clk = 100 MHz, 0 DSPs):
//   - 1 M20K: SEC_ROM [0:2047] x 8b (0x000..0x23F VLC trees, 0x400..0x5FF packed 2b S-boxes)
//   - 1 M20K: u_line_buf (1024 x 8b ping-pong 512-byte VLC decompression line buffers)

module m3_sec_5881 (
    input  logic        clk,
    input  logic        rst,
    input  logic [31:0] sec_key,

    // Register interface (reg_addr = addr[5:2], BE32 words from m3_bus)
    input  logic        reg_req,
    input  logic        reg_we,
    input  logic [3:0]  reg_addr,
    input  logic [3:0]  reg_be,
    input  logic [31:0] reg_wdata,
    output logic        reg_ack,
    output logic [31:0] reg_rdata,

    // Security RAM read master (word32[31:16] at 0xF018_0000 + 4 * mem_addr)
    output logic        mem_req,
    output logic [14:0] mem_addr,
    input  logic        mem_ack,
    input  logic [15:0] mem_rdata
);

    // -------------------------------------------------------------------------
    // Combined VLC tree & packed S-box ROM (1 M20K, no reset on read register)
    // -------------------------------------------------------------------------
    localparam logic [7:0] SEC_ROM [0:2047] = '{
        8'h01, 8'h10, 8'h0F, 8'h05, 8'hC4, 8'h13, 8'h87, 8'h0A, 8'hCC, 8'h81, 8'hCE, 8'h0C, 8'h86, 8'h0E, 8'h84, 8'hC2,
        8'h11, 8'hC1, 8'hC3, 8'hCF, 8'h15, 8'hC8, 8'hCD, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hC7, 8'h02, 8'h03, 8'h04, 8'h80, 8'h06, 8'h07, 8'h08, 8'h09, 8'hC9, 8'h0B, 8'h0D, 8'h82, 8'h83, 8'h85, 8'hC0,
        8'h12, 8'hC6, 8'hC5, 8'h14, 8'h16, 8'hCA, 8'hCB, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'h02, 8'h80, 8'h05, 8'h04, 8'h81, 8'h10, 8'h15, 8'h82, 8'h09, 8'h83, 8'h0B, 8'h0C, 8'h0D, 8'hDC, 8'h0F, 8'hDE,
        8'h1C, 8'hCF, 8'hC5, 8'hDD, 8'h86, 8'h16, 8'h87, 8'h18, 8'h19, 8'h1A, 8'hDA, 8'hCA, 8'hC9, 8'h1E, 8'hCE, 8'hFF,
        8'h01, 8'h17, 8'h03, 8'h0A, 8'h08, 8'h06, 8'h07, 8'hC2, 8'hD9, 8'hC4, 8'hD8, 8'hC8, 8'h0E, 8'h84, 8'hCB, 8'h85,
        8'h11, 8'h12, 8'h13, 8'h14, 8'hCD, 8'h1B, 8'hDB, 8'hC7, 8'hC0, 8'hC1, 8'h1D, 8'hDF, 8'hC3, 8'hC6, 8'hCC, 8'hFF,
        8'hC6, 8'h80, 8'h03, 8'h0B, 8'h05, 8'h07, 8'h82, 8'h08, 8'h15, 8'hDC, 8'hDD, 8'h0C, 8'hD9, 8'hC2, 8'h14, 8'h10,
        8'h85, 8'h86, 8'h18, 8'h16, 8'hC5, 8'hC4, 8'hC8, 8'hC9, 8'hC0, 8'hCC, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'h01, 8'h02, 8'h12, 8'h04, 8'h81, 8'h06, 8'h83, 8'hC3, 8'h09, 8'h0A, 8'h84, 8'h11, 8'h0D, 8'h0E, 8'h0F, 8'h19,
        8'hCA, 8'hC1, 8'h13, 8'hD8, 8'hDA, 8'hDB, 8'h17, 8'hDE, 8'hCD, 8'hCB, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'h01, 8'h80, 8'h0D, 8'h04, 8'h05, 8'h15, 8'h83, 8'h08, 8'hD9, 8'h10, 8'h0B, 8'h0C, 8'h84, 8'h0E, 8'hC0, 8'h14,
        8'h12, 8'hCB, 8'h13, 8'hCA, 8'hC8, 8'hC2, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hC5, 8'h02, 8'h03, 8'h07, 8'h81, 8'h06, 8'h82, 8'hCC, 8'h09, 8'h0A, 8'hC9, 8'h11, 8'hC4, 8'h0F, 8'h85, 8'hD8,
        8'hDA, 8'hDB, 8'hC3, 8'hDC, 8'hDD, 8'hC1, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'h01, 8'h80, 8'h06, 8'h0C, 8'h05, 8'h81, 8'hD8, 8'h84, 8'h09, 8'hDC, 8'h0B, 8'h0F, 8'h0D, 8'h0E, 8'h10, 8'hDB,
        8'h11, 8'hCA, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hC4, 8'h02, 8'h03, 8'h04, 8'hCB, 8'h0A, 8'h07, 8'h08, 8'hD9, 8'h82, 8'hC8, 8'h83, 8'hC0, 8'hC1, 8'hDA, 8'hC2,
        8'hC9, 8'hC3, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'h01, 8'h02, 8'h06, 8'h0A, 8'h83, 8'h0B, 8'h07, 8'h08, 8'h09, 8'h82, 8'hD8, 8'h0C, 8'hD9, 8'hDA, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hC3, 8'h80, 8'h03, 8'h04, 8'h05, 8'h81, 8'hCA, 8'hC8, 8'hDB, 8'hC9, 8'hC0, 8'hC1, 8'h0D, 8'hC2, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'h01, 8'h02, 8'h03, 8'h04, 8'h81, 8'h07, 8'h08, 8'hD8, 8'hDA, 8'hD9, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hC2, 8'h80, 8'h05, 8'hC9, 8'hC8, 8'h06, 8'h82, 8'hC0, 8'h09, 8'hC1, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'h01, 8'h80, 8'h04, 8'hC8, 8'hC0, 8'hD9, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hC1, 8'h02, 8'h03, 8'h81, 8'h05, 8'hD8, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'h01, 8'hD8, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hC0, 8'h80, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hAC, 8'h9D, 8'h9B, 8'h79, 8'h2B, 8'h36, 8'hEC, 8'h26, 8'h5E, 8'h5A, 8'hE1, 8'h63, 8'h55, 8'hB3, 8'h91, 8'hDC,
        8'h2A, 8'h4F, 8'hBA, 8'hA3, 8'hC5, 8'h8B, 8'h44, 8'h5E, 8'hF4, 8'h7D, 8'h2E, 8'hA0, 8'hDC, 8'hAC, 8'hCC, 8'h85,
        8'h34, 8'h57, 8'h79, 8'hE3, 8'h8B, 8'h65, 8'h1D, 8'h48, 8'h1D, 8'hEC, 8'hF2, 8'h00, 8'hF9, 8'hB2, 8'h01, 8'hFA,
        8'h9B, 8'hB9, 8'hAC, 8'hF7, 8'h38, 8'h6F, 8'h25, 8'h4A, 8'h3D, 8'hCC, 8'hD8, 8'h06, 8'h94, 8'h04, 8'hF4, 8'hF2,
        8'h9F, 8'hA0, 8'h66, 8'hD7, 8'hC3, 8'hBC, 8'hB5, 8'hDB, 8'h4E, 8'h4B, 8'h76, 8'hFA, 8'hA7, 8'h9C, 8'h36, 8'hD3,
        8'h12, 8'h2C, 8'h9F, 8'h8D, 8'h08, 8'h78, 8'h97, 8'h33, 8'h23, 8'h68, 8'hF8, 8'h1D, 8'h3D, 8'h74, 8'hC8, 8'h46,
        8'hEA, 8'h45, 8'h5F, 8'h2A, 8'hEC, 8'h63, 8'h3A, 8'h0D, 8'hCB, 8'h12, 8'hA4, 8'h8F, 8'h76, 8'h95, 8'h1C, 8'hB8,
        8'hF4, 8'hF7, 8'h21, 8'hC2, 8'hD9, 8'hB9, 8'hD2, 8'hFC, 8'h80, 8'hE5, 8'h7A, 8'h89, 8'hD8, 8'hF5, 8'h35, 8'h0E,
        8'h10, 8'hC1, 8'hC2, 8'h84, 8'h0C, 8'hB2, 8'hB6, 8'h96, 8'hC0, 8'h14, 8'h18, 8'hA7, 8'h72, 8'h93, 8'h56, 8'h78,
        8'h19, 8'h97, 8'hE0, 8'hDE, 8'hB2, 8'h5E, 8'hC5, 8'h42, 8'h41, 8'hE7, 8'hE0, 8'h13, 8'h38, 8'h49, 8'h7F, 8'h62,
        8'h8C, 8'h09, 8'h05, 8'h17, 8'h0C, 8'hBE, 8'h27, 8'h38, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'h10, 8'h84, 8'hCF, 8'h3B, 8'h2A, 8'hCB, 8'hC1, 8'h03, 8'h1A, 8'hB2, 8'h70, 8'h0F, 8'h96, 8'h51, 8'h9C, 8'hC8,
        8'hFC, 8'h2F, 8'h24, 8'hAA, 8'h85, 8'hB6, 8'h4B, 8'h6E, 8'hEB, 8'h11, 8'h48, 8'hE6, 8'h59, 8'h1A, 8'hED, 8'h72,
        8'h0C, 8'h72, 8'hA5, 8'h76, 8'hDA, 8'hFA, 8'h1C, 8'h4B, 8'h23, 8'h61, 8'h9F, 8'hE2, 8'h3B, 8'hF5, 8'hD8, 8'hE8,
        8'hE4, 8'h7F, 8'hE2, 8'h46, 8'h9A, 8'h2C, 8'h45, 8'h77, 8'h07, 8'h01, 8'hA4, 8'hF5, 8'hF9, 8'h3B, 8'hDA, 8'h23,
        8'h58, 8'hCB, 8'h11, 8'h5B, 8'hCA, 8'h91, 8'hFA, 8'h00, 8'h19, 8'hA6, 8'hEE, 8'h34, 8'h34, 8'h14, 8'h01, 8'h48,
        8'h4F, 8'h04, 8'h0C, 8'h9D, 8'hFC, 8'h46, 8'hA5, 8'hAE, 8'hF6, 8'h5D, 8'h90, 8'h68, 8'h79, 8'h76, 8'h4A, 8'hA3,
        8'h34, 8'hE5, 8'hC2, 8'h76, 8'h0F, 8'hC1, 8'hBC, 8'h4B, 8'hBB, 8'h76, 8'hC5, 8'h6B, 8'h89, 8'h14, 8'h51, 8'h32,
        8'h68, 8'h64, 8'h92, 8'h4F, 8'h97, 8'hD9, 8'hFB, 8'h46, 8'h84, 8'hD4, 8'hB2, 8'hD5, 8'h8E, 8'hA3, 8'h4D, 8'hA9,
        8'hDE, 8'h92, 8'hF0, 8'h7F, 8'h62, 8'h8E, 8'hC4, 8'h18, 8'h4E, 8'hB3, 8'h27, 8'h97, 8'h0C, 8'h62, 8'hBA, 8'h79,
        8'hDE, 8'hF1, 8'hFB, 8'hC2, 8'hCE, 8'hE5, 8'hA5, 8'h04, 8'h46, 8'h92, 8'h5C, 8'h9E, 8'h48, 8'h13, 8'h3A, 8'h3B,
        8'h28, 8'hCA, 8'h6E, 8'hFB, 8'h05, 8'h63, 8'hBD, 8'h4B, 8'h39, 8'h31, 8'h87, 8'hC9, 8'h9E, 8'hB2, 8'h43, 8'hFE,
        8'h31, 8'h64, 8'h10, 8'hE0, 8'h8A, 8'h34, 8'hD2, 8'h4E, 8'hA9, 8'hCD, 8'h14, 8'hFB, 8'hC2, 8'hD9, 8'h1B, 8'hE6,
        8'hDE, 8'hE5, 8'h17, 8'hE1, 8'h06, 8'h4A, 8'hA8, 8'h18, 8'hE7, 8'h8D, 8'h11, 8'hA4, 8'h7B, 8'h5B, 8'h62, 8'h1F,
        8'h4C, 8'h83, 8'hD1, 8'h2A, 8'h3F, 8'hCA, 8'hE0, 8'h6C, 8'hCF, 8'hF8, 8'h15, 8'h5A, 8'h73, 8'h22, 8'hB0, 8'h05,
        8'h4C, 8'h73, 8'hAB, 8'hB3, 8'hA6, 8'hAC, 8'h60, 8'hED, 8'h7E, 8'h92, 8'h06, 8'hE0, 8'hC9, 8'h9D, 8'h1B, 8'h83,
        8'hCA, 8'h1C, 8'hE5, 8'h1E, 8'hB0, 8'hE2, 8'h2D, 8'hDF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'h78, 8'h17, 8'h34, 8'hF6, 8'h62, 8'hF9, 8'h80, 8'h38, 8'hFF, 8'hBE, 8'h13, 8'hBE, 8'h74, 8'hE4, 8'h23, 8'hF3,
        8'h14, 8'h84, 8'h4F, 8'h8E, 8'hF1, 8'h32, 8'h18, 8'hD1, 8'h7C, 8'h32, 8'h2D, 8'hDF, 8'hF8, 8'h96, 8'h66, 8'h52,
        8'h82, 8'hE3, 8'h57, 8'h16, 8'h18, 8'h1C, 8'h3C, 8'h91, 8'h88, 8'hE4, 8'h16, 8'hFF, 8'h1F, 8'h83, 8'h2C, 8'h4A,
        8'h94, 8'h5D, 8'h70, 8'h25, 8'h4B, 8'hF9, 8'h33, 8'hC8, 8'h0B, 8'h7B, 8'hCE, 8'h92, 8'h8A, 8'hA4, 8'hA7, 8'h55,
        8'h24, 8'hCF, 8'hF6, 8'h5C, 8'hBB, 8'h03, 8'hA3, 8'hEB, 8'h7A, 8'h9E, 8'h8C, 8'h07, 8'h9B, 8'hD9, 8'hE1, 8'hB7,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF,
        8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF, 8'hFF
    };

    logic [10:0] rom_addr;
    logic [7:0]  rom_q;
    always_ff @(posedge clk) begin
        rom_q <= SEC_ROM[rom_addr];
    end

    // -------------------------------------------------------------------------
    // Ping-pong 512-byte decompression line buffers (1 M20K)
    // -------------------------------------------------------------------------
    logic       lb_we, lb_re;
    logic [9:0] lb_waddr, lb_raddr;
    logic [7:0] lb_wdata, lb_rdata;

    m3_sdpram #(.WIDTH(8), .DEPTH(1024)) u_line_buf (
        .clk   (clk),
        .we    (lb_we),
        .waddr (lb_waddr),
        .wdata (lb_wdata),
        .re    (lb_re),
        .raddr (lb_raddr),
        .rdata (lb_rdata)
    );

    // -------------------------------------------------------------------------
    // Pure combinational key scheduling & bit permutation helpers
    // -------------------------------------------------------------------------
    function automatic logic [95:0] fn1_sk_vec(input logic [29:0] gk, input logic [15:0] sk);
        begin
            fn1_sk_vec = 96'd0;
            fn1_sk_vec[29] = gk[ 1];
            fn1_sk_vec[71] = gk[ 1];
            fn1_sk_vec[ 4] = gk[ 2];
            fn1_sk_vec[54] = gk[ 2];
            fn1_sk_vec[ 8] = gk[ 3];
            fn1_sk_vec[56] = gk[ 4];
            fn1_sk_vec[73] = gk[ 4];
            fn1_sk_vec[11] = gk[ 5];
            fn1_sk_vec[51] = gk[ 6];
            fn1_sk_vec[92] = gk[ 7];
            fn1_sk_vec[89] = gk[ 8];
            fn1_sk_vec[ 9] = gk[ 9];
            fn1_sk_vec[39] = gk[ 9];
            fn1_sk_vec[58] = gk[ 9];
            fn1_sk_vec[90] = gk[10];
            fn1_sk_vec[ 6] = gk[11];
            fn1_sk_vec[64] = gk[12];
            fn1_sk_vec[49] = gk[13];
            fn1_sk_vec[44] = gk[14];
            fn1_sk_vec[40] = gk[15];
            fn1_sk_vec[69] = gk[16];
            fn1_sk_vec[15] = gk[17];
            fn1_sk_vec[23] = gk[18];
            fn1_sk_vec[43] = gk[18];
            fn1_sk_vec[82] = gk[19];
            fn1_sk_vec[81] = gk[20];
            fn1_sk_vec[32] = gk[21];
            fn1_sk_vec[ 5] = gk[22];
            fn1_sk_vec[66] = gk[23];
            fn1_sk_vec[13] = gk[24];
            fn1_sk_vec[45] = gk[24];
            fn1_sk_vec[12] = gk[25];
            fn1_sk_vec[35] = gk[25];
            fn1_sk_vec[61] = gk[26];
            fn1_sk_vec[10] = gk[27];
            fn1_sk_vec[59] = gk[27];
            fn1_sk_vec[25] = gk[28];
            fn1_sk_vec[86] = gk[29];
            fn1_sk_vec[52] = sk[ 0];
            fn1_sk_vec[34] = sk[ 1];
            fn1_sk_vec[17] = sk[ 2];
            fn1_sk_vec[36] = sk[ 3];
            fn1_sk_vec[84] = sk[ 4];
            fn1_sk_vec[88] = sk[ 4];
            fn1_sk_vec[57] = sk[ 5];
            fn1_sk_vec[48] = sk[ 6];
            fn1_sk_vec[68] = sk[ 6];
            fn1_sk_vec[76] = sk[ 7];
            fn1_sk_vec[83] = sk[ 8];
            fn1_sk_vec[30] = sk[ 9];
            fn1_sk_vec[22] = sk[10];
            fn1_sk_vec[41] = sk[10];
            fn1_sk_vec[38] = sk[11];
            fn1_sk_vec[55] = sk[12];
            fn1_sk_vec[74] = sk[13];
            fn1_sk_vec[19] = sk[14];
            fn1_sk_vec[80] = sk[14];
            fn1_sk_vec[26] = sk[15];
        end
    endfunction

    function automatic logic [95:0] fn2_sk_vec(
        input logic [29:0] gk,
        input logic [15:0] sk,
        input logic [15:0] mr
    );
        begin
            fn2_sk_vec = 96'd0;
            fn2_sk_vec[ 0] = gk[ 0];
            fn2_sk_vec[ 3] = gk[ 1];
            fn2_sk_vec[11] = gk[ 2];
            fn2_sk_vec[20] = gk[ 3];
            fn2_sk_vec[22] = gk[ 4];
            fn2_sk_vec[23] = gk[ 5];
            fn2_sk_vec[29] = gk[ 6];
            fn2_sk_vec[38] = gk[ 7];
            fn2_sk_vec[39] = gk[ 8];
            fn2_sk_vec[55] = gk[ 9];
            fn2_sk_vec[86] = gk[ 9];
            fn2_sk_vec[87] = gk[ 9];
            fn2_sk_vec[50] = gk[10];
            fn2_sk_vec[57] = gk[11];
            fn2_sk_vec[59] = gk[12];
            fn2_sk_vec[61] = gk[13];
            fn2_sk_vec[63] = gk[14];
            fn2_sk_vec[67] = gk[15];
            fn2_sk_vec[72] = gk[16];
            fn2_sk_vec[83] = gk[17];
            fn2_sk_vec[88] = gk[18];
            fn2_sk_vec[94] = gk[19];
            fn2_sk_vec[35] = gk[20];
            fn2_sk_vec[17] = gk[21];
            fn2_sk_vec[ 6] = gk[22];
            fn2_sk_vec[85] = gk[23];
            fn2_sk_vec[16] = gk[24];
            fn2_sk_vec[25] = gk[25];
            fn2_sk_vec[92] = gk[26];
            fn2_sk_vec[47] = gk[27];
            fn2_sk_vec[28] = gk[28];
            fn2_sk_vec[90] = gk[29];
            fn2_sk_vec[77] = sk[ 0];
            fn2_sk_vec[34] = sk[ 1];
            fn2_sk_vec[ 8] = sk[ 2];
            fn2_sk_vec[42] = sk[ 3];
            fn2_sk_vec[36] = sk[ 4];
            fn2_sk_vec[27] = sk[ 5];
            fn2_sk_vec[69] = sk[ 6];
            fn2_sk_vec[66] = sk[ 7];
            fn2_sk_vec[13] = sk[ 8];
            fn2_sk_vec[ 9] = sk[ 9];
            fn2_sk_vec[79] = sk[10];
            fn2_sk_vec[31] = sk[11];
            fn2_sk_vec[49] = sk[12];
            fn2_sk_vec[ 7] = sk[13];
            fn2_sk_vec[24] = sk[14];
            fn2_sk_vec[64] = sk[15];
            fn2_sk_vec[ 1] = mr[ 0];
            fn2_sk_vec[10] = mr[ 1];
            fn2_sk_vec[44] = mr[ 2];
            fn2_sk_vec[68] = mr[ 3];
            fn2_sk_vec[74] = mr[ 4];
            fn2_sk_vec[78] = mr[ 5];
            fn2_sk_vec[81] = mr[ 6];
            fn2_sk_vec[95] = mr[ 7];
            fn2_sk_vec[ 2] = mr[ 8];
            fn2_sk_vec[ 4] = mr[ 9];
            fn2_sk_vec[30] = mr[10];
            fn2_sk_vec[40] = mr[11];
            fn2_sk_vec[41] = mr[12];
            fn2_sk_vec[51] = mr[13];
            fn2_sk_vec[53] = mr[14];
            fn2_sk_vec[58] = mr[15];
        end
    endfunction

    function automatic logic [5:0] sbox_in(
        input logic       fn_sel,
        input logic [1:0] r,
        input logic [1:0] m,
        input logic [7:0] v
    );
        case ({fn_sel, r, m})
            5'b00000: sbox_in = {1'b0, 1'b0, v[7], v[5], v[4], v[3]};
            5'b00001: sbox_in = {v[7], v[6], v[5], v[2], v[1], v[0]};
            5'b00010: sbox_in = {1'b0, v[7], v[6], v[5], v[2], v[0]};
            5'b00011: sbox_in = {v[7], v[6], v[4], v[3], v[2], v[1]};
            5'b00100: sbox_in = {v[7], v[5], v[4], v[3], v[1], v[0]};
            5'b00101: sbox_in = {1'b0, v[6], v[4], v[3], v[1], v[0]};
            5'b00110: sbox_in = {v[6], v[7], v[6], v[5], v[2], v[1]};
            5'b00111: sbox_in = {v[7], v[6], v[5], v[4], v[3], v[2]};
            5'b01000: sbox_in = {v[7], v[5], v[4], v[3], v[2], v[1]};
            5'b01001: sbox_in = {v[7], v[6], v[5], v[4], v[2], v[0]};
            5'b01010: sbox_in = {1'b0, v[7], v[6], v[4], v[2], v[0]};
            5'b01011: sbox_in = {1'b0, v[6], v[3], v[2], v[1], v[0]};
            5'b01100: sbox_in = {v[6], v[5], v[4], v[3], v[1], v[0]};
            5'b01101: sbox_in = {v[7], v[5], v[3], v[2], v[1], v[0]};
            5'b01110: sbox_in = {v[7], v[6], v[5], v[4], v[3], v[2]};
            5'b01111: sbox_in = {v[7], v[6], v[4], v[2], v[1], v[0]};
            5'b10000: sbox_in = {v[7], v[6], v[5], v[4], v[3], v[1]};
            5'b10001: sbox_in = {v[0], v[5], v[6], v[5], v[3], v[0]};
            5'b10010: sbox_in = {1'b0, v[7], v[4], v[3], v[2], v[0]};
            5'b10011: sbox_in = {1'b0, 1'b0, v[6], v[5], v[2], v[1]};
            5'b10100: sbox_in = {v[7], v[6], v[5], v[4], v[1], v[0]};
            5'b10101: sbox_in = {1'b0, v[7], v[6], v[3], v[2], v[0]};
            5'b10110: sbox_in = {v[2], v[7], v[6], v[4], v[3], v[2]};
            5'b10111: sbox_in = {v[6], v[5], v[4], v[3], v[2], v[1]};
            5'b11000: sbox_in = {v[5], v[7], v[6], v[5], v[4], v[1]};
            5'b11001: sbox_in = {v[7], v[6], v[4], v[3], v[2], v[0]};
            5'b11010: sbox_in = {1'b0, v[2], v[7], v[4], v[2], v[1]};
            5'b11011: sbox_in = {v[7], v[5], v[3], v[2], v[1], v[0]};
            5'b11100: sbox_in = {1'b0, v[7], v[4], v[2], v[1], v[0]};
            5'b11101: sbox_in = {1'b0, v[6], v[5], v[3], v[1], v[0]};
            5'b11110: sbox_in = {v[7], v[5], v[4], v[3], v[2], v[0]};
            5'b11111: sbox_in = {v[7], v[6], v[5], v[4], v[3], v[2]};
            default: sbox_in = 6'd0;
        endcase
    endfunction

    function automatic logic [7:0] sbox_out_map(
        input logic       fn_sel,
        input logic [1:0] r,
        input logic [1:0] m,
        input logic [1:0] sb_val
    );
        case ({fn_sel, r, m})
            5'b00000: sbox_out_map = {1'b0, 1'b0, 1'b0, sb_val[1], 1'b0, 1'b0, 1'b0, sb_val[0]};
            5'b00001: sbox_out_map = {1'b0, sb_val[1], 1'b0, 1'b0, 1'b0, 1'b0, sb_val[0], 1'b0};
            5'b00010: sbox_out_map = {1'b0, 1'b0, 1'b0, 1'b0, sb_val[1], sb_val[0], 1'b0, 1'b0};
            5'b00011: sbox_out_map = {sb_val[1], 1'b0, sb_val[0], 1'b0, 1'b0, 1'b0, 1'b0, 1'b0};
            5'b00100: sbox_out_map = {1'b0, 1'b0, 1'b0, sb_val[1], 1'b0, 1'b0, 1'b0, sb_val[0]};
            5'b00101: sbox_out_map = {1'b0, 1'b0, sb_val[1], 1'b0, 1'b0, 1'b0, sb_val[0], 1'b0};
            5'b00110: sbox_out_map = {sb_val[1], 1'b0, 1'b0, 1'b0, 1'b0, sb_val[0], 1'b0, 1'b0};
            5'b00111: sbox_out_map = {1'b0, sb_val[1], 1'b0, 1'b0, sb_val[0], 1'b0, 1'b0, 1'b0};
            5'b01000: sbox_out_map = {1'b0, 1'b0, sb_val[1], 1'b0, 1'b0, 1'b0, 1'b0, sb_val[0]};
            5'b01001: sbox_out_map = {1'b0, sb_val[1], 1'b0, 1'b0, 1'b0, 1'b0, sb_val[0], 1'b0};
            5'b01010: sbox_out_map = {1'b0, 1'b0, 1'b0, 1'b0, sb_val[1], sb_val[0], 1'b0, 1'b0};
            5'b01011: sbox_out_map = {sb_val[1], 1'b0, 1'b0, sb_val[0], 1'b0, 1'b0, 1'b0, 1'b0};
            5'b01100: sbox_out_map = {1'b0, 1'b0, sb_val[1], 1'b0, 1'b0, 1'b0, 1'b0, sb_val[0]};
            5'b01101: sbox_out_map = {sb_val[1], 1'b0, 1'b0, 1'b0, 1'b0, 1'b0, sb_val[0], 1'b0};
            5'b01110: sbox_out_map = {1'b0, 1'b0, 1'b0, 1'b0, sb_val[1], sb_val[0], 1'b0, 1'b0};
            5'b01111: sbox_out_map = {1'b0, sb_val[1], 1'b0, sb_val[0], 1'b0, 1'b0, 1'b0, 1'b0};
            5'b10000: sbox_out_map = {sb_val[1], 1'b0, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0, sb_val[0]};
            5'b10001: sbox_out_map = {1'b0, 1'b0, 1'b0, 1'b0, 1'b0, sb_val[1], sb_val[0], 1'b0};
            5'b10010: sbox_out_map = {1'b0, 1'b0, 1'b0, sb_val[1], sb_val[0], 1'b0, 1'b0, 1'b0};
            5'b10011: sbox_out_map = {1'b0, sb_val[1], sb_val[0], 1'b0, 1'b0, 1'b0, 1'b0, 1'b0};
            5'b10100: sbox_out_map = {sb_val[1], 1'b0, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0, sb_val[0]};
            5'b10101: sbox_out_map = {1'b0, 1'b0, sb_val[1], 1'b0, 1'b0, 1'b0, sb_val[0], 1'b0};
            5'b10110: sbox_out_map = {1'b0, 1'b0, 1'b0, 1'b0, sb_val[1], sb_val[0], 1'b0, 1'b0};
            5'b10111: sbox_out_map = {1'b0, sb_val[1], 1'b0, sb_val[0], 1'b0, 1'b0, 1'b0, 1'b0};
            5'b11000: sbox_out_map = {1'b0, 1'b0, sb_val[1], 1'b0, 1'b0, 1'b0, 1'b0, sb_val[0]};
            5'b11001: sbox_out_map = {sb_val[1], 1'b0, 1'b0, 1'b0, 1'b0, 1'b0, sb_val[0], 1'b0};
            5'b11010: sbox_out_map = {1'b0, 1'b0, 1'b0, sb_val[1], 1'b0, sb_val[0], 1'b0, 1'b0};
            5'b11011: sbox_out_map = {1'b0, sb_val[1], 1'b0, 1'b0, sb_val[0], 1'b0, 1'b0, 1'b0};
            5'b11100: sbox_out_map = {1'b0, 1'b0, sb_val[1], 1'b0, 1'b0, 1'b0, 1'b0, sb_val[0]};
            5'b11101: sbox_out_map = {1'b0, 1'b0, 1'b0, 1'b0, sb_val[1], 1'b0, sb_val[0], 1'b0};
            5'b11110: sbox_out_map = {sb_val[1], 1'b0, 1'b0, 1'b0, 1'b0, sb_val[0], 1'b0, 1'b0};
            5'b11111: sbox_out_map = {1'b0, sb_val[1], 1'b0, sb_val[0], 1'b0, 1'b0, 1'b0, 1'b0};
            default: sbox_out_map = 8'd0;
        endcase
    endfunction

    function automatic logic [15:0] bitswap_fn1_in(input logic [15:0] val);
        bitswap_fn1_in = {
            val[5],  val[12], val[14], val[13], val[9],  val[3],  val[6],  val[4],
            val[8],  val[1],  val[15], val[11], val[0],  val[7],  val[10], val[2]
        };
    endfunction

    function automatic logic [15:0] bitswap_fn2_in(input logic [15:0] val);
        bitswap_fn2_in = {
            val[14], val[3],  val[8],  val[12], val[13], val[7],  val[15], val[4],
            val[6],  val[2],  val[9],  val[5],  val[11], val[0],  val[1],  val[10]
        };
    endfunction

    function automatic logic [15:0] bitswap_fn2_out(input logic [15:0] val);
        bitswap_fn2_out = {
            val[15], val[7],  val[6],  val[14], val[13], val[12], val[5],  val[4],
            val[3],  val[2],  val[11], val[10], val[9],  val[1],  val[0],  val[8]
        };
    endfunction

    // -------------------------------------------------------------------------
    // State machine (every register reset explicitly inside if (rst))
    // -------------------------------------------------------------------------
    typedef enum logic [4:0] {
        ST_IDLE          = 5'd0,
        ST_START_DEC     = 5'd1,
        ST_MEM_WAIT      = 5'd2,
        ST_FEISTEL_REQ   = 5'd3,
        ST_FEISTEL_CAP   = 5'd4,
        ST_FEISTEL_DONE  = 5'd5,
        ST_HDR_WAIT_HI   = 5'd6,
        ST_HDR_WAIT_LO   = 5'd7,
        ST_HDR_MUL       = 5'd8,
        ST_UNC_WAIT      = 5'd9,
        ST_BIT_WAIT      = 5'd10,
        ST_VLC_REQ       = 5'd11,
        ST_VLC_CAP       = 5'd12,
        ST_COPY_RD       = 5'd13,
        ST_COPY_WAIT     = 5'd14,
        ST_COPY_WR       = 5'd15,
        ST_LIT_GET       = 5'd16,
        ST_LIT_WR        = 5'd17,
        ST_LINE_DONE     = 5'd18,
        ST_OUT_RD0       = 5'd19,
        ST_OUT_WAIT0     = 5'd20,
        ST_OUT_WAIT1     = 5'd21,
        ST_ABORT_MEM     = 5'd22
    } state_t;

    typedef enum logic [2:0] {
        RET_HDR_HI   = 3'd0,
        RET_HDR_LO   = 3'd1,
        RET_UNC_WORD = 3'd2,
        RET_BIT_WORD = 3'd3
    } dec_ret_t;

    typedef enum logic [1:0] {
        BIT_VLC = 2'd0,
        BIT_LIT = 2'd1
    } bit_ret_t;

    state_t      state;
    dec_ret_t    dec_ret;
    bit_ret_t    bit_ret;

    // 315-5881 architectural state
    logic [15:0] prot_cur_address;
    logic [15:0] subkey;
    logic [15:0] dec_hist;
    logic [31:0] dec_header;
    logic        first_read;
    logic        enc_ready;
    logic        done_compression;
    logic        curr_page;
    logic [18:0] block_pos;
    logic [18:0] block_size;
    logic [8:0]  block_numlines;
    logic [9:0]  line_buffer_size;
    logic [9:0]  line_buffer_pos;
    logic [2:0]  buffer_bit;
    logic [3:0]  buffer_bit2;
    logic [15:0] buffer2a;

    // Output prefetch holding slot
    logic        out_valid;
    logic [15:0] out_word;
    logic        want_prefetch;

    // Decryption / Feistel temporaries
    logic [15:0] enc_word;
    logic [15:0] dec_result;
    logic        fn_sel;
    logic [1:0]  f_round;
    logic [1:0]  f_sbox;
    logic [7:0]  f_a;
    logic [7:0]  f_b;
    logic [7:0]  f_acc;
    logic [1:0]  f_sub_idx;
    logic [95:0] sk_sr;
    logic [15:0] middle_result;

    // Header multiply temporaries (9-cycle shift-and-add, 0 DSPs)
    logic [18:0] mul_a;
    logic [8:0]  mul_b;
    logic [18:0] mul_acc;
    logic [3:0]  mul_cnt;

    // VLC decompression temporaries
    logic [9:0]  line_i;
    logic [3:0]  vlc_slot;
    logic [4:0]  vlc_node;
    logic [3:0]  run_left;
    logic        copy_off_neg;
    logic        copy_off_pos;
    logic [7:0]  lit_byte;
    logic [2:0]  lit_bit_cnt;
    logic [7:0]  out_b0;
    logic [7:0]  copy_data;

    // Bus control signals
    logic        reg_wait_read;
    wire  [15:0] wdata_le16 = {reg_wdata[23:16], reg_wdata[31:24]};
    wire         prefetch_busy = (state != ST_IDLE);
    wire         is_compressed = dec_header[17];

    // Combinational ROM address mux
    wire [5:0] feistel_idx = sbox_in(fn_sel, f_round, f_sbox, f_round[0] ? f_a : f_b) ^ sk_sr[5:0];
    wire       cur_bit_val = buffer2a[4'd15 - buffer_bit2];
    always_comb begin
        if (state == ST_FEISTEL_REQ)
            rom_addr = {1'b1, 1'b0, fn_sel, f_round, f_sbox, feistel_idx[5:2]};
        else
            rom_addr = {1'b0, vlc_slot, cur_bit_val, vlc_node};
    end

    // Combinational line buffer port mux
    logic [9:0] copy_src_idx;
    always_comb begin
        copy_src_idx = line_i;
        if (copy_off_pos)
            copy_src_idx = (line_i + 10'd1 == line_buffer_size) ? 10'd0 : (line_i + 10'd1);
        else if (copy_off_neg)
            copy_src_idx = (line_i == 10'd0) ? (line_buffer_size - 10'd1) : (line_i - 10'd1);
    end

    always_comb begin
        lb_we    = 1'b0;
        lb_waddr = {curr_page, line_i[8:0] ^ 9'd1};
        lb_wdata = 8'd0;
        lb_re    = 1'b0;
        lb_raddr = {~curr_page, copy_src_idx[8:0] ^ 9'd1};

        unique case (state)
            ST_COPY_RD: begin
                lb_re    = 1'b1;
                lb_raddr = {~curr_page, copy_src_idx[8:0] ^ 9'd1};
            end
            ST_COPY_WR: begin
                lb_we    = 1'b1;
                lb_waddr = {curr_page, line_i[8:0] ^ 9'd1};
                lb_wdata = copy_data;
            end
            ST_LIT_WR: begin
                lb_we    = 1'b1;
                lb_waddr = {curr_page, line_i[8:0] ^ 9'd1};
                lb_wdata = lit_byte;
            end
            ST_OUT_RD0: begin
                lb_re    = 1'b1;
                lb_raddr = {curr_page, line_buffer_pos[8:0]};
            end
            ST_OUT_WAIT0: begin
                lb_re    = 1'b1;
                lb_raddr = {curr_page, line_buffer_pos[8:0] + 9'd1};
            end
            default: ;
        endcase
    end

    function automatic logic [3:0] calc_vlc_slot(input logic [9:0] idx, input logic [9:0] sz);
        logic signed [11:0] sidx;
        logic signed [11:0] slim;
        begin
            sidx = $signed({2'b00, idx});
            slim = $signed({2'b00, sz}) - 12'sd7;
            if (idx == 10'd0)
                calc_vlc_slot = 4'd0;
            else if (sidx < slim)
                calc_vlc_slot = 4'd1;
            else
                calc_vlc_slot = {1'b0, idx[2:0]} + 4'd1;
        end
    endfunction

    always_ff @(posedge clk) begin
        if (rst) begin
            state            <= ST_IDLE;
            dec_ret          <= RET_HDR_HI;
            bit_ret          <= BIT_VLC;
            reg_ack          <= 1'b0;
            reg_rdata        <= 32'd0;
            reg_wait_read    <= 1'b0;
            mem_req          <= 1'b0;
            mem_addr         <= 15'd0;
            prot_cur_address <= 16'd0;
            subkey           <= 16'd0;
            dec_hist         <= 16'd0;
            dec_header       <= 32'd0;
            first_read       <= 1'b0;
            enc_ready        <= 1'b0;
            done_compression <= 1'b0;
            curr_page        <= 1'b0;
            block_pos        <= 19'd0;
            block_size       <= 19'd0;
            block_numlines   <= 9'd0;
            line_buffer_size <= 10'd0;
            line_buffer_pos  <= 10'd0;
            buffer_bit       <= 3'd0;
            buffer_bit2      <= 4'd15;
            buffer2a         <= 16'd0;
            out_valid        <= 1'b0;
            out_word         <= 16'd0;
            want_prefetch    <= 1'b0;
            enc_word         <= 16'd0;
            dec_result       <= 16'd0;
            fn_sel           <= 1'b0;
            f_round          <= 2'd0;
            f_sbox           <= 2'd0;
            f_a              <= 8'd0;
            f_b              <= 8'd0;
            f_acc            <= 8'd0;
            f_sub_idx        <= 2'd0;
            sk_sr            <= 96'd0;
            middle_result    <= 16'd0;
            mul_a            <= 19'd0;
            mul_b            <= 9'd0;
            mul_acc          <= 19'd0;
            mul_cnt          <= 4'd0;
            line_i           <= 10'd0;
            vlc_slot         <= 4'd0;
            vlc_node         <= 5'd0;
            run_left         <= 4'd0;
            copy_off_neg     <= 1'b0;
            copy_off_pos     <= 1'b0;
            lit_byte         <= 8'd0;
            lit_bit_cnt      <= 3'd0;
            out_b0           <= 8'd0;
            copy_data        <= 8'd0;
        end else begin
            reg_ack <= 1'b0;

            // Handle incoming MMIO writes immediately (aborting any in-flight prefetch)
            if (reg_req && reg_we && !reg_ack) begin
                reg_ack       <= 1'b1;
                reg_wait_read <= 1'b0;
                if (reg_be[3:2] != 2'b00) begin
                    unique case (reg_addr)
                        4'h4, 4'h5: begin
                            prot_cur_address <= (reg_addr == 4'h4) ? wdata_le16 : 16'd0;
                            first_read       <= 1'b1;
                            enc_ready        <= 1'b0;
                            out_valid        <= 1'b0;
                            want_prefetch    <= 1'b0;
                            buffer_bit       <= 3'd7;
                            buffer_bit2      <= 4'd15;
                            if (mem_req && mem_ack) mem_req <= 1'b0;
                            state            <= (mem_req && !mem_ack) ? ST_ABORT_MEM : ST_IDLE;
                        end
                        4'h6: begin
                            subkey        <= wdata_le16;
                            enc_ready     <= 1'b0;
                            out_valid     <= 1'b0;
                            want_prefetch <= 1'b0;
                            if (mem_req && mem_ack) mem_req <= 1'b0;
                            state         <= (mem_req && !mem_ack) ? ST_ABORT_MEM : ST_IDLE;
                        end
                        default: ;
                    endcase
                end
            end else begin
                // Handle incoming MMIO reads
                if (reg_req && !reg_we && !reg_ack && !reg_wait_read) begin
                    unique case (reg_addr)
                        4'h0: begin
                            // Status: bit 24 of BE32 (bit 0 of LE16) = busy
                            reg_rdata <= (!first_read && !out_valid && prefetch_busy && (sec_key != 32'd0))
                                         ? 32'h0100_0000 : 32'h0000_0000;
                            reg_ack   <= 1'b1;
                        end
                        4'h7: begin
                            if (first_read) begin
                                reg_rdata     <= 32'hFFFF_0000;
                                reg_ack       <= 1'b1;
                                first_read    <= 1'b0;
                                want_prefetch <= (sec_key != 32'd0);
                            end else if (sec_key == 32'd0) begin
                                reg_rdata <= 32'hFFFF_0000;
                                reg_ack   <= 1'b1;
                            end else if (out_valid) begin
                                reg_rdata     <= {out_word, 16'h0000};
                                reg_ack       <= 1'b1;
                                out_valid     <= 1'b0;
                                want_prefetch <= 1'b1;
                            end else begin
                                reg_wait_read <= 1'b1;
                                want_prefetch <= 1'b1;
                            end
                        end
                        default: begin
                            reg_rdata <= 32'hFFFF_FFFF;
                            reg_ack   <= 1'b1;
                        end
                    endcase
                end else if (reg_wait_read && out_valid) begin
                    reg_rdata     <= {out_word, 16'h0000};
                    reg_ack       <= 1'b1;
                    reg_wait_read <= 1'b0;
                    out_valid     <= 1'b0;
                    want_prefetch <= 1'b1;
                end

                // Advance background decryption / decompression FSM
                unique case (state)
                    ST_ABORT_MEM: begin
                        if (mem_ack) begin
                            mem_req <= 1'b0;
                            state   <= ST_IDLE;
                        end
                    end

                    ST_IDLE: begin
                        if (want_prefetch && !out_valid && sec_key != 32'd0) begin
                            want_prefetch <= 1'b0;
                            if (!enc_ready) begin
                                block_pos        <= 19'd0;
                                done_compression <= 1'b0;
                                if (buffer_bit2 < 4'd14) begin
                                    dec_header[31:16] <= {14'd0, buffer2a[1:0]};
                                    dec_ret           <= RET_HDR_LO;
                                end else begin
                                    dec_hist <= 16'd0;
                                    dec_ret  <= RET_HDR_HI;
                                end
                                state <= ST_START_DEC;
                            end else if (!is_compressed) begin
                                dec_ret <= RET_UNC_WORD;
                                state   <= ST_START_DEC;
                            end else if (line_buffer_pos == line_buffer_size) begin
                                if (done_compression) begin
                                    block_pos        <= 19'd0;
                                    done_compression <= 1'b0;
                                    if (buffer_bit2 < 4'd14) begin
                                        dec_header[31:16] <= {14'd0, buffer2a[1:0]};
                                        dec_ret           <= RET_HDR_LO;
                                    end else begin
                                        dec_hist <= 16'd0;
                                        dec_ret  <= RET_HDR_HI;
                                    end
                                    state <= ST_START_DEC;
                                end else begin
                                    curr_page       <= ~curr_page;
                                    line_buffer_pos <= 10'd0;
                                    line_i          <= 10'd0;
                                    vlc_slot        <= 4'd0;
                                    vlc_node        <= 5'd0;
                                    bit_ret         <= BIT_VLC;
                                    if (buffer_bit2 == 4'd15) begin
                                        dec_ret <= RET_BIT_WORD;
                                        state   <= ST_START_DEC;
                                    end else begin
                                        buffer_bit2 <= buffer_bit2 + 4'd1;
                                        state       <= ST_VLC_REQ;
                                    end
                                end
                            end else begin
                                state <= ST_OUT_RD0;
                            end
                        end
                    end

                    ST_START_DEC: begin
                        if (prot_cur_address[15]) begin
                            logic [15:0] aux1;
                            enc_word      <= 16'd0;
                            aux1          = bitswap_fn1_in(prot_cur_address);
                            fn_sel        <= 1'b0;
                            f_round       <= 2'd0;
                            f_sbox        <= 2'd0;
                            f_b           <= aux1[15:8];
                            f_a           <= aux1[7:0];
                            f_acc         <= 8'd0;
                            sk_sr         <= fn1_sk_vec(sec_key[29:0], subkey);
                            state         <= ST_FEISTEL_REQ;
                        end else begin
                            mem_req  <= 1'b1;
                            mem_addr <= prot_cur_address[14:0];
                            state    <= ST_MEM_WAIT;
                        end
                    end

                    ST_MEM_WAIT: begin
                        if (mem_ack) begin
                            logic [15:0] aux1;
                            mem_req  <= 1'b0;
                            enc_word <= mem_rdata;
                            aux1     = bitswap_fn1_in(prot_cur_address);
                            fn_sel   <= 1'b0;
                            f_round  <= 2'd0;
                            f_sbox   <= 2'd0;
                            f_b      <= aux1[15:8];
                            f_a      <= aux1[7:0];
                            f_acc    <= 8'd0;
                            sk_sr    <= fn1_sk_vec(sec_key[29:0], subkey);
                            state    <= ST_FEISTEL_REQ;
                        end
                    end

                    ST_FEISTEL_REQ: begin
                        f_sub_idx <= feistel_idx[1:0];
                        state     <= ST_FEISTEL_CAP;
                    end

                    ST_FEISTEL_CAP: begin
                        logic [1:0] sb_val;
                        logic [7:0] next_acc;
                        sb_val   = rom_q[{f_sub_idx, 1'b0} +: 2];
                        next_acc = f_acc | sbox_out_map(fn_sel, f_round, f_sbox, sb_val);
                        sk_sr    <= {6'd0, sk_sr[95:6]};
                        if (f_sbox == 2'd3) begin
                            f_sbox <= 2'd0;
                            f_acc  <= 8'd0;
                            if (f_round[0]) f_b <= f_b ^ next_acc;
                            else            f_a <= f_a ^ next_acc;
                            if (f_round == 2'd3) begin
                                state <= ST_FEISTEL_DONE;
                            end else begin
                                f_round <= f_round + 2'd1;
                                state   <= ST_FEISTEL_REQ;
                            end
                        end else begin
                            f_sbox <= f_sbox + 2'd1;
                            f_acc  <= next_acc;
                            state  <= ST_FEISTEL_REQ;
                        end
                    end

                    ST_FEISTEL_DONE: begin
                        if (!fn_sel) begin
                            logic [15:0] mr, aux2;
                            mr            = {f_b, f_a};
                            middle_result <= mr;
                            aux2          = bitswap_fn2_in(enc_word);
                            fn_sel        <= 1'b1;
                            f_round       <= 2'd0;
                            f_sbox        <= 2'd0;
                            f_b           <= aux2[15:8];
                            f_a           <= aux2[7:0];
                            f_acc         <= 8'd0;
                            sk_sr         <= fn2_sk_vec(sec_key[29:0], subkey, mr);
                            state         <= ST_FEISTEL_REQ;
                        end else begin
                            logic [15:0] dec_w;
                            dec_w            = bitswap_fn2_out({f_b, f_a});
                            dec_result       <= (dec_w & 16'h0003) | (dec_hist & 16'hFFFC);
                            dec_hist         <= dec_w;
                            prot_cur_address <= prot_cur_address + 16'd1;
                            unique case (dec_ret)
                                RET_HDR_HI:   state <= ST_HDR_WAIT_HI;
                                RET_HDR_LO:   state <= ST_HDR_WAIT_LO;
                                RET_UNC_WORD: state <= ST_UNC_WAIT;
                                default:      state <= ST_BIT_WAIT;
                            endcase
                        end
                    end

                    ST_HDR_WAIT_HI: begin
                        dec_header[31:16] <= dec_result;
                        dec_ret           <= RET_HDR_LO;
                        state             <= ST_START_DEC;
                    end

                    ST_HDR_WAIT_LO: begin
                        dec_header[15:0] <= dec_result;
                        block_numlines   <= {1'b0, dec_result[7:0]} + 9'd1;
                        mul_a            <= {9'd0, ({1'b0, dec_header[16], dec_result[15:8]} + 10'd1)};
                        mul_b            <= {1'b0, dec_result[7:0]} + 9'd1;
                        mul_acc          <= 19'd0;
                        mul_cnt          <= 4'd0;
                        state            <= ST_HDR_MUL;
                    end

                    ST_HDR_MUL: begin
                        logic [18:0] nxt_acc;
                        nxt_acc = mul_b[0] ? (mul_acc + mul_a) : mul_acc;
                        mul_a   <= {mul_a[17:0], 1'b0};
                        mul_b   <= {1'b0, mul_b[8:1]};
                        mul_acc <= nxt_acc;
                        if (mul_cnt == 4'd8) begin
                            block_size <= nxt_acc;
                            enc_ready  <= 1'b1;
                            if (dec_header[17]) begin
                                logic [9:0] bsz;
                                bsz              = {1'b0, dec_header[16], dec_header[15:8]} + 10'd1;
                                line_buffer_size <= bsz;
                                line_buffer_pos  <= bsz;
                                buffer_bit       <= 3'd7;
                                buffer_bit2      <= 4'd15;
                                // Immediately start filling the first compressed line
                                curr_page       <= ~curr_page;
                                line_buffer_pos <= 10'd0;
                                line_i          <= 10'd0;
                                vlc_slot        <= 4'd0;
                                vlc_node        <= 5'd0;
                                bit_ret         <= BIT_VLC;
                                dec_ret         <= RET_BIT_WORD;
                                state           <= ST_START_DEC;
                            end else begin
                                buffer_bit2 <= 4'd15;
                                dec_ret     <= RET_UNC_WORD;
                                state       <= ST_START_DEC;
                            end
                        end else begin
                            mul_cnt <= mul_cnt + 4'd1;
                        end
                    end

                    ST_UNC_WAIT: begin
                        logic [18:0] next_pos;
                        out_word  <= {dec_result[7:0], dec_result[15:8]};
                        out_valid <= 1'b1;
                        next_pos  = block_pos + 19'd2;
                        block_pos <= next_pos;
                        if (next_pos == block_size)
                            enc_ready <= 1'b0;
                        state <= ST_IDLE;
                    end

                    ST_BIT_WAIT: begin
                        buffer2a    <= dec_result;
                        buffer_bit2 <= 4'd0;
                        state       <= (bit_ret == BIT_VLC) ? ST_VLC_REQ : ST_LIT_GET;
                    end

                    ST_VLC_REQ: begin
                        state <= ST_VLC_CAP;
                    end

                    ST_VLC_CAP: begin
                        if (!rom_q[7]) begin
                            vlc_node <= rom_q[4:0];
                            if (buffer_bit2 == 4'd15) begin
                                bit_ret <= BIT_VLC;
                                dec_ret <= RET_BIT_WORD;
                                state   <= ST_START_DEC;
                            end else begin
                                buffer_bit2 <= buffer_bit2 + 4'd1;
                                state       <= ST_VLC_REQ;
                            end
                        end else if (rom_q == 8'hFF) begin
                            // Empty node: re-read from root (matches Crypto.cpp)
                            vlc_node <= 5'd0;
                            if (buffer_bit2 == 4'd15) begin
                                bit_ret <= BIT_VLC;
                                dec_ret <= RET_BIT_WORD;
                                state   <= ST_START_DEC;
                            end else begin
                                buffer_bit2 <= buffer_bit2 + 4'd1;
                                state       <= ST_VLC_REQ;
                            end
                        end else begin
                            run_left <= {1'b0, rom_q[2:0]} + 4'd1;
                            if (rom_q[6]) begin
                                copy_off_pos <= (rom_q[4:3] == 2'b01);
                                copy_off_neg <= (rom_q[4:3] == 2'b11);
                                state        <= ST_COPY_RD;
                            end else begin
                                lit_byte    <= 8'd0;
                                lit_bit_cnt <= 3'd0;
                                bit_ret     <= BIT_LIT;
                                if (buffer_bit2 == 4'd15) begin
                                    dec_ret <= RET_BIT_WORD;
                                    state   <= ST_START_DEC;
                                end else begin
                                    buffer_bit2 <= buffer_bit2 + 4'd1;
                                    state       <= ST_LIT_GET;
                                end
                            end
                        end
                    end

                    ST_COPY_RD: begin
                        state <= ST_COPY_WAIT;
                    end

                    ST_COPY_WAIT: begin
                        copy_data <= lb_rdata;
                        state     <= ST_COPY_WR;
                    end

                    ST_COPY_WR: begin
                        logic [9:0] nxt_i;
                        nxt_i  = line_i + 10'd1;
                        line_i <= nxt_i;
                        if (run_left == 4'd1) begin
                            if (nxt_i == line_buffer_size) begin
                                state <= ST_LINE_DONE;
                            end else begin
                                vlc_slot <= calc_vlc_slot(nxt_i, line_buffer_size);
                                vlc_node <= 5'd0;
                                bit_ret  <= BIT_VLC;
                                if (buffer_bit2 == 4'd15) begin
                                    dec_ret <= RET_BIT_WORD;
                                    state   <= ST_START_DEC;
                                end else begin
                                    buffer_bit2 <= buffer_bit2 + 4'd1;
                                    state       <= ST_VLC_REQ;
                                end
                            end
                        end else begin
                            run_left <= run_left - 4'd1;
                            state    <= ST_COPY_RD;
                        end
                    end

                    ST_LIT_GET: begin
                        logic [7:0] nxt_lit;
                        nxt_lit  = {lit_byte[6:0], cur_bit_val};
                        lit_byte <= nxt_lit;
                        if (lit_bit_cnt == 3'd7) begin
                            state <= ST_LIT_WR;
                        end else begin
                            lit_bit_cnt <= lit_bit_cnt + 3'd1;
                            bit_ret     <= BIT_LIT;
                            if (buffer_bit2 == 4'd15) begin
                                dec_ret <= RET_BIT_WORD;
                                state   <= ST_START_DEC;
                            end else begin
                                buffer_bit2 <= buffer_bit2 + 4'd1;
                                state       <= ST_LIT_GET;
                            end
                        end
                    end

                    ST_LIT_WR: begin
                        logic [9:0] nxt_i;
                        nxt_i  = line_i + 10'd1;
                        line_i <= nxt_i;
                        if (run_left == 4'd1) begin
                            if (nxt_i == line_buffer_size) begin
                                state <= ST_LINE_DONE;
                            end else begin
                                vlc_slot <= calc_vlc_slot(nxt_i, line_buffer_size);
                                vlc_node <= 5'd0;
                                bit_ret  <= BIT_VLC;
                                if (buffer_bit2 == 4'd15) begin
                                    dec_ret <= RET_BIT_WORD;
                                    state   <= ST_START_DEC;
                                end else begin
                                    buffer_bit2 <= buffer_bit2 + 4'd1;
                                    state       <= ST_VLC_REQ;
                                end
                            end
                        end else begin
                            run_left <= run_left - 4'd1;
                            state    <= ST_LIT_WR;
                        end
                    end

                    ST_LINE_DONE: begin
                        logic [18:0] nxt_pos;
                        nxt_pos   = block_pos + 19'd1;
                        block_pos <= nxt_pos;
                        if (nxt_pos == {10'd0, block_numlines})
                            done_compression <= 1'b1;
                        state <= ST_OUT_RD0;
                    end

                    ST_OUT_RD0: begin
                        state <= ST_OUT_WAIT0;
                    end

                    ST_OUT_WAIT0: begin
                        out_b0 <= lb_rdata;
                        state  <= ST_OUT_WAIT1;
                    end

                    ST_OUT_WAIT1: begin
                        out_word        <= {out_b0, lb_rdata};
                        out_valid       <= 1'b1;
                        line_buffer_pos <= line_buffer_pos + 10'd2;
                        state           <= ST_IDLE;
                    end

                    default: state <= ST_IDLE;
                endcase
            end
        end
    end

endmodule
