// SPDX-License-Identifier: GPL-3.0-or-later
// Out-of-context integration wrapper for all Milestone M3a Sega Model 3
// Step 1.0 mainboard peripherals (excludes PPC 603e and Real3D).

module m3_periph_top #(
    parameter int USART_TX_CYCLES = 21120,
    parameter int SKI_FRAME_CLKS  = 1_666_667,
    parameter bit STREAM_PALETTE = 1'b0,
    parameter bit LATCH_DISPLAY = 1'b0
) (
    input  logic        clk,
    input  logic        rst,
    input  logic        step15 = 1'b0,
    input  logic        step20 = 1'b0,
    input  logic        step21 = 1'b0,
    input  logic        cfg_ski = 1'b0,
    input  logic [31:0] sec_key = 32'd0,

    // Tilegen
    input  logic        tg_reg_req,
    input  logic        tg_reg_we,
    input  logic [4:0]  tg_reg_addr,
    input  logic [31:0] tg_reg_wdata,
    output logic [31:0] tg_reg_rdata,
    output logic [3:0]  tg_live_order,
    input  logic [3:0]  tg_scan_order,
    output logic        tg_draw_frame_pulse,
    input  logic        tg_line_tick,
    output logic [8:0]  tg_active_y,
    output logic        tg_in_active,
    output logic        tg_vblank,
    output logic        tg_ping_pong_flip,
    input  logic        tg_line_start,
    input  logic [8:0]  tg_line_y,
    output logic        tg_line_busy,
    output logic        tg_line_done,
    output logic        tg_vram_req,
    output logic [17:0] tg_vram_addr,
    input  logic        tg_vram_ack,
    input  logic [31:0] tg_vram_rdata,
    output logic        tg_pal_req,
    output logic [14:0] tg_pal_addr,
    input  logic        tg_pal_ack,
    input  logic [15:0] tg_pal_rdata,
    input  logic        comp_re,
    input  logic [8:0]  comp_x,
    input  logic        comp_page,
    input  logic [31:0] r3d_rgba,
    output logic [23:0] comp_rgb,

    // NCR 53C810A
    input  logic        scsi_reg_req,
    input  logic        scsi_reg_we,
    input  logic [6:0]  scsi_reg_addr,
    input  logic [7:0]  scsi_reg_wdata,
    output logic [7:0]  scsi_reg_rdata,
    output logic        scsi_dma_req,
    output logic        scsi_dma_we,
    output logic [31:2] scsi_dma_addr,
    output logic [3:0]  scsi_dma_be,
    output logic [31:0] scsi_dma_wdata,
    input  logic        scsi_dma_ack,
    input  logic [31:0] scsi_dma_rdata,
    output logic        scsi_busy,

    // Real3D DMA controller (0xC200_0000..0xC200_00FF)
    input  logic        r3d_dma_reg_req = 1'b0,
    input  logic        r3d_dma_reg_we = 1'b0,
    input  logic [3:0]  r3d_dma_reg_addr = 4'd0,
    input  logic [3:0]  r3d_dma_reg_be = 4'd0,
    input  logic [31:0] r3d_dma_reg_wdata = 32'd0,
    input  logic [31:0] r3d_stat_rdata = 32'hFFFF_FFFF,
    output logic [31:0] r3d_dma_reg_rdata,

    // MPC105 PCI bridge
    input  logic        pci_addr_we,
    input  logic [31:0] pci_addr_wdata,
    input  logic        pci_data_req,
    input  logic        pci_data_we,
    input  logic [3:0]  pci_data_be,
    input  logic [31:0] pci_data_wdata,
    output logic        pci_data_ack,
    output logic [31:0] pci_data_rdata,
    input  logic        pci_dir_we,
    input  logic [7:0]  pci_dir_addr,
    input  logic [7:0]  pci_dir_wdata,
    output logic [15:0] r3d_cmd,
    output logic [31:0] r3d_bar0,
    output logic [15:0] scsi_cmd,
    output logic [31:0] scsi_bar0,
    output logic [31:0] scsi_bar1,

    // Real3D JTAG decoded outputs
    output logic        block_culling,
    output logic        sun_clamp_en,
    output logic [56:0] upd_mem_cfg,

    // Sega 315-5649 I/O + 93C46 EEPROM
    input  logic        io_reg_req,
    input  logic        io_reg_we,
    input  logic [3:0]  io_reg_addr,
    input  logic [7:0]  io_reg_wdata,
    output logic [7:0]  io_reg_rdata,
    input  logic [7:0]  in_sys_b0,
    input  logic [7:0]  in_sys_b1,
    input  logic [7:0]  in_p1,
    input  logic [7:0]  in_p2,
    input  logic [7:0]  in_dsw,
    input  logic [63:0] in_adc,
    output logic [7:0]  out_port_e,
    output logic [7:0]  out_port_f,
    input  logic        eep_host_en,
    input  logic        eep_host_we,
    input  logic [5:0]  eep_host_addr,
    input  logic [15:0] eep_host_wdata,
    output logic [15:0] eep_host_rdata,

    // RTC-72421
    input  logic        rtc_tick_1hz,
    input  logic        rtc_reg_we,
    input  logic [3:0]  rtc_reg_addr,
    input  logic [3:0]  rtc_reg_wdata,
    output logic [3:0]  rtc_reg_rdata,
    output logic [31:0] rtc_word_rdata,

    // MIDI USART (i8251 / uPD71051)
    input  logic        usart_reg_req,
    input  logic        usart_reg_we,
    input  logic        usart_reg_addr,
    input  logic [7:0]  usart_reg_wdata,
    output logic [7:0]  usart_reg_rdata,
    output logic        midi_tx_valid,
    output logic [7:0]  midi_tx_data,
    input  logic        midi_tx_ready,
    input  logic        midi_rx_valid,
    input  logic [7:0]  midi_rx_data,

    // System regs & IRQ
    input  logic        sys_reg_req,
    input  logic        sys_reg_we,
    input  logic [3:0]  sys_reg_addr,
    input  logic [7:0]  sys_reg_wdata,
    output logic [7:0]  sys_reg_rdata,
    output logic [3:0]  crom_bank,
    output logic        ppc_int_n,
    output logic [7:0]  dbg_led,

    // 315-5881 Security Board (0xF01A_0000..0xF01A_003F)
    input  logic        sec_reg_req   = 1'b0,
    input  logic        sec_reg_we    = 1'b0,
    input  logic [3:0]  sec_reg_addr  = 4'd0,
    input  logic [3:0]  sec_reg_be    = 4'd0,
    input  logic [31:0] sec_reg_wdata = 32'd0,
    output logic        sec_reg_ack,
    output logic [31:0] sec_reg_rdata,
    output logic        sec_mem_req,
    output logic [14:0] sec_mem_addr,
    input  logic        sec_mem_ack   = 1'b0,
    input  logic [15:0] sec_mem_rdata = 16'd0
);

    logic       tg_irq_ack_valid, irq_vblank_end, irq_vbl;
    logic [7:0] tg_irq_ack_mask;
    logic       scsi_53c810_irq, r3d_dma_irq, usart_irq;
    logic       scsi_53c810_busy, r3d_dma_busy;
    logic       jtag_trst_n, jtag_tck, jtag_tdi, jtag_tms, jtag_tdo;

    // Locked round-robin mux for 53C810A and Real3D DMA onto the shared DMA master port
    logic        u_scsi_dma_req, u_scsi_dma_we;
    logic [31:2] u_scsi_dma_addr;
    logic [3:0]  u_scsi_dma_be;
    logic [31:0] u_scsi_dma_wdata;
    logic        u_r3d_dma_req, u_r3d_dma_we;
    logic [31:2] u_r3d_dma_addr;
    logic [3:0]  u_r3d_dma_be;
    logic [31:0] u_r3d_dma_wdata;

    logic        dma_active, dma_owner_r3d, dma_rr;
    wire         sel_r3d_dma = dma_active ? dma_owner_r3d :
                               ((u_r3d_dma_req && !u_scsi_dma_req) ? 1'b1 :
                                (u_scsi_dma_req && !u_r3d_dma_req) ? 1'b0 : dma_rr);

    assign scsi_dma_req   = sel_r3d_dma ? u_r3d_dma_req   : u_scsi_dma_req;
    assign scsi_dma_we    = sel_r3d_dma ? u_r3d_dma_we    : u_scsi_dma_we;
    assign scsi_dma_addr  = sel_r3d_dma ? u_r3d_dma_addr  : u_scsi_dma_addr;
    assign scsi_dma_be    = sel_r3d_dma ? u_r3d_dma_be    : u_scsi_dma_be;
    assign scsi_dma_wdata = sel_r3d_dma ? u_r3d_dma_wdata : u_scsi_dma_wdata;
    assign scsi_busy      = scsi_53c810_busy || r3d_dma_busy;

    always_ff @(posedge clk) begin
        if (rst) begin
            dma_active    <= 1'b0;
            dma_owner_r3d <= 1'b0;
            dma_rr        <= 1'b0;
        end else if (scsi_dma_req && !scsi_dma_ack) begin
            dma_active    <= 1'b1;
            dma_owner_r3d <= sel_r3d_dma;
        end else if (scsi_dma_req && scsi_dma_ack) begin
            dma_active <= 1'b0;
            dma_rr     <= ~sel_r3d_dma;
        end else begin
            dma_active <= 1'b0;
        end
    end

    m3_tilegen #(
        .STREAM_PALETTE(STREAM_PALETTE),
        .LATCH_DISPLAY (LATCH_DISPLAY)
    ) u_tilegen (
        .clk              (clk),
        .rst              (rst),
        .reg_req          (tg_reg_req),
        .reg_we           (tg_reg_we),
        .reg_addr         (tg_reg_addr),
        .reg_wdata        (tg_reg_wdata),
        .reg_rdata        (tg_reg_rdata),
        .tg_live_order, .tg_scan_order,
        .draw_frame_pulse (tg_draw_frame_pulse),
        .irq_ack_valid    (tg_irq_ack_valid),
        .irq_ack_mask     (tg_irq_ack_mask),
        .line_tick        (tg_line_tick),
        .active_y         (tg_active_y),
        .in_active        (tg_in_active),
        .vblank           (tg_vblank),
        .irq_vblank_end   (irq_vblank_end),
        .ping_pong_flip   (tg_ping_pong_flip),
        .irq_vbl          (irq_vbl),
        .line_start       (tg_line_start),
        .line_y           (tg_line_y),
        .line_busy        (tg_line_busy),
        .line_done        (tg_line_done),
        .vram_req         (tg_vram_req),
        .vram_addr        (tg_vram_addr),
        .vram_ack         (tg_vram_ack),
        .vram_rdata       (tg_vram_rdata),
        .pal_req          (tg_pal_req),
        .pal_addr         (tg_pal_addr),
        .pal_ack          (tg_pal_ack),
        .pal_rdata        (tg_pal_rdata),
        .comp_re          (comp_re),
        .comp_x           (comp_x),
        .comp_page        (comp_page),
        .r3d_rgba         (r3d_rgba),
        .comp_rgb         (comp_rgb)
    );

    m3_53c810 u_scsi (
        .clk       (clk),
        .rst       (rst),
        .reg_req   (scsi_reg_req),
        .reg_we    (scsi_reg_we),
        .reg_addr  (scsi_reg_addr),
        .reg_wdata (scsi_reg_wdata),
        .reg_rdata (scsi_reg_rdata),
        .dma_req   (u_scsi_dma_req),
        .dma_we    (u_scsi_dma_we),
        .dma_addr  (u_scsi_dma_addr),
        .dma_be    (u_scsi_dma_be),
        .dma_wdata (u_scsi_dma_wdata),
        .dma_ack   (scsi_dma_ack && !sel_r3d_dma),
        .dma_rdata (scsi_dma_rdata),
        .irq_out   (scsi_53c810_irq),
        .busy      (scsi_53c810_busy)
    );

    m3_r3d_dma u_r3d_dma (
        .clk            (clk),
        .rst            (rst),
        .reg_req        (r3d_dma_reg_req),
        .reg_we         (r3d_dma_reg_we),
        .reg_addr       (r3d_dma_reg_addr),
        .reg_be         (r3d_dma_reg_be),
        .reg_wdata      (r3d_dma_reg_wdata),
        .r3d_stat_rdata (r3d_stat_rdata),
        .reg_rdata      (r3d_dma_reg_rdata),
        .dma_req        (u_r3d_dma_req),
        .dma_we         (u_r3d_dma_we),
        .dma_addr       (u_r3d_dma_addr),
        .dma_be         (u_r3d_dma_be),
        .dma_wdata      (u_r3d_dma_wdata),
        .dma_ack        (scsi_dma_ack && sel_r3d_dma),
        .dma_rdata      (scsi_dma_rdata),
        .irq_out        (r3d_dma_irq),
        .busy           (r3d_dma_busy)
    );

    m3_mpc105 u_mpc105 (
        .clk            (clk),
        .rst            (rst),
        .step20         (step20 || step21),
        .cfg_addr_we    (pci_addr_we),
        .cfg_addr_wdata (pci_addr_wdata),
        .cfg_data_req   (pci_data_req),
        .cfg_data_we    (pci_data_we),
        .cfg_data_be    (pci_data_be),
        .cfg_data_wdata (pci_data_wdata),
        .cfg_data_ack   (pci_data_ack),
        .cfg_data_rdata (pci_data_rdata),
        .dir_we         (pci_dir_we),
        .dir_addr       (pci_dir_addr),
        .dir_wdata      (pci_dir_wdata),
        .r3d_cmd        (r3d_cmd),
        .r3d_bar0       (r3d_bar0),
        .scsi_cmd       (scsi_cmd),
        .scsi_bar0      (scsi_bar0),
        .scsi_bar1      (scsi_bar1)
    );

    m3_jtag u_jtag (
        .clk           (clk),
        .rst           (rst),
        .step15        (step15),
        .step20        (step20),
        .step21        (step21),
        .trst_n        (jtag_trst_n),
        .tck           (jtag_tck),
        .tdi           (jtag_tdi),
        .tms           (jtag_tms),
        .tdo           (jtag_tdo),
        .block_culling (block_culling),
        .sun_clamp_en  (sun_clamp_en),
        .upd_mem_cfg   (upd_mem_cfg)
    );

    m3_io_5649 #(
        .SKI_FRAME_CLKS (SKI_FRAME_CLKS)
    ) u_io (
        .clk            (clk),
        .rst            (rst),
        .cfg_ski        (cfg_ski),
        .reg_req        (io_reg_req),
        .reg_we         (io_reg_we),
        .reg_addr       (io_reg_addr),
        .reg_wdata      (io_reg_wdata),
        .reg_rdata      (io_reg_rdata),
        .in_sys_b0      (in_sys_b0),
        .in_sys_b1      (in_sys_b1),
        .in_p1          (in_p1),
        .in_p2          (in_p2),
        .in_dsw         (in_dsw),
        .in_adc         (in_adc),
        .out_port_e     (out_port_e),
        .out_port_f     (out_port_f),
        .eep_host_en    (eep_host_en),
        .eep_host_we    (eep_host_we),
        .eep_host_addr  (eep_host_addr),
        .eep_host_wdata (eep_host_wdata),
        .eep_host_rdata (eep_host_rdata)
    );

    m3_rtc_72421 u_rtc (
        .clk        (clk),
        .rst        (rst),
        .tick_1hz   (rtc_tick_1hz),
        .reg_we     (rtc_reg_we),
        .reg_addr   (rtc_reg_addr),
        .reg_wdata  (rtc_reg_wdata),
        .reg_rdata  (rtc_reg_rdata),
        .word_rdata (rtc_word_rdata)
    );

    m3_usart_8251 #(.TX_CYCLES(USART_TX_CYCLES)) u_usart (
        .clk           (clk),
        .rst           (rst),
        .reg_req       (usart_reg_req),
        .reg_we        (usart_reg_we),
        .reg_addr      (usart_reg_addr),
        .reg_wdata     (usart_reg_wdata),
        .reg_rdata     (usart_reg_rdata),
        .midi_tx_valid (midi_tx_valid),
        .midi_tx_data  (midi_tx_data),
        .midi_tx_ready (midi_tx_ready),
        .midi_rx_valid (midi_rx_valid),
        .midi_rx_data  (midi_rx_data),
        .irq_out       (usart_irq)
    );

    m3_sys_regs u_sys (
        .clk              (clk),
        .rst              (rst),
        .reg_req          (sys_reg_req),
        .reg_we           (sys_reg_we),
        .reg_addr         (sys_reg_addr),
        .reg_wdata        (sys_reg_wdata),
        .reg_rdata        (sys_reg_rdata),
        .crom_bank        (crom_bank),
        .jtag_trst_n      (jtag_trst_n),
        .jtag_tck         (jtag_tck),
        .jtag_tdi         (jtag_tdi),
        .jtag_tms         (jtag_tms),
        .jtag_tdo         (jtag_tdo),
        .irq_vblank_end   (irq_vblank_end),
        .irq_vbl          (irq_vbl),
        .usart_irq        (usart_irq),
        .scsi_irq         (scsi_53c810_irq || r3d_dma_irq),
        .tg_irq_ack_valid (tg_irq_ack_valid),
        .tg_irq_ack_mask  (tg_irq_ack_mask),
        .ppc_int_n        (ppc_int_n),
        .dbg_led          (dbg_led)
    );

    m3_sec_5881 u_sec (
        .clk       (clk),
        .rst       (rst),
        .sec_key   (sec_key),
        .reg_req   (sec_reg_req),
        .reg_we    (sec_reg_we),
        .reg_addr  (sec_reg_addr),
        .reg_be    (sec_reg_be),
        .reg_wdata (sec_reg_wdata),
        .reg_ack   (sec_reg_ack),
        .reg_rdata (sec_reg_rdata),
        .mem_req   (sec_mem_req),
        .mem_addr  (sec_mem_addr),
        .mem_ack   (sec_mem_ack),
        .mem_rdata (sec_mem_rdata)
    );

endmodule
