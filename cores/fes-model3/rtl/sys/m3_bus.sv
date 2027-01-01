// SPDX-License-Identifier: GPL-3.0-or-later
// Clean-room Sega Model 3 Step 1.0 System Bus Fabric, Arbiter,
// 64->32->8 Splitter, and BE<->LE Byte-Address-Invariant Bridge.
//
// Masters (rotating anti-starvation priority):
//   0: PPC 603e D-bus (64-bit BE)
//   1: PPC 603e I-fetch (32-bit BE)
//   2: NCR 53C810A DMA (32-bit BE)

module m3_bus (
    input  logic        clk,
    input  logic        rst,
    input  logic        step20 = 1'b0,

    // Master 0: PPC 603e data port (64-bit BE)
    input  logic        d_req,
    input  logic        d_fill,
    input  logic        d_we,
    input  logic [31:3] d_addr,
    input  logic [7:0]  d_be,
    input  logic [63:0] d_wdata,
    output logic        d_ack,
    output logic [63:0] d_rdata,

    // Master 1: PPC 603e instruction port (32-bit BE)
    input  logic        i_req,
    input  logic        i_fill,
    input  logic [31:2] i_addr,
    output logic        i_ack,
    output logic        i_pair_ack,
    output logic [63:0] i_pair_data,
    output logic [31:0] i_rdata,

    // Master 2: NCR 53C810A DMA port (32-bit BE)
    input  logic        scsi_dma_req,
    input  logic        scsi_dma_we,
    input  logic [31:2] scsi_dma_addr,
    input  logic [3:0]  scsi_dma_be,
    input  logic [31:0] scsi_dma_wdata,
    output logic        scsi_dma_ack,
    output logic [31:0] scsi_dma_rdata,

    // System CROM bank select from m3_sys_regs
    input  logic [3:0]  crom_bank,

    // Fast 64-bit BE system memory port
    // Regions: 0=Main RAM (8 MiB), 1=Fixed CROM (8 MiB),
    //          2=Banked CROM (16x8 MiB), 3=Backup RAM (128 KiB)
    output logic        sys_mem_req,
    output logic        sys_mem_we,
    output logic [1:0]  sys_mem_region,
    output logic [23:0] sys_mem_addr,
    output logic [7:0]  sys_mem_be,
    output logic [63:0] sys_mem_wdata,
    input  logic        sys_mem_ack,
    // Every system read returns the complete aligned line, high
    // word first. Hold the response until the next read completes.
    input  logic [255:0] sys_mem_line,

    // Real3D bus memory port (32-bit LE: 0=cull_lo, 1=cull_hi, 2=poly_ram)
    output logic        r3d_bus_req,
    output logic        r3d_bus_we,
    output logic [1:0]  r3d_bus_region,
    output logic [19:0] r3d_bus_addr,
    output logic [3:0]  r3d_bus_be,
    output logic [31:0] r3d_bus_wdata,
    input  logic        r3d_bus_ack,
    input  logic [31:0] r3d_bus_rdata,

    // m3_r3d_host interface
    output logic [3:0]  r3d_stat_addr,
    input  logic [31:0] r3d_stat_rdata,
    output logic        r3d_cmd_flush,
    output logic        r3d_tex_port_we,
    output logic [31:0] r3d_tex_port_wdata,
    input  logic        r3d_tex_port_full,
    output logic        r3d_tex_fifo_req,
    output logic [31:0] r3d_tex_fifo_wdata,
    input  logic        r3d_tex_fifo_ack,
    output logic        r3d_cfg_we,
    output logic [1:0]  r3d_cfg_addr,
    output logic [31:0] r3d_cfg_wdata,

    // Tilegen VRAM/Palette bus ports (32-bit LE)
    output logic        tg_vram_bus_req,
    output logic        tg_vram_bus_we,
    output logic [17:0] tg_vram_bus_addr,
    output logic [3:0]  tg_vram_bus_be,
    output logic [31:0] tg_vram_bus_wdata,
    input  logic        tg_vram_bus_ack,
    input  logic [31:0] tg_vram_bus_rdata,

    output logic        tg_pal_bus_req,
    output logic        tg_pal_bus_we,
    output logic [14:0] tg_pal_bus_addr,
    output logic [3:0]  tg_pal_bus_be,
    output logic [31:0] tg_pal_bus_wdata,
    input  logic        tg_pal_bus_ack,
    input  logic [31:0] tg_pal_bus_rdata,

    // Tilegen register port (LE32)
    output logic        tg_reg_req,
    output logic        tg_reg_we,
    output logic [4:0]  tg_reg_addr,
    output logic [31:0] tg_reg_wdata,
    input  logic [31:0] tg_reg_rdata,

    // NCR 53C810A byte register port
    output logic        scsi_reg_req,
    output logic        scsi_reg_we,
    output logic [6:0]  scsi_reg_addr,
    output logic [7:0]  scsi_reg_wdata,
    input  logic [7:0]  scsi_reg_rdata,

    // MPC105 PCI bridge ports
    output logic        pci_addr_we,
    output logic [31:0] pci_addr_wdata,
    output logic        pci_data_req,
    output logic        pci_data_we,
    output logic [3:0]  pci_data_be,
    output logic [31:0] pci_data_wdata,
    input  logic        pci_data_ack,
    input  logic [31:0] pci_data_rdata,
    output logic        pci_dir_we,
    output logic [7:0]  pci_dir_addr,
    output logic [7:0]  pci_dir_wdata,

    // 315-5649 I/O port
    output logic        io_reg_req,
    output logic        io_reg_we,
    output logic [3:0]  io_reg_addr,
    output logic [7:0]  io_reg_wdata,
    input  logic [7:0]  io_reg_rdata,

    // RTC-72421 port
    output logic        rtc_reg_we,
    output logic [3:0]  rtc_reg_addr,
    output logic [3:0]  rtc_reg_wdata,
    input  logic [31:0] rtc_word_rdata,

    // MIDI USART port
    output logic        usart_reg_req,
    output logic        usart_reg_we,
    output logic        usart_reg_addr,
    output logic [7:0]  usart_reg_wdata,
    input  logic [7:0]  usart_reg_rdata,

    // System regs port
    output logic        sys_reg_req,
    output logic        sys_reg_we,
    output logic [3:0]  sys_reg_addr,
    output logic [7:0]  sys_reg_wdata,
    input  logic [7:0]  sys_reg_rdata,

    // Real3D DMA controller port (0xC200_0000..0xC200_00FF)
    output logic        r3d_dma_reg_req,
    output logic        r3d_dma_reg_we,
    output logic [3:0]  r3d_dma_reg_addr,
    output logic [3:0]  r3d_dma_reg_be,
    output logic [31:0] r3d_dma_reg_wdata,
    input  logic [31:0] r3d_dma_reg_rdata = 32'd0,

    // 315-5881 Security Board MMIO & RAM read ports
    output logic        sec_reg_req,
    output logic        sec_reg_we,
    output logic [3:0]  sec_reg_addr,
    output logic [3:0]  sec_reg_be,
    output logic [31:0] sec_reg_wdata,
    input  logic        sec_reg_ack   = 1'b1,
    input  logic [31:0] sec_reg_rdata = 32'hFFFF_FFFF,
    input  logic        sec_mem_req   = 1'b0,
    input  logic [14:0] sec_mem_addr  = 15'd0,
    output logic        sec_mem_ack,
    output logic [15:0] sec_mem_rdata
);

    function automatic logic [31:0] bswap32(input logic [31:0] x);
        bswap32 = {x[7:0], x[15:8], x[23:16], x[31:24]};
    endfunction

    function automatic logic [3:0] bitrev4(input logic [3:0] x);
        bitrev4 = {x[0], x[1], x[2], x[3]};
    endfunction

    // Fast 64-bit sys_mem region decode
    function automatic logic is_sys_mem_addr(
        input  logic [31:3] a,
        output logic [1:0]  region,
        output logic [23:0] raddr,
        output logic        ro
    );
        logic [31:0] fa;
        fa = {a, 3'b000};
        if (fa[31:23] == 9'b0000_0000_0) begin
            // Main RAM: 0x0000_0000..0x007F_FFFF (8 MiB)
            is_sys_mem_addr = 1'b1;
            region = 2'd0;
            raddr  = {4'd0, fa[22:3]};
            ro     = 1'b0;
        end else if (fa[31:23] == 9'b1111_1111_1) begin
            // Fixed CROM: 0xFF80_0000..0xFFFF_FFFF (8 MiB)
            is_sys_mem_addr = 1'b1;
            region = 2'd1;
            raddr  = {4'd0, fa[22:3]};
            ro     = 1'b1;
        end else if (fa[31:23] == 9'b1111_1111_0 ||
                     (step20 && fa[31:23] == 9'b1100_0011_0)) begin
            // Banked CROM: 0xFF00_0000..0xFF7F_FFFF (16 x 8 MiB),
            // and Step 2.x PCI Dev 16 (0x1827:0x11DB) CROM expansion window
            // at 0xC300_0000..0xC37F_FFFF (used via DBAT3L remap for banks >= 8).
            is_sys_mem_addr = 1'b1;
            region = 2'd2;
            raddr  = {crom_bank, fa[22:3]};
            ro     = 1'b1;
        end else if (((fa[31:24] == 8'hF0) || (fa[31:24] == 8'hFE)) &&
                     (fa[23:17] == 7'b0000_110)) begin
            // Backup RAM: 0xF00C_0000..0xF00D_FFFF & 0xFE0C..0xFE0D (128 KiB)
            is_sys_mem_addr = 1'b1;
            region = 2'd3;
            raddr  = {10'd0, fa[16:3]};
            ro     = 1'b0;
        end else if (((fa[31:24] == 8'hF0) || (fa[31:24] == 8'hFE)) &&
                     (fa[23:17] == 7'b0001_100)) begin
            // Security Board RAM: 0xF018_0000..0xF019_FFFF & 0xFE18..0xFE19 (128 KiB -> Bank B +0x0102_0000)
            is_sys_mem_addr = 1'b1;
            region = 2'd3;
            raddr  = {9'd0, 1'b1, fa[16:3]};
            ro     = 1'b0;
        end else begin
            is_sys_mem_addr = 1'b0;
            region = 2'd0;
            raddr  = 24'd0;
            ro     = 1'b0;
        end
    endfunction

    typedef enum logic [2:0] {
        ST_IDLE     = 3'd0,
        ST_SYS_MEM  = 3'd1,
        ST_BEAT_DIS = 3'd2,
        ST_BEAT_WT  = 3'd3,
        ST_BYTE_RUN = 3'd4,
        ST_BYTE_GAP = 3'd5,
        ST_MMIO_WT  = 3'd6,
        ST_STREAM   = 3'd7
    } state_t;

    typedef enum logic [2:0] {
        WT_R3D  = 3'd0,
        WT_FIFO = 3'd1,
        WT_TGV  = 3'd2,
        WT_TGP  = 3'd3,
        WT_PCI  = 3'd4,
        WT_PORT = 3'd5,
        WT_SEC  = 3'd6
    } wt_src_t;

    typedef enum logic [2:0] {
        MM_STAT   = 3'd0,
        MM_IO     = 3'd1,
        MM_USART  = 3'd2,
        MM_SYS    = 3'd3,
        MM_RTC    = 3'd4,
        MM_TGREG  = 3'd5,
        MM_R3DDMA = 3'd6
    } mm_src_t;

    typedef enum logic [1:0] {
        BT_SCSI = 2'd0,
        BT_PCID = 2'd1
    } byte_tgt_t;

    state_t      state;
    logic [1:0]  stream_beat;

    // In ST_IDLE the registered address describes the last completed
    // system transfer. Bank B holds its line until the next read. The
    // fixed CROM region is immutable while running and is never the
    // target of a system store. Reset selects region zero.
    logic i_ack_q, d_ack_q;
    // A reply belongs to exactly one registered grant. Assemble MMIO
    // words directly in the memory return register and select the
    // addressed half for both 32-bit clients. A concurrent fixed-ROM
    // hit uses the separately held Bank B line.
    logic lower_word;
    wire [31:0] word_reply = lower_word ? d_rdata[31:0] : d_rdata[63:32];
    assign scsi_dma_rdata = word_reply;
    logic sec_mem_busy, sec_mem_odd;
    wire fixed_match = !rst && !sec_mem_busy && state == ST_IDLE && i_req && !i_ack_q &&
                       !i_fill && sys_mem_region == 2'd1 && (&i_addr[31:23]) &&
                       sys_mem_addr[19:2] == i_addr[22:5];
    wire [1:0] line_index = state == ST_IDLE ? i_addr[4:3] : stream_beat;
    wire [63:0] line_beat = sys_mem_line[{~line_index, 6'b0} +: 64];
    wire [31:0] instruction = i_addr[2] ? line_beat[31:0] : line_beat[63:32];

    // A hit consumes no memory port. The arbiter masks acknowledged
    // requests so data and DMA clients can still take this edge.
    assign i_ack = i_ack_q || fixed_match;
    assign i_rdata = fixed_match ? instruction : word_reply;
    wt_src_t     wt_src;
    mm_src_t     mm_src;
    byte_tgt_t   byte_tgt;
    logic [1:0]  rr_ptr;      // rotating priority: 0=D-bus, 1=I-fetch, 2=SCSI DMA
    logic [1:0]  owner;       // 0=D-bus, 1=I-fetch, 2=SCSI DMA
    logic        tx_we;
    logic [31:3] tx_daddr;
    logic [7:0]  tx_dbe;
    logic [63:0] tx_dwdata;
    logic        beat_idx;    // 0=upper word [63:32], 1=lower word [31:0]
    logic        beat1_todo;
    logic [1:0]  byte_idx;
    logic [31:0] byte_rdata_buf;

    // Active 32-bit beat signals
    wire [31:2] cur_waddr = {tx_daddr, beat_idx};
    wire [31:0] cur_wbyte = {cur_waddr, 2'b00};
    wire [3:0]  cur_be    = beat_idx ? tx_dbe[3:0]     : tx_dbe[7:4];
    wire [31:0] cur_wdata = beat_idx ? tx_dwdata[31:0] : tx_dwdata[63:32];

    // One transaction owns the memory port. Peripheral accesses
    // dispatch one 32-bit beat at a time and hold it through any
    // wait states. Share the registered payload across destinations.
    // The high culling aperture has address bits 21:20 fixed at zero.
    logic [31:0] beat_data;
    logic [21:2] beat_addr;
    logic [3:0] beat_be;
    assign sys_mem_we          = !sec_mem_busy && tx_we;
    assign sys_mem_be          = tx_dbe;
    assign sys_mem_wdata       = tx_dwdata;
    assign r3d_bus_wdata       = beat_data;
    assign r3d_tex_fifo_wdata  = beat_data;
    assign r3d_cfg_wdata       = beat_data;
    assign pci_addr_wdata      = beat_data;
    assign pci_data_wdata      = beat_data;
    assign tg_vram_bus_wdata   = beat_data;
    assign tg_pal_bus_wdata    = beat_data;
    assign tg_reg_wdata        = beat_data;
    assign r3d_tex_port_wdata  = beat_data;
    assign r3d_bus_be          = beat_be;
    assign pci_data_be         = beat_be;
    assign tg_vram_bus_be      = beat_be;
    assign tg_pal_bus_be       = beat_be;
    assign r3d_bus_addr        = beat_addr;
    assign r3d_cfg_addr        = beat_addr[3:2];
    assign tg_vram_bus_addr    = beat_addr[19:2];
    assign tg_pal_bus_addr     = beat_addr[16:2];
    assign tg_reg_addr         = beat_addr[6:2];

    // Combinational round-robin arbitration helper
    logic       arb_valid;
    logic [1:0] arb_sel;
    always_comb begin
        logic [2:0] reqv;
        arb_valid = 1'b0;
        arb_sel   = 2'd0;
        // Mask masters whose registered ack is asserted this cycle so ST_IDLE
        // never re-accepts a request the master is about to retire.
        reqv      = {scsi_dma_req && !scsi_dma_ack, i_req && !i_ack, d_req && !d_ack_q};
        for (int k = 0; k < 3; k++) begin
            logic [1:0] cand;
            int idx;
            idx  = int'(rr_ptr) + k;
            cand = (idx >= 3) ? 2'(idx - 3) : 2'(idx);
            if (!arb_valid && reqv[cand]) begin
                arb_valid = 1'b1;
                arb_sel   = cand;
            end
        end
    end

    // Send the first pair on the memory acknowledgement itself. The
    // held Bank B line supplies the next three pairs without another read.
    assign i_pair_ack = !rst && owner == 2'd1 && (state == ST_STREAM ||
                        (state == ST_SYS_MEM && sys_mem_ack && i_fill && i_addr[4:2] == 3'd0));
    assign i_pair_data = line_beat;

    // A data store hands off its complete payload to this bus on the
    // grant. The main RAM writer has seen d_ack, so its next request can
    // arbitrate on the edge that retires the held write. Reads, line
    // refills and DMA return a registered ack and must first release it.
    wire retire_store = !sec_mem_busy && state == ST_SYS_MEM && owner == 2'd0 && sys_mem_we && sys_mem_ack;

    // Release a main RAM store on its grant edge, as soon as the
    // bus takes ownership of all enabled bytes. No other request
    // can overtake it. Keep the registered response for other ports.
    wire fast_store = !rst && !sec_mem_busy && (state == ST_IDLE || retire_store) &&
                      arb_valid && arb_sel == 2'd0 && d_we && d_addr[31:23] == 9'd0;
    assign d_ack = d_ack_q || fast_store;

    // Advance helper logic via local variables in always_ff
    task automatic reply_owner(input logic [1:0] grant);
        case (grant)
            2'd0: d_ack_q        <= 1'b1;
            2'd1: i_ack_q      <= 1'b1;
            default: scsi_dma_ack <= 1'b1;
        endcase
    endtask

    task automatic finish_beat(input logic [31:0] data);
        begin
            if (beat_idx) d_rdata[31:0]  <= data;
            else          d_rdata[63:32] <= data;
            lower_word <= beat_idx;
            if (!beat_idx && beat1_todo) begin
                beat_idx   <= 1'b1;
                beat1_todo <= 1'b0;
                state      <= ST_BEAT_DIS;
            end else begin
                reply_owner(owner);
                state <= ST_IDLE;
            end
        end
    endtask

    always_ff @(posedge clk) begin
        if (rst) begin
            state              <= ST_IDLE;
            stream_beat        <= 2'd0;
            wt_src             <= WT_R3D;
            mm_src             <= MM_STAT;
            byte_tgt           <= BT_SCSI;
            rr_ptr             <= 2'd0;
            owner              <= 2'd0;
            tx_we              <= 1'b0;
            tx_daddr           <= 29'd0;
            tx_dbe             <= 8'd0;
            tx_dwdata          <= 64'd0;
            beat_data          <= 32'd0;
            beat_addr          <= 20'd0;
            beat_be            <= 4'd0;
            beat_idx           <= 1'b0;
            beat1_todo         <= 1'b0;
            byte_idx           <= 2'd0;
            byte_rdata_buf     <= 32'd0;
            d_ack_q              <= 1'b0;
            d_rdata            <= 64'd0;
            i_ack_q            <= 1'b0;
            lower_word         <= 1'b0;
            scsi_dma_ack       <= 1'b0;
            sys_mem_req        <= 1'b0;
            sys_mem_region     <= 2'd0;
            sys_mem_addr       <= 24'd0;
            r3d_bus_req        <= 1'b0;
            r3d_bus_we         <= 1'b0;
            r3d_bus_region     <= 2'd0;
            r3d_stat_addr      <= 4'd0;
            r3d_cmd_flush      <= 1'b0;
            r3d_tex_port_we    <= 1'b0;
            r3d_tex_fifo_req   <= 1'b0;
            r3d_cfg_we         <= 1'b0;
            tg_vram_bus_req    <= 1'b0;
            tg_vram_bus_we     <= 1'b0;
            tg_pal_bus_req     <= 1'b0;
            tg_pal_bus_we      <= 1'b0;
            tg_reg_req         <= 1'b0;
            tg_reg_we          <= 1'b0;
            scsi_reg_req       <= 1'b0;
            scsi_reg_we        <= 1'b0;
            scsi_reg_addr      <= 7'd0;
            scsi_reg_wdata     <= 8'd0;
            pci_addr_we        <= 1'b0;
            pci_data_req       <= 1'b0;
            pci_data_we        <= 1'b0;
            pci_dir_we         <= 1'b0;
            pci_dir_addr       <= 8'd0;
            pci_dir_wdata      <= 8'd0;
            io_reg_req         <= 1'b0;
            io_reg_we          <= 1'b0;
            io_reg_addr        <= 4'd0;
            io_reg_wdata       <= 8'd0;
            rtc_reg_we         <= 1'b0;
            rtc_reg_addr       <= 4'd0;
            rtc_reg_wdata      <= 4'd0;
            usart_reg_req      <= 1'b0;
            usart_reg_we       <= 1'b0;
            usart_reg_addr     <= 1'b0;
            usart_reg_wdata    <= 8'd0;
            sys_reg_req        <= 1'b0;
            sys_reg_we         <= 1'b0;
            sys_reg_addr       <= 4'd0;
            sys_reg_wdata      <= 8'd0;
            r3d_dma_reg_req    <= 1'b0;
            r3d_dma_reg_we     <= 1'b0;
            r3d_dma_reg_addr   <= 4'd0;
            r3d_dma_reg_be     <= 4'd0;
            r3d_dma_reg_wdata  <= 32'd0;
            sec_reg_req        <= 1'b0;
            sec_reg_we         <= 1'b0;
            sec_reg_addr       <= 4'd0;
            sec_reg_be         <= 4'd0;
            sec_reg_wdata      <= 32'd0;
            sec_mem_busy       <= 1'b0;
            sec_mem_odd        <= 1'b0;
            sec_mem_ack        <= 1'b0;
            sec_mem_rdata      <= 16'd0;
        end else begin
            // Default 1-cycle strobes/acks
            d_ack_q           <= 1'b0;
            i_ack_q         <= 1'b0;
            scsi_dma_ack    <= 1'b0;
            sec_mem_ack     <= 1'b0;
            r3d_cmd_flush   <= 1'b0;
            r3d_tex_port_we <= 1'b0;
            r3d_cfg_we      <= 1'b0;
            tg_reg_req      <= 1'b0;
            tg_reg_we       <= 1'b0;
            scsi_reg_req    <= 1'b0;
            scsi_reg_we     <= 1'b0;
            pci_addr_we     <= 1'b0;
            pci_dir_we      <= 1'b0;
            io_reg_req      <= 1'b0;
            io_reg_we       <= 1'b0;
            rtc_reg_we      <= 1'b0;
            usart_reg_req   <= 1'b0;
            usart_reg_we    <= 1'b0;
            sys_reg_req     <= 1'b0;
            sys_reg_we      <= 1'b0;
            r3d_dma_reg_req <= 1'b0;
            r3d_dma_reg_we  <= 1'b0;

            if ((state == ST_IDLE || retire_store) && !sec_mem_busy) begin
                state <= ST_IDLE;
                sys_mem_req <= 1'b0;
                if (arb_valid) begin
                    logic [31:3] sa;
                    logic [7:0]  sbe;
                    logic [63:0] sw;
                    logic        swe;
                    logic [1:0]  sreg;
                    logic [23:0] sra;
                    logic        sro, is_sm;

                    owner <= arb_sel;
                    rr_ptr <= (arb_sel == 2'd2) ? 2'd0 : (arb_sel + 2'd1);

                    if (arb_sel == 2'd0) begin
                        sa  = d_addr;
                        sbe = d_be;
                        sw  = d_wdata;
                        swe = d_we;
                    end else if (arb_sel == 2'd1) begin
                        sa  = i_addr[31:3];
                        sbe = i_addr[2] ? 8'h0F : 8'hF0;
                        sw  = 64'd0;
                        swe = 1'b0;
                    end else begin
                        sa  = scsi_dma_addr[31:3];
                        sbe = scsi_dma_addr[2] ? {4'd0, scsi_dma_be} : {scsi_dma_be, 4'd0};
                        sw  = {scsi_dma_wdata, scsi_dma_wdata};
                        swe = scsi_dma_we;
                    end

                    tx_we     <= swe;
                    tx_daddr  <= sa;
                    tx_dbe    <= sbe;
                    tx_dwdata <= sw;
                    // Disabled MMIO halves and empty transfers read zero.
                    d_rdata   <= 64'd0;

                    is_sm = is_sys_mem_addr(sa, sreg, sra, sro);
                    if (is_sm) begin
                        if (swe && sro) begin
                            // Silently ignore writes to CROM
                            if (arb_sel == 2'd0) d_ack_q <= 1'b1;
                            else if (arb_sel == 2'd2) scsi_dma_ack <= 1'b1;
                        end else begin
                            // The bus owns the RAM write from this edge
                            // until memory acknowledges it. No read, DMA
                            // or MMIO access can pass it. Release only the
                            // CPU store, retaining the registered payload.
                            if (arb_sel == 2'd0 && swe && sreg != 0) d_ack_q <= 1'b1;
                            sys_mem_req    <= 1'b1;
                            sys_mem_region <= sreg;
                            // Bank B can prefetch the remaining lines of a
                            // burst only on a line-aligned read. Rotate the
                            // 256-bit reply here, preserving that contract.
                            sys_mem_addr   <= arb_sel == 2'd0 && d_fill && !swe ?
                                              {sra[23:2], 2'd0} : sra;
                            stream_beat    <= sa[4:3];
                            state          <= ST_SYS_MEM;
                        end
                    end else if (sbe == 8'd0) begin
                        // Zero-byte access: ack immediately
                        reply_owner(arb_sel);
                    end else begin
                        if (sbe[7:4] != 4'd0) begin
                            beat_idx   <= 1'b0;
                            beat1_todo <= (sbe[3:0] != 4'd0);
                        end else begin
                            beat_idx   <= 1'b1;
                            beat1_todo <= 1'b0;
                        end
                        state <= ST_BEAT_DIS;
                    end
                end
            end else unique case (state)
                ST_SYS_MEM: begin
                    if (sys_mem_ack) begin
                        sys_mem_req <= 1'b0;
                        d_rdata    <= line_beat;
                        lower_word <= tx_dbe[7:4] == 4'd0;
                        if (!i_pair_ack) reply_owner(owner);
                        if (i_pair_ack || (owner == 2'd0 && d_fill && !sys_mem_we)) begin
                            state       <= ST_STREAM;
                            stream_beat <= tx_daddr[4:3] + 2'd1;
                        end else begin
                            state <= ST_IDLE;
                        end
                    end
                end

                // Both line transfers wrap from the requested 64-bit beat.
                ST_STREAM: begin
                    d_rdata     <= line_beat;
                    d_ack_q     <= owner == 2'd0;
                    stream_beat <= stream_beat + 2'd1;
                    if (stream_beat == tx_daddr[4:3] - 2'd1) state <= ST_IDLE;
                end

                ST_BEAT_DIS: begin
                    logic [31:0] a;
                    logic        beat_done;
                    logic [31:0] beat_rd;
                    logic [31:0] w_le;
                    a         = cur_wbyte;
                    w_le      = bswap32(cur_wdata);
                    beat_done = 1'b0;
                    beat_rd   = 32'hFFFF_FFFF;

                    beat_data <= w_le;
                    beat_addr <= a[21:2];
                    beat_be   <= bitrev4(cur_be);

                    // Pre-drive combinational read addresses for zero-latency peripherals
                    // (On Real3D DMA command write at 0xC200_0010, status word index is w_le[5:2].)
                    r3d_stat_addr  <= (a[31:24] == 8'hC2) ? w_le[5:2] : a[5:2];
                    io_reg_addr    <= a[5:2];
                    usart_reg_addr <= a[2];
                    sys_reg_addr   <= a[5:2];
                    rtc_reg_addr   <= a[5:2];

                    if (a[31:24] == 8'h84) begin
                        // Real3D status & LOS registers (LE32 -> BE32)
                        if (tx_we) begin
                            beat_done = 1'b1;
                        end else begin
                            mm_src <= MM_STAT;
                            state  <= ST_MMIO_WT;
                        end
                    end else if (a[31:24] == 8'h88) begin
                        // Real3D command port flush
                        if (tx_we) r3d_cmd_flush <= 1'b1;
                        beat_done = 1'b1;
                    end else if (a[31:22] == 10'b1000_1100_00) begin
                        // 0x8C00_0000..0x8C3F_FFFF: Real3D Low Culling RAM (4 MiB)
                        r3d_bus_req    <= 1'b1;
                        r3d_bus_we     <= tx_we;
                        r3d_bus_region <= 2'd0;
                        wt_src         <= WT_R3D;
                        state          <= ST_BEAT_WT;
                    end else if (a[31:20] == 12'h8E0) begin
                        // 0x8E00_0000..0x8E0F_FFFF: Real3D High Culling RAM (1 MiB)
                        r3d_bus_req    <= 1'b1;
                        r3d_bus_we     <= tx_we;
                        r3d_bus_region <= 2'd1;
                        wt_src         <= WT_R3D;
                        state          <= ST_BEAT_WT;
                    end else if (a[31:24] == 8'h90) begin
                        // VROM / poly_ram texture port (1-word Step 1.0, 3-word Step 1.5)
                        if (tx_we) begin
                            if (!r3d_tex_port_full) begin
                                r3d_tex_port_we    <= 1'b1;
                                beat_done          = 1'b1;
                            end else begin
                                wt_src <= WT_PORT;
                                state  <= ST_BEAT_WT;
                            end
                        end else begin
                            beat_done = 1'b1;
                        end
                    end else if (a[31:20] == 12'h940) begin
                        // Real3D Texture FIFO (0x9400_0000..0x940F_FFFF)
                        if (tx_we) begin
                            r3d_tex_fifo_req   <= 1'b1;
                            wt_src             <= WT_FIFO;
                            state              <= ST_BEAT_WT;
                        end else begin
                            beat_done = 1'b1;
                        end
                    end else if (a[31:22] == 10'b1001_1000_00) begin
                        // 0x9800_0000..0x983F_FFFF: Real3D Polygon RAM (4 MiB)
                        r3d_bus_req    <= 1'b1;
                        r3d_bus_we     <= tx_we;
                        r3d_bus_region <= 2'd2;
                        wt_src         <= WT_R3D;
                        state          <= ST_BEAT_WT;
                    end else if (a[31:24] == 8'h9C) begin
                        // Real3D configuration registers
                        if (tx_we) begin
                            r3d_cfg_we    <= 1'b1;
                        end
                        beat_done = 1'b1;
                    end else if (a[31:24] == 8'hC2) begin
                        // Real3D DMA & command registers (0xC200_0000..0xC200_00FF)
                        r3d_dma_reg_req   <= 1'b1;
                        r3d_dma_reg_we    <= tx_we;
                        r3d_dma_reg_addr  <= a[5:2];
                        r3d_dma_reg_be    <= cur_be;
                        r3d_dma_reg_wdata <= cur_wdata;
                        mm_src            <= MM_R3DDMA;
                        state             <= ST_MMIO_WT;
                    end else if (step20 && a[31:23] == 9'b1100_0011_1) begin
                        // Step 2.x PCI Dev 16 CROM expansion bank select register
                        // (0xC380_0000, byte lane 0) mirrors sys_regs 0xFE10_0008 (addr 4'h2).
                        sys_reg_req   <= 1'b1;
                        sys_reg_we    <= tx_we;
                        sys_reg_addr  <= 4'h2;
                        sys_reg_wdata <= cur_wdata[31:24];
                        mm_src        <= MM_SYS;
                        state         <= ST_MMIO_WT;
                    end else if ((!step20 && a[31:24] == 8'hC0) || a[31:24] == 8'hC1 || a[31:24] == 8'hF9) begin
                        // NCR 53C810A byte registers
                        byte_tgt       <= BT_SCSI;
                        byte_idx       <= 2'd0;
                        byte_rdata_buf <= 32'd0;
                        state          <= ST_BYTE_RUN;
                    end else if (a[31:24] == 8'hF0 || a[31:24] == 8'hFE) begin
                        case (a[23:16])
                            8'h04: begin // 315-5649 I/O (byte lane 0)
                                io_reg_req   <= 1'b1;
                                io_reg_we    <= tx_we;
                                io_reg_addr  <= a[5:2];
                                io_reg_wdata <= cur_wdata[31:24];
                                mm_src       <= MM_IO;
                                state        <= ST_MMIO_WT;
                            end
                            8'h08: begin // MIDI USART (byte lane 0)
                                usart_reg_req   <= 1'b1;
                                usart_reg_we    <= tx_we;
                                usart_reg_addr  <= a[2];
                                usart_reg_wdata <= cur_wdata[31:24];
                                mm_src          <= MM_USART;
                                state           <= ST_MMIO_WT;
                            end
                            8'h10: begin // System regs (byte lane 0)
                                sys_reg_req   <= 1'b1;
                                sys_reg_we    <= tx_we;
                                sys_reg_addr  <= a[5:2];
                                sys_reg_wdata <= cur_wdata[31:24];
                                mm_src        <= MM_SYS;
                                state         <= ST_MMIO_WT;
                            end
                            8'h14: begin // RTC-72421 (word_rdata includes 0x03 battery OK at byte +1)
                                rtc_reg_addr  <= a[5:2];
                                if (tx_we) begin
                                    rtc_reg_we    <= 1'b1;
                                    rtc_reg_wdata <= (cur_be == 4'hF) ? cur_wdata[3:0] : cur_wdata[27:24];
                                end
                                mm_src <= MM_RTC;
                                state  <= ST_MMIO_WT;
                            end
                            8'h1A: begin // 315-5881 Security Board registers (0xF01A_0000..0xF01A_003F)
                                if (a[15:6] == 10'd0) begin
                                    sec_reg_req   <= 1'b1;
                                    sec_reg_we    <= tx_we;
                                    sec_reg_addr  <= a[5:2];
                                    sec_reg_be    <= cur_be;
                                    sec_reg_wdata <= cur_wdata;
                                    wt_src        <= WT_SEC;
                                    state         <= ST_BEAT_WT;
                                end else begin
                                    beat_done = 1'b1;
                                end
                            end
                            8'h80: begin // MPC105 CONFIG_ADDR (0xF080_0CF8)
                                if (!step20 && tx_we && a[11:2] == 10'h33E) begin
                                    pci_addr_we    <= 1'b1;
                                end
                                beat_done = 1'b1;
                            end
                            default: begin
                                if (step20 && a[23:21] == 3'b110) begin
                                    // MPC106 CONFIG_ADDR (0xFEC0_0000..0xFEDF_FFFF, mirror 0xF0C0..0xF0DF)
                                    if (tx_we) pci_addr_we <= 1'b1;
                                    beat_done = 1'b1;
                                end else if (step20 && a[23:20] == 4'hE) begin
                                    // MPC106 CONFIG_DATA (0xFEE0_0000..0xFEEF_FFFF, mirror 0xF0E0..0xF0EF)
                                    pci_data_req <= 1'b1;
                                    pci_data_we  <= tx_we;
                                    wt_src       <= WT_PCI;
                                    state        <= ST_BEAT_WT;
                                end else if (!step20 && a[23:16] == 8'hC0 && a[11:3] == 9'h19F) begin
                                    // MPC105 CONFIG_DATA (0xF0C0_0CF8..0xF0C0_0CFF)
                                    pci_data_req <= 1'b1;
                                    pci_data_we  <= tx_we;
                                    wt_src       <= WT_PCI;
                                    state        <= ST_BEAT_WT;
                                end else begin
                                    beat_done = 1'b1;
                                end
                            end
                        endcase
                    end else if (a[31:20] == 12'hF10) begin
                        // Tilegen VRAM (0xF100_0000..0xF10F_FFFF, 1 MiB)
                        tg_vram_bus_req   <= 1'b1;
                        tg_vram_bus_we    <= tx_we;
                        wt_src            <= WT_TGV;
                        state             <= ST_BEAT_WT;
                    end else if (a[31:17] == 15'b1111_0001_0001_000) begin
                        // Tilegen Palette RAM (0xF110_0000..0xF111_FFFF, 128 KiB)
                        tg_pal_bus_req   <= 1'b1;
                        tg_pal_bus_we    <= tx_we;
                        wt_src           <= WT_TGP;
                        state            <= ST_BEAT_WT;
                    end else if (a[31:8] == 24'hF118_00 && !a[7]) begin
                        // Tilegen Registers (0xF118_0000..0xF118_007F)
                        tg_reg_req   <= 1'b1;
                        tg_reg_we    <= tx_we;
                        mm_src       <= MM_TGREG;
                        state        <= ST_MMIO_WT;
                    end else if (!step20 && a[31:8] == 24'hF8FF_F0) begin
                        // MPC105 direct internal register writes (byte-iterated with 1-cyc gap)
                        if (tx_we) begin
                            byte_tgt       <= BT_PCID;
                            byte_idx       <= 2'd0;
                            byte_rdata_buf <= 32'd0;
                            state          <= ST_BYTE_RUN;
                        end else begin
                            beat_done = 1'b1;
                        end
                    end else begin
                        beat_done = 1'b1;
                    end

                    if (beat_done) begin
                        finish_beat(beat_rd);
                    end
                end

                ST_MMIO_WT: begin
                    // Registered address is now stable; sample readback & commit write cleanly
                    logic [31:0] beat_rd;
                    case (mm_src)
                        MM_STAT:  beat_rd = bswap32(r3d_stat_rdata);
                        MM_IO:    beat_rd = {io_reg_rdata, 24'h000000};
                        MM_USART: beat_rd = {usart_reg_rdata, 24'h000000};
                        MM_SYS:   beat_rd = {sys_reg_rdata, 24'h000000};
                        MM_RTC:    beat_rd = rtc_word_rdata;
                        MM_R3DDMA: beat_rd = r3d_dma_reg_rdata;
                        default:   beat_rd = bswap32(tg_reg_rdata);
                    endcase
                    finish_beat(beat_rd);
                end

                ST_BEAT_WT: begin
                    logic        got;
                    logic [31:0] beat_rd;
                    got     = 1'b0;
                    beat_rd = 32'hFFFF_FFFF;

                    case (wt_src)
                        WT_R3D: begin
                            if (r3d_bus_ack) begin
                                r3d_bus_req <= 1'b0;
                                r3d_bus_we  <= 1'b0;
                                beat_rd     = bswap32(r3d_bus_rdata);
                                got         = 1'b1;
                            end
                        end
                        WT_FIFO: begin
                            if (r3d_tex_fifo_ack) begin
                                r3d_tex_fifo_req <= 1'b0;
                                got              = 1'b1;
                            end
                        end
                        WT_TGV: begin
                            if (tg_vram_bus_ack) begin
                                tg_vram_bus_req <= 1'b0;
                                tg_vram_bus_we  <= 1'b0;
                                beat_rd         = bswap32(tg_vram_bus_rdata);
                                got             = 1'b1;
                            end
                        end
                        WT_TGP: begin
                            if (tg_pal_bus_ack) begin
                                tg_pal_bus_req <= 1'b0;
                                tg_pal_bus_we  <= 1'b0;
                                beat_rd        = bswap32(tg_pal_bus_rdata);
                                got            = 1'b1;
                            end
                        end
                        WT_PCI: begin
                            if (pci_data_ack) begin
                                pci_data_req <= 1'b0;
                                pci_data_we  <= 1'b0;
                                beat_rd      = bswap32(pci_data_rdata);
                                got          = 1'b1;
                            end
                        end
                        WT_PORT: begin
                            if (!r3d_tex_port_full) begin
                                r3d_tex_port_we    <= 1'b1;
                                got                = 1'b1;
                            end
                        end
                        WT_SEC: begin
                            if (sec_reg_ack) begin
                                sec_reg_req <= 1'b0;
                                sec_reg_we  <= 1'b0;
                                beat_rd     = sec_reg_rdata;
                                got         = 1'b1;
                            end
                        end
                        default: got = 1'b1;
                    endcase

                    if (got) begin
                        finish_beat(beat_rd);
                    end
                end

                ST_BYTE_RUN: begin
                    logic [31:0] a, nd_buf;
                    logic [7:0]  wbyte;
                    logic        lane_en;
                    a       = cur_wbyte;
                    nd_buf  = byte_rdata_buf;
                    lane_en = cur_be[2'd3 - byte_idx];
                    wbyte   = cur_wdata[31 - {3'd0, byte_idx} * 8 -: 8];

                    if (lane_en) begin
                        if (byte_tgt == BT_SCSI) begin
                            scsi_reg_req   <= 1'b1;
                            scsi_reg_we    <= tx_we;
                            scsi_reg_addr  <= {a[6:2], byte_idx};
                            scsi_reg_wdata <= wbyte;
                            // Wait 1 cycle to sample combinational scsi_reg_rdata with updated addr
                            state          <= ST_BYTE_GAP;
                        end else begin
                            pci_dir_we    <= 1'b1;
                            pci_dir_addr  <= {a[7:2], byte_idx};
                            pci_dir_wdata <= wbyte;
                            // Mandatory 1-cycle gap so m3_mpc105's 2-cycle M20K RMW commits
                            state         <= ST_BYTE_GAP;
                        end
                    end else if (byte_idx == 2'd3) begin
                        finish_beat(nd_buf);
                    end else begin
                        byte_idx <= byte_idx + 2'd1;
                    end
                end

                ST_BYTE_GAP: begin
                    logic [31:0] nd_buf;
                    nd_buf = byte_rdata_buf;
                    if (byte_tgt == BT_SCSI && !tx_we) begin
                        nd_buf[31 - {3'd0, byte_idx} * 8 -: 8] = scsi_reg_rdata;
                    end
                    byte_rdata_buf <= nd_buf;

                    if (byte_idx == 2'd3) begin
                        finish_beat(nd_buf);
                    end else begin
                        byte_idx <= byte_idx + 2'd1;
                        state    <= ST_BYTE_RUN;
                    end
                end

                default: state <= ST_IDLE;
            endcase

            // Service 315-5881 Security RAM reads on sys_mem region 3 (Bank B +0x0102_0000)
            if (sec_mem_busy) begin
                if (sys_mem_ack) begin
                    logic [63:0] sec_beat64;
                    sec_beat64    = sys_mem_line[{~sys_mem_addr[1:0], 6'b0} +: 64];
                    sys_mem_req  <= 1'b0;
                    sec_mem_busy <= 1'b0;
                    sec_mem_ack  <= 1'b1;
                    sec_mem_rdata <= sec_mem_odd ? sec_beat64[31:16] : sec_beat64[63:48];
                end
            end else if (sec_mem_req && !sec_mem_ack && !sys_mem_req &&
                         ((state == ST_IDLE && !arb_valid) || state == ST_BEAT_DIS || state == ST_BEAT_WT)) begin
                sec_mem_busy   <= 1'b1;
                sec_mem_odd    <= sec_mem_addr[0];
                sys_mem_req    <= 1'b1;
                sys_mem_region <= 2'd3;
                sys_mem_addr   <= {9'd0, 1'b1, sec_mem_addr[14:1]};
            end
        end
    end

endmodule
