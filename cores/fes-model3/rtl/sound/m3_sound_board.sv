// SPDX-License-Identifier: GPL-3.0-or-later
// Clean-room Sega Model 3 Step 1.0 Sound Board (Milestone M5).
// Integrates:
//   - Pinned shared cycle-accurate m68000 (from fes-system/fes fes-common/rtl/m68000)
//   - Dual-SCSP (Master + Slave) via m3_scsp_timers + m3_scsp_voice + m3_scsp_dsp
//   - Boot-vector copy FSM (0x600000..0x60000F -> ram1 0x000000..0x00000F)
//   - SCSP DMA engine (RAM <-> SCSP registers)
//   - 4-client internal sound memory arbiter -> single 16-bit external Bank B port
//
// Model 3 68EC000 memory map (24-bit big-endian):
//   0x000000..0x0FFFFF: Master SCSP RAM (ram1, region 0, 1 MiB)
//   0x100000..0x1FFFFF: Master SCSP registers (mirrored)
//   0x200000..0x2FFFFF: Slave SCSP RAM  (ram2, region 1, 1 MiB)
//   0x300000..0x3FFFFF: Slave SCSP registers (mirrored)
//   0x400001          : ctrlReg write (bit 4 selects sample ROM upper/lower 8 MiB bank)
//   0x600000..0x67FFFF: 68K Sound Program ROM (sound_prg, region 2, 512 KiB, mirrored)
//   0x800000..0xFFFFFF: Banked Sample ROM (sound_samples, region 3, 2x 8 MiB)

module m3_sound_board
    import m3_scsp_pkg::*;
#(
    parameter int CLK_HZ        = 100_000_000,
    parameter int M68K_HZ       = 11_289_600,
    parameter int M68K_ADDR_REG = (CLK_HZ >= 70_000_000) ? 1 : 0
) (
    input  logic        clk,
    input  logic        rst,

    // MIDI link from/to mainboard m3_usart_8251
    input  logic        midi_in_valid,
    input  logic [7:0]  midi_in_data,
    output logic        midi_in_ready,
    output logic        midi_out_valid,
    output logic [7:0]  midi_out_data,

    // 16-bit external sound memory port (to m3_bankb_axi or testbench)
    // Regions: 0=ram1 (1 MiB R/W), 1=ram2 (1 MiB R/W),
    //          2=sound_prg (512 KiB R/O), 3=sound_samples (16 MiB R/O)
    output logic        snd_mem_req,
    output logic        snd_mem_we,
    output logic [1:0]  snd_mem_region,
    output logic [23:1] snd_mem_addr,
    output logic [1:0]  snd_mem_be,
    output logic [15:0] snd_mem_wdata,
    input  logic        snd_mem_ack,
    input  logic [15:0] snd_mem_rdata,

    // Stereo 16-bit PCM output (44.1 kHz, held on clk for fes_de25_machine_audio)
    output logic signed [15:0] audio_left,
    output logic signed [15:0] audio_right,
    output logic        audio_valid,

    // Telemetry
    output logic        dbg_boot_valid,
    output logic [31:0] dbg_m68k_pc,
    output logic [15:0] dbg_midi_rx_cnt,
    output logic [7:0]  dbg_irq_cnt,
    output logic [6:0]  dbg_active_slots,
    output logic [15:0] dbg_peak_l,
    output logic [15:0] dbg_peak_r,
    output logic [15:0] dbg_overruns
);

    // -------------------------------------------------------------------------
    // Fractional clock-enable generator: 2 * 11.2896 MHz half-clocks + 44.1 kHz tick
    // -------------------------------------------------------------------------
    localparam int STEP_NUM = (2 * M68K_HZ) / 100; // 225,792
    localparam int STEP_DEN = CLK_HZ / 100;        // 1,000,000 @ 100 MHz
    localparam int ACC_BITS = $clog2(STEP_DEN) + 1;

    logic [ACC_BITS-1:0] phase_acc;
    logic                next_half;
    logic [8:0]          half_cnt;
    logic                clk_en_p, clk_en_n, sample_tick;
    logic [31:0]         sample_cnt;
    logic                sound_boot_valid;

    wire [ACC_BITS-1:0] phase_sum = phase_acc + ACC_BITS'(STEP_NUM);
    wire                phase_due = sound_boot_valid && (phase_sum >= ACC_BITS'(STEP_DEN));

    assign clk_en_p    = sound_boot_valid && phase_due && !next_half;
    assign clk_en_n    = sound_boot_valid && phase_due &&  next_half;
    assign dbg_boot_valid = sound_boot_valid;

    always_ff @(posedge clk) begin
        sample_tick <= 1'b0;
        if (rst || !sound_boot_valid) begin
            phase_acc  <= '0;
            next_half  <= 1'b0;
            half_cnt   <= 9'd0;
            sample_cnt <= 32'd0;
        end else if (phase_due) begin
            phase_acc <= phase_sum - ACC_BITS'(STEP_DEN);
            next_half <= !next_half;
            if (half_cnt == 9'd511) begin
                half_cnt    <= 9'd0;
                sample_tick <= 1'b1;
                sample_cnt  <= sample_cnt + 32'd1;
            end else begin
                half_cnt <= half_cnt + 9'd1;
            end
        end else begin
            phase_acc <= phase_sum;
        end
    end

    // -------------------------------------------------------------------------
    // Pinned shared m68000 (NEVER copied into fes-model3)
    // -------------------------------------------------------------------------
    wire [23:1] m68k_addr;
    wire        m68k_as_n, m68k_uds_n, m68k_lds_n, m68k_rw;
    logic [15:0] m68k_din;
    wire [15:0] m68k_dout;
    wire [2:0]  m68k_fc;
    wire [2:0]  scsp_ipl_n;
    logic       m68k_dtack_n, m68k_vpa_n;
    /* verilator lint_off UNUSEDSIGNAL */
    wire        m68k_data_oe, m68k_vma_n, m68k_e, m68k_bg_n;
    wire        m68k_reset_out, m68k_halt_out, m68k_bus_oe;
    /* verilator lint_on UNUSEDSIGNAL */

    m68000 #(.ADDR_REG(M68K_ADDR_REG), .STEP_RAM(1)) u_m68k (
        .clk        (clk),
        .rst        (rst || !sound_boot_valid),
        .clk_en_p   (clk_en_p),
        .clk_en_n   (clk_en_n),
        .addr       (m68k_addr),
        .as_n       (m68k_as_n),
        .uds_n      (m68k_uds_n),
        .lds_n      (m68k_lds_n),
        .rw         (m68k_rw),
        .data_in    (m68k_din),
        .data_out   (m68k_dout),
        .data_oe    (m68k_data_oe),
        .fc         (m68k_fc),
        .dtack_n    (m68k_dtack_n),
        .berr_n     (1'b1),
        .vpa_n      (m68k_vpa_n),
        .vma_n      (m68k_vma_n),
        .e          (m68k_e),
        .ipl_n      (scsp_ipl_n),
        .br_n       (1'b1),
        .bg_n       (m68k_bg_n),
        .bgack_n    (1'b1),
        .reset_in_n (sound_boot_valid),
        .halt_in_n  (sound_boot_valid),
        .reset_out  (m68k_reset_out),
        .halt_out   (m68k_halt_out),
        .bus_oe     (m68k_bus_oe)
    );

    // -------------------------------------------------------------------------
    // Dual-SCSP Submodules
    // -------------------------------------------------------------------------
    logic [3:0]  mvol [0:1];
    logic        dac18b [0:1];
    logic [1:0]  dsp_rbl [0:1];
    logic [6:0]  dsp_rbp [0:1];
    logic        mon_chip;
    logic [4:0]  mon_slot;
    logic [10:0] mon_data;
    logic [1:0]  dma_start_pulse, dma_done_pulse, dma_dgate, dma_ddir;
    logic [19:1] dma_dmea [0:1];
    logic [11:1] dma_drga [0:1];
    logic [11:1] dma_dtlg [0:1];

    logic        scsp_t_req, scsp_t_we, scsp_t_chip;
    logic [4:0]  scsp_t_idx;
    logic [1:0]  scsp_t_be;
    logic [15:0] scsp_t_wdata, scsp_t_rdata;

    logic        scsp_v_req, scsp_v_we, scsp_v_chip, scsp_v_is_ring;
    logic [9:1]  scsp_v_addr;
    logic [1:0]  scsp_v_be;
    logic [15:0] scsp_v_wdata, scsp_v_rdata;
    logic        scsp_v_ready;

    logic        scsp_d_req, scsp_d_we, scsp_d_chip;
    logic [11:1] scsp_d_addr;
    logic [1:0]  scsp_d_be;
    logic [15:0] scsp_d_wdata, scsp_d_rdata;
    logic        scsp_d_ready;

    logic        dsp_start, dsp_chip, dsp_busy, dsp_done;
    logic [1:0]  dsp_rbl_out;
    logic [6:0]  dsp_rbp_out;
    logic        mixs_we, mixs_chip;
    logic [3:0]  mixs_sel;
    logic signed [19:0] mixs_add;
    logic        ef_chip;
    logic [3:0]  ef_sel;
    logic [15:0] ef_val;

    logic        voice_mem_req, voice_mem_chip, voice_mem_ack;
    logic [19:1] voice_mem_addr;
    logic [15:0] voice_mem_rdata;

    logic        dsp_mem_req, dsp_mem_we, dsp_mem_chip, dsp_mem_ack;
    logic [19:1] dsp_mem_addr;
    logic [15:0] dsp_mem_wdata, dsp_mem_rdata;

    m3_scsp_timers u_timers (
        .clk             (clk),
        .rst             (rst || !sound_boot_valid),
        .sample_tick     (sample_tick),
        .sample_cnt      (sample_cnt),
        .reg_req         (scsp_t_req),
        .reg_we          (scsp_t_we),
        .reg_chip        (scsp_t_chip),
        .reg_idx         (scsp_t_idx),
        .reg_be          (scsp_t_be),
        .reg_wdata       (scsp_t_wdata),
        .reg_rdata       (scsp_t_rdata),
        .midi_in_valid   (midi_in_valid && sound_boot_valid),
        .midi_in_data    (midi_in_data),
        .midi_in_ready   (midi_in_ready),
        .midi_out_valid  (midi_out_valid),
        .midi_out_data   (midi_out_data),
        .mon_chip        (mon_chip),
        .mon_slot        (mon_slot),
        .mon_data        (mon_data),
        .mvol            (mvol),
        .dac18b          (dac18b),
        .dsp_rbl         (dsp_rbl),
        .dsp_rbp         (dsp_rbp),
        .dma_start_pulse (dma_start_pulse),
        .dma_dmea        (dma_dmea),
        .dma_drga        (dma_drga),
        .dma_dtlg        (dma_dtlg),
        .dma_dgate       (dma_dgate),
        .dma_ddir        (dma_ddir),
        .dma_done_pulse  (dma_done_pulse),
        .ipl_n           (scsp_ipl_n),
        .dbg_midi_rx_cnt (dbg_midi_rx_cnt),
        .dbg_irq_cnt     (dbg_irq_cnt)
    );

    m3_scsp_dsp u_dsp (
        .clk       (clk),
        .rst       (rst || !sound_boot_valid),
        .reg_req   (scsp_d_req),
        .reg_we    (scsp_d_we),
        .reg_chip  (scsp_d_chip),
        .reg_addr  (scsp_d_addr),
        .reg_be    (scsp_d_be),
        .reg_wdata (scsp_d_wdata),
        .reg_ready (scsp_d_ready),
        .reg_rdata (scsp_d_rdata),
        .mixs_we   (mixs_we),
        .mixs_chip (mixs_chip),
        .mixs_sel  (mixs_sel),
        .mixs_add  (mixs_add),
        .ef_chip   (ef_chip),
        .ef_sel    (ef_sel),
        .ef_val    (ef_val),
        .dsp_start (dsp_start),
        .dsp_chip  (dsp_chip),
        .rbl_in    (dsp_rbl_out),
        .rbp_in    (dsp_rbp_out),
        .dsp_busy  (dsp_busy),
        .dsp_done  (dsp_done),
        .mem_req   (dsp_mem_req),
        .mem_we    (dsp_mem_we),
        .mem_chip  (dsp_mem_chip),
        .mem_addr  (dsp_mem_addr),
        .mem_wdata (dsp_mem_wdata),
        .mem_ack   (dsp_mem_ack),
        .mem_rdata (dsp_mem_rdata)
    );

    m3_scsp_voice u_voice (
        .clk              (clk),
        .rst              (rst || !sound_boot_valid),
        .sample_tick      (sample_tick),
        .sample_cnt       (sample_cnt),
        .mvol             (mvol),
        .dac18b           (dac18b),
        .dsp_rbl          (dsp_rbl),
        .dsp_rbp          (dsp_rbp),
        .reg_req          (scsp_v_req),
        .reg_we           (scsp_v_we),
        .reg_chip         (scsp_v_chip),
        .reg_is_ring      (scsp_v_is_ring),
        .reg_addr         (scsp_v_addr),
        .reg_be           (scsp_v_be),
        .reg_wdata        (scsp_v_wdata),
        .reg_ready        (scsp_v_ready),
        .reg_rdata        (scsp_v_rdata),
        .mon_chip         (mon_chip),
        .mon_slot         (mon_slot),
        .mon_data         (mon_data),
        .dsp_start        (dsp_start),
        .dsp_chip         (dsp_chip),
        .dsp_rbl_out      (dsp_rbl_out),
        .dsp_rbp_out      (dsp_rbp_out),
        .dsp_busy         (dsp_busy),
        .dsp_done         (dsp_done),
        .mixs_we          (mixs_we),
        .mixs_chip        (mixs_chip),
        .mixs_sel         (mixs_sel),
        .mixs_add         (mixs_add),
        .ef_chip          (ef_chip),
        .ef_sel           (ef_sel),
        .ef_val           (ef_val),
        .mem_req          (voice_mem_req),
        .mem_chip         (voice_mem_chip),
        .mem_addr         (voice_mem_addr),
        .mem_ack          (voice_mem_ack),
        .mem_rdata        (voice_mem_rdata),
        .audio_left       (audio_left),
        .audio_right      (audio_right),
        .audio_valid      (audio_valid),
        .dbg_active_slots (dbg_active_slots),
        .dbg_peak_l       (dbg_peak_l),
        .dbg_peak_r       (dbg_peak_r),
        .dbg_overruns     (dbg_overruns)
    );

    // -------------------------------------------------------------------------
    // Boot-vector copy FSM (reads sound_prg[0..7] -> writes ram1[0..7])
    // Holds m68k parked silently if boot_pc == 0 (no sound ROM loaded).
    // -------------------------------------------------------------------------
    typedef enum logic [2:0] {
        BT_RD     = 3'd0,
        BT_RD_W   = 3'd1,
        BT_WR     = 3'd2,
        BT_WR_W   = 3'd3,
        BT_DONE   = 3'd4,
        BT_PARKED = 3'd5
    } boot_t;

    boot_t       boot_st;
    logic [2:0]  boot_idx;
    logic [15:0] boot_word;
    logic [31:0] boot_pc;
    logic        boot_mem_req, boot_mem_we, boot_mem_ack;
    logic [1:0]  boot_mem_region;
    logic [23:1] boot_mem_addr;
    logic [15:0] boot_mem_wdata;

    // -------------------------------------------------------------------------
    // SCSP DMA FSM (copies between ram1/ram2 and SCSP regs)
    // -------------------------------------------------------------------------
    typedef enum logic [3:0] {
        DM_IDLE     = 4'd0,
        DM_NEXT     = 4'd1,
        DM_MEM_RD   = 4'd2,
        DM_REG_RD   = 4'd3,
        DM_REG_RD_W = 4'd4,
        DM_REG_WR   = 4'd5,
        DM_REG_WR_W = 4'd6,
        DM_MEM_WR   = 4'd7,
        DM_DONE     = 4'd8
    } dma_t;

    dma_t        dma_st;
    logic        dma_chip_l, dma_dgate_l, dma_ddir_l;
    logic [19:1] dma_maddr;
    logic [11:1] dma_raddr;
    logic [10:0] dma_rem;
    logic [15:0] dma_data_l;
    logic [1:0]  dma_pend;
    logic        dma_mem_req, dma_mem_we, dma_mem_ack;
    logic        dma_scsp_req, dma_scsp_we;
    logic [11:1] dma_scsp_addr;
    logic [15:0] dma_scsp_wdata;

    wire dma_skip_reg = ({dma_raddr, 1'b0} >= 12'hEE4) ||
                        (({dma_raddr, 1'b0} >= 12'h412) && ({dma_raddr, 1'b0} <= 12'h416));

    // -------------------------------------------------------------------------
    // 68000 Bus Bridge FSM
    // -------------------------------------------------------------------------
    typedef enum logic [2:0] {
        BUS_IDLE     = 3'd0,
        BUS_MEM_WAIT = 3'd1,
        BUS_REG_WAIT = 3'd2,
        BUS_ACK      = 3'd3
    } bus_t;

    bus_t        bus_st;
    logic [7:0]  ctrl_reg;
    logic        bus_mem_req, bus_mem_we, bus_mem_ack;
    logic [1:0]  bus_mem_region, bus_mem_be;
    logic [23:1] bus_mem_addr;
    logic [15:0] bus_mem_wdata;
    logic        cpu_scsp_req, cpu_scsp_we, cpu_scsp_chip;
    logic [11:1] cpu_scsp_addr;
    logic [1:0]  cpu_scsp_be;
    logic [15:0] cpu_scsp_wdata;
    logic [15:0] bus_rdata_lat;
    logic        bus_is_iack;
    logic        bus_reg_sent;

    wire bus_strobe = !m68k_as_n && (!m68k_uds_n || !m68k_lds_n);
    wire [1:0] m68k_be = {!m68k_uds_n, !m68k_lds_n};

    // Route active SCSP register client (DMA takes priority over 68K)
    wire        scsp_cli_req   = (dma_st == DM_REG_RD || dma_st == DM_REG_RD_W || dma_st == DM_REG_WR || dma_st == DM_REG_WR_W)
                                 ? dma_scsp_req : cpu_scsp_req;
    wire        scsp_cli_we    = (dma_st == DM_REG_RD || dma_st == DM_REG_RD_W || dma_st == DM_REG_WR || dma_st == DM_REG_WR_W)
                                 ? dma_scsp_we : cpu_scsp_we;
    wire        scsp_cli_chip  = (dma_st == DM_REG_RD || dma_st == DM_REG_RD_W || dma_st == DM_REG_WR || dma_st == DM_REG_WR_W)
                                 ? dma_chip_l : cpu_scsp_chip;
    wire [11:1] scsp_cli_addr  = (dma_st == DM_REG_RD || dma_st == DM_REG_RD_W || dma_st == DM_REG_WR || dma_st == DM_REG_WR_W)
                                 ? dma_scsp_addr : cpu_scsp_addr;
    wire [1:0]  scsp_cli_be    = (dma_st == DM_REG_RD || dma_st == DM_REG_RD_W || dma_st == DM_REG_WR || dma_st == DM_REG_WR_W)
                                 ? 2'b11 : cpu_scsp_be;
    wire [15:0] scsp_cli_wdata = (dma_st == DM_REG_RD || dma_st == DM_REG_RD_W || dma_st == DM_REG_WR || dma_st == DM_REG_WR_W)
                                 ? dma_scsp_wdata : cpu_scsp_wdata;

    wire sel_scsp_v = (scsp_cli_addr < 11'h200) || (scsp_cli_addr >= 11'h300 && scsp_cli_addr < 11'h340);
    wire sel_scsp_t = (scsp_cli_addr >= 11'h200 && scsp_cli_addr < 11'h218);
    wire sel_scsp_d = (scsp_cli_addr >= 11'h380 && scsp_cli_addr < 11'h770);

    assign scsp_v_req     = scsp_cli_req && sel_scsp_v;
    assign scsp_v_we      = scsp_cli_we;
    assign scsp_v_chip    = scsp_cli_chip;
    assign scsp_v_is_ring = (scsp_cli_addr >= 11'h300);
    assign scsp_v_addr    = scsp_cli_addr[9:1];
    assign scsp_v_be      = scsp_cli_be;
    assign scsp_v_wdata   = scsp_cli_wdata;

    logic scsp_t_fired;

    assign scsp_t_req     = scsp_cli_req && sel_scsp_t && !scsp_t_fired;
    assign scsp_t_we      = scsp_cli_we;
    assign scsp_t_chip    = scsp_cli_chip;
    assign scsp_t_idx     = scsp_cli_addr[5:1];
    assign scsp_t_be      = scsp_cli_be;
    assign scsp_t_wdata   = scsp_cli_wdata;

    assign scsp_d_req     = scsp_cli_req && sel_scsp_d;
    assign scsp_d_we      = scsp_cli_we;
    assign scsp_d_chip    = scsp_cli_chip;
    assign scsp_d_addr    = scsp_cli_addr;
    assign scsp_d_be      = scsp_cli_be;
    assign scsp_d_wdata   = scsp_cli_wdata;

    wire scsp_cli_ready = sel_scsp_v ? scsp_v_ready :
                          sel_scsp_d ? scsp_d_ready : 1'b1;
    wire [15:0] scsp_cli_rdata = sel_scsp_v ? scsp_v_rdata :
                                 sel_scsp_t ? scsp_t_rdata :
                                 sel_scsp_d ? scsp_d_rdata : 16'h0000;

    // -------------------------------------------------------------------------
    // Internal 5-client Sound Memory Arbiter -> single 16-bit external port
    // Priority: 0=boot, 1=DMA, 2=68K CPU, 3=DSP, 4=Voice
    // -------------------------------------------------------------------------
    logic       arb_busy;
    logic [2:0] arb_owner;

    assign boot_mem_ack  = arb_busy && (arb_owner == 3'd0) && snd_mem_ack;
    assign dma_mem_ack   = arb_busy && (arb_owner == 3'd1) && snd_mem_ack;
    assign bus_mem_ack   = arb_busy && (arb_owner == 3'd2) && snd_mem_ack;
    assign dsp_mem_ack   = arb_busy && (arb_owner == 3'd3) && snd_mem_ack;
    assign voice_mem_ack = arb_busy && (arb_owner == 3'd4) && snd_mem_ack;
    assign voice_mem_rdata = snd_mem_rdata;
    assign dsp_mem_rdata   = snd_mem_rdata;

    always_ff @(posedge clk) begin
        if (rst) begin
            arb_busy       <= 1'b0;
            arb_owner      <= 3'd0;
            snd_mem_req    <= 1'b0;
            snd_mem_we     <= 1'b0;
            snd_mem_region <= 2'd0;
            snd_mem_addr   <= 23'd0;
            snd_mem_be     <= 2'd0;
            snd_mem_wdata  <= 16'd0;
        end else if (arb_busy) begin
            if (snd_mem_ack) begin
                arb_busy    <= 1'b0;
                snd_mem_req <= 1'b0;
                snd_mem_we  <= 1'b0;
            end
        end else if (boot_mem_req) begin
            arb_busy       <= 1'b1;
            arb_owner      <= 3'd0;
            snd_mem_req    <= 1'b1;
            snd_mem_we     <= boot_mem_we;
            snd_mem_region <= boot_mem_region;
            snd_mem_addr   <= boot_mem_addr;
            snd_mem_be     <= 2'b11;
            snd_mem_wdata  <= boot_mem_wdata;
        end else if (voice_mem_req) begin
            arb_busy       <= 1'b1;
            arb_owner      <= 3'd4;
            snd_mem_req    <= 1'b1;
            snd_mem_we     <= 1'b0;
            snd_mem_region <= {1'b0, voice_mem_chip};
            snd_mem_addr   <= {4'd0, voice_mem_addr};
            snd_mem_be     <= 2'b11;
            snd_mem_wdata  <= 16'd0;
        end else if (dsp_mem_req) begin
            arb_busy       <= 1'b1;
            arb_owner      <= 3'd3;
            snd_mem_req    <= 1'b1;
            snd_mem_we     <= dsp_mem_we;
            snd_mem_region <= {1'b0, dsp_mem_chip};
            snd_mem_addr   <= {4'd0, dsp_mem_addr};
            snd_mem_be     <= 2'b11;
            snd_mem_wdata  <= dsp_mem_wdata;
        end else if (dma_mem_req) begin
            arb_busy       <= 1'b1;
            arb_owner      <= 3'd1;
            snd_mem_req    <= 1'b1;
            snd_mem_we     <= dma_mem_we;
            snd_mem_region <= {1'b0, dma_chip_l};
            snd_mem_addr   <= {4'd0, dma_maddr};
            snd_mem_be     <= 2'b11;
            snd_mem_wdata  <= dma_data_l;
        end else if (bus_mem_req) begin
            arb_busy       <= 1'b1;
            arb_owner      <= 3'd2;
            snd_mem_req    <= 1'b1;
            snd_mem_we     <= bus_mem_we;
            snd_mem_region <= bus_mem_region;
            snd_mem_addr   <= bus_mem_addr;
            snd_mem_be     <= bus_mem_be;
            snd_mem_wdata  <= bus_mem_wdata;
        end
    end

    // -------------------------------------------------------------------------
    // Boot FSM, DMA FSM, and 68K Bus Bridge FSM
    // -------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        dma_done_pulse <= 2'b00;

        if (rst) begin
            boot_st          <= BT_RD;
            boot_idx         <= 3'd0;
            boot_word        <= 16'd0;
            boot_pc          <= 32'd0;
            boot_mem_req     <= 1'b0;
            boot_mem_we      <= 1'b0;
            boot_mem_region  <= 2'd2;
            boot_mem_addr    <= 23'd0;
            boot_mem_wdata   <= 16'd0;
            sound_boot_valid <= 1'b0;

            dma_st         <= DM_IDLE;
            dma_chip_l     <= 1'b0;
            dma_dgate_l    <= 1'b0;
            dma_ddir_l     <= 1'b0;
            dma_maddr      <= 19'd0;
            dma_raddr      <= 11'd0;
            dma_rem        <= 11'd0;
            dma_data_l     <= 16'd0;
            dma_pend       <= 2'b00;
            dma_mem_req    <= 1'b0;
            dma_mem_we     <= 1'b0;
            dma_scsp_req   <= 1'b0;
            dma_scsp_we    <= 1'b0;
            dma_scsp_addr  <= 11'd0;
            dma_scsp_wdata <= 16'd0;

            bus_st         <= BUS_IDLE;
            ctrl_reg       <= 8'd0;
            bus_mem_req    <= 1'b0;
            bus_mem_we     <= 1'b0;
            bus_mem_region <= 2'd0;
            bus_mem_be     <= 2'b00;
            bus_mem_addr   <= 23'd0;
            bus_mem_wdata  <= 16'd0;
            cpu_scsp_req   <= 1'b0;
            cpu_scsp_we    <= 1'b0;
            cpu_scsp_chip  <= 1'b0;
            cpu_scsp_addr  <= 11'd0;
            cpu_scsp_be    <= 2'b00;
            cpu_scsp_wdata <= 16'd0;
            bus_rdata_lat  <= 16'd0;
            bus_is_iack    <= 1'b0;
            bus_reg_sent   <= 1'b0;
            scsp_t_fired   <= 1'b0;
            m68k_dtack_n   <= 1'b1;
            m68k_vpa_n     <= 1'b1;
            m68k_din       <= 16'd0;
            dbg_m68k_pc    <= 32'd0;
        end else begin
            // Latch DMA start requests
            dma_pend <= dma_pend | dma_start_pulse;

            // 1. Boot vector table copy (sound_prg[0..7] -> ram1[0..7])
            unique case (boot_st)
                BT_RD: begin
                    boot_mem_req    <= 1'b1;
                    boot_mem_we     <= 1'b0;
                    boot_mem_region <= 2'd2;
                    boot_mem_addr   <= {20'd0, boot_idx};
                    boot_st         <= BT_RD_W;
                end
                BT_RD_W: begin
                    if (boot_mem_ack) begin
                        boot_mem_req <= 1'b0;
                        boot_word    <= snd_mem_rdata;
                        if (boot_idx == 3'd2) boot_pc[31:16] <= snd_mem_rdata;
                        if (boot_idx == 3'd3) boot_pc[15:0]  <= snd_mem_rdata;
                        boot_st      <= BT_WR;
                    end
                end
                BT_WR: begin
                    boot_mem_req    <= 1'b1;
                    boot_mem_we     <= 1'b1;
                    boot_mem_region <= 2'd0;
                    boot_mem_addr   <= {20'd0, boot_idx};
                    boot_mem_wdata  <= boot_word;
                    boot_st         <= BT_WR_W;
                end
                BT_WR_W: begin
                    if (boot_mem_ack) begin
                        boot_mem_req <= 1'b0;
                        if (boot_idx == 3'd7) begin
                            if (boot_pc != 32'd0) begin
                                sound_boot_valid <= 1'b1;
                                boot_st          <= BT_DONE;
                            end else begin
                                boot_st <= BT_PARKED;
                            end
                        end else begin
                            boot_idx <= boot_idx + 3'd1;
                            boot_st  <= BT_RD;
                        end
                    end
                end
                default: ;
            endcase

            // 2. SCSP DMA FSM
            unique case (dma_st)
                DM_IDLE: begin
                    dma_mem_req  <= 1'b0;
                    dma_scsp_req <= 1'b0;
                    if (dma_pend[0]) begin
                        dma_pend[0] <= 1'b0;
                        dma_chip_l  <= 1'b0;
                        dma_dgate_l <= dma_dgate[0];
                        dma_ddir_l  <= dma_ddir[0];
                        dma_maddr   <= dma_dmea[0];
                        dma_raddr   <= dma_drga[0];
                        dma_rem     <= dma_dtlg[0];
                        dma_st      <= DM_NEXT;
                    end else if (dma_pend[1]) begin
                        dma_pend[1] <= 1'b0;
                        dma_chip_l  <= 1'b1;
                        dma_dgate_l <= dma_dgate[1];
                        dma_ddir_l  <= dma_ddir[1];
                        dma_maddr   <= dma_dmea[1];
                        dma_raddr   <= dma_drga[1];
                        dma_rem     <= dma_dtlg[1];
                        dma_st      <= DM_NEXT;
                    end
                end

                DM_NEXT: begin
                    if (dma_rem == 11'd0) begin
                        dma_st <= DM_DONE;
                    end else if (dma_skip_reg) begin
                        dma_maddr <= dma_maddr + 19'd1;
                        dma_raddr <= dma_raddr + 11'd1;
                        dma_rem   <= dma_rem - 11'd1;
                    end else if (dma_ddir_l) begin
                        // registers -> sound memory
                        if (dma_dgate_l) begin
                            dma_data_l  <= 16'd0;
                            dma_mem_req <= 1'b1;
                            dma_mem_we  <= 1'b1;
                            dma_st      <= DM_MEM_WR;
                        end else begin
                            dma_scsp_req  <= 1'b1;
                            dma_scsp_we   <= 1'b0;
                            dma_scsp_addr <= dma_raddr;
                            dma_st        <= DM_REG_RD;
                        end
                    end else begin
                        // sound memory -> registers
                        if (dma_dgate_l) begin
                            dma_data_l     <= 16'd0;
                            dma_scsp_req   <= 1'b1;
                            dma_scsp_we    <= 1'b1;
                            dma_scsp_addr  <= dma_raddr;
                            dma_scsp_wdata <= 16'd0;
                            dma_st         <= DM_REG_WR;
                        end else begin
                            dma_mem_req <= 1'b1;
                            dma_mem_we  <= 1'b0;
                            dma_st      <= DM_MEM_RD;
                        end
                    end
                end

                DM_MEM_RD: begin
                    if (dma_mem_ack) begin
                        dma_mem_req    <= 1'b0;
                        dma_data_l     <= snd_mem_rdata;
                        dma_scsp_req   <= 1'b1;
                        dma_scsp_we    <= 1'b1;
                        dma_scsp_addr  <= dma_raddr;
                        dma_scsp_wdata <= snd_mem_rdata;
                        dma_st         <= DM_REG_WR;
                    end
                end

                DM_REG_RD: begin
                    if (scsp_cli_ready) begin
                        dma_scsp_req <= 1'b0;
                        scsp_t_fired <= 1'b0;
                        dma_data_l   <= scsp_cli_rdata;
                        dma_mem_req  <= 1'b1;
                        dma_mem_we   <= 1'b1;
                        dma_st       <= DM_MEM_WR;
                    end else begin
                        scsp_t_fired <= 1'b1;
                        dma_st       <= DM_REG_RD_W;
                    end
                end

                DM_REG_RD_W: begin
                    if (scsp_cli_ready) begin
                        dma_scsp_req <= 1'b0;
                        scsp_t_fired <= 1'b0;
                        dma_data_l   <= scsp_cli_rdata;
                        dma_mem_req  <= 1'b1;
                        dma_mem_we   <= 1'b1;
                        dma_st       <= DM_MEM_WR;
                    end
                end

                DM_REG_WR: begin
                    if (scsp_cli_ready) begin
                        dma_scsp_req <= 1'b0;
                        scsp_t_fired <= 1'b0;
                        dma_maddr    <= dma_maddr + 19'd1;
                        dma_raddr    <= dma_raddr + 11'd1;
                        dma_rem      <= dma_rem - 11'd1;
                        dma_st       <= DM_NEXT;
                    end else begin
                        scsp_t_fired <= 1'b1;
                        dma_st       <= DM_REG_WR_W;
                    end
                end

                DM_REG_WR_W: begin
                    if (scsp_cli_ready) begin
                        dma_scsp_req <= 1'b0;
                        scsp_t_fired <= 1'b0;
                        dma_maddr    <= dma_maddr + 19'd1;
                        dma_raddr    <= dma_raddr + 11'd1;
                        dma_rem      <= dma_rem - 11'd1;
                        dma_st       <= DM_NEXT;
                    end
                end

                DM_MEM_WR: begin
                    if (dma_mem_ack) begin
                        dma_mem_req <= 1'b0;
                        dma_maddr   <= dma_maddr + 19'd1;
                        dma_raddr   <= dma_raddr + 11'd1;
                        dma_rem     <= dma_rem - 11'd1;
                        dma_st      <= DM_NEXT;
                    end
                end

                DM_DONE: begin
                    dma_done_pulse[dma_chip_l] <= 1'b1;
                    dma_st <= DM_IDLE;
                end

                default: dma_st <= DM_IDLE;
            endcase

            // 3. 68000 Bus Bridge FSM
            unique case (bus_st)
                BUS_IDLE: begin
                    m68k_dtack_n <= 1'b1;
                    m68k_vpa_n   <= 1'b1;
                    bus_mem_req  <= 1'b0;
                    cpu_scsp_req <= 1'b0;
                    bus_reg_sent <= 1'b0;

                    if (sound_boot_valid && bus_strobe) begin
                        // Track instruction fetch PC for telemetry
                        if (m68k_rw && (m68k_fc[1:0] == 2'b10))
                            dbg_m68k_pc <= {8'd0, m68k_addr, 1'b0};

                        if (m68k_fc == 3'b111) begin
                            // Autovectored interrupt acknowledge
                            bus_is_iack <= 1'b1;
                            m68k_vpa_n  <= 1'b0;
                            bus_st      <= BUS_ACK;
                        end else begin
                            bus_is_iack <= 1'b0;
                            unique case (m68k_addr[23:20])
                                4'h0: begin // Master SCSP RAM (1 MiB)
                                    bus_mem_req    <= 1'b1;
                                    bus_mem_we     <= !m68k_rw;
                                    bus_mem_region <= 2'd0;
                                    bus_mem_addr   <= {4'd0, m68k_addr[19:1]};
                                    bus_mem_be     <= m68k_be;
                                    bus_mem_wdata  <= m68k_dout;
                                    bus_st         <= BUS_MEM_WAIT;
                                end
                                4'h1: begin // Master SCSP regs
                                    cpu_scsp_chip  <= 1'b0;
                                    cpu_scsp_we    <= !m68k_rw;
                                    cpu_scsp_addr  <= m68k_addr[11:1];
                                    cpu_scsp_be    <= m68k_be;
                                    cpu_scsp_wdata <= m68k_dout;
                                    bus_st         <= BUS_REG_WAIT;
                                end
                                4'h2: begin // Slave SCSP RAM (1 MiB)
                                    bus_mem_req    <= 1'b1;
                                    bus_mem_we     <= !m68k_rw;
                                    bus_mem_region <= 2'd1;
                                    bus_mem_addr   <= {4'd0, m68k_addr[19:1]};
                                    bus_mem_be     <= m68k_be;
                                    bus_mem_wdata  <= m68k_dout;
                                    bus_st         <= BUS_MEM_WAIT;
                                end
                                4'h3: begin // Slave SCSP regs
                                    cpu_scsp_chip  <= 1'b1;
                                    cpu_scsp_we    <= !m68k_rw;
                                    cpu_scsp_addr  <= m68k_addr[11:1];
                                    cpu_scsp_be    <= m68k_be;
                                    cpu_scsp_wdata <= m68k_dout;
                                    bus_st         <= BUS_REG_WAIT;
                                end
                                4'h4: begin // ctrlReg @ 0x400001
                                    if (!m68k_rw && (m68k_addr[19:1] == 19'd0) && !m68k_lds_n)
                                        ctrl_reg <= m68k_dout[7:0];
                                    bus_rdata_lat <= 16'd0;
                                    m68k_din      <= 16'd0;
                                    m68k_dtack_n  <= 1'b0;
                                    bus_st        <= BUS_ACK;
                                end
                                4'h6: begin // Sound Program ROM (512 KiB)
                                    if (m68k_rw) begin
                                        bus_mem_req    <= 1'b1;
                                        bus_mem_we     <= 1'b0;
                                        bus_mem_region <= 2'd2;
                                        bus_mem_addr   <= {5'd0, m68k_addr[18:1]};
                                        bus_mem_be     <= 2'b11;
                                        bus_st         <= BUS_MEM_WAIT;
                                    end else begin
                                        m68k_din     <= 16'd0;
                                        m68k_dtack_n <= 1'b0;
                                        bus_st       <= BUS_ACK;
                                    end
                                end
                                4'h8, 4'h9, 4'hA, 4'hB,
                                4'hC, 4'hD, 4'hE, 4'hF: begin // Banked Sample ROM (2x 8 MiB)
                                    if (m68k_rw) begin
                                        bus_mem_req    <= 1'b1;
                                        bus_mem_we     <= 1'b0;
                                        bus_mem_region <= 2'd3;
                                        bus_mem_addr   <= {ctrl_reg[4], m68k_addr[22:1]};
                                        bus_mem_be     <= 2'b11;
                                        bus_st         <= BUS_MEM_WAIT;
                                    end else begin
                                        m68k_din     <= 16'd0;
                                        m68k_dtack_n <= 1'b0;
                                        bus_st       <= BUS_ACK;
                                    end
                                end
                                default: begin // unmapped 0x5xxxxx / 0x7xxxxx
                                    m68k_din     <= 16'd0;
                                    m68k_dtack_n <= 1'b0;
                                    bus_st       <= BUS_ACK;
                                end
                            endcase
                        end
                    end
                end

                BUS_MEM_WAIT: begin
                    if (bus_mem_ack) begin
                        bus_mem_req   <= 1'b0;
                        bus_rdata_lat <= snd_mem_rdata;
                        m68k_din      <= snd_mem_rdata;
                        m68k_dtack_n  <= 1'b0;
                        bus_st        <= BUS_ACK;
                    end
                end

                BUS_REG_WAIT: begin
                    // Wait until DMA is not owning the SCSP register port
                    if (dma_st == DM_IDLE || dma_st == DM_MEM_RD || dma_st == DM_MEM_WR) begin
                        if (!bus_reg_sent) begin
                            cpu_scsp_req <= 1'b1;
                            bus_reg_sent <= 1'b1;
                            scsp_t_fired <= 1'b0;
                        end else begin
                            if (scsp_cli_ready) begin
                                cpu_scsp_req  <= 1'b0;
                                scsp_t_fired  <= 1'b0;
                                bus_rdata_lat <= scsp_cli_rdata;
                                m68k_din      <= scsp_cli_rdata;
                                m68k_dtack_n  <= 1'b0;
                                bus_st        <= BUS_ACK;
                            end else begin
                                scsp_t_fired <= 1'b1;
                            end
                        end
                    end
                end

                BUS_ACK: begin
                    if (m68k_as_n) begin
                        m68k_dtack_n <= 1'b1;
                        m68k_vpa_n   <= 1'b1;
                        bus_st       <= BUS_IDLE;
                    end
                end

                default: bus_st <= BUS_IDLE;
            endcase
        end
    end

endmodule
