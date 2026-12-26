// SPDX-License-Identifier: GPL-3.0-or-later
// Clean-room Time-Multiplexed 64-Slot Dual-SCSP Voice & Mixer Engine.
//   Slots  0..31 = Master SCSP (chip 0)
//   Slots 32..63 = Slave SCSP  (chip 1)
// Stores slot registers, voice state, FM ring buffer, and attenuation LUT in M20Ks.
// Supports 8/16-bit PCM, SBCTL XOR, SSCTL noise/zero, all 4 loop modes, AEG + KRS +
// LPSLNK + EGHOLD, pitch/amp LFO + 17-bit LFSR, 5-slot-delayed FM stack, stereo pan,
// DSP MIXS send & EFREG wet mix, DAC18B/MVOL, and Master+Slave stereo downmix.

module m3_scsp_voice
    import m3_scsp_pkg::*;
(
    input  logic        clk,
    input  logic        rst,

    // Sample trigger (44.1 kHz pulse)
    input  logic        sample_tick,
    input  logic [31:0] sample_cnt,

    // Common control parameters from m3_scsp_timers
    input  logic [3:0]  mvol [0:1],
    input  logic        dac18b [0:1],
    input  logic [1:0]  dsp_rbl [0:1],
    input  logic [6:0]  dsp_rbp [0:1],

    // CPU register access port (0x000..0x3FF slots, 0x600..0x67F sound stack)
    input  logic        reg_req,
    input  logic        reg_we,
    input  logic        reg_chip,
    input  logic        reg_is_ring,   // 0=slot regs 0x000..0x3FF, 1=ringbuf 0x600..0x67F
    input  logic [9:1]  reg_addr,      // slot: {slot[4:0], word[3:0]}, ring: {3'b0, idx[5:0]}
    input  logic [1:0]  reg_be,
    input  logic [15:0] reg_wdata,
    output logic        reg_ready,
    output logic [15:0] reg_rdata,

    // Slot monitor read port (0x408 MSLC)
    input  logic        mon_chip,
    input  logic [4:0]  mon_slot,
    output logic [10:0] mon_data,

    // DSP interface (m3_scsp_dsp)
    output logic        dsp_start,
    output logic        dsp_chip,
    output logic [1:0]  dsp_rbl_out,
    output logic [6:0]  dsp_rbp_out,
    input  logic        dsp_busy,
    input  logic        dsp_done,
    output logic        mixs_we,
    output logic        mixs_chip,
    output logic [3:0]  mixs_sel,
    output logic signed [19:0] mixs_add,
    output logic        ef_chip,
    output logic [3:0]  ef_sel,
    input  logic [15:0] ef_val,

    // Sound memory read port (16-bit word, chip 0=ram1, 1=ram2)
    output logic        mem_req,
    output logic        mem_chip,
    output logic [19:1] mem_addr,
    input  logic        mem_ack,
    input  logic [15:0] mem_rdata,

    // Stereo 16-bit PCM output (held across sample period)
    output logic signed [15:0] audio_left,
    output logic signed [15:0] audio_right,
    output logic        audio_valid,

    // Telemetry
    output logic [6:0]  dbg_active_slots,
    output logic [15:0] dbg_peak_l,
    output logic [15:0] dbg_peak_r
);

    `include "m3_scsp_att_lut.svh"

    // -------------------------------------------------------------------------
    // M20K / MLAB RAMs
    // -------------------------------------------------------------------------
    // Slot registers: 64 slots x 16 words x 16 bits = 1024 words (1 M20K)
    (* ramstyle = "M20K, no_rw_check" *) logic [15:0] slot_regs [0:1023];
    // Per-slot runtime state (64 entries)
    (* ramstyle = "MLAB, no_rw_check" *) logic [31:0] st_cur_addr [0:63];
    (* ramstyle = "MLAB, no_rw_check" *) logic [31:0] st_nxt_addr [0:63];
    // {active[39], back[38], eg_state[37:36], eg_att[35:26], lfo_cnt[25:18], lfo_tcnt[17:2], pad[1:0]}
    (* ramstyle = "MLAB, no_rw_check" *) logic [39:0] st_misc     [0:63];
    // Slot monitor shadow for instant 0x408 readback
    (* ramstyle = "MLAB, no_rw_check" *) logic [10:0] mon_ram     [0:63];
    // Sound stack ring buffer: 2 chips x 64 words
    (* ramstyle = "MLAB, no_rw_check" *) logic [15:0] ringbuf     [0:127];

    // 1024x13-bit Q12 attenuation ROM (0 -> 4096, 1023 -> 0)
    (* romstyle = "M20K" *) logic [12:0] att_rom [0:1023];
    initial begin
        for (int i = 0; i < 1024; i++)
            att_rom[i] = scsp_att_rom_init(10'(i));
    end
    logic [9:0]  att_raddr;
    logic [12:0] att_rq;
    always_ff @(posedge clk) att_rq <= att_rom[att_raddr];

    // Per-chip FM delay pipeline (5 slots) & noise LFSR
    logic signed [15:0] delaybuf   [0:1][0:SCSP_FM_DELAY-1];
    logic               delayvalid [0:1][0:SCSP_FM_DELAY-1];
    logic [2:0]         delayptr   [0:1];
    logic [5:0]         bufptr     [0:1];
    logic [16:0]        lfsr       [0:1];

    // Monitor shadow readback
    assign mon_data = mon_ram[{mon_chip, mon_slot}];

    // -------------------------------------------------------------------------
    // FSM states
    // -------------------------------------------------------------------------
    typedef enum logic [4:0] {
        ST_IDLE       = 5'd0,
        ST_INIT       = 5'd1,
        ST_CPU_RD     = 5'd2,
        ST_CPU_WR     = 5'd3,
        ST_KEX_RD     = 5'd4,
        ST_KEX_EVAL   = 5'd5,
        ST_SL_LD      = 5'd6,
        ST_SL_EG_LFO  = 5'd8,
        ST_SL_FM_RD   = 5'd9,
        ST_SL_MEM1    = 5'd10,
        ST_SL_MEM2    = 5'd11,
        ST_SL_INTERP  = 5'd12,
        ST_SL_ATT_EG  = 5'd13,
        ST_SL_STACK   = 5'd14,
        ST_SL_MIXS    = 5'd15,
        ST_SL_DIR_L   = 5'd16,
        ST_SL_DIR_R   = 5'd17,
        ST_SL_STORE   = 5'd18,
        ST_DSP0_WAIT  = 5'd19,
        ST_DSP1_WAIT  = 5'd20,
        ST_EF_RD      = 5'd21,
        ST_EF_L       = 5'd22,
        ST_EF_R       = 5'd23,
        ST_MVOL_0     = 5'd24,
        ST_MVOL_1     = 5'd25,
        ST_OUTPUT     = 5'd26
    } state_t;

    state_t state;
    logic        sample_pend;
    logic [31:0] cur_sc;
    logic [31:0] cur_scxc;
    logic [5:0]  init_idx;

    // CPU request latch
    logic        cpu_chip_l, cpu_is_ring_l, cpu_we_l;
    logic [9:1]  cpu_addr_l;
    logic [1:0]  cpu_be_l;
    logic [15:0] cpu_wdata_l;
    logic [15:0] cpu_rdata_q;
    logic        cpu_ready_q;
    assign reg_ready = cpu_ready_q;
    assign reg_rdata = cpu_rdata_q;

    // KEYONEX scan state
    logic       kex_chip;
    logic [4:0] kex_slot;
    logic [2:0] kex_word;
    logic [15:0] kex_r0, kex_r4, kex_r5, kex_r8;

    // Active slot working registers
    logic [5:0]  cur_slot;
    logic        cur_chip;
    logic [3:0]  ld_idx;
    logic [15:0] sr [0:11];
    logic [31:0] cur_addr_r, nxt_addr_r;
    logic        active_r, back_r;
    logic [1:0]  eg_state_r;
    logic [9:0]  eg_att_r;
    logic [7:0]  lfo_cnt_r;
    logic [15:0] lfo_tcnt_r;
    logic signed [15:0] plfo_r;
    logic [9:0]  alfo_r;
    logic [15:0] noise_r;
    logic signed [10:0] fm_shift_r;
    logic [19:0] mem_baddr1, mem_baddr2;
    logic signed [15:0] pcm_p1, pcm_p2;
    logic signed [15:0] smp_raw_r;
    logic signed [15:0] smp_eg_r;
    logic signed [15:0] stack_val_r;
    logic [1:0]  att_wait;

    // EFREG loop & mix accumulators
    logic        ef_loop_chip;
    logic [3:0]  ef_loop_idx;
    logic [15:0] ef_sr11;
    logic signed [15:0] ef_val_lat;
    logic signed [31:0] out_l [0:1];
    logic signed [31:0] out_r [0:1];
    logic signed [15:0] final_l [0:1];
    logic signed [15:0] final_r [0:1];
    logic [6:0]  active_cnt;

    // Slot register field decoders (from latched sr[0..11])
    wire        s_keyonb = sr[0][11];
    wire [1:0]  s_sbctl  = sr[0][10:9];
    wire [1:0]  s_ssctl  = sr[0][8:7];
    wire [1:0]  s_lpctl  = sr[0][6:5];
    wire        s_pcm8b  = sr[0][4];
    wire [19:0] s_sa     = {sr[0][3:0], sr[1]};
    wire [15:0] s_lsa    = sr[2];
    wire [15:0] s_lea    = sr[3];
    wire [4:0]  s_d2r    = sr[4][15:11];
    wire [4:0]  s_d1r    = sr[4][10:6];
    wire        s_eghold = sr[4][5];
    wire [4:0]  s_ar     = sr[4][4:0];
    wire        s_lpslnk = sr[5][14];
    wire [3:0]  s_krs    = sr[5][13:10];
    wire [4:0]  s_dl     = sr[5][9:5];
    wire [4:0]  s_rr     = sr[5][4:0];
    wire        s_stwinh = sr[6][9];
    wire        s_sdir   = sr[6][8];
    wire [7:0]  s_tl     = sr[6][7:0];
    wire [3:0]  s_mdl    = sr[7][15:12];
    wire [5:0]  s_mdxsl  = sr[7][11:6];
    wire [5:0]  s_mdysl  = sr[7][5:0];
    wire [3:0]  s_oct    = sr[8][14:11];
    wire [9:0]  s_fns    = sr[8][9:0];
    wire        s_lfore  = sr[9][15];
    wire [4:0]  s_lfof   = sr[9][14:10];
    wire [1:0]  s_plfows = sr[9][9:8];
    wire [2:0]  s_plfos  = sr[9][7:5];
    wire [1:0]  s_alfows = sr[9][4:3];
    wire [2:0]  s_alfos  = sr[9][2:0];
    wire [3:0]  s_isel   = sr[10][6:3];
    wire [2:0]  s_imxl   = sr[10][2:0];
    wire [2:0]  s_disdl  = sr[11][15:13];
    wire [4:0]  s_dipan  = sr[11][12:8];
    wire [2:0]  s_efsdl  = ef_sr11[7:5];
    wire [4:0]  s_efpan  = ef_sr11[4:0];

    wire [15:0] sb_xor   = {s_sbctl[1], {15{s_sbctl[0]}}};
    wire [9:0]  eg_lvl_c = (eg_state_r == EG_ATTACK && s_eghold) ? 10'd0 : eg_att_r;
    wire [7:0]  tl_eff_c = s_sdir ? 8'd0 : s_tl;

    // Synchronous read port for slot_regs
    logic [9:0]  slot_raddr;
    logic [15:0] slot_rq;
    always_comb begin
        slot_raddr = {cur_slot, (ld_idx < 4'd12) ? ld_idx : 4'd11};
        if (state == ST_IDLE && reg_req && !reg_is_ring)
            slot_raddr = {reg_chip, reg_addr};
        else if (state == ST_KEX_RD) begin
            case (kex_word)
                3'd0:    slot_raddr = {kex_chip, kex_slot, 4'd0};
                3'd1:    slot_raddr = {kex_chip, kex_slot, 4'd4};
                3'd2:    slot_raddr = {kex_chip, kex_slot, 4'd5};
                default: slot_raddr = {kex_chip, kex_slot, 4'd8};
            endcase
        end else if (state == ST_EF_RD) begin
            slot_raddr = {ef_loop_chip, 1'b0, ef_loop_idx, 4'd11};
        end
    end
    always_ff @(posedge clk) slot_rq <= slot_regs[slot_raddr];

    // Helper: compute Key Rate Scaling (0..15)
    function automatic logic [4:0] calc_ks(input logic [3:0] krs, input logic [3:0] oct);
        int signed s;
        if (krs == 4'hF) begin
            calc_ks = 5'd0;
        end else begin
            s = int'(krs) + (int'(4'(oct ^ 4'd8)) - 8);
            if (s < 0)       calc_ks = 5'd0;
            else if (s > 15) calc_ks = 5'd15;
            else             calc_ks = 5'(s);
        end
    endfunction

    // Helper: compute pan attenuation (0..1023)
    function automatic logic [9:0] pan_att(input logic [4:0] pan, input logic is_left);
        logic [3:0] mag;
        logic       atten_side;
        mag        = pan[3:0];
        atten_side = is_left ? !pan[4] : pan[4];
        if (!atten_side)       pan_att = 10'd0;
        else if (mag == 4'hF)  pan_att = 10'h3FF;
        else                   pan_att = {1'b0, mag, 5'd0}; // 3 dB/step = 32 steps
    endfunction

    // Helper: SDL attenuation (0..7 -> mute, 36, 30, 24, 18, 12, 6, 0 dB)
    function automatic logic [9:0] sdl_att(input logic [2:0] sdl);
        if (sdl == 3'd0) sdl_att = 10'h3FF;
        else             sdl_att = {1'b0, (3'd7 - sdl), 6'd0}; // 6 dB/step = 64 steps
    endfunction

    // Helper: decode 8/16-bit PCM word & apply SBCTL XOR
    function automatic logic signed [15:0] decode_pcm(
        input logic [15:0] rdata,
        input logic        is8b,
        input logic        odd_byte,
        input logic [15:0] xval
    );
        logic [15:0] raw;
        if (is8b) raw = {odd_byte ? rdata[7:0] : rdata[15:8], 8'h00};
        else      raw = rdata;
        decode_pcm = $signed(raw ^ xval);
    endfunction

    // Helper: apply LPCTL loop update to a 32-bit 18.14 address
    task automatic apply_loop(
        input  logic [1:0]  lpctl,
        input  logic [15:0] lsa,
        input  logic [15:0] lea,
        inout  logic [31:0] a,
        inout  logic        bk,
        inout  logic        act
    );
        logic [17:0] ap;
        logic [31:0] lsa32, lea32;
        ap    = a[31:14];
        lsa32 = {2'b00, lsa, 14'd0};
        lea32 = {2'b00, lea, 14'd0};
        unique case (lpctl)
            2'd0: begin
                if ((ap >= {2'b00, lsa}) && (ap >= {2'b00, lea}))
                    act = 1'b0;
            end
            2'd1: begin
                if (ap >= {2'b00, lea})
                    a = lsa32 + (a - lea32);
            end
            2'd2: begin
                if ((ap >= {2'b00, lsa}) && !bk) begin
                    a  = lea32 - (a - lsa32);
                    bk = 1'b1;
                end else if (((ap < {2'b00, lsa}) || a[31]) && bk) begin
                    a  = lea32 - (lsa32 - a);
                end
            end
            default: begin
                if (ap >= {2'b00, lea}) begin
                    a  = lea32 - (a - lea32);
                    bk = 1'b1;
                end else if (((ap < {2'b00, lsa}) || a[31]) && bk) begin
                    a  = lsa32 + (lsa32 - a);
                    bk = 1'b0;
                end
            end
        endcase
    endtask

    // Combinational attenuation LUT address mux
    always_comb begin
        att_raddr = 10'd0;
        unique case (state)
            ST_SL_ATT_EG: att_raddr = scsp_add_att(eg_lvl_c, alfo_r);
            ST_SL_STACK:  att_raddr = {tl_eff_c, 2'b00};
            ST_SL_MIXS:   att_raddr = scsp_add_att({tl_eff_c, 2'b00}, sdl_att(s_imxl));
            ST_SL_DIR_L:  att_raddr = scsp_add_att(scsp_add_att({tl_eff_c, 2'b00}, sdl_att(s_disdl)), pan_att(s_dipan, 1'b1));
            ST_SL_DIR_R:  att_raddr = scsp_add_att(scsp_add_att({tl_eff_c, 2'b00}, sdl_att(s_disdl)), pan_att(s_dipan, 1'b0));
            ST_EF_L:      att_raddr = scsp_add_att(sdl_att(s_efsdl), pan_att(s_efpan, 1'b1));
            ST_EF_R:      att_raddr = scsp_add_att(sdl_att(s_efsdl), pan_att(s_efpan, 1'b0));
            ST_MVOL_0:    att_raddr = (mvol[0] == 4'd0) ? 10'h3FF : {1'b0, (4'd15 - mvol[0]), 5'd0};
            ST_MVOL_1:    att_raddr = (mvol[1] == 4'd0) ? 10'h3FF : {1'b0, (4'd15 - mvol[1]), 5'd0};
            default:      att_raddr = 10'd0;
        endcase
    end

    assign ef_chip     = ef_loop_chip;
    assign ef_sel      = ef_loop_idx;
    assign dsp_rbl_out = dsp_rbl[dsp_chip];
    assign dsp_rbp_out = dsp_rbp[dsp_chip];

    // Hoisted temporaries for Verilator warning cleanliness
    logic [31:0] step_c;
    logic [10:0] fns_plfo_c;
    logic signed [16:0] fm_sum_c;
    logic signed [31:0] fm_shf_c;
    logic signed [31:0] interp_num_c;
    logic signed [31:0] att_mul_c;

    always_comb begin
        fns_plfo_c = 11'({1'b0, 1'b1, s_fns}) + plfo_r[10:0];
        step_c     = ({21'd0, fns_plfo_c} << (s_oct ^ 4'd8)) >> 4;
        fm_sum_c   = $signed({ringbuf[{cur_chip, 6'(bufptr[cur_chip] + s_mdxsl)}][15],
                              ringbuf[{cur_chip, 6'(bufptr[cur_chip] + s_mdxsl)}]}) +
                     $signed({ringbuf[{cur_chip, 6'(bufptr[cur_chip] + s_mdysl)}][15],
                              ringbuf[{cur_chip, 6'(bufptr[cur_chip] + s_mdysl)}]});
        fm_shf_c   = $signed({{16{fm_sum_c[16]}}, fm_sum_c[16:1]}) <<< 10;
        interp_num_c = 32'($signed(pcm_p1) * $signed({1'b0, 15'd16384 - {1'b0, cur_addr_r[13:0]}})
                         + $signed(pcm_p2) * $signed({2'b00, cur_addr_r[13:0]}));
        att_mul_c  = 32'sd0;
        if (state == ST_SL_ATT_EG)     att_mul_c = $signed(smp_raw_r) * $signed({1'b0, att_rq});
        else if (state == ST_SL_STACK) att_mul_c = $signed(smp_eg_r)  * $signed({1'b0, att_rq});
        else if (state == ST_SL_MIXS)  att_mul_c = $signed(smp_eg_r)  * $signed({1'b0, att_rq});
        else if (state == ST_SL_DIR_L || state == ST_SL_DIR_R)
                                       att_mul_c = $signed(smp_eg_r)  * $signed({1'b0, att_rq});
        else if (state == ST_EF_L || state == ST_EF_R)
                                       att_mul_c = $signed(ef_val_lat) * $signed({1'b0, att_rq});
    end

    // Main sequential FSM
    always_ff @(posedge clk) begin
        dsp_start   <= 1'b0;
        mixs_we     <= 1'b0;
        audio_valid <= 1'b0;
        cpu_ready_q <= 1'b0;

        if (rst) begin
            state            <= ST_INIT;
            init_idx         <= 6'd0;
            sample_pend      <= 1'b0;
            cur_sc           <= 32'd0;
            cur_scxc         <= 32'd0;
            cur_slot         <= 6'd0;
            cur_chip         <= 1'b0;
            ld_idx           <= 4'd0;
            active_r         <= 1'b0;
            back_r           <= 1'b0;
            eg_state_r       <= EG_RELEASE;
            eg_att_r         <= 10'h3FF;
            lfo_cnt_r        <= 8'd0;
            lfo_tcnt_r       <= 16'd1;
            cur_addr_r       <= 32'd0;
            nxt_addr_r       <= 32'd0;
            plfo_r           <= 16'sd0;
            alfo_r           <= 10'd0;
            noise_r          <= 16'd0;
            fm_shift_r       <= 11'sd0;
            mem_baddr1       <= 20'd0;
            mem_baddr2       <= 20'd0;
            pcm_p1           <= 16'sd0;
            pcm_p2           <= 16'sd0;
            smp_raw_r        <= 16'sd0;
            smp_eg_r         <= 16'sd0;
            stack_val_r      <= 16'sd0;
            att_wait         <= 2'd0;
            mem_req          <= 1'b0;
            mem_chip         <= 1'b0;
            mem_addr         <= 19'd0;
            dsp_chip         <= 1'b0;
            mixs_chip        <= 1'b0;
            mixs_sel         <= 4'd0;
            mixs_add         <= 20'sd0;
            ef_loop_chip     <= 1'b0;
            ef_loop_idx      <= 4'd0;
            ef_sr11          <= 16'd0;
            ef_val_lat       <= 16'sd0;
            audio_left       <= 16'sd0;
            audio_right      <= 16'sd0;
            dbg_active_slots <= 7'd0;
            dbg_peak_l       <= 16'd0;
            dbg_peak_r       <= 16'd0;
            active_cnt       <= 7'd0;
            cpu_chip_l       <= 1'b0;
            cpu_is_ring_l    <= 1'b0;
            cpu_we_l         <= 1'b0;
            cpu_addr_l       <= 9'd0;
            cpu_be_l         <= 2'b00;
            cpu_wdata_l      <= 16'd0;
            cpu_rdata_q      <= 16'd0;
            kex_chip         <= 1'b0;
            kex_slot         <= 5'd0;
            kex_word         <= 3'd0;
            kex_r0           <= 16'd0;
            kex_r4           <= 16'd0;
            kex_r5           <= 16'd0;
            kex_r8           <= 16'd0;
            for (int c = 0; c < 2; c++) begin
                out_l[c]    <= 32'sd0;
                out_r[c]    <= 32'sd0;
                final_l[c]  <= 16'sd0;
                final_r[c]  <= 16'sd0;
                delayptr[c] <= 3'd0;
                bufptr[c]   <= 6'd0;
                lfsr[c]     <= 17'd1;
                for (int d = 0; d < SCSP_FM_DELAY; d++) begin
                    delaybuf[c][d]   <= 16'sd0;
                    delayvalid[c][d] <= 1'b0;
                end
            end
            for (int w = 0; w < 12; w++) sr[w] <= 16'd0;
        end else begin
            // Latch incoming 44.1 kHz sample ticks
            if (sample_tick) begin
                sample_pend <= 1'b1;
                cur_sc      <= sample_cnt;
                cur_scxc    <= (sample_cnt ^ (sample_cnt - 32'd1)) & (sample_cnt ^ 32'd1);
            end

            unique case (state)
                ST_INIT: begin
                    // Initialize all 64 slots to RELEASE, att=0x3FF, lfo_tcnt=1
                    st_cur_addr[init_idx] <= 32'd0;
                    st_nxt_addr[init_idx] <= 32'd0;
                    st_misc[init_idx]     <= {1'b0, 1'b0, EG_RELEASE, 10'h3FF, 8'd0, 16'd1, 2'd0};
                    mon_ram[init_idx]     <= {4'd0, EG_RELEASE, 5'h1F};
                    ringbuf[{init_idx[5], init_idx[4:0], 1'b0}] <= 16'd0;
                    ringbuf[{init_idx[5], init_idx[4:0], 1'b1}] <= 16'd0;
                    if (init_idx == 6'd63) state <= ST_IDLE;
                    else                   init_idx <= init_idx + 6'd1;
                end

                ST_IDLE: begin
                    mem_req <= 1'b0;
                    if (reg_req && !cpu_ready_q) begin
                        cpu_chip_l    <= reg_chip;
                        cpu_is_ring_l <= reg_is_ring;
                        cpu_we_l      <= reg_we;
                        cpu_addr_l    <= reg_addr;
                        cpu_be_l      <= reg_be;
                        cpu_wdata_l   <= reg_wdata;
                        state         <= reg_we ? ST_CPU_WR : ST_CPU_RD;
                    end else if (sample_pend) begin
                        sample_pend <= 1'b0;
                        out_l[0]    <= 32'sd0;
                        out_r[0]    <= 32'sd0;
                        out_l[1]    <= 32'sd0;
                        out_r[1]    <= 32'sd0;
                        active_cnt  <= 7'd0;
                        cur_slot    <= 6'd0;
                        cur_chip    <= 1'b0;
                        ld_idx      <= 4'd0;
                        state       <= ST_SL_LD;
                    end
                end

                ST_CPU_RD: begin
                    if (cpu_is_ring_l)
                        cpu_rdata_q <= ringbuf[{cpu_chip_l, cpu_addr_l[6:1]}];
                    else
                        cpu_rdata_q <= slot_rq;
                    cpu_ready_q <= 1'b1;
                    state       <= ST_IDLE;
                end

                ST_CPU_WR: begin
                    if (cpu_is_ring_l) begin
                        logic [15:0] old_r;
                        old_r = ringbuf[{cpu_chip_l, cpu_addr_l[6:1]}];
                        ringbuf[{cpu_chip_l, cpu_addr_l[6:1]}] <= {
                            cpu_be_l[1] ? cpu_wdata_l[15:8] : old_r[15:8],
                            cpu_be_l[0] ? cpu_wdata_l[7:0]  : old_r[7:0]
                        };
                        cpu_ready_q <= 1'b1;
                        state       <= ST_IDLE;
                    end else begin
                        logic [15:0] merged;
                        merged = {
                            cpu_be_l[1] ? cpu_wdata_l[15:8] : slot_rq[15:8],
                            cpu_be_l[0] ? cpu_wdata_l[7:0]  : slot_rq[7:0]
                        };
                        // KEYONEX clears itself and triggers a 32-slot key-on/off scan
                        if ((cpu_addr_l[4:1] == 4'd0) && cpu_be_l[1] && cpu_wdata_l[12]) begin
                            slot_regs[{cpu_chip_l, cpu_addr_l}] <= merged & 16'hEFFF;
                            kex_chip <= cpu_chip_l;
                            kex_slot <= 5'd0;
                            kex_word <= 3'd0;
                            state    <= ST_KEX_RD;
                        end else begin
                            slot_regs[{cpu_chip_l, cpu_addr_l}] <= merged;
                            cpu_ready_q <= 1'b1;
                            state       <= ST_IDLE;
                        end
                    end
                end

                ST_KEX_RD: begin
                    if (kex_word == 3'd0) begin
                        kex_word <= 3'd1;
                    end else if (kex_word == 3'd1) begin
                        kex_r0   <= slot_rq;
                        kex_word <= 3'd2;
                    end else if (kex_word == 3'd2) begin
                        kex_r4   <= slot_rq;
                        kex_word <= 3'd3;
                    end else if (kex_word == 3'd3) begin
                        kex_r5   <= slot_rq;
                        kex_word <= 3'd4;
                    end else begin
                        kex_r8 <= slot_rq;
                        state  <= ST_KEX_EVAL;
                    end
                end

                ST_KEX_EVAL: begin
                    logic [39:0] misc;
                    logic [1:0]  es;
                    logic [4:0]  ks;
                    misc = st_misc[{kex_chip, kex_slot}];
                    es   = misc[37:36];
                    ks   = calc_ks(kex_r5[13:10], kex_r8[14:11]);
                    if (kex_r0[11]) begin
                        if (es == EG_RELEASE) begin
                            logic [9:0] start_att;
                            start_att = (({1'b0, kex_r4[4:0]} + {1'b0, ks}) >= 6'd32) ? 10'd0 : 10'h280;
                            st_cur_addr[{kex_chip, kex_slot}] <= 32'd0;
                            st_nxt_addr[{kex_chip, kex_slot}] <= 32'h0000_4000;
                            st_misc[{kex_chip, kex_slot}]     <= {1'b1, 1'b0, EG_ATTACK, start_att, misc[25:0]};
                        end
                    end else begin
                        // Key off: transition to RELEASE
                        st_misc[{kex_chip, kex_slot}] <= {misc[39:38], EG_RELEASE, misc[35:0]};
                    end
                    if (kex_slot == 5'd31) begin
                        cpu_ready_q <= 1'b1;
                        state       <= ST_IDLE;
                    end else begin
                        kex_slot <= kex_slot + 5'd1;
                        kex_word <= 3'd0;
                        state    <= ST_KEX_RD;
                    end
                end

                ST_SL_LD: begin
                    // Pipelined 1-cycle/word read: cycle k issues addr k and captures word k-1
                    if (ld_idx != 4'd0)
                        sr[ld_idx - 4'd1] <= slot_rq;
                    if (ld_idx == 4'd12) begin
                        logic [39:0] misc;
                        misc       = st_misc[cur_slot];
                        cur_addr_r <= st_cur_addr[cur_slot];
                        nxt_addr_r <= st_nxt_addr[cur_slot];
                        active_r   <= misc[39];
                        back_r     <= misc[38];
                        eg_state_r <= misc[37:36];
                        eg_att_r   <= misc[35:26];
                        lfo_cnt_r  <= misc[25:18];
                        lfo_tcnt_r <= misc[17:2];
                        state      <= ST_SL_EG_LFO;
                    end else begin
                        ld_idx <= ld_idx + 4'd1;
                    end
                end

                ST_SL_EG_LFO: begin
                    logic        act_n;
                    logic [1:0]  egs_n;
                    logic [9:0]  ega_n;
                    logic [4:0]  rate_ns, ks, rate;
                    logic [5:0]  rate_sum;
                    logic [4:0]  rate_min18, rate_wbt, ermaxo;
                    logic        shf_adj, eg_clk;
                    logic [2:0]  srac;
                    logic signed [11:0] inc_b, inc_s;
                    logic signed [12:0] new_lvl;
                    logic [7:0]  lcnt_n;
                    logic [15:0] ltcnt_n;
                    logic [16:0] lfsr_n;

                    // Active cutoff at 0x3C0
                    act_n = (eg_att_r >= 10'h3C0) ? 1'b0 : active_r;

                    // EG_Run
                    unique case (eg_state_r)
                        EG_ATTACK:  rate_ns = s_ar;
                        EG_DECAY1:  rate_ns = s_d1r;
                        EG_DECAY2:  rate_ns = s_d2r;
                        default:    rate_ns = s_rr;
                    endcase
                    ks       = calc_ks(s_krs, s_oct);
                    rate_sum = {1'b0, rate_ns} + {1'b0, ks};
                    rate     = (rate_sum > 6'd31) ? 5'd31 : rate_sum[4:0];
                    rate_min18 = (rate > 5'd24) ? 5'd24 : rate;
                    rate_wbt = (5'd24 - rate_min18) >> 1;
                    shf_adj  = (rate < 5'd24) && rate[0];
                    eg_clk   = ((((cur_scxc | (shf_adj ? (cur_scxc >> 1) : 32'd0)) >> (rate_wbt + {4'd0, shf_adj})) & 32'd1) != 32'd0)
                               && (rate_ns != 5'd0)
                               && !(eg_state_r == EG_ATTACK && rate_sum >= 6'd32);
                    ermaxo   = (rate < 5'd24) ? 5'd24 : ((rate > 5'd30) ? 5'd30 : rate);
                    srac     = 3'((6'd32 - {1'b0, ermaxo}) >> 1) + ((ermaxo[0] && ((cur_sc >> (rate_wbt + 5'd1)) & 32'd1) != 0) ? 3'd1 : 3'd0);
                    inc_b    = (eg_state_r == EG_ATTACK) ? ~{2'b00, eg_att_r} : 12'sd16;
                    inc_s    = inc_b >>> srac;
                    new_lvl  = $signed({3'b000, eg_att_r}) + $signed({inc_s[11], inc_s});
                    ega_n    = eg_clk ? (new_lvl < 13'sd0 ? 10'd0 : (new_lvl > 13'sd1023 ? 10'h3FF : new_lvl[9:0])) : eg_att_r;
                    egs_n    = eg_state_r;
                    if (eg_state_r == EG_DECAY1 && (eg_att_r[9:5] == s_dl))
                        egs_n = EG_DECAY2;
                    else if (eg_state_r == EG_ATTACK && !s_lpslnk && eg_att_r == 10'd0)
                        egs_n = EG_DECAY1;

                    // LFO_Run + LFSR advance (PLFO/noise before step, ALFO after)
                    plfo_r  <= scsp_plfo(lfo_cnt_r, s_plfows, s_plfos, s_fns, lfsr[cur_chip]);
                    noise_r <= {lfsr[cur_chip][7:0], 8'h00};
                    if (lfo_tcnt_r <= 16'd1) begin
                        lcnt_n  = lfo_cnt_r + 8'd1;
                        ltcnt_n = scsp_lfo_period(s_lfof);
                    end else begin
                        lcnt_n  = lfo_cnt_r;
                        ltcnt_n = lfo_tcnt_r - 16'd1;
                    end
                    if (s_lfore) lcnt_n = 8'd0;
                    lfsr_n = scsp_lfsr_next(lfsr[cur_chip]);
                    lfsr[cur_chip] <= lfsr_n;
                    alfo_r  <= scsp_alfo(lcnt_n, s_alfows, s_alfos, lfsr_n);

                    active_r   <= act_n;
                    eg_state_r <= egs_n;
                    eg_att_r   <= ega_n;
                    lfo_cnt_r  <= lcnt_n;
                    lfo_tcnt_r <= ltcnt_n;
                    stack_val_r <= 16'sd0;

                    if (act_n) begin
                        active_cnt <= active_cnt + 7'd1;
                        state      <= ST_SL_FM_RD;
                    end else begin
                        state      <= ST_SL_STORE;
                    end
                end

                ST_SL_FM_RD: begin
                    logic signed [10:0] fms;
                    logic [19:0] start_b;
                    logic [19:0] b1, b2;
                    if (s_mdl >= 4'd5) begin
                        logic signed [31:0] s2;
                        s2  = fm_shf_c >>> (5'd25 - {1'b0, s_mdl});
                        fms = $signed(s2[10:0]);
                    end else begin
                        fms = 11'sd0;
                    end
                    fm_shift_r <= fms;
                    start_b = s_pcm8b ? s_sa : {s_sa[19:1], 1'b0};
                    if (s_pcm8b) begin
                        b1 = start_b + {2'b00, cur_addr_r[31:14]} + {{9{fms[10]}}, fms};
                        b2 = start_b + {2'b00, nxt_addr_r[31:14]} + {{9{fms[10]}}, fms};
                    end else begin
                        b1 = start_b + {1'b0, cur_addr_r[31:14], 1'b0} + {{8{fms[10]}}, fms, 1'b0};
                        b2 = start_b + {1'b0, nxt_addr_r[31:14], 1'b0} + {{8{fms[10]}}, fms, 1'b0};
                        b1[0] = 1'b0;
                        b2[0] = 1'b0;
                    end
                    mem_baddr1 <= b1;
                    mem_baddr2 <= b2;
                    if (s_ssctl == 2'd0) begin
                        mem_req  <= 1'b1;
                        mem_chip <= cur_chip;
                        mem_addr <= b1[19:1];
                        state    <= ST_SL_MEM1;
                    end else if (s_ssctl == 2'd1) begin
                        smp_raw_r <= $signed(noise_r ^ sb_xor);
                        state     <= ST_SL_INTERP;
                    end else begin
                        smp_raw_r <= $signed(sb_xor);
                        state     <= ST_SL_INTERP;
                    end
                end

                ST_SL_MEM1: begin
                    if (mem_ack) begin
                        pcm_p1 <= decode_pcm(mem_rdata, s_pcm8b, mem_baddr1[0], sb_xor);
                        if (mem_baddr1[19:1] == mem_baddr2[19:1]) begin
                            mem_req <= 1'b0;
                            pcm_p2  <= decode_pcm(mem_rdata, s_pcm8b, mem_baddr2[0], sb_xor);
                            state   <= ST_SL_INTERP;
                        end else begin
                            mem_req  <= 1'b1;
                            mem_chip <= cur_chip;
                            mem_addr <= mem_baddr2[19:1];
                            state    <= ST_SL_MEM2;
                        end
                    end
                end

                ST_SL_MEM2: begin
                    if (mem_ack) begin
                        mem_req <= 1'b0;
                        pcm_p2  <= decode_pcm(mem_rdata, s_pcm8b, mem_baddr2[0], sb_xor);
                        state   <= ST_SL_INTERP;
                    end
                end

                ST_SL_INTERP: begin
                    logic [31:0] ca, na;
                    logic        bk, act;
                    if (s_ssctl == 2'd0)
                        smp_raw_r <= $signed(interp_num_c[29:14]);
                    ca  = back_r ? (cur_addr_r - step_c) : (cur_addr_r + step_c);
                    na  = ca + 32'h0000_4000;
                    bk  = back_r;
                    act = active_r;
                    if (ca[31:14] >= {2'b00, s_lsa} && !bk && s_lpslnk && eg_state_r == EG_ATTACK)
                        eg_state_r <= EG_DECAY1;
                    apply_loop(s_lpctl, s_lsa, s_lea, ca, bk, act);
                    apply_loop(s_lpctl, s_lsa, s_lea, na, bk, act);
                    cur_addr_r <= ca;
                    nxt_addr_r <= na;
                    back_r     <= bk;
                    active_r   <= act;
                    att_wait   <= 2'd0;
                    state      <= ST_SL_ATT_EG;
                end

                ST_SL_ATT_EG: begin
                    if (att_wait == 2'd0) begin
                        att_wait <= 2'd1;
                    end else begin
                        att_wait <= 2'd0;
                        if (s_sdir) smp_eg_r <= smp_raw_r;
                        else        smp_eg_r <= $signed(att_mul_c[27:12]);
                        state <= ST_SL_STACK;
                    end
                end

                ST_SL_STACK: begin
                    if (att_wait == 2'd0) begin
                        att_wait <= 2'd1;
                    end else begin
                        att_wait    <= 2'd0;
                        stack_val_r <= scsp_clamp16(att_mul_c >>> 12);
                        state       <= ST_SL_MIXS;
                    end
                end

                ST_SL_MIXS: begin
                    if (att_wait == 2'd0) begin
                        att_wait <= 2'd1;
                    end else begin
                        att_wait <= 2'd0;
                        if (s_imxl != 3'd0) begin
                            mixs_we   <= 1'b1;
                            mixs_chip <= cur_chip;
                            mixs_sel  <= s_isel;
                            mixs_add  <= att_mul_c[27:8]; // 16x scale for 20-bit MIXS
                        end
                        state <= ST_SL_DIR_L;
                    end
                end

                ST_SL_DIR_L: begin
                    if (att_wait == 2'd0) begin
                        att_wait <= 2'd1;
                    end else begin
                        att_wait <= 2'd0;
                        if (s_disdl != 3'd0)
                            out_l[cur_chip] <= out_l[cur_chip] + (att_mul_c >>> 10);
                        state <= ST_SL_DIR_R;
                    end
                end

                ST_SL_DIR_R: begin
                    if (att_wait == 2'd0) begin
                        att_wait <= 2'd1;
                    end else begin
                        att_wait <= 2'd0;
                        if (s_disdl != 3'd0)
                            out_r[cur_chip] <= out_r[cur_chip] + (att_mul_c >>> 10);
                        state <= ST_SL_STORE;
                    end
                end

                ST_SL_STORE: begin
                    logic [2:0] oldest_p;
                    logic [2:0] next_dp;
                    st_cur_addr[cur_slot] <= cur_addr_r;
                    st_nxt_addr[cur_slot] <= nxt_addr_r;
                    st_misc[cur_slot]     <= {active_r, back_r, eg_state_r, eg_att_r, lfo_cnt_r, lfo_tcnt_r, 2'd0};
                    mon_ram[cur_slot]     <= {cur_addr_r[29:26], eg_state_r, eg_lvl_c[9:5]};

                    // Push sound stack through 5-slot delay pipeline (STWINH skips write)
                    oldest_p = (delayptr[cur_chip] == 3'd4) ? 3'd0 : (delayptr[cur_chip] + 3'd1);
                    if (delayvalid[cur_chip][oldest_p])
                        ringbuf[{cur_chip, 6'(bufptr[cur_chip] + 6'd60)}] <= delaybuf[cur_chip][oldest_p];
                    delaybuf[cur_chip][delayptr[cur_chip]]   <= stack_val_r;
                    delayvalid[cur_chip][delayptr[cur_chip]] <= !s_stwinh;
                    next_dp = (delayptr[cur_chip] == 3'd4) ? 3'd0 : (delayptr[cur_chip] + 3'd1);
                    delayptr[cur_chip] <= next_dp;
                    bufptr[cur_chip]   <= bufptr[cur_chip] + 6'd1;

                    if (cur_slot == 6'd63) begin
                        dsp_start <= 1'b1;
                        dsp_chip  <= 1'b0;
                        state     <= ST_DSP0_WAIT;
                    end else begin
                        cur_slot <= cur_slot + 6'd1;
                        cur_chip <= (cur_slot == 6'd31) ? 1'b1 : cur_chip;
                        ld_idx   <= 4'd0;
                        state    <= ST_SL_LD;
                    end
                end

                ST_DSP0_WAIT: begin
                    if (dsp_done) begin
                        dsp_start <= 1'b1;
                        dsp_chip  <= 1'b1;
                        state     <= ST_DSP1_WAIT;
                    end
                end

                ST_DSP1_WAIT: begin
                    if (dsp_done) begin
                        ef_loop_chip <= 1'b0;
                        ef_loop_idx  <= 4'd0;
                        att_wait     <= 2'd0;
                        state        <= ST_EF_RD;
                    end
                end

                ST_EF_RD: begin
                    if (att_wait == 2'd0) begin
                        att_wait <= 2'd1;
                    end else begin
                        att_wait   <= 2'd0;
                        ef_sr11    <= slot_rq;
                        ef_val_lat <= $signed(ef_val);
                        state      <= ST_EF_L;
                    end
                end

                ST_EF_L: begin
                    if (att_wait == 2'd0) begin
                        att_wait <= 2'd1;
                    end else begin
                        att_wait <= 2'd0;
                        if (s_efsdl != 3'd0)
                            out_l[ef_loop_chip] <= out_l[ef_loop_chip] + (att_mul_c >>> 10);
                        state <= ST_EF_R;
                    end
                end

                ST_EF_R: begin
                    if (att_wait == 2'd0) begin
                        att_wait <= 2'd1;
                    end else begin
                        att_wait <= 2'd0;
                        if (s_efsdl != 3'd0)
                            out_r[ef_loop_chip] <= out_r[ef_loop_chip] + (att_mul_c >>> 10);
                        if (ef_loop_idx == 4'd15) begin
                            if (ef_loop_chip == 1'b0) begin
                                ef_loop_chip <= 1'b1;
                                ef_loop_idx  <= 4'd0;
                                state        <= ST_EF_RD;
                            end else begin
                                state <= ST_MVOL_0;
                            end
                        end else begin
                            ef_loop_idx <= ef_loop_idx + 4'd1;
                            state       <= ST_EF_RD;
                        end
                    end
                end

                ST_MVOL_0: begin
                    if (att_wait == 2'd0) begin
                        att_wait <= 2'd1;
                    end else begin
                        logic signed [31:0] sl, sr_v;
                        att_wait <= 2'd0;
                        sl = (out_l[0] * $signed({1'b0, att_rq})) >>> 14;
                        sr_v = (out_r[0] * $signed({1'b0, att_rq})) >>> 14;
                        final_l[0] <= scsp_clamp16(sl);
                        final_r[0] <= scsp_clamp16(sr_v);
                        state <= ST_MVOL_1;
                    end
                end

                ST_MVOL_1: begin
                    if (att_wait == 2'd0) begin
                        att_wait <= 2'd1;
                    end else begin
                        logic signed [31:0] sl, sr_v;
                        att_wait <= 2'd0;
                        sl = (out_l[1] * $signed({1'b0, att_rq})) >>> 14;
                        sr_v = (out_r[1] * $signed({1'b0, att_rq})) >>> 14;
                        final_l[1] <= scsp_clamp16(sl);
                        final_r[1] <= scsp_clamp16(sr_v);
                        state <= ST_OUTPUT;
                    end
                end

                ST_OUTPUT: begin
                    logic signed [15:0] mix_l, mix_r;
                    logic [15:0] abs_l, abs_r;
                    mix_l = scsp_clamp16($signed({{16{final_l[0][15]}}, final_l[0]}) +
                                         $signed({{16{final_l[1][15]}}, final_l[1]}));
                    mix_r = scsp_clamp16($signed({{16{final_r[0][15]}}, final_r[0]}) +
                                         $signed({{16{final_r[1][15]}}, final_r[1]}));
                    audio_left       <= mix_l;
                    audio_right      <= mix_r;
                    audio_valid      <= 1'b1;
                    dbg_active_slots <= active_cnt;

                    abs_l = mix_l[15] ? (~mix_l + 16'd1) : mix_l;
                    abs_r = mix_r[15] ? (~mix_r + 16'd1) : mix_r;
                    if (abs_l > dbg_peak_l) dbg_peak_l <= abs_l;
                    if (abs_r > dbg_peak_r) dbg_peak_r <= abs_r;
                    state <= ST_IDLE;
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
