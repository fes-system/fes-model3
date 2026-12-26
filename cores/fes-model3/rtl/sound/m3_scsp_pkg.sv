// SPDX-License-Identifier: GPL-3.0-or-later
// Clean-room Sega SCSP (YMF292-F) shared package for Model 3 Step 1.0 Dual-SCSP.
// Designed as a standalone package with no Model 3 bus dependencies so the SCSP
// engine can move to fes-common (e.g. Saturn) and share DSP/AEG/LFO blocks with AICA.

package m3_scsp_pkg;

    localparam int SCSP_NUM_SLOTS          = 64; // 0..31 = Master, 32..63 = Slave
    localparam int SCSP_ADDR_SHIFT         = 14;
    localparam int SCSP_FM_DELAY           = 5;
    localparam int SCSP_MIDI_RX_DEPTH      = 256;
    localparam int SCSP_MIDI_OUT_DEPTH     = 4;
    localparam int SCSP_MIDI_OUT_SPB       = 14; // ~320 us/byte @ 44.1 kHz

    // Envelope generator states (matches SGC monitor encoding)
    typedef enum logic [1:0] {
        EG_ATTACK  = 2'd0,
        EG_DECAY1  = 2'd1,
        EG_DECAY2  = 2'd2,
        EG_RELEASE = 2'd3
    } scsp_eg_state_t;

    // -------------------------------------------------------------------------
    // Clamping helpers
    // -------------------------------------------------------------------------
    function automatic logic signed [15:0] scsp_clamp16(input logic signed [31:0] v);
        if (v > 32'sd32767)       scsp_clamp16 = 16'sd32767;
        else if (v < -32'sd32768) scsp_clamp16 = -16'sd32768;
        else                      scsp_clamp16 = v[15:0];
    endfunction

    function automatic logic signed [23:0] scsp_clamp24(input logic signed [25:0] v);
        if (v > 26'sd8388607)       scsp_clamp24 = 24'sd8388607;
        else if (v < -26'sd8388608) scsp_clamp24 = -24'sd8388608;
        else                        scsp_clamp24 = v[23:0];
    endfunction

    // -------------------------------------------------------------------------
    // LFO & 17-bit LFSR noise helpers (manual Table 4.21, Mednafen waveforms)
    // -------------------------------------------------------------------------
    function automatic logic [15:0] scsp_lfo_period(input logic [4:0] lfof);
        logic [10:0] base;
        base = ({9'd0, 2'd0} + (11'd8 - {9'd0, lfof[1:0]})) << 7;
        scsp_lfo_period = {5'd0, (base >> lfof[4:2])} - 16'd4;
    endfunction

    function automatic logic [16:0] scsp_lfsr_next(input logic [16:0] lfsr);
        scsp_lfsr_next = {lfsr[5] ^ lfsr[0], lfsr[16:1]};
    endfunction

    function automatic logic signed [15:0] scsp_plfo(
        input logic [7:0]  cnt,
        input logic [1:0]  ws,
        input logic [2:0]  level,
        input logic [9:0]  fns,
        input logic [16:0] lfsr
    );
        logic signed [7:0]  v;
        logic signed [15:0] v_scaled;
        logic signed [15:0] fns_fac;
        logic signed [31:0] prod;
        if (level == 3'd0) begin
            scsp_plfo = 16'sd0;
        end else begin
            unique case (ws)
                2'd0: v = $signed({cnt[7:1], 1'b0}); // saw
                2'd1: v = cnt[7] ? -8'sd128 : 8'sd126; // square
                2'd2: begin
                    logic [6:0] t;
                    t = {1'b0, cnt[5:0] ^ {6{cnt[6]}}} ^ {7{cnt[7]}};
                    v = $signed({t, 1'b0}); // triangle
                end
                default: v = $signed({lfsr[7:1], 1'b0}); // noise
            endcase
            v_scaled = $signed({{8{v[7]}}, v}) >>> (3'd7 - level);
            fns_fac  = $signed({9'd0, (7'h40 ^ {1'b0, fns[9:4]})});
            prod     = fns_fac * v_scaled;
            scsp_plfo = prod[21:6]; // arithmetic >>> 6
        end
    endfunction

    function automatic logic [9:0] scsp_alfo(
        input logic [7:0]  cnt,
        input logic [1:0]  ws,
        input logic [2:0]  level,
        input logic [16:0] lfsr
    );
        logic [7:0] v;
        if (level == 3'd0) begin
            scsp_alfo = 10'd0;
        end else begin
            unique case (ws)
                2'd0: v = {cnt[7:1], 1'b0};
                2'd1: v = cnt[7] ? 8'hFE : 8'h00;
                2'd2: v = (cnt ^ {8{cnt[7]}}) << 1;
                default: v = {lfsr[7:1], 1'b0};
            endcase
            scsp_alfo = {2'd0, v >> (3'd7 - level)};
        end
    endfunction

    // -------------------------------------------------------------------------
    // SCSP DSP 16-bit pseudo-float <-> 24-bit signed linear conversion
    // -------------------------------------------------------------------------
    function automatic logic [15:0] scsp_dsp_pack(input logic signed [23:0] val);
        logic        sign;
        logic [23:0] temp;
        logic [3:0]  exp;
        logic        found;
        logic [23:0] shifted;
        sign  = val[23];
        temp  = val ^ {val[22:0], 1'b0};
        exp   = 4'd0;
        found = 1'b0;
        for (int k = 0; k < 12; k++) begin
            if (!found) begin
                if (temp[23]) begin
                    found = 1'b1;
                end else begin
                    temp = {temp[22:0], 1'b0};
                    exp  = exp + 4'd1;
                end
            end
        end
        if (exp < 4'd12)
            shifted = (val << exp) & 24'h3FFFFF;
        else
            shifted = val << 11;
        scsp_dsp_pack = {sign, exp, shifted[21:11]};
    endfunction

    function automatic logic signed [23:0] scsp_dsp_unpack(input logic [15:0] val);
        logic        sign;
        logic [3:0]  exp;
        logic [10:0] mant;
        logic signed [23:0] uval;
        sign = val[15];
        exp  = val[14:11];
        mant = val[10:0];
        uval = {sign, (exp > 4'd11) ? sign : ~sign, mant, 11'd0};
        if (exp > 4'd11)
            scsp_dsp_unpack = uval >>> 11;
        else
            scsp_dsp_unpack = uval >>> exp;
    endfunction

    // -------------------------------------------------------------------------
    // Saturating 10-bit attenuation add
    // -------------------------------------------------------------------------
    function automatic logic [9:0] scsp_add_att(input logic [9:0] a, input logic [9:0] b);
        logic [10:0] sum;
        sum = {1'b0, a} + {1'b0, b};
        scsp_add_att = sum[10] ? 10'h3FF : sum[9:0];
    endfunction

endpackage
