// SPDX-License-Identifier: GPL-3.0-or-later
// Clean-room 44.1 kHz -> 48 kHz stereo linear resampler for Model 3 sound output.
// Converts Dual-SCSP native 44.1 kHz sample-and-hold updates into a smooth
// continuous stereo stream suitable for both physical 48 kHz HDMI I2S
// (fes_de25_machine_audio) and the network PCM2 48 kHz capture ring
// (fes_de25_pcm_capture).
module m3_audio_resampler #(
    parameter int PERIOD_CYCLES = 2268
) (
    input  logic               clk,
    input  logic               rst,
    input  logic               mute,
    input  logic               in_valid,
    input  logic signed [15:0] in_left,
    input  logic signed [15:0] in_right,
    output logic signed [15:0] out_left,
    output logic signed [15:0] out_right
);
    localparam logic [23:0] STEP_Q24  = 24'((32'd1 << 24) / 32'(PERIOD_CYCLES));
    localparam logic [23:0] MAX_PHASE = 24'hFF_0000 - STEP_Q24;

    logic signed [15:0] prev_l, cur_l;
    logic signed [15:0] prev_r, cur_r;
    logic        [23:0] frac_acc;

    // 8-bit linear interpolation between prev and cur using frac_acc[23:16]
    wire        [7:0]  alpha  = frac_acc[23:16];
    wire signed [16:0] diff_l = $signed({cur_l[15], cur_l}) - $signed({prev_l[15], prev_l});
    wire signed [16:0] diff_r = $signed({cur_r[15], cur_r}) - $signed({prev_r[15], prev_r});
    wire signed [25:0] prod_l = diff_l * $signed({1'b0, alpha});
    wire signed [25:0] prod_r = diff_r * $signed({1'b0, alpha});
    wire signed [16:0] sum_l  = $signed({prev_l[15], prev_l}) + 17'(prod_l >>> 8);
    wire signed [16:0] sum_r  = $signed({prev_r[15], prev_r}) + 17'(prod_r >>> 8);

    wire signed [15:0] sat_l = (sum_l > 17'sd32767)  ? 16'sd32767  :
                               (sum_l < -17'sd32768) ? -16'sd32768 : sum_l[15:0];
    wire signed [15:0] sat_r = (sum_r > 17'sd32767)  ? 16'sd32767  :
                               (sum_r < -17'sd32768) ? -16'sd32768 : sum_r[15:0];

    always_ff @(posedge clk) begin
        if (rst || mute) begin
            prev_l    <= 16'sd0;
            cur_l     <= 16'sd0;
            prev_r    <= 16'sd0;
            cur_r     <= 16'sd0;
            frac_acc  <= 24'd0;
            out_left  <= 16'sd0;
            out_right <= 16'sd0;
        end else begin
            if (in_valid) begin
                prev_l   <= cur_l;
                cur_l    <= in_left;
                prev_r   <= cur_r;
                cur_r    <= in_right;
                frac_acc <= 24'd0;
            end else if (frac_acc < MAX_PHASE) begin
                frac_acc <= frac_acc + STEP_Q24;
            end
            out_left  <= sat_l;
            out_right <= sat_r;
        end
    end
endmodule
