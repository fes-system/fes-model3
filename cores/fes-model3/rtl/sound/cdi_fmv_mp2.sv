// SPDX-License-Identifier: GPL-3.0-or-later
// From fes-system/fes-cdi, cores/fes-cdi/rtl/cdi_fmv_mp2.sv
// upstream blob 4bf7b64866fcd68339fdac764258a48e43d34889.
// Model 3 maps per-subband tables and the output block into small RAMs.
// At 100 MHz we can also shift a bit at a time for parsing and rounding.
// This keeps the variable-width operations off the multiplier paths.
// An MPEG-1 audio Layer II decoder (ISO 11172-3, 2.4.1 syntax, 2.4.2
// semantics, 2.4.3.3 the Layer II decoding, annex B's tables): the audio
// elementary stream in, a byte at a time; out, stereo 16-bit samples at the
// stream's rate, a mono stream's sample on both sides (out_rate: the
// sampling frequency's index, 0 44.1 kHz, 1 48 kHz, 2 32 kHz).
//
// The frame: a header (sync hFFF, layer II; a bit rate index of 0 (free
// format) or 15, or a sampling index of 3, is no header), the CRC word if
// the protection bit asks for one (skipped, not checked), then the bit
// allocation, the scale factor selection, the scale factors and twelve
// granules of three samples a subband, by tables B.2a-d (the table from
// the bit rate per channel and the sampling frequency), with the joint
// stereo mode's bound. A frame is 144000 x kbit/s / Hz bytes, rounded down,
// plus the padding byte; bits read past its end are zeros, and the bytes
// not read are skipped. Between frames the decoder looks for the next
// header a byte at a time (CHOICE: past anything that is not one).
//
// The arithmetic, an integer one (the standard fixes the decoder's accuracy,
// in ISO 11172-4, not its arithmetic; CHOICE, and its bench's twin repeats
// it bit for bit):
//   - a sample of L levels and code c (a grouped code's three digits taken
//     out by dividing by L) is (2c - (L - 1)) / L (2.4.3.3.4's C (s + D),
//     the same number); with b the bits of L's codes (2 for L = 3, 3 for
//     5, 4 for 9) and R(L) = round(2^(25 + b) / L), it is
//     v = (n R(L) + 2^(b-1)) >>> b, n = 2c - (L - 1), in 2^-25;
//   - the scale factor index i = 3q + j gives 2 x 2^(-i/3)
//     (table B.1): with M(j) = round(2^25 x 2^(-j/3)), the subband sample
//     is S = (v M(j) + 2^(24+q)) >>> (25 + q), in 2^-24;
//   - the matrixing (2.4.3.3.5): V(i) = sum over k of N(i, k) S(k), with
//     N(i, k) = cos((16 + i)(2k + 1) pi / 64) as round(2^25 cos(n pi / 64))
//     for n mod 128; V = (sum + 2^28) >>> 29, in 2^-20, limited to 27 bits;
//   - the windowing: a sample is (sum over the 16 products of V and D,
//     D in 2^-16, + 2^20) >>> 21, limited to -32768..32767 (full scale 1.0
//     at 32768, rounded half up).
// ">>>" rounds down. On the discs' audio this is within 0.035 of an
// output step of the standard's arithmetic done in floating point (an RMS
// of 0.011 steps); it is the rounding to 16 bits that is felt.
// D[512], the synthesis window (table B.3), was measured from a reference
// decoder's output for streams made to sound one subband sample at a time:
// every value fell on the 2^-16 grid the standard's table is given on.
// D(64i + 16) never meets a V that is not 0 (N(16, k) is always 0) and
// reads 0 here.
//
// One multiplier (27 x 27 bits) does it all, a product a clock, with the
// subband samples, V (1024 a channel) and the window in block RAM. The
// fastest stream (48 kHz) leaves 2.4 million clocks per frame at 100 MHz.
//
// `reset` (or the audio stopped and started again) forgets everything; V is
// cleared then, a word a clock (2048 clocks) before a byte is taken.
module cdi_fmv_mp2 (
    input  logic               clk,
    input  logic               reset,
    input  logic               in_valid,
    output logic               in_ready,
    input  logic [7:0]         in_data,
    output logic               out_valid,
    input  logic               out_ready,
    output logic signed [15:0] out_left,
    output logic signed [15:0] out_right,
    output logic [1:0]         out_rate,
    output logic               frame_start      // one clock: a frame's header read
);
    // cos(n pi / 64) x 2^25, rounded, n = 0..127.
    localparam logic signed [26:0] COS [128] = '{
        27'sd33554432, 27'sd33514014, 27'sd33392858, 27'sd33191256, 27'sd32909693, 27'sd32548848,
        27'sd32109589, 27'sd31592976, 27'sd31000253, 27'sd30332847, 27'sd29592367, 27'sd28780596,
        27'sd27899491, 27'sd26951172, 27'sd25937927, 27'sd24862194, 27'sd23726566, 27'sd22533779,
        27'sd21286706, 27'sd19988352, 27'sd18641844, 27'sd17250426, 27'sd15817450, 27'sd14346368,
        27'sd12840725, 27'sd11304148, 27'sd9740337, 27'sd8153062, 27'sd6546145, 27'sd4923458,
        27'sd3288909, 27'sd1646438, 27'sd0, -27'sd1646438, -27'sd3288909, -27'sd4923458,
        -27'sd6546145, -27'sd8153062, -27'sd9740337, -27'sd11304148, -27'sd12840725, -27'sd14346368,
        -27'sd15817450, -27'sd17250426, -27'sd18641844, -27'sd19988352, -27'sd21286706, -27'sd22533779,
        -27'sd23726566, -27'sd24862194, -27'sd25937927, -27'sd26951172, -27'sd27899491, -27'sd28780596,
        -27'sd29592367, -27'sd30332847, -27'sd31000253, -27'sd31592976, -27'sd32109589, -27'sd32548848,
        -27'sd32909693, -27'sd33191256, -27'sd33392858, -27'sd33514014, -27'sd33554432, -27'sd33514014,
        -27'sd33392858, -27'sd33191256, -27'sd32909693, -27'sd32548848, -27'sd32109589, -27'sd31592976,
        -27'sd31000253, -27'sd30332847, -27'sd29592367, -27'sd28780596, -27'sd27899491, -27'sd26951172,
        -27'sd25937927, -27'sd24862194, -27'sd23726566, -27'sd22533779, -27'sd21286706, -27'sd19988352,
        -27'sd18641844, -27'sd17250426, -27'sd15817450, -27'sd14346368, -27'sd12840725, -27'sd11304148,
        -27'sd9740337, -27'sd8153062, -27'sd6546145, -27'sd4923458, -27'sd3288909, -27'sd1646438,
        27'sd0, 27'sd1646438, 27'sd3288909, 27'sd4923458, 27'sd6546145, 27'sd8153062,
        27'sd9740337, 27'sd11304148, 27'sd12840725, 27'sd14346368, 27'sd15817450, 27'sd17250426,
        27'sd18641844, 27'sd19988352, 27'sd21286706, 27'sd22533779, 27'sd23726566, 27'sd24862194,
        27'sd25937927, 27'sd26951172, 27'sd27899491, 27'sd28780596, 27'sd29592367, 27'sd30332847,
        27'sd31000253, 27'sd31592976, 27'sd32109589, 27'sd32548848, 27'sd32909693, 27'sd33191256,
        27'sd33392858, 27'sd33514014
    };
    // The synthesis window D[512], in 2^-16 (D(i) x 65536), eight to a line.
    // (table begins)
    localparam logic signed [17:0] WINDOW [512] = '{
        18'sd0, -18'sd1, -18'sd1, -18'sd1, -18'sd1, -18'sd1, -18'sd1, -18'sd2,
        -18'sd2, -18'sd2, -18'sd2, -18'sd3, -18'sd3, -18'sd4, -18'sd4, -18'sd5,
        18'sd0, -18'sd6, -18'sd7, -18'sd7, -18'sd8, -18'sd9, -18'sd10, -18'sd11,
        -18'sd13, -18'sd14, -18'sd16, -18'sd17, -18'sd19, -18'sd21, -18'sd24, -18'sd26,
        -18'sd29, -18'sd31, -18'sd35, -18'sd38, -18'sd41, -18'sd45, -18'sd49, -18'sd53,
        -18'sd58, -18'sd63, -18'sd68, -18'sd73, -18'sd79, -18'sd85, -18'sd91, -18'sd97,
        -18'sd104, -18'sd111, -18'sd117, -18'sd125, -18'sd132, -18'sd139, -18'sd147, -18'sd154,
        -18'sd161, -18'sd169, -18'sd176, -18'sd183, -18'sd190, -18'sd196, -18'sd202, -18'sd208,
        18'sd213, 18'sd218, 18'sd222, 18'sd225, 18'sd227, 18'sd228, 18'sd228, 18'sd227,
        18'sd224, 18'sd221, 18'sd215, 18'sd208, 18'sd200, 18'sd189, 18'sd177, 18'sd163,
        18'sd0, 18'sd127, 18'sd106, 18'sd83, 18'sd57, 18'sd29, -18'sd2, -18'sd36,
        -18'sd72, -18'sd111, -18'sd153, -18'sd197, -18'sd244, -18'sd294, -18'sd347, -18'sd401,
        -18'sd459, -18'sd519, -18'sd581, -18'sd645, -18'sd711, -18'sd779, -18'sd848, -18'sd919,
        -18'sd991, -18'sd1064, -18'sd1137, -18'sd1210, -18'sd1283, -18'sd1356, -18'sd1428, -18'sd1498,
        -18'sd1567, -18'sd1634, -18'sd1698, -18'sd1759, -18'sd1817, -18'sd1870, -18'sd1919, -18'sd1962,
        -18'sd2001, -18'sd2032, -18'sd2057, -18'sd2075, -18'sd2085, -18'sd2087, -18'sd2080, -18'sd2063,
        18'sd2037, 18'sd2000, 18'sd1952, 18'sd1893, 18'sd1822, 18'sd1739, 18'sd1644, 18'sd1535,
        18'sd1414, 18'sd1280, 18'sd1131, 18'sd970, 18'sd794, 18'sd605, 18'sd402, 18'sd185,
        18'sd0, -18'sd288, -18'sd545, -18'sd814, -18'sd1095, -18'sd1388, -18'sd1692, -18'sd2006,
        -18'sd2330, -18'sd2663, -18'sd3004, -18'sd3351, -18'sd3705, -18'sd4063, -18'sd4425, -18'sd4788,
        -18'sd5153, -18'sd5517, -18'sd5879, -18'sd6237, -18'sd6589, -18'sd6935, -18'sd7271, -18'sd7597,
        -18'sd7910, -18'sd8209, -18'sd8491, -18'sd8755, -18'sd8998, -18'sd9219, -18'sd9416, -18'sd9585,
        -18'sd9727, -18'sd9838, -18'sd9916, -18'sd9959, -18'sd9966, -18'sd9935, -18'sd9863, -18'sd9750,
        -18'sd9592, -18'sd9389, -18'sd9139, -18'sd8840, -18'sd8492, -18'sd8092, -18'sd7640, -18'sd7134,
        18'sd6574, 18'sd5959, 18'sd5288, 18'sd4561, 18'sd3776, 18'sd2935, 18'sd2037, 18'sd1082,
        18'sd70, -18'sd998, -18'sd2122, -18'sd3300, -18'sd4533, -18'sd5818, -18'sd7154, -18'sd8540,
        18'sd0, -18'sd11455, -18'sd12980, -18'sd14548, -18'sd16155, -18'sd17799, -18'sd19478, -18'sd21189,
        -18'sd22929, -18'sd24694, -18'sd26482, -18'sd28289, -18'sd30112, -18'sd31947, -18'sd33791, -18'sd35640,
        -18'sd37489, -18'sd39336, -18'sd41176, -18'sd43006, -18'sd44821, -18'sd46617, -18'sd48390, -18'sd50137,
        -18'sd51853, -18'sd53534, -18'sd55178, -18'sd56778, -18'sd58333, -18'sd59838, -18'sd61289, -18'sd62684,
        -18'sd64019, -18'sd65290, -18'sd66494, -18'sd67629, -18'sd68692, -18'sd69679, -18'sd70590, -18'sd71420,
        -18'sd72169, -18'sd72835, -18'sd73415, -18'sd73908, -18'sd74313, -18'sd74630, -18'sd74856, -18'sd74992,
        18'sd75038, 18'sd74992, 18'sd74856, 18'sd74630, 18'sd74313, 18'sd73908, 18'sd73415, 18'sd72835,
        18'sd72169, 18'sd71420, 18'sd70590, 18'sd69679, 18'sd68692, 18'sd67629, 18'sd66494, 18'sd65290,
        18'sd0, 18'sd62684, 18'sd61289, 18'sd59838, 18'sd58333, 18'sd56778, 18'sd55178, 18'sd53534,
        18'sd51853, 18'sd50137, 18'sd48390, 18'sd46617, 18'sd44821, 18'sd43006, 18'sd41176, 18'sd39336,
        18'sd37489, 18'sd35640, 18'sd33791, 18'sd31947, 18'sd30112, 18'sd28289, 18'sd26482, 18'sd24694,
        18'sd22929, 18'sd21189, 18'sd19478, 18'sd17799, 18'sd16155, 18'sd14548, 18'sd12980, 18'sd11455,
        18'sd9975, 18'sd8540, 18'sd7154, 18'sd5818, 18'sd4533, 18'sd3300, 18'sd2122, 18'sd998,
        -18'sd70, -18'sd1082, -18'sd2037, -18'sd2935, -18'sd3776, -18'sd4561, -18'sd5288, -18'sd5959,
        18'sd6574, 18'sd7134, 18'sd7640, 18'sd8092, 18'sd8492, 18'sd8840, 18'sd9139, 18'sd9389,
        18'sd9592, 18'sd9750, 18'sd9863, 18'sd9935, 18'sd9966, 18'sd9959, 18'sd9916, 18'sd9838,
        18'sd0, 18'sd9585, 18'sd9416, 18'sd9219, 18'sd8998, 18'sd8755, 18'sd8491, 18'sd8209,
        18'sd7910, 18'sd7597, 18'sd7271, 18'sd6935, 18'sd6589, 18'sd6237, 18'sd5879, 18'sd5517,
        18'sd5153, 18'sd4788, 18'sd4425, 18'sd4063, 18'sd3705, 18'sd3351, 18'sd3004, 18'sd2663,
        18'sd2330, 18'sd2006, 18'sd1692, 18'sd1388, 18'sd1095, 18'sd814, 18'sd545, 18'sd288,
        18'sd45, -18'sd185, -18'sd402, -18'sd605, -18'sd794, -18'sd970, -18'sd1131, -18'sd1280,
        -18'sd1414, -18'sd1535, -18'sd1644, -18'sd1739, -18'sd1822, -18'sd1893, -18'sd1952, -18'sd2000,
        18'sd2037, 18'sd2063, 18'sd2080, 18'sd2087, 18'sd2085, 18'sd2075, 18'sd2057, 18'sd2032,
        18'sd2001, 18'sd1962, 18'sd1919, 18'sd1870, 18'sd1817, 18'sd1759, 18'sd1698, 18'sd1634,
        18'sd0, 18'sd1498, 18'sd1428, 18'sd1356, 18'sd1283, 18'sd1210, 18'sd1137, 18'sd1064,
        18'sd991, 18'sd919, 18'sd848, 18'sd779, 18'sd711, 18'sd645, 18'sd581, 18'sd519,
        18'sd459, 18'sd401, 18'sd347, 18'sd294, 18'sd244, 18'sd197, 18'sd153, 18'sd111,
        18'sd72, 18'sd36, 18'sd2, -18'sd29, -18'sd57, -18'sd83, -18'sd106, -18'sd127,
        -18'sd146, -18'sd163, -18'sd177, -18'sd189, -18'sd200, -18'sd208, -18'sd215, -18'sd221,
        -18'sd224, -18'sd227, -18'sd228, -18'sd228, -18'sd227, -18'sd225, -18'sd222, -18'sd218,
        18'sd213, 18'sd208, 18'sd202, 18'sd196, 18'sd190, 18'sd183, 18'sd176, 18'sd169,
        18'sd161, 18'sd154, 18'sd147, 18'sd139, 18'sd132, 18'sd125, 18'sd117, 18'sd111,
        18'sd0, 18'sd97, 18'sd91, 18'sd85, 18'sd79, 18'sd73, 18'sd68, 18'sd63,
        18'sd58, 18'sd53, 18'sd49, 18'sd45, 18'sd41, 18'sd38, 18'sd35, 18'sd31,
        18'sd29, 18'sd26, 18'sd24, 18'sd21, 18'sd19, 18'sd17, 18'sd16, 18'sd14,
        18'sd13, 18'sd11, 18'sd10, 18'sd9, 18'sd8, 18'sd7, 18'sd7, 18'sd6,
        18'sd5, 18'sd5, 18'sd4, 18'sd4, 18'sd3, 18'sd3, 18'sd2, 18'sd2,
        18'sd2, 18'sd2, 18'sd1, 18'sd1, 18'sd1, 18'sd1, 18'sd1, 18'sd1
    };
    // (table ends)

    // ---- The class of a quantisation: L - 1, its code's bits, b, grouped, R(L).
    function automatic void class_of(input logic [4:0] cls, output logic [16:0] lm1, output logic [4:0] cb,
                                     output logic [4:0] b, output logic grp, output logic [26:0] r);
        unique case (cls)
            5'd0: begin lm1 = 17'd2; cb = 5'd5; b = 5'd2; grp = 1'b1; r = 27'd44739243; end
            5'd1: begin lm1 = 17'd4; cb = 5'd7; b = 5'd3; grp = 1'b1; r = 27'd53687091; end
            5'd2: begin lm1 = 17'd6; cb = 5'd3; b = 5'd3; grp = 1'b0; r = 27'd38347922; end
            5'd3: begin lm1 = 17'd8; cb = 5'd10; b = 5'd4; grp = 1'b1; r = 27'd59652324; end
            5'd4: begin lm1 = 17'd14; cb = 5'd4; b = 5'd4; grp = 1'b0; r = 27'd35791394; end
            5'd5: begin lm1 = 17'd30; cb = 5'd5; b = 5'd5; grp = 1'b0; r = 27'd34636833; end
            5'd6: begin lm1 = 17'd62; cb = 5'd6; b = 5'd6; grp = 1'b0; r = 27'd34087042; end
            5'd7: begin lm1 = 17'd126; cb = 5'd7; b = 5'd7; grp = 1'b0; r = 27'd33818640; end
            5'd8: begin lm1 = 17'd254; cb = 5'd8; b = 5'd8; grp = 1'b0; r = 27'd33686018; end
            5'd9: begin lm1 = 17'd510; cb = 5'd9; b = 5'd9; grp = 1'b0; r = 27'd33620096; end
            5'd10: begin lm1 = 17'd1022; cb = 5'd10; b = 5'd10; grp = 1'b0; r = 27'd33587232; end
            5'd11: begin lm1 = 17'd2046; cb = 5'd11; b = 5'd11; grp = 1'b0; r = 27'd33570824; end
            5'd12: begin lm1 = 17'd4094; cb = 5'd12; b = 5'd12; grp = 1'b0; r = 27'd33562626; end
            5'd13: begin lm1 = 17'd8190; cb = 5'd13; b = 5'd13; grp = 1'b0; r = 27'd33558529; end
            5'd14: begin lm1 = 17'd16382; cb = 5'd14; b = 5'd14; grp = 1'b0; r = 27'd33556480; end
            5'd15: begin lm1 = 17'd32766; cb = 5'd15; b = 5'd15; grp = 1'b0; r = 27'd33555456; end
            default: begin lm1 = 17'd65534; cb = 5'd16; b = 5'd16; grp = 1'b0; r = 27'd33554944; end
        endcase
    endfunction
    // Tables B.2: the class of allocation index a (not 0) in subband sb, and the index's bits.
    // cd: table c or d (a or b otherwise; each pair differs only in its sblimit).
    function automatic logic [4:0] class_at(input logic cd, input logic [4:0] sb, input logic [3:0] a);
        logic [4:0] c;
        if (!cd) begin
            if (sb < 5'd3) c = a == 4'd1 ? 5'd0 : a == 4'd2 ? 5'd2 : 5'(a) + 5'd1; // 3, 7, 15, ..., 65535
            else if (sb < 5'd11) c = a == 4'd15 ? 5'd16 : 5'(a - 4'd1);          // 3, 5, 7, 9, 15, ..., 8191, 65535
            else if (sb < 5'd23) c = a == 4'd7 ? 5'd16 : 5'(a - 4'd1);           // 3, 5, 7, 9, 15, 31, 65535
            else c = a == 4'd3 ? 5'd16 : 5'(a - 4'd1);                           // 3, 5, 65535
        end else begin
            c = a <= 4'd2 ? 5'(a - 4'd1) : 5'(a);   // 3, 5, 9, 15, ..., 32767 (sb 0, 1); 3, 5, 9, ..., 127
        end
        return c;
    endfunction
    function automatic logic [2:0] nbal_at(input logic cd, input logic [4:0] sb);
        if (!cd) return sb < 5'd11 ? 3'd4 : sb < 5'd23 ? 3'd3 : 3'd2;
        return sb < 5'd2 ? 3'd4 : 3'd3;
    endfunction
    function automatic logic [9:0] kbps_of(input logic [3:0] i);
        unique case (i)
            4'd1: return 10'd32;  4'd2: return 10'd48;  4'd3: return 10'd56;  4'd4: return 10'd64;
            4'd5: return 10'd80;  4'd6: return 10'd96;  4'd7: return 10'd112; 4'd8: return 10'd128;
            4'd9: return 10'd160; 4'd10: return 10'd192; 4'd11: return 10'd224; 4'd12: return 10'd256;
            4'd13: return 10'd320; default: return 10'd384;
        endcase
    endfunction
    // 144000 x kbit/s / Hz, rounded down.
    function automatic logic [10:0] bytes_of(input logic [1:0] fi, input logic [3:0] bi);
        logic [10:0] t44 [16], t48 [16], t32 [16];
        t44 = '{11'd0, 11'd104, 11'd156, 11'd182, 11'd208, 11'd261, 11'd313, 11'd365, 11'd417, 11'd522, 11'd626, 11'd731, 11'd835, 11'd1044, 11'd1253, 11'd0};
        t48 = '{11'd0, 11'd96, 11'd144, 11'd168, 11'd192, 11'd240, 11'd288, 11'd336, 11'd384, 11'd480, 11'd576, 11'd672, 11'd768, 11'd960, 11'd1152, 11'd0};
        t32 = '{11'd0, 11'd144, 11'd216, 11'd252, 11'd288, 11'd360, 11'd432, 11'd504, 11'd576, 11'd720, 11'd864, 11'd1008, 11'd1152, 11'd1440, 11'd1728, 11'd0};
        return fi == 2'd0 ? t44[bi] : fi == 2'd1 ? t48[bi] : t32[bi];
    endfunction
    // M(j) = round(2^25 x 2^(-j/3)).
    function automatic logic signed [26:0] mant_of(input logic [1:0] j);
        return j == 2'd0 ? 27'sd33554432 : j == 2'd1 ? 27'sd26632170 : 27'sd21137968;
    endfunction

    // ---- The state.
    typedef enum logic [4:0] {CLEAR, SYNC, CRC, ALLOC, SCFSI, SCF, CODES, DIGITS, REQ, SYN, MAT, MAT_DRAIN,
                              WIN, WIN_DRAIN, PUSH, SKIP} st_t;
    st_t st;

    // The header, as it is looked for.
    logic [31:0] hw;
    logic [2:0]  hcnt;
    wire header_ok = hcnt == 3'd4 && hw[31:20] == 12'hFFF && hw[18:17] == 2'b10 &&
                     hw[15:12] != 4'd0 && hw[15:12] != 4'd15 && hw[11:10] != 2'd3;

    // The frame.
    logic        nch2;                       // two channels
    logic        cd;                         // tables c, d
    logic [4:0]  sbl;
    logic [5:0]  bound;
    logic [10:0] fbytes, taken;

    // Allocation, selection, scale factors.
    // Every referenced allocation is written anew in ALLOC. CODES
    // synthesizes zero above sbl and skips channel 1 for a mono frame.
    // Avoid a frame-wide clear and give each small RAM one write port.
    (* ramstyle = "MLAB, no_rw_check" *) logic [7:0]  alloc_mem [32];
    (* ramstyle = "MLAB, no_rw_check" *) logic [19:0] scf_mem [64];

    // The loops.
    logic       c;                           // channel
    logic [4:0] sb;
    logic [1:0] ph;                          // a scale factor's step; a code's
    logic [3:0] gr;
    logic [1:0] k;                           // the granule's sample (0-2)
    logic [15:0] code [3];
    logic [9:0]  w;                          // a grouped code's digits still to take out

    wire [5:0]  slot      = {c, sb};
    wire [7:0]  alloc_rd  = alloc_mem[sb];
    wire [3:0]  alloc     = c ? alloc_rd[7:4] : alloc_rd[3:0];
    wire [19:0] scf_rd    = scf_mem[slot];
    wire [1:0]  cur_scfsi = scf_rd[19:18];
    wire [5:0]  scale     = gr[3] ? scf_rd[17:12] : gr[2] ? scf_rd[11:6] : scf_rd[5:0];

    // The class of this subband's quantisation (the channel's allocation).
    logic [4:0]  cls;
    logic [16:0] q_lm1;
    logic [4:0]  q_cb, q_b;
    logic        q_grp;
    logic [26:0] q_r;
    always_comb begin
        cls = class_at(cd, sb, alloc);
        class_of(cls, q_lm1, q_cb, q_b, q_grp, q_r);
    end
    // Fields are at most 16 bits. Consume one bit per clock and advance
    // the byte count only on a handshake. Truncated frames are zero-padded
    // until synthesis finishes, leaving the next header untouched.
    logic [7:0] bits;
    logic [3:0] available;
    logic [4:0] used, need;
    logic [14:0] field;
    wire [15:0] value = {field, bits[7]};
    always_comb begin
        need = 0;
        case (st)
            CRC: need = 16;
            ALLOC: need = 5'(nbal_at(cd, sb));
            SCFSI: if (alloc != 0) need = 2;
            SCF: if (alloc != 0) need = 6;
            CODES: if (sb < sbl && alloc != 0 && (!c || (nch2 && 6'(sb) < bound)))
                need = q_cb;
            default: ;
        endcase
    end
    wire read_bit = need != 0 && available != 0;
    wire complete = read_bit && used + 1'b1 == need;
    assign in_ready = (st == SYNC && !header_ok) ||
                      ((st == SKIP || (need != 0 && available == 0)) && taken < fbytes);

    // Divide a grouped code by 3, 5 or 9. Each cycle shifts a quotient
    // bit into the bottom of w. After ten cycles the next digit is ready.
    logic [3:0] remainder, bit_no;
    wire [4:0] divisor = q_lm1[4:0] + 1'b1;
    wire [4:0] dividend = {remainder, w[9]};
    wire quotient_bit = dividend >= divisor;
    wire [4:0] digit = quotient_bit ? dividend - divisor : dividend;

    // ---- The multiplier, a product a clock.
    logic signed [26:0] mul_a, mul_b;
    logic signed [53:0] prod;
    always_ff @(posedge clk) prod <= mul_a * mul_b;

    // ---- Requantisation: n R, then v M.
    logic [2:0]         rq;                  // its step
    // (x + 2^(n-1)) >>> n = ((x >>> (n-1)) + 1) >>> 1, also
    // for negative x. The first product fits in 44 signed bits. The
    // second always drops at least 24 bits before rounding.
    logic signed [43:0] norm;
    logic [4:0] shifts;
    wire signed [26:0] rq_v = $signed(norm[27:1] + 27'(norm[0]));
    logic [5:0]         rq_i;                // the scale factor index
    logic [4:0]         rq_q;
    logic [1:0]         rq_j;
    always_comb begin
        rq_q = 5'(rq_i / 6'd3);
        rq_j = 2'(rq_i - 6'(rq_q) * 6'd3);
    end

    // ---- The subband samples: S[c][k][sb], in 2^-24.
    logic signed [26:0] smem [256];
    logic        s_we;
    logic [7:0]  s_waddr, s_raddr;
    logic signed [26:0] s_wdata, s_q;
    always_ff @(posedge clk) begin
        if (s_we) smem[s_waddr] <= s_wdata;
        s_q <= smem[s_raddr];
    end

    // ---- V: two channels of 1024, in 2^-20, and the window.
    logic signed [26:0] vmem [2048];
    logic        v_we;
    logic [10:0] v_waddr, v_raddr;
    logic signed [26:0] v_wdata, v_q;
    always_ff @(posedge clk) begin
        if (v_we) vmem[v_waddr] <= v_wdata;
        v_q <= vmem[v_raddr];
    end
    logic [9:0]  base [2];                   // each channel's V(0)'s place (it moves only as the channel is synthesised)
    logic [6:0]  cos_n;
    logic [8:0]  win_n;
    logic signed [26:0] cos_q;
    logic signed [17:0] win_q;
    always_ff @(posedge clk) begin cos_q <= COS[cos_n]; win_q <= WINDOW[win_n]; end

    // ---- The products' pipeline in the synthesis: issued (the memories read), multiplied, summed.
    logic       p1, p2, p3, f1, f2, l1, l2, l3;   // valid, first and last of a sum
    logic [5:0] t1, t2, t3;                       // the sum's i (MAT) or j (WIN)
    logic       mac_win;                          // the window's sums, not the matrix's
    logic signed [57:0] acc;
    logic [5:0] mi;                               // MAT: i; WIN: j
    logic [4:0] mk;                               // MAT: k of the sum; WIN: the product (0-15)
    logic [6:0] mn, mstep;                        // MAT: the cosine's n and its step
    (* ramstyle = "MLAB, no_rw_check" *) logic signed [15:0] obuf_l [32], obuf_r [32];
    logic [4:0] oj;                               // PUSH: the sample

    function automatic logic signed [15:0] saturate(input logic signed [53:0] r);
        return r > 54'sd32767 ? 16'sd32767 : r < -54'sd32768 ? -16'sd32768 : 16'(r);
    endfunction

    // The multiplier's operands. (n = 2c - (L - 1), -65534..65536)
    wire signed [17:0] rq_n = $signed({1'b0, code[k], 1'b0}) - $signed({1'b0, q_lm1});
    always_comb begin
        if (st == REQ && rq == 3'd0) begin mul_a = 27'(rq_n); mul_b = $signed(q_r); end
        else if (st == REQ) begin mul_a = rq_v; mul_b = mant_of(rq_j); end
        else if (mac_win) begin mul_a = v_q; mul_b = 27'(win_q); end
        else begin mul_a = s_q; mul_b = cos_q; end
    end

    // The read addresses.
    always_comb begin
        s_raddr = {c, k, mk};
        cos_n = mn;
        // WIN: the product t = mk[3:0], i = t >> 1, the half t & 1.
        v_raddr = {c, base[c] + {mk[3:1], 7'd0} + (mk[0] ? 10'd96 : 10'd0) + 10'(mi[4:0])};
        win_n = {mk[3:1], 6'd0} + (mk[0] ? 9'd32 : 9'd0) + 9'(mi[4:0]);
    end

    always_ff @(posedge clk) begin
        logic signed [53:0] r;
        s_we <= 1'b0; v_we <= 1'b0; frame_start <= 1'b0;
        if (need != 0 && available == 0 && (taken >= fbytes || in_valid)) begin
            bits <= taken < fbytes ? in_data : 8'd0;
            available <= 8;
            if (taken < fbytes) taken <= taken + 1'b1;
        end else if (read_bit) begin
            bits <= {bits[6:0], 1'b0};
            available <= available - 1'b1;
            used <= complete ? 0 : used + 1'b1;
            field <= complete ? 0 : value[14:0];
        end

        // The products: summed, and each sum's end written.
        p2 <= p1; f2 <= f1; l2 <= l1; t2 <= t1;
        p3 <= p2; l3 <= l2; t3 <= t2;
        if (p2) acc <= f2 ? 58'(prod) : acc + 58'(prod);
        if (p3 && l3) begin
            if (!mac_win) begin
                r = 54'((acc + 58'sd268435456) >>> 29);
                v_we <= 1'b1; v_waddr <= {c, base[c] + 10'(t3)};
                v_wdata <= r > 54'sd67108863 ? 27'sd67108863 : r < -54'sd67108864 ? -27'sd67108864 : 27'(r);
            end else begin
                r = 54'((acc + 58'sd1048576) >>> 21);
                if (c) obuf_r[t3[4:0]] <= saturate(r);
                else   obuf_l[t3[4:0]] <= saturate(r);
            end
        end
        p1 <= 1'b0;

        unique case (st)
            CLEAR: begin
                v_we <= 1'b1; v_waddr <= v_waddr + 11'd1; v_wdata <= '0;
                if (v_waddr == 11'd2046) begin st <= SYNC; hcnt <= '0; end
            end
            SYNC: if (header_ok) begin
                // (the header's 32 bits: sync, ID, layer, protection; bit rate, sampling, padding, private; mode, extension, ...)
                logic [9:0] per;
                frame_start <= 1'b1;
                nch2 <= hw[7:6] != 2'd3;
                per = hw[7:6] == 2'd3 ? kbps_of(hw[15:12]) : kbps_of(hw[15:12]) >> 1;
                cd <= per <= 10'd48;
                sbl <= per <= 10'd48 ? (hw[11:10] == 2'd2 ? 5'd12 : 5'd8) : per <= 10'd80 ? 5'd27 : hw[11:10] == 2'd1 ? 5'd27 : 5'd30;
                bound <= hw[7:6] == 2'd1 ? {2'd0, hw[5:4], 2'd0} + 6'd4 : 6'd32;
                fbytes <= bytes_of(hw[11:10], hw[15:12]) + 11'(hw[9]);
                out_rate <= hw[11:10];
                taken <= 11'd4; field <= '0; used <= '0; available <= '0;
                c <= 1'b0; sb <= '0;
                st <= hw[16] ? ALLOC : CRC;
            end else if (in_valid) begin
                hw <= {hw[23:0], in_data};
                if (hcnt != 3'd4) hcnt <= hcnt + 3'd1;
            end
            CRC: if (complete) st <= ALLOC;
            ALLOC: if (complete) begin
                logic [3:0] a;
                a = value[3:0];
                alloc_mem[sb] <= {
                    (c || 6'(sb) >= bound) ? a : alloc_rd[7:4],
                    (!c)                   ? a : alloc_rd[3:0]
                };
                if (!c && nch2 && 6'(sb) < bound) c <= 1'b1;
                else begin
                    c <= 1'b0; sb <= sb + 5'd1;
                    if (sb + 5'd1 == sbl) begin sb <= '0; st <= SCFSI; end
                end
            end
            SCFSI: if (alloc == 0 || complete) begin
                if (complete) scf_mem[slot] <= {value[1:0], scf_rd[17:0]};
                if (!c && nch2) c <= 1'b1;
                else begin
                    c <= 1'b0; sb <= sb + 5'd1;
                    if (sb + 5'd1 == sbl) begin sb <= '0; ph <= '0; st <= SCF; end
                end
            end
            SCF: if (alloc == 0 || complete) begin
                logic done;
                logic [5:0] v6;
                v6 = value[5:0];
                done = 1'b1;
                if (alloc != 4'd0) begin
                    // Selection 0 sends all three. Selection 2 sends one.
                    // Selections 1 and 3 repeat the first and last respectively.
                    logic [5:0] n_scf0, n_scf1, n_scf2;
                    done = cur_scfsi == 0 ? ph == 2 : cur_scfsi == 2 || ph == 1;
                    n_scf0 = (ph == 0) ? v6 : scf_rd[5:0];
                    n_scf1 = ((cur_scfsi == 1 || cur_scfsi == 2) ? ph == 0 : ph == 1) ? v6 : scf_rd[11:6];
                    n_scf2 = done ? v6 : scf_rd[17:12];
                    scf_mem[slot] <= {cur_scfsi, n_scf2, n_scf1, n_scf0};
                end
                ph <= done ? 2'd0 : ph + 2'd1;
                if (done) begin
                    if (!c && nch2) c <= 1'b1;
                    else begin
                        c <= 1'b0; sb <= sb + 5'd1;
                        if (sb + 5'd1 == sbl) begin sb <= '0; gr <= '0; st <= CODES; end
                    end
                end
            end
            // A granule: each subband of each channel, its three codes, then their samples.
            CODES: begin
                if (c && !nch2) begin                // (one channel: nothing for the second)
                    c <= 1'b0; sb <= sb + 5'd1;
                    if (sb == 5'd31) begin k <= '0; c <= 1'b0; st <= SYN; end
                end else if (sb >= sbl || alloc == 4'd0) begin   // nothing sent: zeros
                    s_we <= 1'b1; s_waddr <= {c, ph, sb}; s_wdata <= '0;
                    ph <= ph + 2'd1;
                    if (ph == 2'd2) begin
                        ph <= '0;
                        if (!c) c <= 1'b1;
                        else begin c <= 1'b0; sb <= sb + 5'd1; if (sb == 5'd31) begin k <= '0; st <= SYN; end end
                    end
                end else if (c && 6'(sb) >= bound) begin    // the second channel past the bound: the first's codes
                    k <= '0; rq <= '0; rq_i <= scale; st <= REQ;
                end else if (complete) begin
                    if (q_grp) begin
                        w <= value[9:0]; remainder <= '0; bit_no <= 9;
                        ph <= '0; st <= DIGITS;
                    end else begin
                        code[ph] <= value;
                        ph <= ph + 2'd1;
                        if (ph == 2'd2) begin ph <= '0; k <= '0; rq <= '0; rq_i <= scale; st <= REQ; end
                    end
                end
            end
            DIGITS: begin
                w <= {w[8:0], quotient_bit};
                if (bit_no != 0) begin
                    remainder <= digit[3:0];
                    bit_no <= bit_no - 1'b1;
                end else begin
                    code[ph] <= 16'(digit);
                    remainder <= '0;
                    bit_no <= 9;
                    ph <= ph + 1'b1;
                    if (ph == 2) begin ph <= '0; k <= '0; rq <= '0; rq_i <= scale; st <= REQ; end
                end
            end
            // Reuse a single serial rounder for both products. Even
            // the longest pair takes at most 15 + 21 shift clocks.
            REQ: begin
                if (rq == 0) rq <= 1;
                else if (rq == 1) begin
                    norm <= prod[43:0];
                    shifts <= q_b - 1'b1;
                    rq <= 2;
                end else if (rq == 3) begin
                    norm <= 44'($signed(prod[53:24]));
                    shifts <= rq_q;
                    rq <= 4;
                end else if (shifts != 0) begin
                    norm <= norm >>> 1;
                    shifts <= shifts - 1'b1;
                end else if (rq == 2) rq <= 3;
                else begin
                    s_we <= 1'b1; s_waddr <= {c, k, sb}; s_wdata <= rq_v;
                    rq <= '0;
                    k <= k + 2'd1;
                    if (k == 2'd2) begin
                        k <= '0; st <= CODES;
                        if (!c) c <= 1'b1;
                        else begin c <= 1'b0; sb <= sb + 5'd1; if (sb == 5'd31) st <= SYN; end
                    end
                end
            end
            // The synthesis of sample k of the granule: V moved on, then each channel's matrix and window.
            SYN: begin
                base[0] <= base[0] - 10'd64;
                mi <= '0; mk <= '0; mn <= 7'd16; mstep <= 7'd32; mac_win <= 1'b0;
                st <= MAT;
            end
            MAT: begin
                p1 <= 1'b1; f1 <= mk == 5'd0; l1 <= mk == 5'd31; t1 <= mi;
                mk <= mk + 5'd1; mn <= mn + mstep;
                if (mk == 5'd31) begin
                    mi <= mi + 6'd1; mn <= 7'(mi) + 7'd17; mstep <= (7'(mi) + 7'd17) << 1;
                    if (mi == 6'd63) st <= MAT_DRAIN;
                end
            end
            MAT_DRAIN: if (!p1 && !p2 && !p3 && !v_we) begin mi <= '0; mk <= '0; mac_win <= 1'b1; st <= WIN; end
            WIN: begin
                p1 <= 1'b1; f1 <= mk[3:0] == 4'd0; l1 <= mk[3:0] == 4'd15; t1 <= mi;
                mk <= {1'b0, mk[3:0] + 4'd1};
                if (mk[3:0] == 4'd15) begin
                    mi <= mi + 6'd1;
                    if (mi == 6'd31) st <= WIN_DRAIN;
                end
            end
            WIN_DRAIN: if (!p1 && !p2 && !p3) begin
                mi <= '0; mk <= '0; mn <= 7'd16; mstep <= 7'd32; mac_win <= 1'b0;
                if (!c && nch2) begin c <= 1'b1; base[1] <= base[1] - 10'd64; st <= MAT; end
                else begin c <= 1'b0; oj <= '0; st <= PUSH; end
            end
            PUSH: if (out_ready) begin
                oj <= oj + 5'd1;
                if (oj == 5'd31) begin
                    k <= k + 2'd1;
                    if (k != 2'd2) st <= SYN;
                    else begin
                        k <= '0; gr <= gr + 4'd1; sb <= '0; c <= 1'b0; ph <= '0;
                        st <= gr == 4'd11 ? SKIP : CODES;
                    end
                end
            end
            SKIP: begin
                if (in_valid && taken < fbytes) taken <= taken + 11'd1;
                if (taken >= fbytes || (in_valid && taken + 11'd1 >= fbytes)) begin st <= SYNC; hcnt <= '0; end
            end
            default: st <= CLEAR;
        endcase
        if (reset) begin
            st <= CLEAR; v_waddr <= 11'h7FF; v_we <= 1'b0; s_we <= 1'b0; base[0] <= '0; base[1] <= '0; hcnt <= '0; available <= '0; used <= '0; field <= '0;
            taken <= '0; fbytes <= '0; p1 <= 1'b0; p2 <= 1'b0; p3 <= 1'b0; mac_win <= 1'b0; frame_start <= 1'b0; out_rate <= '0;
            c <= 1'b0; sb <= '0; ph <= '0; k <= '0; gr <= '0;
        end
    end
    assign out_valid = st == PUSH;
    assign out_left = obuf_l[oj];
    assign out_right = nch2 ? obuf_r[oj] : obuf_l[oj];
endmodule
