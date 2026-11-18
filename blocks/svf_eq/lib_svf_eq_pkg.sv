// -----------------------------------------------------------------------------
// lib_svf_eq_pkg.sv
//
// The parametric EQ's stated numbers (docs/writing_a_block.md), in one place,
// so the block, its binding, its TB and whatever composes it agree. The
// formats are the reference model's EQ_FMT (model/svf_eq.py; chosen by
// FPGAmixer docs/eq_proposal_2026-11-17.md sec. 5):
//   signals and states  SIG = 35 bits: DF = 27 fraction, HB = 7 headroom
//   a1, a2, a3          CW = 26 bits: AF = 24 fraction
//   m0, m1, m2          CW = 26 bits (their values fit 25: MF = 18 fraction,
//                       6 integer bits)
//   error feedback      remainders of AF bits (EW = 24), one per state sum
//
// ----- Schedule (the block's header has the picture) -----
// Lane 0 runs bands 0, 2, ..., lane 1 bands 1, 3, ...; each issues one
// section per cycle. Band pair p of slot s: lane 0 at t = 1 + p*T + s, lane
// 1 at t = 1 + D1 + p*T + s, t counted from the input's last beat (t = 0).
//   LANE_LAT   issue -> the section's result registered
//   D1         lane 1's offset: a result is readable the cycle after it is
//              written, so lane 1 reads lane 0's band-2p result in time
//   period(S)  T = max(S, 2*LANE_LAT + 2): lane 0's next band reads lane 1's
//   lat_last   the last output beat, cycles after the last input beat
// -----------------------------------------------------------------------------
package lib_svf_eq_pkg;

    localparam int DF  = 27;
    localparam int HB  = 7;
    localparam int SIG = 1 + HB + DF;     // 35
    localparam int AF  = 24;
    localparam int MF  = 18;
    localparam int CW  = 26;
    localparam int EW  = AF;              // a remainder: [-2^(AF-1), 2^(AF-1))
    localparam int NC  = 6;               // coefficients per section: a1 a2 a3 m0 m1 m2
    localparam int SW  = 24;              // the stream's samples

    // The flat section (model: quantize(IDENTITY, EQ_FMT)): a peak at 0 dB;
    // m = (1, 0, 0) makes the output the input exactly, whatever the a's.
    localparam logic signed [CW-1:0] A1_FLAT = 26'sd15681995;
    localparam logic signed [CW-1:0] A2_FLAT = 26'sd1027852;
    localparam logic signed [CW-1:0] A3_FLAT = 26'sd67369;
    localparam logic signed [CW-1:0] M0_ONE  = 26'sd262144;     // 1.0 = 2^MF

    localparam int MUL_PIPE = 4;          // operands registered -> sum registered
    localparam int LANE_LAT = 1 + 1 + MUL_PIPE + 1 + MUL_PIPE + 1;   // 12
    localparam int D1       = LANE_LAT + 1;

    function automatic int period(input int s);
        return (s > 2 * LANE_LAT + 2) ? s : 2 * LANE_LAT + 2;
    endfunction

    // the last output beat (lane 1, the last band pair, slot S-1), cycles
    // after the last input beat: its issue, LANE_LAT to the result, one more
    // for the output's 24-bit rounding register
    function automatic int lat_last(input int s, input int b);
        return 1 + D1 + (b / 2 - 1) * period(s) + (s - 1) + LANE_LAT + 1;
    endfunction
    // ... and the first (slot 0)
    function automatic int lat_first(input int s, input int b);
        return lat_last(s, b) - (s - 1);
    endfunction

    // Whether the block keeps up with frames frame_cycles apart: a frame's
    // processing (its last state write, one cycle after the last result) is
    // done before the next frame's last input beat starts the next one, and
    // band 0 has read the input buffer before the next frame's beats arrive.
    function automatic bit fits(input int s, input int b, input int frame_cycles);
        return s >= 1 && b >= 2 && (b % 2) == 0 && lat_last(s, b) + 2 <= frame_cycles
            && 1 + s <= frame_cycles - s;
    endfunction

    // the coefficient register index of (slot, band, j); j = 0..5: a1 a2 a3 m0 m1 m2
    function automatic int coef_index(input int slot, input int band, input int j, input int b);
        return (slot * b + band) * NC + j;
    endfunction

endpackage
