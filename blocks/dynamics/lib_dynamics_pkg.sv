// -----------------------------------------------------------------------------
// lib_dynamics_pkg.sv
//
// The dynamics block's stated numbers (docs/writing_a_block.md), in one place,
// so the block, its binding, its TB and whatever composes it agree. The
// formats are the reference model's (model/dynamics.py; chosen by FPGAmixer
// docs/dynamics_proposal_2026-11-22.md sec. 9):
//   levels, t, hw, rho, hyst, makeup, the reduction   LF = 16 fraction bits (log2 units)
//   s, inv2w                                          SF = 12
//   the ballistic state y                             YF = 32 (40-bit word)
//   alpha words                                       {sh 6, mant 17}
//   the key high-pass                                 27-bit signals; g 21, a1 and k 16
//                                                     fraction bits; remainders 21/16/21
//   log2 / exp2                                       128 linear segments (LOG_TAB, EXP_TAB,
//                                                     the model's tables, checked by
//                                                     model/dyn_vectors.py)
//
// ----- Coefficients: two entries per slot, one read port -----
// A word = NL = 11 lanes of CW = 23 bits; word 2s = entry A (read in pass 1),
// word 2s+1 = entry B (pass 2); register index = word * NL + lane.
//   entry A: lanes 0..6 unused (0), 7 ctl {link 5, hpf_on 1, mode 2},
//            8 hpf_g, 9 hpf_a1, 10 hpf_k
//   entry B: 0 t, 1 s, 2 hw, 3 inv2w, 4 rho, 5 hyst, 6 makeup,
//            7 a_inc, 8 a_dec, 9 hold, 10 unused (0)
// Lanes 7..10 hold words that must not glide (NOSMOOTH_LANES for a
// coef_smooth on the port); lanes 0..6 are smoothed, and in entry A they
// stay 0. Signed words are stored sign-extended to CW bits; a_inc, a_dec,
// hold and ctl are unsigned.
//
// ----- Schedule (the block's header has the picture) -----
// t = 0: the input's last beat (coef_swap). Pass 1 issues slot s at t = 1 + s;
// its level is registered P1_LAT cycles later and written to the slot
// buffers at the end of that cycle. Pass 2 issues slot s at t = T2 + s and
// its output is valid P2_LAT cycles later.
// -----------------------------------------------------------------------------
package lib_dynamics_pkg;

    localparam int SW  = 24;              // the stream's samples
    localparam int CW  = 23;              // a coefficient lane
    localparam int NL  = 11;              // lanes per word
    localparam int LF  = 16;
    localparam int SF  = 12;
    localparam int YF  = 32;
    localparam int YW  = 40;              // the ballistic state's word
    localparam int AMB = 17;              // an alpha word's mantissa bits
    localparam int HSB = 27;              // the key high-pass's signals and states
    localparam int HGF = 21, HAF = 16, HKF = 16;
    localparam int TAB = 7;               // 128 segments
    localparam int HOLDW = 17;
    localparam int LW  = 24;              // a level / log2-domain value, signed

    localparam int COMP = 0, EXP = 1, GATE = 2;

    // lanes
    localparam int LA_CTL = 7, LA_HG = 8, LA_HA1 = 9, LA_HK = 10;
    localparam int LB_T = 0, LB_S = 1, LB_HW = 2, LB_INV2W = 3, LB_RHO = 4, LB_HYST = 5,
                   LB_MAKEUP = 6, LB_AINC = 7, LB_ADEC = 8, LB_HOLD = 9;
    localparam logic [NL-1:0] NOSMOOTH_LANES = 11'b111_1000_0000;

    localparam logic signed [LW-1:0] L_MIN = -(24 <<< LF);
    localparam logic signed [LW-1:0] C_MIN = -(24 <<< LF);
    localparam logic signed [LW-1:0] C_MAX = (4 <<< LF) - 1;

    localparam int P1_LAT = 16;           // pass 1: issue -> the level registered
    localparam int P2_LAT = 18;           // pass 2: issue -> the output valid

    function automatic int t2(input int s);              // pass 2's first issue
        return s + P1_LAT + 1;
    endfunction
    function automatic int lat_first(input int s);
        return t2(s) + P2_LAT;
    endfunction
    function automatic int lat_last(input int s);
        return t2(s) + (s - 1) + P2_LAT;
    endfunction

    // Whether the block keeps up with frames frame_cycles apart: a frame's run
    // is done before the next frame's last beat, and the input and key
    // buffers have been read (pass 2 reads slot j at T2 + j) before the next
    // frame's beat for slot j can arrive (no earlier than frame - s + 1 + j).
    function automatic bit fits(input int s, input int frame_cycles);
        return s >= 1 && s <= 32 && lat_last(s) + 2 <= frame_cycles
            && t2(s) + s <= frame_cycles;
    endfunction

    // the register index of (slot, entry 0 = A / 1 = B, lane)
    function automatic int coef_index(input int slot, input int entry, input int lane);
        return (2 * slot + entry) * NL + lane;
    endfunction

    // log2(1 + i/128) and 2^(i/128), 16 fraction bits (model/dynamics.py)
    localparam logic [17:0] LOG_TAB [129] = '{
        18'd0, 18'd736, 18'd1466, 18'd2190, 18'd2909, 18'd3623, 18'd4331, 18'd5034,
        18'd5732, 18'd6425, 18'd7112, 18'd7795, 18'd8473, 18'd9146, 18'd9814, 18'd10477,
        18'd11136, 18'd11791, 18'd12440, 18'd13086, 18'd13727, 18'd14363, 18'd14996, 18'd15624,
        18'd16248, 18'd16868, 18'd17484, 18'd18096, 18'd18704, 18'd19308, 18'd19909, 18'd20505,
        18'd21098, 18'd21687, 18'd22272, 18'd22854, 18'd23433, 18'd24007, 18'd24579, 18'd25146,
        18'd25711, 18'd26272, 18'd26830, 18'd27384, 18'd27936, 18'd28484, 18'd29029, 18'd29571,
        18'd30109, 18'd30645, 18'd31178, 18'd31707, 18'd32234, 18'd32758, 18'd33279, 18'd33797,
        18'd34312, 18'd34825, 18'd35334, 18'd35841, 18'd36346, 18'd36847, 18'd37346, 18'd37842,
        18'd38336, 18'd38827, 18'd39316, 18'd39802, 18'd40286, 18'd40767, 18'd41246, 18'd41722,
        18'd42196, 18'd42667, 18'd43137, 18'd43603, 18'd44068, 18'd44530, 18'd44990, 18'd45448,
        18'd45904, 18'd46357, 18'd46809, 18'd47258, 18'd47705, 18'd48150, 18'd48593, 18'd49034,
        18'd49472, 18'd49909, 18'd50344, 18'd50776, 18'd51207, 18'd51636, 18'd52063, 18'd52488,
        18'd52911, 18'd53332, 18'd53751, 18'd54169, 18'd54584, 18'd54998, 18'd55410, 18'd55820,
        18'd56229, 18'd56635, 18'd57040, 18'd57443, 18'd57845, 18'd58245, 18'd58643, 18'd59039,
        18'd59434, 18'd59827, 18'd60219, 18'd60609, 18'd60997, 18'd61384, 18'd61769, 18'd62152,
        18'd62534, 18'd62915, 18'd63294, 18'd63671, 18'd64047, 18'd64421, 18'd64794, 18'd65166,
        18'd65536
    };
    localparam logic [17:0] EXP_TAB [129] = '{
        18'd65536, 18'd65892, 18'd66250, 18'd66609, 18'd66971, 18'd67335, 18'd67700, 18'd68068,
        18'd68438, 18'd68809, 18'd69183, 18'd69558, 18'd69936, 18'd70316, 18'd70698, 18'd71082,
        18'd71468, 18'd71856, 18'd72246, 18'd72638, 18'd73032, 18'd73429, 18'd73828, 18'd74229,
        18'd74632, 18'd75037, 18'd75444, 18'd75854, 18'd76266, 18'd76680, 18'd77096, 18'd77515,
        18'd77936, 18'd78359, 18'd78785, 18'd79212, 18'd79642, 18'd80075, 18'd80510, 18'd80947,
        18'd81386, 18'd81828, 18'd82273, 18'd82719, 18'd83169, 18'd83620, 18'd84074, 18'd84531,
        18'd84990, 18'd85451, 18'd85915, 18'd86382, 18'd86851, 18'd87322, 18'd87796, 18'd88273,
        18'd88752, 18'd89234, 18'd89719, 18'd90206, 18'd90696, 18'd91188, 18'd91684, 18'd92181,
        18'd92682, 18'd93185, 18'd93691, 18'd94200, 18'd94711, 18'd95226, 18'd95743, 18'd96263,
        18'd96785, 18'd97311, 18'd97839, 18'd98370, 18'd98905, 18'd99442, 18'd99982, 18'd100524,
        18'd101070, 18'd101619, 18'd102171, 18'd102726, 18'd103283, 18'd103844, 18'd104408, 18'd104975,
        18'd105545, 18'd106118, 18'd106694, 18'd107274, 18'd107856, 18'd108442, 18'd109031, 18'd109623,
        18'd110218, 18'd110816, 18'd111418, 18'd112023, 18'd112631, 18'd113243, 18'd113858, 18'd114476,
        18'd115098, 18'd115723, 18'd116351, 18'd116983, 18'd117618, 18'd118257, 18'd118899, 18'd119544,
        18'd120194, 18'd120846, 18'd121502, 18'd122162, 18'd122825, 18'd123492, 18'd124163, 18'd124837,
        18'd125515, 18'd126197, 18'd126882, 18'd127571, 18'd128263, 18'd128960, 18'd129660, 18'd130364,
        18'd131072
    };

endpackage
