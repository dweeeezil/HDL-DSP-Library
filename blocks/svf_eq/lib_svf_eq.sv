// -----------------------------------------------------------------------------
// lib_svf_eq.sv
//
// A parametric EQ for S channels (slots), B bands each in series, every band
// a TPT state-variable section (Simper's linear trapezoidal SVF). The
// reference model, bit for bit, is model/svf_eq.py FixedBand with EQ_FMT;
// the design and its numbers: FPGAmixer docs/eq_proposal_2026-11-17.md.
//
// ----- Function (per band; lib_svf_eq_pkg has the formats) -----
//   v3 = sat(v0 - ic2)
//   s1 = a1 ic1 + a2 v3 + e1        s2 = a2 ic1 + a3 v3 + e2     (exact)
//   q  = rnd(s, AF): (s + 2^(AF-1)) >>> AF;  e = s - (q << AF)  (error feedback)
//   v1 = sat(q1)                    v2 = sat(ic2 + q2)
//   ic1 = sat(2 v1 - ic1)           ic2 = sat(2 v2 - ic2)
//   out = sat(rnd(m0 v0 + m1 v1 + m2 v2, MF))
// The input sample enters with DF - 23 more fraction bits; the last band's
// output leaves rounded to 24 bits and saturated. m = (1, 0, 0) is exact
// identity whatever the states hold (a flat or bypassed band: the server's).
//
// ----- Streams (docs/stream_contract.md) -----
// In: channels (slots) 0 .. S-1, ascending, once per frame; the last beat
// (slot S-1) starts the frame's run. Out: slots 0 .. S-1, one per cycle,
// ascending, from lat_first to lat_last cycles after the input's last beat.
//
// ----- Coefficients (docs/coefficient_contract.md) -----
// Two read ports (one per lane), on ONE bank: coef_bank_ram with LANES = 6
// (a word = a section's a1 a2 a3 m0 m1 m2, lane j at [j*CW +: CW]) and
// PORTS = 2. Word address = slot * B + band; register index (the bank's,
// the server's) = word * 6 + j.
//   coef_rd[l]: lane l's real reads, each word exactly once per frame (a
//               coef_smooth on each port: the lanes read disjoint words)
//   coef_swap : the input's last beat: the frame's reads all come after it
//   smoothing : safe (the a form stays stable on every glide; the study)
//
// ----- Schedule (lib_svf_eq_pkg) -----
// t = 0: the input's last beat. Lane 0 runs bands 0, 2, ...: band 2p of
// slot s issued at t = 1 + p*T + s, reading the input (p = 0) or lane 1's
// last result for that slot. Lane 1 runs bands 1, 3, ...: band 2p + 1 of
// slot s at t = 1 + D1 + p*T + s, reading lane 0's. Results pass through two
// slot-indexed buffers; lane 1's last band is the output stream itself.
// Each lane, per section, LANE_LAT = 12 cycles:
//   c      issue: coefficient, state and sample reads (registered)
//   c+1    v3 = v0 - ic2; the multiplier operands registered
//   c+2..5 a1 ic1, a2 v3, a2 ic1, a3 v3: two DSP-style pipeline stages, the
//          sums (+ the remainders), registered twice
//   c+6    rounding, remainders, v1, v2, the new states (written at c+7)
//   c+7..10 m0 v0 + m1 v1 + m2 v2, the same way
//   c+11   rounded and saturated: the section's result, valid in c+12
//
// ----- Resources -----
// Per lane: 4 multiplies 26 x 35 and 3 multiplies 26 x 35 (the m's fit 25):
// 14 DSP48E2 expected (2 each); the states (ic1, ic2, e1, e2: 118 bits) of
// S * B / 2 sections in RAM; three S-word sample buffers.
// -----------------------------------------------------------------------------
module lib_svf_eq
    import lib_svf_eq_pkg::*;
#(
    parameter int S = 32,          // slots (channels)
    parameter int B = 8,           // bands per slot (even)
    localparam int SLW = (S > 1) ? $clog2(S) : 1,
    localparam int CAW = $clog2(S * B),            // coefficient word address
    localparam int T   = period(S),
    localparam int NW  = (T > 1) ? $clog2(T) + 1 : 2,
    localparam int PW  = (B / 2 > 1) ? $clog2(B / 2) : 1,
    localparam int STW = $clog2(S * (B / 2))       // state address
) (
    input  logic                    mclk,
    input  logic                    rst_n,

    // ----- input stream -----
    input  logic                    in_valid,
    input  logic [SLW-1:0]          in_ch,
    input  logic [SW-1:0]           in_data,

    // ----- coefficient read ports (lane l at [l*...]) -----
    output logic [2*CAW-1:0]        coef_addr,
    output logic [1:0]              coef_rd,
    output logic                    coef_swap,
    input  logic [2*NC*CW-1:0]      coef_data,

    // ----- output stream -----
    output logic                    out_valid,
    output logic [SLW-1:0]          out_ch,
    output logic [SW-1:0]           out_data,

    output logic                    err_o      // a frame's last beat while the last run still goes
);

    generate
        if (!fits(S, B, 256))
            $error("lib_svf_eq: %0d slots x %0d bands don't fit a 256-cycle frame (lat_last %0d)",
                   S, B, lat_last(S, B));
        if (S * (B / 2) != 2 ** STW || S * B != 2 ** CAW)
            $error("lib_svf_eq: S (%0d) and B (%0d) must be powers of two", S, B);
    endgenerate

    localparam logic signed [SIG-1:0] SMAX = {1'b0, {(SIG-1){1'b1}}};
    localparam logic signed [SIG-1:0] SMIN = {1'b1, {(SIG-1){1'b0}}};

    function automatic logic signed [SIG-1:0] sat_sig(input logic signed [63:0] x);
        if (x > 64'(SMAX)) return SMAX;
        if (x < 64'(SMIN)) return SMIN;
        return x[SIG-1:0];
    endfunction

    function automatic logic signed [SW-1:0] to_24(input logic signed [SIG-1:0] v);
        logic signed [SIG:0] r;
        r = ($signed({v[SIG-1], v}) + (1 <<< (DF - 24))) >>> (DF - 23);
        if (r > 2 ** (SW - 1) - 1) return {1'b0, {(SW-1){1'b1}}};
        if (r < -(2 ** (SW - 1)))  return {1'b1, {(SW-1){1'b0}}};
        return r[SW-1:0];
    endfunction

    // ===== the frame's start, the input buffer =====
    wire last_beat = in_valid && (in_ch == SLW'(S - 1));
    assign coef_swap = last_beat;

    // The raw samples; widened to SIG bits as band 0 reads them. NOT stored
    // widened: Vivado 2026.1 synthesis trims a RAM of sign-extended, shifted
    // words to 30 bits and loses the sign extension (a negative sample read
    // back as a large positive one: +full scale out). XSim is right, the
    // netlist wrong; found on the board 2026-11-18 (FPGAmixer
    // docs/eq_proposal_2026-11-17.md sec. 7.7), caught since by the
    // netlist run (scripts/netsim.ps1).
    logic [SW-1:0] in_buf [S];
    always_ff @(posedge mclk)
        if (in_valid) in_buf[in_ch] <= in_data;
    function automatic logic signed [SIG-1:0] widen(input logic [SW-1:0] x);
        return SIG'($signed(x)) <<< (DF - 23);
    endfunction

    // ===== lane 0's schedule; lane 1's is the same, D1 cycles later =====
    logic           run;
    logic [NW-1:0]  n;
    logic [PW-1:0]  p;
    logic           iss [2];
    logic [SLW-1:0] iss_s [2];
    logic [PW-1:0]  iss_p [2];

    always_ff @(posedge mclk) begin
        if (!rst_n) begin
            run <= 1'b0; n <= '0; p <= '0; err_o <= 1'b0;
        end else begin
            err_o <= last_beat && run;
            if (last_beat) begin
                run <= 1'b1; n <= '0; p <= '0;
            end else if (run) begin
                if (int'(n) == T - 1) begin
                    n <= '0;
                    if (int'(p) == B / 2 - 1) run <= 1'b0;
                    else p <= p + 1'b1;
                end else
                    n <= n + 1'b1;
            end
        end
    end
    assign iss[0]   = run && (int'(n) < S);
    assign iss_s[0] = SLW'(n);
    assign iss_p[0] = p;

    logic           d_v [D1];
    logic [SLW-1:0] d_s [D1];
    logic [PW-1:0]  d_p [D1];
    always_ff @(posedge mclk) begin
        d_v[0] <= rst_n && iss[0];
        d_s[0] <= iss_s[0];
        d_p[0] <= iss_p[0];
        for (int j = 1; j < D1; j++) begin
            d_v[j] <= rst_n && d_v[j-1];
            d_s[j] <= d_s[j-1];
            d_p[j] <= d_p[j-1];
        end
    end
    assign iss[1]   = d_v[D1-1];
    assign iss_s[1] = d_s[D1-1];
    assign iss_p[1] = d_p[D1-1];

    // ===== the inter-lane buffers =====
    logic signed [SIG-1:0] buf01 [S];          // lane 0's results, for lane 1
    logic signed [SIG-1:0] buf10 [S];          // lane 1's results, for lane 0
    logic                  res_v [2];
    logic [SLW-1:0]        res_s [2];
    logic [PW-1:0]         res_p [2];
    logic signed [SIG-1:0] res_d [2];

    always_ff @(posedge mclk) begin
        if (res_v[0]) buf01[res_s[0]] <= res_d[0];
        if (res_v[1] && int'(res_p[1]) != B / 2 - 1) buf10[res_s[1]] <= res_d[1];
    end

    // the output: lane 1's last band, rounded to 24 bits
    always_ff @(posedge mclk) begin
        out_valid <= rst_n && res_v[1] && int'(res_p[1]) == B / 2 - 1;
        out_ch    <= res_s[1];
        out_data  <= to_24(res_d[1]);
    end

    // ===== the lanes =====
    genvar gl;
    generate
        for (gl = 0; gl < 2; gl++) begin : g_lane
            // ----- issue (c): the reads -----
            wire [STW-1:0] st_a = STW'(int'(iss_p[gl]) * S + int'(iss_s[gl]));
            assign coef_addr[gl*CAW +: CAW] = CAW'(int'(iss_s[gl]) * B + 2 * int'(iss_p[gl]) + gl);
            assign coef_rd[gl] = iss[gl];

            logic [2*SIG+2*EW-1:0] st_mem [S * (B / 2)];
            initial for (int j = 0; j < S * (B / 2); j++) st_mem[j] = '0;
            logic [2*SIG+2*EW-1:0] st_q;
            logic signed [SIG-1:0] src_q;
            always_ff @(posedge mclk) begin
                st_q <= st_mem[st_a];
                if (gl == 0) src_q <= (iss_p[gl] == '0) ? widen(in_buf[iss_s[gl]]) : buf10[iss_s[gl]];
                else         src_q <= buf01[iss_s[gl]];
            end

            // control through the pipeline: k = cycles after issue
            logic           cv [LANE_LAT+1];
            logic [SLW-1:0] cs [LANE_LAT+1];
            logic [PW-1:0]  cp [LANE_LAT+1];
            assign cv[0] = iss[gl];
            assign cs[0] = iss_s[gl];
            assign cp[0] = iss_p[gl];
            always_ff @(posedge mclk)
                for (int k = 1; k <= LANE_LAT; k++) begin
                    cv[k] <= rst_n && cv[k-1];
                    cs[k] <= cs[k-1];
                    cp[k] <= cp[k-1];
                end

            // ----- c+1: unpack, v3, operands -----
            logic signed [SIG-1:0] ic1_1, ic2_1, v0_1;
            logic signed [EW-1:0]  e1_1, e2_1;
            logic signed [CW-1:0]  c_1 [NC];
            assign {ic1_1, ic2_1, e1_1, e2_1} = st_q;
            assign v0_1 = src_q;
            for (genvar j = 0; j < NC; j++) begin : g_c
                assign c_1[j] = coef_data[(gl*NC + j)*CW +: CW];
            end

            logic signed [SIG-1:0] o_ic1, o_ic2, o_v3, o_v0;
            logic signed [EW-1:0]  o_e1, o_e2;
            logic signed [CW-1:0]  o_c [NC];
            always_ff @(posedge mclk) begin
                o_ic1 <= ic1_1;  o_ic2 <= ic2_1;  o_v0 <= v0_1;
                o_v3  <= sat_sig(64'(v0_1) - 64'(ic2_1));
                o_e1  <= e1_1;   o_e2  <= e2_1;
                for (int j = 0; j < NC; j++) o_c[j] <= c_1[j];
            end

            // ----- c+2..c+5: the filter's products and sums -----
            logic signed [CW+SIG-1:0] pa1, pa2, pa3, pa4, pb1, pb2, pb3, pb4;
            logic signed [63:0]       sa1, sa2, sb1, sb2;
            logic signed [EW-1:0]     k_e1 [2], k_e2 [2];  // the remainders, two stages behind
            // carried alongside (4 stages)
            logic signed [SIG-1:0] k_ic1 [4], k_ic2 [4], k_v0 [4];
            logic signed [CW-1:0]  k_m [4][3];
            always_ff @(posedge mclk) begin
                pa1 <= o_c[0] * o_ic1;  pa2 <= o_c[1] * o_v3;
                pa3 <= o_c[1] * o_ic1;  pa4 <= o_c[2] * o_v3;
                pb1 <= pa1;  pb2 <= pa2;  pb3 <= pa3;  pb4 <= pa4;
                sa1 <= 64'(pb1) + 64'(pb2) + 64'(k_e1[1]);
                sa2 <= 64'(pb3) + 64'(pb4) + 64'(k_e2[1]);
                sb1 <= sa1;  sb2 <= sa2;
                k_ic1[0] <= o_ic1;  k_ic2[0] <= o_ic2;  k_v0[0] <= o_v0;
                for (int j = 0; j < 3; j++) k_m[0][j] <= o_c[3 + j];
                for (int s = 1; s < 4; s++) begin
                    k_ic1[s] <= k_ic1[s-1];  k_ic2[s] <= k_ic2[s-1];  k_v0[s] <= k_v0[s-1];
                    for (int j = 0; j < 3; j++) k_m[s][j] <= k_m[s-1][j];
                end
            end
            // the remainders join the sums at c+4 (two stages after the operands)
            always_ff @(posedge mclk) begin
                k_e1[0] <= o_e1;  k_e2[0] <= o_e2;
                k_e1[1] <= k_e1[0];  k_e2[1] <= k_e2[0];
            end

            // ----- c+6: rounding, remainders, the new states -----
            logic signed [63:0] t1, t2, q1, q2;
            logic signed [SIG-1:0] v1_n, v2_n;
            always_comb begin
                t1 = sb1 + (64'sd1 <<< (AF - 1));
                t2 = sb2 + (64'sd1 <<< (AF - 1));
                q1 = t1 >>> AF;
                q2 = t2 >>> AF;
                v1_n = sat_sig(q1);
                v2_n = sat_sig(64'(k_ic2[3]) + q2);
            end
            logic signed [SIG-1:0] s_v1, s_v2, s_ic1, s_ic2, s_v0;
            logic signed [EW-1:0]  s_e1, s_e2;
            logic signed [CW-1:0]  s_m [3];
            always_ff @(posedge mclk) begin
                s_v1  <= v1_n;
                s_v2  <= v2_n;
                s_ic1 <= sat_sig(2 * 64'(v1_n) - 64'(k_ic1[3]));
                s_ic2 <= sat_sig(2 * 64'(v2_n) - 64'(k_ic2[3]));
                s_e1  <= {~t1[AF-1], t1[AF-2:0]};     // (t mod 2^AF) - 2^(AF-1)
                s_e2  <= {~t2[AF-1], t2[AF-2:0]};
                s_v0  <= k_v0[3];
                for (int j = 0; j < 3; j++) s_m[j] <= k_m[3][j];
            end
            // the state write (c+7), at the address the section was read from
            logic [STW-1:0] w_a;
            assign w_a = STW'(int'(cp[7]) * S + int'(cs[7]));
            always_ff @(posedge mclk)
                if (cv[7]) st_mem[w_a] <= {s_ic1, s_ic2, s_e1, s_e2};

            // ----- c+7..c+10: the output mix -----
            logic signed [CW+SIG-1:0] pm0, pm1, pm2, pn0, pn1, pn2;
            logic signed [63:0]       sm, sn;
            always_ff @(posedge mclk) begin
                pm0 <= s_m[0] * s_v0;  pm1 <= s_m[1] * s_v1;  pm2 <= s_m[2] * s_v2;
                pn0 <= pm0;  pn1 <= pm1;  pn2 <= pm2;
                sm  <= 64'(pn0) + 64'(pn1) + 64'(pn2);
                sn  <= sm;
            end

            // ----- c+11: the section's result (valid in c+12) -----
            logic signed [SIG-1:0] r_d;
            always_ff @(posedge mclk)
                r_d <= sat_sig((sn + (64'sd1 <<< (MF - 1))) >>> MF);
            assign res_v[gl] = cv[LANE_LAT];
            assign res_s[gl] = cs[LANE_LAT];
            assign res_p[gl] = cp[LANE_LAT];
            assign res_d[gl] = r_d;
        end
    endgenerate

endmodule
