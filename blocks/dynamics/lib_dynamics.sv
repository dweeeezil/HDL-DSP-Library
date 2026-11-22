// -----------------------------------------------------------------------------
// lib_dynamics.sv
//
// Dynamics for S channels (slots): each slot a compressor, expander or gate,
// with a key input (sidechain), a key high-pass, and detectors linked by
// group. The reference model, bit for bit, is model/dynamics.py FixedPool;
// the design and its numbers: FPGAmixer docs/dynamics_proposal_2026-11-22.md.
//
// ----- Function (model/dynamics.py has every rounding) -----
//   pass 1, per slot: kh = the key high-pass of the key (always run);
//                     L = log2 |hpf_on ? kh : key|; a linked slot raises
//                     its group's level to L
//   pass 2, per slot: Le = the group's level, or the slot's own;
//                     x_L = the static curve (compressor / expander with a
//                     soft knee, or a gate with hysteresis); y = x_L through
//                     the ballistics (attack / release / hold, the snap);
//                     out = sat24(x * 2^(makeup - y))
// All-zero coefficients are the identity (out = x exactly).
//
// ----- Streams (docs/stream_contract.md) -----
// In: channels (slots) 0 .. S-1, ascending, once per frame, with the key
// sample beside each (key_data, same beat); the last beat (slot S-1) starts
// the frame's run. Out: slots 0 .. S-1, one per cycle, ascending, from
// lat_first to lat_last cycles after the input's last beat. Meters: each
// slot's reduction y (LF fraction bits), one per cycle in pass 2.
//
// ----- Coefficients (docs/coefficient_contract.md) -----
// One read port on one bank: coef_bank_ram with LANES = NL (11), a word =
// one entry, word 2s = slot s's entry A (pass 1), 2s+1 its entry B (pass 2)
// (lib_dynamics_pkg has the lanes). Each word is read exactly once per frame,
// all after coef_swap (the input's last beat), so a frame sees one bank.
// A coef_smooth on the port takes NOSMOOTH = NOSMOOTH_LANES.
//
// ----- Schedule (lib_dynamics_pkg) -----
// t = 0: the input's last beat. The inputs and keys wait in two S-word
// buffers, RAW (a RAM of widened words lost its sign in Vivado 2026.1:
// FPGAmixer docs/eq_proposal_2026-11-17.md sec. 7.7).
//   pass 1: slot s issued at t = 1 + s: entry A, the key, the high-pass
//           states read (c); results registered c+2 .. c+P1_LAT: v3, g v3,
//           + e0, round, a1 (ic1 + t), + e1, round, g v1 and k v1, + e2,
//           round and the new states (written), the key choice and |k|,
//           the leading one, the segment, slope x fraction, the level;
//           at the end of c+P1_LAT: the slot buffers and the group maxima
//   pass 2: slot s issued at t = T2 + s: entry B, the level, ctl, the
//           sample and the ballistic state read (c); registered c+2 ..
//           c+P2_LAT: u, the knee region, q (q >> 2), round, x inv2w,
//           round and choose, x s, round and x_L, the ballistic step's
//           operands, d x mant, the new state (written), c = makeup - y,
//           the segment, slope x fraction, m, x m, the output
//
// ----- Resources -----
// 11 multiplies, each one DSP48E2 (27 x 18): the high-pass 4 (g v3,
// a1 (ic1 + t), g v1, k v1), log2 1, the knee 2, the slope 1, the
// ballistics 1, exp2 1, the gain 1. States in LUT-RAM: the high-pass's
// (112 bits a slot) and the ballistics' (58 bits).
// -----------------------------------------------------------------------------
module lib_dynamics
    import lib_dynamics_pkg::*;
#(
    parameter int S = 32,          // slots (channels)
    localparam int SLW = (S > 1) ? $clog2(S) : 1,
    localparam int CAW = SLW + 1   // coefficient word address
) (
    input  logic                 mclk,
    input  logic                 rst_n,

    // ----- input stream, with the key beside it -----
    input  logic                 in_valid,
    input  logic [SLW-1:0]       in_ch,
    input  logic [SW-1:0]        in_data,
    input  logic [SW-1:0]        key_data,

    // ----- coefficient read port -----
    output logic [CAW-1:0]       coef_addr,
    output logic                 coef_rd,
    output logic                 coef_swap,
    input  logic [NL*CW-1:0]     coef_data,

    // ----- output stream -----
    output logic                 out_valid,
    output logic [SLW-1:0]       out_ch,
    output logic [SW-1:0]        out_data,

    // ----- meters: each slot's reduction, per frame -----
    output logic                 mtr_valid,
    output logic [SLW-1:0]       mtr_ch,
    output logic [LW-1:0]        mtr_data,

    output logic                 err_o      // a frame's last beat while the last run still goes
);

    generate
        if (!fits(S, 256))
            $error("lib_dynamics: %0d slots don't fit a 256-cycle frame (lat_last %0d)", S, lat_last(S));
    endgenerate

    localparam int T2   = t2(S);
    localparam int TEND = lat_last(S) + 1;     // the run is over

    // ----- helpers -----
    function automatic logic signed [63:0] sat(input logic signed [63:0] x, input int bits);
        logic signed [63:0] hi, lo;
        hi = (64'sd1 <<< (bits - 1)) - 1;
        lo = -(64'sd1 <<< (bits - 1));
        return (x > hi) ? hi : (x < lo) ? lo : x;
    endfunction
    function automatic logic signed [63:0] rnd(input logic signed [63:0] x, input int f);
        return (f <= 0) ? x : ((x + (64'sd1 <<< (f - 1))) >>> f);
    endfunction
    function automatic logic signed [CW-1:0] lane(input logic [NL*CW-1:0] w, input int l);
        return w[l*CW +: CW];
    endfunction

    // ===== the frame's start, the buffers =====
    wire last_beat = in_valid && (in_ch == SLW'(S - 1));
    assign coef_swap = last_beat;

    logic [SW-1:0] xbuf [S];
    logic [SW-1:0] kbuf [S];
    always_ff @(posedge mclk)
        if (in_valid) begin
            xbuf[in_ch] <= in_data;
            kbuf[in_ch] <= key_data;
        end

    // ===== the schedule =====
    logic [8:0] tc;              // cycles since the last beat (stops at TEND)
    logic       run;
    always_ff @(posedge mclk) begin
        if (!rst_n) begin
            run <= 1'b0; tc <= '0; err_o <= 1'b0;
        end else begin
            err_o <= last_beat && run;
            if (last_beat) begin
                run <= 1'b1; tc <= 9'd1;
            end else if (run) begin
                if (int'(tc) == TEND) run <= 1'b0;
                else tc <= tc + 1'b1;
            end
        end
    end
    wire            p1_iss = run && int'(tc) >= 1 && int'(tc) <= S;
    wire [SLW-1:0]  p1_s   = SLW'(int'(tc) - 1);
    wire            p2_iss = run && int'(tc) >= T2 && int'(tc) < T2 + S;
    wire [SLW-1:0]  p2_s   = SLW'(int'(tc) - T2);

    assign coef_addr = p2_iss ? {p2_s, 1'b1} : {p1_s, 1'b0};
    assign coef_rd   = p1_iss || p2_iss;

    // ===================================================================
    // pass 1: the key high-pass, the level, the group maxima
    // ===================================================================
    typedef struct packed {
        logic                     v;
        logic [SLW-1:0]           s;
        logic [7:0]               ctl;
        logic signed [HSB-1:0]    v0, v3, ic1, ic2, t, x1, v1, v2, ic1n, ic2n;
        logic signed [20:0]       e0, e0n;
        logic signed [15:0]       e1, e1n;
        logic signed [20:0]       e2, e2n;
        logic signed [17:0]       g, a1, k;
        logic signed [44:0]       pr0, pr1, pr2, prk;
        logic signed [47:0]       s0, s1, s2;
        logic signed [SW-1:0]     hp;
        logic [SW-1:0]            a;          // |the key|, 0 .. 2^23
        logic [4:0]               p;          // its leading one
        logic                     zero;
        logic [15:0]              f;
        logic [17:0]              lt0;
        logic [9:0]               dl;
        logic [8:0]               fr;
        logic [18:0]              pd;
        logic signed [LW-1:0]     lv;
    } p1_t;

    // the high-pass states: {ic1, ic2, e0, e1, e2}
    localparam int HSTW = 2 * HSB + 21 + 16 + 21;
    logic [HSTW-1:0] hst_mem [S];
    initial for (int j = 0; j < S; j++) hst_mem[j] = '0;

    logic           a0_v;
    logic [SLW-1:0] a0_s;
    logic [SW-1:0]  a0_k;
    logic [HSTW-1:0] a0_h;
    always_ff @(posedge mclk) begin
        a0_v <= rst_n && p1_iss;
        a0_s <= p1_s;
        a0_k <= kbuf[p1_s];
        a0_h <= hst_mem[p1_s];
    end

    p1_t r1, r2, r3, r4, r5, r6, r7, r8, r9, r10, r11, r12, r13, r14, r15;

    // c+1 -> r1: unpack, v3
    always_ff @(posedge mclk) begin
        r1 <= '0;
        r1.v   <= rst_n && a0_v;
        r1.s   <= a0_s;
        r1.ctl <= coef_data[LA_CTL*CW +: 8];
        r1.g   <= coef_data[LA_HG*CW +: 18];
        r1.a1  <= coef_data[LA_HA1*CW +: 18];
        r1.k   <= coef_data[LA_HK*CW +: 18];
        r1.v0  <= HSB'($signed(a0_k));
        {r1.ic1, r1.ic2, r1.e0, r1.e1, r1.e2} <= a0_h;
        r1.v3  <= HSB'(sat(64'($signed(a0_k)) - 64'($signed(a0_h[HSTW-HSB-1 -: HSB])), HSB));
    end
    // r2: g v3
    always_ff @(posedge mclk) begin
        r2 <= r1; r2.v <= rst_n && r1.v;
        r2.pr0 <= r1.g * r1.v3;
    end
    // r3: + e0
    always_ff @(posedge mclk) begin
        r3 <= r2; r3.v <= rst_n && r2.v;
        r3.s0 <= 48'(r2.pr0) + 48'(r2.e0);
    end
    // r4: t = rnd(s0, HGF), its remainder, x1 = sat(ic1 + t)
    always_ff @(posedge mclk) begin
        logic signed [63:0] q;
        q = rnd(64'(r3.s0), HGF);
        r4 <= r3; r4.v <= rst_n && r3.v;
        r4.t   <= HSB'(sat(q, HSB));
        r4.e0n <= 21'(64'(r3.s0) - (q <<< HGF));
        r4.x1  <= HSB'(sat(64'(r3.ic1) + sat(q, HSB), HSB));
    end
    // r5: a1 x1
    always_ff @(posedge mclk) begin
        r5 <= r4; r5.v <= rst_n && r4.v;
        r5.pr1 <= r4.a1 * r4.x1;
    end
    // r6: + e1
    always_ff @(posedge mclk) begin
        r6 <= r5; r6.v <= rst_n && r5.v;
        r6.s1 <= 48'(r5.pr1) + 48'(r5.e1);
    end
    // r7: v1 = sat(rnd(s1, HAF)), its remainder
    always_ff @(posedge mclk) begin
        logic signed [63:0] q;
        q = rnd(64'(r6.s1), HAF);
        r7 <= r6; r7.v <= rst_n && r6.v;
        r7.v1  <= HSB'(sat(q, HSB));
        r7.e1n <= 16'(64'(r6.s1) - (q <<< HAF));
    end
    // r8: g v1, k v1
    always_ff @(posedge mclk) begin
        r8 <= r7; r8.v <= rst_n && r7.v;
        r8.pr2 <= r7.g * r7.v1;
        r8.prk <= r7.k * r7.v1;
    end
    // r9: + e2
    always_ff @(posedge mclk) begin
        r9 <= r8; r9.v <= rst_n && r8.v;
        r9.s2 <= 48'(r8.pr2) + 48'(r8.e2);
    end
    // r10: v2, the new states (written), the high-pass output
    always_ff @(posedge mclk) begin
        logic signed [63:0] q, v2, ic1n, ic2n;
        logic signed [21:0] e2n;
        q    = rnd(64'(r9.s2), HGF);
        e2n  = 22'(64'(r9.s2) - (q <<< HGF));
        v2   = sat(64'(r9.ic2) + q, HSB);
        ic1n = sat(2 * 64'(r9.v1) - 64'(r9.ic1), HSB);
        ic2n = sat(2 * v2 - 64'(r9.ic2), HSB);
        r10 <= r9; r10.v <= rst_n && r9.v;
        r10.v2  <= HSB'(v2);
        r10.e2n <= 21'(e2n);
        r10.hp  <= SW'(sat(64'(r9.v0) - rnd(64'(r9.prk), HKF) - v2, SW));
        if (r9.v)
            hst_mem[r9.s] <= {HSB'(ic1n), HSB'(ic2n), r9.e0n, r9.e1n, 21'(e2n)};
    end
    // r11: the key (high-passed or raw), its magnitude
    always_ff @(posedge mclk) begin
        logic signed [SW-1:0] ks;
        ks = r10.ctl[2] ? r10.hp : SW'(r10.v0);
        r11 <= r10; r11.v <= rst_n && r10.v;
        r11.a <= ks[SW-1] ? SW'(-$signed({ks[SW-1], ks})) : SW'(ks);
    end
    // r12: the leading one, the 16 bits below it
    always_ff @(posedge mclk) begin
        logic [4:0]    p;
        logic [SW-1:0] an;
        p = '0;
        for (int b = 0; b < SW; b++) if (r11.a[b]) p = 5'(b);
        an = r11.a << (23 - p);
        r12 <= r11; r12.v <= rst_n && r11.v;
        r12.p    <= p;
        r12.zero <= (r11.a == '0);
        r12.f    <= an[22:7];
    end
    // r13: the segment
    always_ff @(posedge mclk) begin
        logic [6:0] i;
        i = r12.f[15:9];
        r13 <= r12; r13.v <= rst_n && r12.v;
        r13.lt0 <= LOG_TAB[i];
        r13.dl  <= 10'(LOG_TAB[int'(i) + 1] - LOG_TAB[i]);
        r13.fr  <= r12.f[8:0];
    end
    // r14: slope x fraction
    always_ff @(posedge mclk) begin
        r14 <= r13; r14.v <= rst_n && r13.v;
        r14.pd <= r13.dl * r13.fr;
    end
    // r15: the level
    always_ff @(posedge mclk) begin
        logic signed [63:0] lg;
        lg = 64'(r14.lt0) + rnd(64'(r14.pd), 9);
        r15 <= r14; r15.v <= rst_n && r14.v;
        r15.lv <= r14.zero ? L_MIN : LW'(((64'(r14.p) - 23) <<< LF) + lg);
    end

    // the slot buffers and the group maxima (end of the cycle r15 is valid)
    logic signed [LW-1:0] lvbuf [S];
    logic [7:0]           ctlbuf [S];
    logic signed [LW-1:0] gmax [32];
    logic [31:0]          seen;
    always_ff @(posedge mclk) begin
        if (r15.v) begin
            lvbuf[r15.s]  <= r15.lv;
            ctlbuf[r15.s] <= r15.ctl;
        end
        if (last_beat)
            seen <= '0;
        else if (r15.v && r15.ctl[7:3] != '0) begin
            seen[r15.ctl[7:3]] <= 1'b1;
            if (!seen[r15.ctl[7:3]] || r15.lv > gmax[r15.ctl[7:3]])
                gmax[r15.ctl[7:3]] <= r15.lv;
        end
    end

    // ===================================================================
    // pass 2: the curve, the ballistics, the gain
    // ===================================================================
    typedef struct packed {
        logic                     v;
        logic [SLW-1:0]           s;
        logic [1:0]               mode;
        logic signed [SW-1:0]     x;
        logic signed [CW-1:0]     t, hw, rho, hyst, mk;
        logic signed [17:0]       sl, inv2w;     // their values fit 18 bits: one DSP each
        logic [CW-1:0]            ainc, adec;
        logic [HOLDW-1:0]         hold, cnt, cntn;
        logic signed [YW-1:0]     y, yn;
        logic                     closed, closedn;
        logic signed [LW-1:0]     le, u, q, vv, xl, d, yr, c;
        logic                     below, knee, move;
        logic signed [41:0]       psq;
        logic signed [LW-1:0]     qsq;
        logic signed [46:0]       pv, pr;
        logic [16:0]              mant;
        logic [5:0]               sh;
        logic signed [41:0]       pdd;
        logic signed [5:0]        n;
        logic [17:0]              et0, m;
        logic [9:0]               dl;
        logic [8:0]               fr;
        logic [18:0]              pe;
        logic signed [41:0]       pg;
    } p2_t;

    localparam int BSTW = YW + HOLDW + 1;
    logic [BSTW-1:0] bst_mem [S];
    initial for (int j = 0; j < S; j++) bst_mem[j] = '0;

    logic                 b0_v;
    logic [SLW-1:0]       b0_s;
    logic signed [LW-1:0] b0_lv;
    logic [7:0]           b0_ctl;
    logic [SW-1:0]        b0_x;
    logic [BSTW-1:0]      b0_b;
    always_ff @(posedge mclk) begin
        b0_v   <= rst_n && p2_iss;
        b0_s   <= p2_s;
        b0_lv  <= lvbuf[p2_s];
        b0_ctl <= ctlbuf[p2_s];
        b0_x   <= xbuf[p2_s];
        b0_b   <= bst_mem[p2_s];
    end

    p2_t q1, q2, q3, q4, q5, q6, q7, q8, q9, q10, q11, q12, q13, q14, q15, q16, q17;

    // c+1 -> q1: unpack, the level, u, the gate
    always_ff @(posedge mclk) begin
        logic signed [LW-1:0] le, t;
        logic [4:0] link;
        link = b0_ctl[7:3];
        le = (link != '0) ? gmax[link] : b0_lv;
        t  = LW'(lane(coef_data, LB_T));
        q1 <= '0;
        q1.v     <= rst_n && b0_v;
        q1.s     <= b0_s;
        q1.mode  <= b0_ctl[1:0];
        q1.x     <= b0_x;
        q1.t     <= lane(coef_data, LB_T);
        q1.sl    <= coef_data[LB_S*CW +: 18];
        q1.hw    <= lane(coef_data, LB_HW);
        q1.inv2w <= coef_data[LB_INV2W*CW +: 18];
        q1.rho   <= lane(coef_data, LB_RHO);
        q1.hyst  <= lane(coef_data, LB_HYST);
        q1.mk    <= lane(coef_data, LB_MAKEUP);
        q1.ainc  <= coef_data[LB_AINC*CW +: CW];
        q1.adec  <= coef_data[LB_ADEC*CW +: CW];
        q1.hold  <= coef_data[LB_HOLD*CW +: HOLDW];
        {q1.y, q1.cnt, q1.closed} <= b0_b;
        q1.le    <= le;
        q1.u     <= (b0_ctl[1:0] == 2'(COMP)) ? le - t : t - le;
        // the gate's flag moves only in gate mode (model: curve_fx)
        if (b0_ctl[1:0] != 2'(GATE)) q1.closedn <= b0_b[0];
        else q1.closedn <= b0_b[0] ? (le < t)
                                   : (64'(le) < 64'(t) - 64'(lane(coef_data, LB_HYST)));
    end
    // q2: the knee region, q
    always_ff @(posedge mclk) begin
        logic below, knee;
        below = 64'(q1.u) <= -64'(q1.hw);
        knee  = !below && (64'(q1.u) < 64'(q1.hw));
        q2 <= q1; q2.v <= rst_n && q1.v;
        q2.below <= below;
        q2.knee  <= knee;
        q2.q     <= knee ? LW'(64'(q1.u) + 64'(q1.hw)) : '0;
    end
    // q3: q (q >> 2)
    always_ff @(posedge mclk) begin
        q3 <= q2; q3.v <= rst_n && q2.v;
        q3.psq <= q2.q * (q2.q >>> 2);
    end
    // q4: q2 = rnd(., 14)
    always_ff @(posedge mclk) begin
        q4 <= q3; q4.v <= rst_n && q3.v;
        q4.qsq <= LW'(rnd(64'(q3.psq), 14));
    end
    // q5: x inv2w
    always_ff @(posedge mclk) begin
        q5 <= q4; q5.v <= rst_n && q4.v;
        q5.pv <= q4.qsq * q4.inv2w;
    end
    // q6: v
    always_ff @(posedge mclk) begin
        q6 <= q5; q6.v <= rst_n && q5.v;
        q6.vv <= q5.below ? '0 : q5.knee ? LW'(rnd(64'(q5.pv), SF)) : q5.u;
    end
    // q7: x s
    always_ff @(posedge mclk) begin
        q7 <= q6; q7.v <= rst_n && q6.v;
        q7.pr <= q6.vv * q6.sl;
    end
    // q8: x_L
    always_ff @(posedge mclk) begin
        logic signed [63:0] r;
        r = rnd(64'(q7.pr), SF);
        q8 <= q7; q8.v <= rst_n && q7.v;
        if (q7.mode == 2'(GATE))
            q8.xl <= q7.closedn ? LW'(q7.rho) : '0;
        else
            q8.xl <= (r < 64'(q7.rho)) ? LW'(r) : LW'(q7.rho);
    end
    // q9: the ballistic step's operands
    always_ff @(posedge mclk) begin
        logic signed [63:0] yr, d;
        logic dz, rising, held, blocked;
        logic [CW-1:0] aw;
        yr = rnd(64'(q8.y), YF - LF);
        d  = 64'(q8.xl) - yr;
        dz = (d == 0);
        rising = d > 0;
        held = (q8.mode != 2'(COMP)) ? rising : !rising;
        blocked = held && (q8.cnt != '0);
        aw = rising ? q8.ainc : q8.adec;
        q9 <= q8; q9.v <= rst_n && q8.v;
        q9.d    <= LW'(d);
        q9.move <= !dz && !blocked;
        q9.cntn <= dz ? q8.hold : blocked ? q8.cnt - 1'b1 : !held ? q8.hold : q8.cnt;
        q9.mant <= aw[AMB-1:0];
        q9.sh   <= aw[CW-1:AMB];
    end
    // q10: d x mant
    always_ff @(posedge mclk) begin
        q10 <= q9; q10.v <= rst_n && q9.v;
        q10.pdd <= q9.d * $signed({1'b0, q9.mant});
    end
    // q11: the new state (written)
    always_ff @(posedge mclk) begin
        logic signed [63:0] inc, yn;
        inc = rnd(64'(q10.pdd), int'(q10.sh));
        if (!q10.move)    yn = 64'(q10.y);
        else if (inc == 0) yn = 64'(q10.xl) <<< (YF - LF);
        else              yn = 64'(q10.y) + inc;
        q11 <= q10; q11.v <= rst_n && q10.v;
        q11.yn <= YW'(yn);
        if (q10.v)
            bst_mem[q10.s] <= {YW'(yn), q10.cntn, q10.closedn};
    end
    // q12: c = clamp(makeup - yr)
    always_ff @(posedge mclk) begin
        logic signed [63:0] yr, c;
        yr = rnd(64'(q11.yn), YF - LF);
        c  = 64'(q11.mk) - yr;
        if (c < 64'(C_MIN)) c = 64'(C_MIN);
        if (c > 64'(C_MAX)) c = 64'(C_MAX);
        q12 <= q11; q12.v <= rst_n && q11.v;
        q12.yr <= LW'(yr);
        q12.c  <= LW'(c);
    end
    assign mtr_valid = q12.v;
    assign mtr_ch    = q12.s;
    assign mtr_data  = q12.yr;
    // q13: the segment
    always_ff @(posedge mclk) begin
        logic [6:0] i;
        i = q12.c[15:9];
        q13 <= q12; q13.v <= rst_n && q12.v;
        q13.n   <= 6'(q12.c >>> LF);
        q13.et0 <= EXP_TAB[i];
        q13.dl  <= 10'(EXP_TAB[int'(i) + 1] - EXP_TAB[i]);
        q13.fr  <= q12.c[8:0];
    end
    // q14: slope x fraction
    always_ff @(posedge mclk) begin
        q14 <= q13; q14.v <= rst_n && q13.v;
        q14.pe <= q13.dl * q13.fr;
    end
    // q15: m
    always_ff @(posedge mclk) begin
        q15 <= q14; q15.v <= rst_n && q14.v;
        q15.m <= 18'(64'(q14.et0) + rnd(64'(q14.pe), 9));
    end
    // q16: x m
    always_ff @(posedge mclk) begin
        q16 <= q15; q16.v <= rst_n && q15.v;
        q16.pg <= q15.x * $signed({1'b0, q15.m});
    end
    // q17: the output
    always_ff @(posedge mclk) begin
        q17 <= q16; q17.v <= rst_n && q16.v;
        q17.x <= SW'(sat(rnd(64'(q16.pg), LF - int'(q16.n)), SW));
    end
    assign out_valid = q17.v;
    assign out_ch    = q17.s;
    assign out_data  = q17.x;

endmodule
