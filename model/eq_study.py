#!/usr/bin/env python3
"""
eq_study.py -- step A of FPGAmixer docs/eq_proposal_2026-11-17.md: the
numbers that decide the EQ block's structure and fixed-point formats.
Runs on the PC, standard library only:

    python eq_study.py            (from model/; a few minutes)

Measures, over the user's ranges (20 Hz-20 kHz, +-15 dB, Q 0.1-10, the five
types), for the two forms of the filter (svf_eq: the "a form", 7 multiplies;
the "g form", 6 multiplies):
  1. the coefficients' ranges (integer bits) and smallest values (precision);
  2. the response error the coefficients' rounding causes, per format;
  3. the headroom the states need;
  4. the coefficient smoother's paths (every word moves by the same fraction
     each frame, so the path is a convex mix): the largest spectral radius on
     any path between the extremes, power-on (from all zeros) included;
  5. the arithmetic noise (bit-true vs float, the same quantized coefficients),
     and limit cycles after the input stops;
  6. bit-true sweeps through the smoother with a sine playing;
  7. the DSP48E2 count per lane.
"""

import math
import random
import sys
import time

import svf_eq as m

LOGF = [20.0 * (1000.0 ** (i / 119)) for i in range(120)]            # 20 Hz .. 20 kHz
GRID_F = (20.0, 40.0, 100.0, 300.0, 1000.0, 3000.0, 10000.0, 20000.0)
GRID_G = (-15.0, -6.0, 0.0, 6.0, 15.0)
GRID_Q = (0.1, 0.3, 0.7071, 2.0, 10.0)


def grid():
    for kind in m.KINDS:
        for f in GRID_F:
            for g in (GRID_G if kind not in ("highpass", "lowpass") else (0.0,)):
                for q in GRID_Q:
                    yield (kind, f, g, q)


def db(x):
    return 20.0 * math.log10(max(abs(x), 1e-300))


def resp_err_db(cref, cq):
    """Worst |dB(quantized) - dB(exact)| over 20 Hz-20 kHz, where the exact
    response is above -60 dB (a stopband's last digits don't matter)."""
    worst = 0.0
    for f in LOGF:
        h = m.response(cref, f)
        if db(h) < -60.0:
            continue
        worst = max(worst, abs(db(m.response(cq, f)) - db(h)))
    return worst


def section(title):
    print()
    print("=" * 78)
    print(title)
    print("=" * 78)


def main():
    t0 = time.time()
    designs = list(grid())
    print(f"{len(designs)} designs: {len(m.KINDS)} types x {len(GRID_F)} freqs x gains x {len(GRID_Q)} Qs")

    # ----- 1. ranges -----
    section("1. Coefficient ranges")
    mx = [0.0] * 6
    mn_pos = [1e9] * 6
    gmax, gmin = 0.0, 1e9
    for d in designs:
        c = m.design(*d).as_tuple()
        for i, x in enumerate(c):
            mx[i] = max(mx[i], abs(x))
            if x != 0:
                mn_pos[i] = min(mn_pos[i], abs(x))
        gg = m.design_g(*d)[0]
        gmax, gmin = max(gmax, gg), min(gmin, gg)
    names = ("a1", "a2", "a3", "m0", "m1", "m2")
    for n, a, b in zip(names, mx, mn_pos):
        print(f"  {n}: max |x| {a:10.4f}   smallest nonzero |x| {b:.3e}   (integer bits {max(0, math.ceil(math.log2(a + 1e-12)))})")
    print(f"  g (g form): {gmin:.3e} .. {gmax:.4f}   (integer bits {math.ceil(math.log2(gmax))})")
    mi = max(0, math.ceil(math.log2(max(mx[3:]) + 1e-9)))
    print(f"  -> m0..m2 need {mi} integer bits; g needs {math.ceil(math.log2(gmax))}")

    # ----- 2. coefficient rounding -> response error -----
    section("2. Response error from the coefficients' rounding (worst over all designs, dB)")
    print("  a form: AF (a1..a3 fraction bits), MF = 24")
    for af in (20, 24, 28, 32, 34, 36):
        fmt = m.Fmt(af=af, mf=24, mi=mi)
        worst, where = 0.0, None
        for d in designs:
            c = m.design(*d)
            e = resp_err_db(c, m.dequantize(m.quantize(c, fmt), fmt))
            if e > worst:
                worst, where = e, d
        print(f"    AF {af:2d}: {worst:9.5f} dB   worst at {where}")
    print("  g form: GF = AF (g and a1 fraction bits), MF = 24")
    for gf in (16, 18, 20, 22, 24, 26):
        fmt = m.Fmt(gf=gf, af=gf, mf=24, mi=mi)
        worst, where = 0.0, None
        for d in designs:
            cg = m.design_g(*d)
            e = resp_err_db(m.g_to_a(cg), m.g_to_a(m.dequantize_g(m.quantize_g(cg, fmt), fmt)))
            if e > worst:
                worst, where = e, d
        print(f"    GF {gf:2d}: {worst:9.5f} dB   worst at {where}")
    print("  MF (m fraction bits), a form AF = 24")
    for mf in (14, 16, 18, 20):
        fmt = m.Fmt(af=24, mf=mf, mi=mi)
        worst, where = 0.0, None
        for d in designs:
            c = m.design(*d)
            e = resp_err_db(c, m.dequantize(m.quantize(c, fmt), fmt))
            if e > worst:
                worst, where = e, d
        print(f"    MF {mf:2d}: {worst:9.5f} dB   worst at {where}")
    print("  MF (m fraction bits), g form GF = AF = 24")
    for mf in (12, 14, 16, 18, 20):
        fmt = m.Fmt(gf=24, af=24, mf=mf, mi=mi)
        worst, where = 0.0, None
        for d in designs:
            cg = m.design_g(*d)
            e = resp_err_db(m.g_to_a(cg), m.g_to_a(m.dequantize_g(m.quantize_g(cg, fmt), fmt)))
            if e > worst:
                worst, where = e, d
        print(f"    MF {mf:2d}: {worst:9.5f} dB   worst at {where}")

    # ----- 3. headroom -----
    section("3. State headroom (largest gain from the input to a state, over all designs and frequencies)")
    worst = [0.0] * 4
    where = [None] * 4
    out_worst = 0.0
    for d in designs:
        c = m.design(*d)
        for f in LOGF + [d[1]]:
            s = m.state_gains(c, f)
            for i in range(4):
                if s[i] > worst[i]:
                    worst[i], where[i] = s[i], d
            out_worst = max(out_worst, abs(m.response(c, f)))
    for n, w, wh in zip(("ic1", "ic2", "v1", "v2"), worst, where):
        print(f"  {n}: x{w:8.2f} ({math.ceil(math.log2(w)):2d} bits above full scale)  at {wh}")
    print(f"  one band's output: x{out_worst:.2f} ({math.ceil(math.log2(out_worst))} bits)")
    hb = max(math.ceil(math.log2(w)) for w in worst + [out_worst])

    # ----- 4. smoother paths -----
    section("4. Smoother paths: largest spectral radius on any convex path (must be < 1)")
    ext = [d for d in designs if d[1] in (20.0, 1000.0, 20000.0) and d[3] in (0.1, 0.7071, 10.0)
           and d[2] in (-15.0, 0.0, 15.0)]
    for form in ("a", "g"):
        sets = [(d, m.design(*d).as_tuple() if form == "a" else m.design_g(*d)) for d in ext]
        zero = (0.0,) * (6 if form == "a" else 5)
        to_a = (lambda x: x) if form == "a" else m.g_to_a
        worst, wpair, n = 0.0, None, 0
        for i in range(len(sets)):
            for j in range(len(sets)):
                if i == j:
                    continue
                for s in range(1, 50):
                    lam = s / 50
                    r = m.spectral_radius(to_a(m.mix(sets[i][1], sets[j][1], lam)))
                    n += 1
                    if r > worst:
                        worst, wpair = r, (sets[i][0], sets[j][0], lam)
        pw, pwhere = 0.0, None
        for d, c in sets:                       # power-on: every coefficient from 0
            for s in range(1, 50):
                r = m.spectral_radius(to_a(m.mix(zero, c, s / 50)))
                if r > pw:
                    pw, pwhere = r, (d, s / 50)
        print(f"  {form} form: {n} points on {len(sets) * (len(sets) - 1)} paths between settings: "
              f"worst radius {worst:.9f}  {'STABLE' if worst < 1 else 'UNSTABLE'}")
        print(f"     at {wpair}")
        print(f"     power-on (from all zeros, {len(sets)} targets): worst {pw:.9f}  at {pwhere}")
    fq = m.Fmt(af=24, mf=18, mi=mi)
    rq = max(m.spectral_radius(m.dequantize(m.quantize(m.design(*d), fq), fq)) for d in designs)
    print(f"  a form, every design's QUANTIZED coefficients (AF 24): worst radius {rq:.9f}")

    # ----- 5. arithmetic noise -----
    section("5. Arithmetic noise: bit-true vs float with the SAME quantized coefficients")
    cases = [("lowshelf", 20.0, 15.0, 0.7071), ("lowshelf", 20.0, -15.0, 0.7071),
             ("peak", 20.0, 15.0, 10.0), ("peak", 20.0, -15.0, 10.0),
             ("highpass", 20.0, 0.0, 0.7071), ("lowpass", 20.0, 0.0, 0.7071),
             ("peak", 1000.0, 15.0, 0.1), ("highshelf", 20000.0, 15.0, 0.7071),
             ("peak", 20000.0, -15.0, 10.0)]
    n = 1 << 14
    rnd = random.Random(1)
    noise = [rnd.gauss(0.0, 0.0316) for _ in range(n)]           # -30 dBFS rms: +15 dB never clips
    x24 = [max(-(1 << 23), min((1 << 23) - 1, int(round(x * (1 << 23))))) for x in noise]
    floor24 = db(2 ** -23 / math.sqrt(12))
    print(f"  input: white noise -30 dBFS, {n} samples; the 24-bit output's own rounding floor is {floor24:.1f} dBFS")
    fmts = {"DF23": m.Fmt(df=23, hb=hb, af=24, mf=18, mi=mi),
            "DF23 EF": m.Fmt(df=23, hb=hb, af=24, mf=18, mi=mi, ef=True),
            "DF27": m.Fmt(df=27, hb=hb, af=24, mf=18, mi=mi),
            "DF27 EF": m.Fmt(df=27, hb=hb, af=24, mf=18, mi=mi, ef=True),
            "DF31": m.Fmt(df=31, hb=hb, af=24, mf=18, mi=mi),
            "DF31 EF": m.Fmt(df=31, hb=hb, af=24, mf=18, mi=mi, ef=True)}
    print("  a form, AF 24, MF 18; EF = error feedback on the two state sums")
    print(f"  {'case':38s}" + "".join(f"{k:>12s}" for k in fmts) + "   (residual rms, dBFS, at the 24-bit output)")
    for case in cases:
        row = []
        for name, fmt in fmts.items():
            q = m.quantize(m.design(*case), fmt)
            fx = m.FixedBand(q, fmt)
            fl = m.FloatBand(m.dequantize(q, fmt))
            acc = 0.0
            for x in x24:
                y = m.to_24(fx.step(m.to_internal(x, fmt)), fmt)
                r = fl.step(x / (1 << 23))
                acc += (y / (1 << 23) - r) ** 2
            row.append(db(math.sqrt(acc / n)))
        print(f"  {str(case):38s}" + "".join(f"{v:12.1f}" for v in row))

    print("  deadband / limit cycles: noise, then 8 s of silence; the 24-bit output in the last 1 s")
    print("  (a 20 Hz Q 10 peak rings down with a time constant of ~0.35 s: 8 s is ~23 of them)")
    for name, fmt in fmts.items():
        worst, wcase = 0, None
        for case in cases:
            fx = m.FixedBand(m.quantize(m.design(*case), fmt), fmt)
            for x in x24:
                fx.step(m.to_internal(x, fmt))
            for i in range(8 * 48000):
                y = m.to_24(fx.step(0), fmt)
                if i >= 7 * 48000 and abs(y) > worst:
                    worst, wcase = abs(y), case
        print(f"    {name}: largest |output| after the input stopped: {worst} LSB" + (f" ({wcase})" if worst else ""))

    # ----- 6. bit-true sweeps through the smoother -----
    section("6. Bit-true sweeps: target jumps, the smoother (K = 8) moves the coefficients, a sine plays")
    amp = 0.1                                   # -20 dBFS: +15 dB leaves 5 dB to full scale
    jumps = [(("peak", 20.0, 15.0, 10.0), ("peak", 20000.0, -15.0, 0.1)),
             (("peak", 20000.0, 15.0, 10.0), ("peak", 20.0, 15.0, 10.0)),
             (("lowshelf", 20.0, 15.0, 10.0), ("highshelf", 20000.0, 15.0, 10.0)),
             (("highpass", 20.0, 0.0, 10.0), ("lowpass", 20000.0, 0.0, 0.1)),
             (("peak", 997.0, -15.0, 10.0), ("peak", 997.0, 15.0, 10.0)),
             (None, ("peak", 1000.0, 15.0, 10.0))]                      # power-on: from zero
    print(f"  sine 997 Hz at {amp} FS; 'peak' = the largest |output| during the 1 s transition,")
    print(f"  'steady' = the larger of the two settings' outputs")
    for form in ("a", "g"):
        fmt = m.Fmt(df=27, hb=hb, gf=24, af=24, mf=18, mi=mi, ef=(form == "a"))
        des, qz, band_cls = ((m.design, m.quantize, m.FixedBand) if form == "a"
                             else (m.design_g, m.quantize_g, m.FixedBandG))
        for frm, to in jumps:
            q_to = qz(des(*to), fmt)
            q_from = qz(des(*frm), fmt) if frm else (0,) * len(q_to)
            cur = [x << 8 for x in q_from]
            band = band_cls(q_from, fmt)
            peak, sat = 0, 0
            for i in range(48000):
                cur = [m.smooth_step(c, t, 8) for c, t in zip(cur, q_to)]
                band.q = tuple(c >> 8 for c in cur)
                x = int(amp * (1 << 23) * math.sin(2 * math.pi * 997.0 * i / 48000))
                y = m.to_24(band.step(m.to_internal(x, fmt)), fmt)
                peak = max(peak, abs(y))
                if abs(y) >= (1 << 23) - 1:
                    sat += 1
            steady = amp * max(abs(m.response(m.design(*d), 997.0)) for d in ([frm] if frm else []) + [to])
            print(f"  {form} form {str(frm):38s} -> {str(to):34s}: peak {peak / (1 << 23):.3f} FS "
                  f"(steady {steady:.3f}), {sat} saturated")

    # a type change through the band's flat setting (the server's job): the old
    # filter with the flat mix, then the new filter with the flat mix (silent:
    # flat ignores the states), then the new mix
    fmt = m.Fmt(df=27, hb=hb, af=24, mf=18, mi=mi, ef=True)
    one = 1 << fmt.mf
    print("  type changes through flat (the server's sequence), a form:")
    for frm, to in (jumps[2], jumps[3]):
        qa, qb = m.quantize(m.design(*frm), fmt), m.quantize(m.design(*to), fmt)
        for label, seq in (("direct", [(100, qa), (48000, qb)]),
                           ("via flat", [(100, qa), (4800, qa[:3] + (one, 0, 0)),
                                         (4800, qb[:3] + (one, 0, 0)), (48000, qb)])):
            cur = [x << 8 for x in seq[0][1]]
            band = m.FixedBand(seq[0][1], fmt)
            peak, i = 0, 0
            for dur, tgt in seq:
                for _ in range(dur):
                    cur = [m.smooth_step(c, t, 8) for c, t in zip(cur, tgt)]
                    band.q = tuple(c >> 8 for c in cur)
                    x = int(amp * (1 << 23) * math.sin(2 * math.pi * 997.0 * i / 48000))
                    i += 1
                    peak = max(peak, abs(m.to_24(band.step(m.to_internal(x, fmt)), fmt)))
            steady = amp * max(abs(m.response(m.design(*d), 997.0)) for d in (frm, to))
            print(f"    {str(frm):34s} -> {str(to):34s} {label:9s}: peak {peak / (1 << 23):.3f} FS (steady {steady:.3f})")

    # ----- 7. cost -----
    section("7. DSP48E2 (27 x 18 signed) per lane")

    def tiles(wa, wb):
        return min(math.ceil((wa - 1) / 26) * math.ceil((wb - 1) / 17),
                   math.ceil((wa - 1) / 17) * math.ceil((wb - 1) / 26))

    print(f"  (headroom HB = {hb} bits; MF 18, m {1 + mi + 18} bits; error feedback adds two")
    print(f"   remainders per band to the state memory and an adder each, no multiplies)")
    for name, fmt, form in (("a form, AF 24, DF 23", m.Fmt(df=23, hb=hb, af=24, mf=18, mi=mi), "a"),
                            ("a form, AF 24, DF 27", m.Fmt(df=27, hb=hb, af=24, mf=18, mi=mi), "a"),
                            ("a form, AF 24, DF 31", m.Fmt(df=31, hb=hb, af=24, mf=18, mi=mi), "a"),
                            ("g form, GF/AF 24, DF 27", m.Fmt(df=27, hb=hb, gf=24, af=24, mf=18, mi=mi), "g")):
        sb = fmt.sig_bits
        if form == "a":
            n = 4 * tiles(fmt.a_bits, sb) + 3 * tiles(fmt.m_bits, sb)
            ws = f"a {fmt.a_bits} b, m {fmt.m_bits} b, signal {sb} b"
        else:
            n = 2 * tiles(fmt.g_bits, sb) + tiles(fmt.af + 2, sb) + 3 * tiles(fmt.m_bits, sb)
            ws = f"g {fmt.g_bits} b, a1 {fmt.af + 2} b, m {fmt.m_bits} b, signal {sb} b"
        print(f"  {name:26s}: {n:2d} DSPs per lane, {2 * n} for 2 lanes   ({ws})")

    print(f"\n(done in {time.time() - t0:.0f} s)")


if __name__ == "__main__":
    sys.exit(main())
