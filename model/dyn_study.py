#!/usr/bin/env python3
"""
dyn_study.py -- step A of FPGAmixer docs/dynamics_proposal_2026-11-22.md: the
numbers that decide the dynamics block's fixed-point formats. Runs on the PC,
standard library only:

    python dyn_study.py            (from model/; a few minutes)

Measures (dynamics.py's FixedPool against FloatPool and the exact formulas):
  1. the words: ranges over the user's settings, and their widths;
  2. log2 and exp2: the worst error of the tables, in dB;
  3. the static curve, end to end (level -> gain), over the ranges, knee
     included: the worst error in dB;
  4. the time constants (0.05 ms .. 5 s): the 63 % point against the exact
     one-pole, and when the state reaches its target exactly (no deadband);
  5. the arithmetic noise on program-like material through a slow release
     (gain zipper), fixed point vs floating point with the same words;
  6. identity: bit-exact, and how long a removal takes to get there;
  7. linked slots: identical gains, sample for sample;
  8. the key high-pass: two candidate formats (the EQ's own, and the smaller
     g form with error feedback): response, DC residual, noise, stability;
  9. the smoother: the largest gain step per sample on a jump of a setting;
 10. the DSP48E2 count.
"""

import math
import random
import sys
import time

import dynamics as d
import svf_eq

FS = d.FS


def db(x):
    return 20.0 * math.log10(max(abs(x), 1e-300))


def header(title):
    print()
    print("=" * 78)
    print(title)
    print("=" * 78)


def one(words):
    return [words]


# ----- 1. the words ----------------------------------------------------------------

def study_words():
    header("1. The words (one slot): ranges over the user's settings")
    lo = {}
    hi = {}
    combos = 0
    for mode in d.MODES:
        for thr in (-60.0, -30.0, 0.0):
            for ratio in (1.0, 1.5, 20.0, 100.0):
                for knee in (0.0, 0.1, 6.0, 24.0):
                    for att, rel in ((0.05, 5.0), (200.0, 5000.0)):
                        for hold in (0.0, 2000.0):
                            for rng in (-80.0, 0.0):
                                for mk in (0.0, 24.0):
                                    for hpf in (0.0, 20.0, 500.0):
                                        p = d.Params(mode=mode, threshold_db=thr, ratio=ratio,
                                                     knee_db=knee, attack_ms=att, release_ms=rel,
                                                     hold_ms=hold, range_db=rng, makeup_db=mk,
                                                     key_hpf_hz=hpf)
                                        w = d.quantize(d.design(p, link=31))
                                        combos += 1
                                        for j, x in enumerate(w):
                                            lo[j] = min(lo.get(j, x), x)
                                            hi[j] = max(hi.get(j, x), x)
    print(f"  {combos} settings at the extremes, all quantized without overflow")
    print(f"  {'word':8s} {'width':>5s} {'signed':>6s} {'smoothed':>8s} {'min':>12s} {'max':>12s}")
    for j, (name, bits, signed, sm) in enumerate(d.WORDS):
        print(f"  {name:8s} {bits:5d} {str(signed):>6s} {str(sm):>8s} {lo[j]:12d} {hi[j]:12d}")
    print(f"  -> {d.NW} words per slot, {32 * d.NW} for 32 slots (a 4 KB window holds 1,024)")


# ----- 2. log2 and exp2 --------------------------------------------------------------

def study_tables():
    header("2. log2 and exp2 (128 linear segments, 16 fraction bits)")
    worst, at = 0.0, None
    # every mantissa at the top octave (p = 23 .. 16 use all 16 bits below the
    # leading one), and every value below 2^16 (the short mantissas)
    cands = list(range(1, 1 << 16)) + [(1 << 23) - 1 - i for i in range(1 << 16)] \
        + [(1 << 20) + i * 7 for i in range(1 << 14)]
    for a in cands:
        e = abs(d.log2_fx(a) / 65536.0 - math.log2(a / 2.0 ** 23)) * d.LOG2DB
        if e > worst:
            worst, at = e, a
    print(f"  log2: worst {worst:.5f} dB over {len(cands)} magnitudes (at |k| = {at})")
    worst, at = 0.0, None
    for f in range(1 << 16):
        m, n = d.exp2_fx(f)
        e = abs(db(m / 65536.0) - db(2.0 ** (f / 65536.0)))
        if e > worst:
            worst, at = e, f
    print(f"  exp2: worst {worst:.5f} dB over all 65,536 fractions (at f = {at})")
    print(f"  exp2(0) = {d.exp2_fx(0)}: exactly 1.0 (2^16, shift 0)")


# ----- 3. the static curve -------------------------------------------------------------

def study_curve():
    header("3. The static curve, end to end: level -> gain (no ballistics), dB")
    worst = {}
    n = 0
    t0 = time.time()
    levels = [-90.0 + 0.25 * i for i in range(361)]
    mags = [max(1, int(round(10.0 ** (lv / 20.0) * 2.0 ** 23))) for lv in levels]
    mags = [min(m, (1 << 23)) for m in mags]
    lfx = [d.log2_fx(m) for m in mags]
    lfl = [d.level_float(m) for m in mags]
    for mode in ("compressor", "expander"):
        for thr in (-60.0, -40.0, -20.0, -6.0, 0.0):
            ratios = (1.2, 2.0, 4.0, 10.0, 20.0) + ((100.0,) if mode == "compressor" else ())
            for ratio in ratios:
                for knee in (0.0, 1.0, 6.0, 24.0):
                    for mk in ((0.0, 12.0, 24.0) if mode == "compressor" else (0.0,)):
                        p = d.Params(mode=mode, threshold_db=thr, ratio=ratio, knee_db=knee,
                                     makeup_db=mk, range_db=-80.0)
                        c = d.design(p)
                        w = d.quantize(c)
                        for lx, lf in zip(lfx, lfl):
                            xl, _ = d.curve_fx(w, lx, False)
                            cc = min(max(w[d.W_MAKEUP] - xl, d.C_MIN), d.C_MAX)
                            m, e = d.exp2_fx(cc)
                            gfx = db(m * 2.0 ** (e - 16))
                            xf, _ = d.curve_float(c, lf, False)
                            gfl = d.LOG2DB * max(min(c.makeup - xf, 4.0), -24.0)
                            err = abs(gfx - gfl)
                            n += 1
                            key = (mode, knee > 0)
                            if err > worst.get(key, (0.0,))[0]:
                                worst[key] = (err, thr, ratio, knee, mk, 20 * lf / (1 / d.LOG2DB) / 20)
    for (mode, soft), (err, thr, ratio, knee, mk, lvl) in sorted(worst.items()):
        print(f"  {mode:10s} {'soft' if soft else 'hard'} knee: worst {err:.4f} dB "
              f"(threshold {thr}, ratio {ratio}, knee {knee}, makeup {mk}, level {lvl:.2f} dBFS)")
    print(f"  ({n} points, {time.time() - t0:.0f} s; the float side uses the exact settings,"
          f" so this includes the words' rounding)")


# ----- 4. time constants -------------------------------------------------------------

def _run_ballistics(w, xl, y0, n):
    st = d._FixedSlot()
    st.y = y0 << (d.YF - d.LF)
    out = []
    for _ in range(n):
        out.append(st.ballistics(w, xl))
    return out


def study_time():
    header("4. Time constants: the 63 % point, and the exact settle (a 10 dB step)")
    step = int(round(10.0 / d.LOG2DB * 65536))
    print(f"  {'':8s} {'ms':>8s} {'exact n63':>10s} {'fixed n63':>10s} {'error':>8s}"
          f" {'fixed: exact at':>16s} {'float: 0.001 dB at':>19s}")
    for kind, mss in (("attack", (0.05, 0.1, 1.0, 10.0, 100.0, 200.0)),
                      ("release", (5.0, 50.0, 150.0, 1000.0, 5000.0))):
        for ms in mss:
            p = d.Params(ratio=4.0, attack_ms=ms if kind == "attack" else 10.0,
                         release_ms=ms if kind == "release" else 150.0)
            w = d.quantize(d.design(p))
            a = d.alpha(ms)
            n63x = math.log(1 - 0.632120558828) / math.log(1 - a)
            ns = int(n63x * 25) + 100
            if kind == "attack":
                ys = _run_ballistics(w, step, 0, ns)
                target = step
                hit = next(i for i, y in enumerate(ys) if y >= 0.632120558828 * step) + 1
            else:
                ys = _run_ballistics(w, 0, step, ns)
                target = 0
                hit = next(i for i, y in enumerate(ys) if y <= (1 - 0.632120558828) * step) + 1
            exact = next((i + 1 for i, y in enumerate(ys) if y == target), None)
            fl = math.log(0.001 / 10.0) / math.log(1 - a)
            print(f"  {kind:8s} {ms:8.2f} {n63x:10.1f} {hit:10d} {100 * (hit - n63x) / n63x:7.2f}%"
                  f" {str(exact):>16s} {fl:19.0f}")
    print("  (n63 in samples; 'exact at': the first sample the state equals its target,"
          " after which it stays)")


# ----- 5. arithmetic noise -------------------------------------------------------------

def study_noise():
    header("5. Arithmetic noise: a slow release under a sine (gain zipper)")
    p = d.Params(threshold_db=-20.0, ratio=4.0, knee_db=0.0, attack_ms=10.0, release_ms=5000.0)
    w = d.quantize(d.design(p))
    c = d.dequantize(w)
    fx, fl = d.FixedPool(1), d.FloatPool(1)
    n_burst, n_rel = int(0.5 * FS), int(3.0 * FS)
    e2 = s2 = 0.0
    gmin = 1.0
    for i in range(n_burst + n_rel):
        amp = 10 ** (-3.0 / 20) if i < n_burst else 10 ** (-24.0 / 20)
        x = int(round(amp * (2 ** 23 - 1) * math.sin(2 * math.pi * 997.0 * i / FS)))
        o, _, g = fx.process([x], [x], [w])
        of, _, gf = fl.process([x], [x], [c])
        if i >= n_burst:
            e2 += (o[0] - of[0]) ** 2
            s2 += of[0] ** 2
            gmin = min(gmin, gf[0])
    snr = 10 * math.log10(s2 / e2)
    ideal = 10 * math.log10(s2 / (n_rel / 12.0))
    print(f"  4:1 at -20 dBFS, a -3 dBFS burst then -24 dBFS for 3 s, release 5 s"
          f" (the gain starts {db(gmin):.1f} dB)")
    print(f"  fixed vs float (same words), during the release: SNR {snr:.1f} dB")
    print(f"  the 24-bit output's own rounding alone would give {ideal:.1f} dB")


# ----- 6. identity ------------------------------------------------------------------

def study_identity():
    header("6. Identity: bit-exact, and the removal's way there")
    rnd = random.Random(1)
    xs = [rnd.randint(-(1 << 23), (1 << 23) - 1) for _ in range(48000)] + [-(1 << 23), (1 << 23) - 1]
    pool = d.FixedPool(1)
    w0 = d.quantize(d.IDENTITY)
    ok = all(pool.process([x], [x], [w0])[0][0] == x for x in xs)
    print(f"  all-zero words (the reset state): {len(xs)} random samples, full scale incl.: "
          f"{'bit-exact' if ok else 'NOT EXACT'}")
    for rel in (5.0, 20.0, 150.0):
        p = d.Params(threshold_db=-30.0, ratio=10.0, makeup_db=6.0, attack_ms=1.0, release_ms=150.0)
        c = d.design(p)
        pool = d.FixedPool(1)
        sm = d.Smoother(1, k=8, init=[d.quantize(c)])
        tgt = [d.quantize(c)]
        for i in range(int(0.3 * FS)):
            x = rnd.randint(-(1 << 22), 1 << 22)
            pool.process([x], [x], sm.step(tgt))
        tgt = [d.quantize(replace_release(d.to_identity(c), rel))]
        first = None
        for i in range(int(4.0 * FS)):
            x = rnd.randint(-(1 << 22), 1 << 22)
            o = pool.process([x], [x], sm.step(tgt))[0][0]
            if o == x:
                if first is None:
                    first = i
            else:
                first = None
        ms = "never" if first is None else f"{1000 * first / FS:.0f} ms"
        print(f"  removal (fade to identity, release forced to {rel:5.0f} ms) from 10:1 at -30 dBFS"
              f" +6 dB on noise: bit-exact from {ms}, and after")


def replace_release(c, ms):
    import dataclasses
    return dataclasses.replace(c, a_dec=d.alpha(ms))


# ----- 7. linked slots ----------------------------------------------------------------

def study_link():
    header("7. Linked slots: one detector for the group")
    p = d.Params(threshold_db=-30.0, ratio=4.0, attack_ms=1.0, release_ms=100.0)
    wl = d.quantize(d.design(p, link=1))
    wu = d.quantize(d.design(p, link=0))
    pl, pu = d.FixedPool(2), d.FixedPool(2)
    same_l = same_u = 0
    n = int(1.0 * FS)
    for i in range(n):
        a = int(0.5 * 2 ** 23 * math.sin(2 * math.pi * 220 * i / FS))
        b = int(0.05 * 2 ** 23 * math.sin(2 * math.pi * 3100 * i / FS))
        gl = pl.process([a, b], [a, b], [wl, wl])[2]
        gu = pu.process([a, b], [a, b], [wu, wu])[2]
        same_l += gl[0] == gl[1]
        same_u += gu[0] == gu[1]
    print(f"  a loud left, a quiet right, 4:1 at -30 dBFS: linked gains identical in"
          f" {same_l}/{n} samples; unlinked in {same_u}/{n}")


# ----- 8. the key high-pass -------------------------------------------------------------

def study_hpf():
    header("8. The key high-pass (2nd order, Q 0.707): two formats")
    print("  A: the EQ's a form at EQ_FMT (35-bit signals, 26-bit coefficients: 2 DSPs a product)")
    print("  B: the g form, 27-bit signals, 18-bit g / a1 / k, error feedback (1 DSP a product)")
    logf = [20.0 * (1000.0 ** (i / 119)) for i in range(120)]
    print(f"  {'corner':>7s} {'A resp err':>11s} {'B resp err':>11s} {'B radius':>10s}")
    for f in (20.0, 30.0, 50.0, 100.0, 200.0, 500.0):
        exact = svf_eq.design("highpass", f, 0.0, math.sqrt(0.5))
        qa = svf_eq.dequantize(svf_eq.quantize(exact, svf_eq.EQ_FMT), svf_eq.EQ_FMT)
        c = d.dequantize(d.quantize(d.design(d.Params(key_hpf_hz=f))))
        qb = d._hpf_coefs(c)
        ea = eb = 0.0
        for fr in logf:
            h = svf_eq.response(exact, fr)
            if db(h) < -60.0:
                continue
            ea = max(ea, abs(db(svf_eq.response(qa, fr)) - db(h)))
            eb = max(eb, abs(db(svf_eq.response(qb, fr)) - db(h)))
        print(f"  {f:7.0f} {ea:10.4f}dB {eb:10.4f}dB {svf_eq.spectral_radius(qb):10.7f}")
    # DC residual and noise, B with and without error feedback
    for f in (20.0, 100.0, 500.0):
        w = d.quantize(d.design(d.Params(key_hpf_hz=f)))
        for ef in (True, False):
            h = d.KeyHpf(ef=ef)
            dc = int(0.5 * 2 ** 23)
            res = 0
            n = int(2.0 * FS)
            for i in range(n):
                o = h.step(dc, w[d.W_HG], w[d.W_HA1], w[d.W_HK])
                if i >= n - int(0.2 * FS):
                    res = max(res, abs(o))
            print(f"  B {'with' if ef else 'without'} error feedback, {f:4.0f} Hz:"
                  f" DC residual after 2 s of a -6 dBFS DC: {res} LSB"
                  + (f" ({db(res / 2 ** 23):.0f} dBFS)" if res else " (none)"))
    w = d.quantize(d.design(d.Params(key_hpf_hz=100.0)))
    c = d.dequantize(w)
    h = d.KeyHpf()
    fb = svf_eq.FloatBand(d._hpf_coefs(c))
    e2 = s2 = 0.0
    for i in range(int(0.5 * FS)):
        x = int(round(10 ** (-60 / 20) * 2 ** 23 * math.sin(2 * math.pi * 1000 * i / FS)))
        o = h.step(x, w[d.W_HG], w[d.W_HA1], w[d.W_HK])
        of = fb.step(float(x))
        if i > 4800:
            e2 += (o - of) ** 2
            s2 += of * of
    print(f"  B at 100 Hz, a -60 dBFS 1 kHz sine: SNR vs float {10 * math.log10(s2 / e2):.1f} dB"
          f" (the detector needs ~0.01 dB of level, i.e. ~60 dB)")


# ----- 9. the smoother ----------------------------------------------------------------

def study_smoother():
    header("9. The smoother (coef_smooth, K = 8): the largest gain step per sample")
    cases = (
        ("makeup 0 -> +24 dB", d.Params(ratio=1.0), d.Params(ratio=1.0, makeup_db=24.0), 0),
        ("threshold 0 -> -60 dBFS at inf:1, 0.05 ms attack", d.Params(threshold_db=0.0, ratio=100.0, attack_ms=0.05),
         d.Params(threshold_db=-60.0, ratio=100.0, attack_ms=0.05), 1 << 22),
        ("ratio 1:1 -> inf:1 at -40 dBFS, 0.05 ms attack", d.Params(threshold_db=-40.0, ratio=1.0, attack_ms=0.05),
         d.Params(threshold_db=-40.0, ratio=100.0, attack_ms=0.05), 1 << 22),
        ("a gate's range 0 -> -80 dB (closed)", d.Params(mode="gate", threshold_db=-20.0, range_db=0.0, release_ms=5.0),
         d.Params(mode="gate", threshold_db=-20.0, range_db=-80.0, release_ms=5.0), 1 << 10),
    )
    for name, pa, pb, x in cases:
        wa, wb = d.quantize(d.design(pa)), d.quantize(d.design(pb))
        res = []
        for smooth in (True, False):
            pool = d.FixedPool(1)
            sm = d.Smoother(1, k=8, init=[wa])
            for _ in range(2000):
                g = pool.process([x], [x], sm.step([wa]) if smooth else [wa])[2][0]
            prev = db(g[0] * 2.0 ** (g[1] - 16))      # the jump's first sample counts
            worst = 0.0
            for _ in range(int(0.2 * FS)):
                g = pool.process([x], [x], sm.step([wb]) if smooth else [wb])[2][0]
                gd = db(g[0] * 2.0 ** (g[1] - 16))
                if prev is not None:
                    worst = max(worst, abs(gd - prev))
                prev = gd
            res.append(worst)
        print(f"  {name:52s} smoothed {res[0]:7.4f} dB   unsmoothed {res[1]:7.3f} dB")


# ----- 10. DSPs ---------------------------------------------------------------------

def study_dsps():
    header("10. DSP48E2 (27 x 18 signed) per block, one product each")
    rows = (
        ("key high-pass (B): g v3, a1 (ic1 + t), g v1, k v1", 4),
        ("log2: the segment's slope x the fraction", 1),
        ("knee: q x q, then x inv2w", 2),
        ("slope: s x v", 1),
        ("ballistics: d x mant", 1),
        ("exp2: the segment's slope x the fraction", 1),
        ("gain: x (24 b) x m (17 b)", 1),
    )
    for what, nd in rows:
        print(f"  {nd:2d}  {what}")
    print(f"  {sum(r[1] for r in rows):2d}  in all (the key high-pass at format A instead: +6)")


def main():
    t0 = time.time()
    print(f"dyn_study.py: dynamics.py, {d.NW} words per slot")
    study_words()
    study_tables()
    study_curve()
    study_time()
    study_noise()
    study_identity()
    study_link()
    study_hpf()
    study_smoother()
    study_dsps()
    print(f"\n({time.time() - t0:.0f} s)")


if __name__ == "__main__":
    sys.exit(main())
