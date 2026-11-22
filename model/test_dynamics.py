#!/usr/bin/env python3
"""
Tests for dynamics.py, the dynamics processor's reference model. Standard
library only:

    python -m unittest -v test_dynamics        (from model/)
"""

import math
import random
import unittest

import dynamics as d

FS = d.FS


def gain_db(g):
    m, n = g
    return 20.0 * math.log10(m * 2.0 ** (n - 16))


def run(words, xs, keys=None, pool=None):
    pool = pool or d.FixedPool(1)
    keys = keys if keys is not None else xs
    return [pool.process([x], [k], [words]) for x, k in zip(xs, keys)]


class Tables(unittest.TestCase):

    def test_powers_of_two_are_exact_and_zero_is_the_floor(self):
        for p in range(24):
            self.assertEqual(d.log2_fx(1 << p), (p - 23) << 16)
        self.assertEqual(d.log2_fx(0), d.L_MIN)
        for n in range(-24, 4):
            self.assertEqual(d.exp2_fx(n << 16), (1 << 16, n))

    def test_log2_and_exp2_within_a_thousandth_of_a_db(self):
        rnd = random.Random(2)
        for _ in range(20000):
            a = rnd.randint(1, 1 << 23)
            self.assertLess(abs(d.log2_fx(a) / 65536 - math.log2(a / 2 ** 23)) * d.LOG2DB, 1e-3)
            f = rnd.randint(0, 65535)
            m, _n = d.exp2_fx(f)
            self.assertLess(abs(20 * math.log10(m / 65536) - 20 * math.log10(2 ** (f / 65536))), 1e-3)


class Words(unittest.TestCase):

    def test_extremes_fit_their_widths(self):
        for mode in d.MODES:
            for p in (d.Params(mode=mode, threshold_db=-60, ratio=100, knee_db=24, attack_ms=0.05,
                               release_ms=5000, hold_ms=2000, range_db=-80, makeup_db=24,
                               key_hpf_hz=500),
                      d.Params(mode=mode, threshold_db=0, ratio=1, knee_db=0.1, attack_ms=200,
                               release_ms=5, range_db=0, key_hpf_hz=20)):
                d.quantize(d.design(p, link=31))

    def test_alpha_words_round_trip(self):
        for ms in (0.05, 1.0, 10.0, 150.0, 5000.0):
            a = d.alpha(ms)
            self.assertAlmostEqual(d.alpha_value(d.alpha_word(a)) / a, 1.0, delta=2e-5)

    def test_identity_is_all_zero_and_dyn_on_0_is_identity(self):
        self.assertEqual(d.quantize(d.IDENTITY), (0,) * d.NW)
        w = d.quantize(d.design(d.Params(on=False, ratio=8, makeup_db=10)))
        self.assertEqual((w[d.W_S], w[d.W_RHO], w[d.W_MAKEUP]), (0, 0, 0))


class Identity(unittest.TestCase):

    def test_identity_is_bit_exact_for_every_mode(self):
        rnd = random.Random(3)
        xs = [rnd.randint(-(1 << 23), (1 << 23) - 1) for _ in range(3000)] + [-(1 << 23), (1 << 23) - 1, 0]
        for mode in d.MODES:
            w = d.quantize(d.design(d.Params(on=False, mode=mode, threshold_db=-50, ratio=10,
                                             key_hpf_hz=100)))
            outs = [r[0][0] for r in run(w, xs)]
            self.assertEqual(outs, xs, mode)

    def test_a_removal_with_a_fast_release_reaches_exact_identity(self):
        rnd = random.Random(4)
        c = d.design(d.Params(threshold_db=-30, ratio=10, makeup_db=6, attack_ms=1, release_ms=150))
        pool = d.FixedPool(1)
        sm = d.Smoother(1, init=[d.quantize(c)])
        for _ in range(4800):
            x = rnd.randint(-(1 << 22), 1 << 22)
            pool.process([x], [x], sm.step([d.quantize(c)]))
        import dataclasses
        tgt = [d.quantize(dataclasses.replace(d.to_identity(c), a_dec=d.alpha(5.0)))]
        for _ in range(int(0.2 * FS)):
            x = rnd.randint(-(1 << 22), 1 << 22)
            pool.process([x], [x], sm.step(tgt))
        for _ in range(4800):
            x = rnd.randint(-(1 << 23), (1 << 23) - 1)
            self.assertEqual(pool.process([x], [x], sm.step(tgt))[0][0], x)


class Curve(unittest.TestCase):

    def steady_reduction_db(self, p, level_db):
        w = d.quantize(d.design(p))
        x = int(round(10 ** (level_db / 20) * 2 ** 23))
        res = run(w, [x] * 20000)
        return res[-1][1][0] / 65536 * d.LOG2DB

    def test_compressor_hard_knee(self):
        p = d.Params(threshold_db=-20, ratio=4, knee_db=0, attack_ms=0.05)
        self.assertAlmostEqual(self.steady_reduction_db(p, -8), 9.0, delta=0.01)
        self.assertEqual(self.steady_reduction_db(p, -21), 0.0)

    def test_compressor_soft_knee_at_the_threshold(self):
        # in the knee's middle: (1 - 1/R) (W/2)^2 / (2W) = (1 - 1/R) W / 8
        p = d.Params(threshold_db=-20, ratio=4, knee_db=12, attack_ms=0.05)
        self.assertAlmostEqual(self.steady_reduction_db(p, -20), 0.75 * 12 / 8, delta=0.01)

    def test_infinite_ratio_holds_the_threshold(self):
        p = d.Params(threshold_db=-30, ratio=100, knee_db=0, attack_ms=0.05)
        self.assertAlmostEqual(self.steady_reduction_db(p, -6), 24.0, delta=0.01)

    def test_expander_below_threshold_and_its_range(self):
        p = d.Params(mode="expander", threshold_db=-40, ratio=2, knee_db=0, attack_ms=0.05,
                     release_ms=1, range_db=-30)
        self.assertAlmostEqual(self.steady_reduction_db(p, -50), 10.0, delta=0.01)
        self.assertAlmostEqual(self.steady_reduction_db(p, -80), 30.0, delta=0.01)
        self.assertEqual(self.steady_reduction_db(p, -39), 0.0)

    def test_makeup(self):
        w = d.quantize(d.design(d.Params(ratio=1, makeup_db=12)))
        self.assertAlmostEqual(gain_db(run(w, [1000])[0][2][0]), 12.0, delta=0.001)


class Ballistics(unittest.TestCase):

    def test_attack_time_constant(self):
        for ms in (0.05, 1.0, 10.0):
            w = d.quantize(d.design(d.Params(ratio=100, threshold_db=-40, knee_db=0, attack_ms=ms)))
            x = 1 << 22                                   # -6 dBFS: 34 dB over
            target = int(round(34 / d.LOG2DB * 65536))
            ys = [r[1][0] for r in run(w, [x] * int(ms * 48 * 10 + 50))]
            n63 = next(i for i, y in enumerate(ys) if y >= 0.6321 * target) + 1
            exact = math.log(1 - 0.6321) / math.log(1 - d.alpha(ms))
            # the 63 % point falls between samples: within one sample (+1 %)
            self.assertLessEqual(abs(n63 - exact), 1.5 + 0.01 * exact, ms)

    def test_a_5_second_release_ends_exactly_at_zero(self):
        w = d.quantize(d.design(d.Params(ratio=4, release_ms=5000)))
        st = d._FixedSlot()
        st.y = (10 << 16) << 16
        n = 0
        while st.ballistics(w, 0) != 0:
            n += 1
            self.assertLess(n, 48000 * 120)
        self.assertEqual(st.ballistics(w, 0), 0)

    def test_gate_hysteresis_and_hold(self):
        hold = 480
        p = d.Params(mode="gate", threshold_db=-40, range_db=-60, attack_ms=0.05, hold_ms=10,
                     release_ms=0.05)
        w = d.quantize(d.design(p))
        lv = lambda db_: int(round(10 ** (db_ / 20) * 2 ** 23))
        pool = d.FixedPool(1)
        # starts open; -38 dBFS stays open
        for _ in range(100):
            r = pool.process([lv(-38)], [lv(-38)], [w])
        self.assertEqual(r[1][0], 0)
        # -42 dBFS: inside the hysteresis (closes below -43): stays open
        for _ in range(2000):
            r = pool.process([lv(-42)], [lv(-42)], [w])
        self.assertEqual(r[1][0], 0)
        # -50 dBFS: closes, but only after the hold
        ys = [pool.process([lv(-50)], [lv(-50)], [w])[1][0] for _ in range(hold + 200)]
        self.assertTrue(all(y == 0 for y in ys[:hold]))
        self.assertGreater(ys[hold], 0)
        self.assertEqual(ys[-1], w[d.W_RHO])
        # -42 dBFS again: still closed (opens only at -40)
        for _ in range(500):
            r = pool.process([lv(-42)], [lv(-42)], [w])
        self.assertEqual(r[1][0], w[d.W_RHO])
        for _ in range(500):
            r = pool.process([lv(-39)], [lv(-39)], [w])
        self.assertEqual(r[1][0], 0)


class Link(unittest.TestCase):

    def test_linked_slots_get_identical_gains(self):
        p = d.Params(threshold_db=-30, ratio=4, attack_ms=1, release_ms=50)
        wl = d.quantize(d.design(p, link=3))
        pool = d.FixedPool(3)
        w_other = d.quantize(d.design(p, link=0))
        for i in range(9600):
            a = int(0.5 * 2 ** 23 * math.sin(2 * math.pi * 220 * i / FS))
            b = int(0.01 * 2 ** 23 * math.sin(2 * math.pi * 3100 * i / FS))
            g = pool.process([a, b, b], [a, b, b], [wl, w_other, wl])[2]
            self.assertEqual(g[0], g[2])

    def test_an_external_key_drives_the_gain(self):
        p = d.Params(threshold_db=-30, ratio=100, knee_db=0, attack_ms=0.05)
        w = d.quantize(d.design(p))
        quiet, loud = 1 << 10, 1 << 22
        r = run(w, [quiet] * 2000, keys=[loud] * 2000)
        self.assertAlmostEqual(r[-1][1][0] / 65536 * d.LOG2DB, 30.0 - d.LOG2DB, delta=0.01)  # key at -6.02 dBFS


class KeyFilter(unittest.TestCase):

    def test_the_high_pass_removes_dc_and_passes_the_top(self):
        w = d.quantize(d.design(d.Params(key_hpf_hz=100)))
        h = d.KeyHpf()
        for _ in range(48000):
            o = h.step(1 << 22, w[d.W_HG], w[d.W_HA1], w[d.W_HK])
        self.assertLessEqual(abs(o), 16)      # -114 dBFS: far below any threshold
        h = d.KeyHpf()
        peak = 0
        for i in range(4800):
            x = int(0.5 * 2 ** 23 * math.sin(2 * math.pi * 5000 * i / FS))
            o = h.step(x, w[d.W_HG], w[d.W_HA1], w[d.W_HK])
            if i > 480:
                peak = max(peak, abs(o))
        self.assertAlmostEqual(20 * math.log10(peak / (0.5 * 2 ** 23)), 0.0, delta=0.05)

    def test_the_key_filter_changes_the_detection(self):
        lo = [int(0.5 * 2 ** 23 * math.sin(2 * math.pi * 40 * i / FS)) for i in range(24000)]
        for hz, more in ((0.0, True), (500.0, False)):
            w = d.quantize(d.design(d.Params(threshold_db=-20, ratio=4, attack_ms=1, key_hpf_hz=hz)))
            red = run(w, lo)[-1][1][0] / 65536 * d.LOG2DB
            self.assertEqual(red > 5.0, more, hz)


class Smoothing(unittest.TestCase):

    def test_unsmoothed_words_jump_and_smoothed_words_glide(self):
        a = d.quantize(d.design(d.Params(ratio=2, attack_ms=1, makeup_db=0)))
        b = d.quantize(d.design(d.Params(ratio=2, attack_ms=100, makeup_db=12)))
        sm = d.Smoother(1, init=[a])
        v = sm.step([b])[0]
        self.assertEqual(v[d.W_AINC], b[d.W_AINC])
        self.assertNotEqual(v[d.W_MAKEUP], b[d.W_MAKEUP])
        for _ in range(5000):
            v = sm.step([b])[0]
        self.assertEqual(v, b)


if __name__ == "__main__":
    unittest.main()
