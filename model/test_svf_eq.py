#!/usr/bin/env python3
"""
Tests for svf_eq.py, the EQ's reference model. Standard library only:

    python -m unittest -v test_svf_eq        (from model/)
"""

import math
import random
import unittest

import svf_eq as m


def db(h):
    return 20.0 * math.log10(abs(h))


class Design(unittest.TestCase):
    """The formulas against their textbook targets."""

    def test_peak_hits_its_gain_at_its_frequency_and_is_flat_far_away(self):
        for f, g, q in ((1000.0, 12.0, 2.0), (50.0, -15.0, 0.5), (15000.0, 6.0, 10.0)):
            c = m.design("peak", f, g, q)
            self.assertAlmostEqual(db(m.response(c, f)), g, places=6)
            self.assertAlmostEqual(db(m.response(c, 1e-3)), 0.0, places=6)

    def test_shelves_half_gain_at_the_corner_full_at_the_end(self):
        c = m.design("lowshelf", 100.0, 9.0, 0.7071)
        self.assertAlmostEqual(db(m.response(c, 100.0)), 4.5, places=6)
        self.assertAlmostEqual(db(m.response(c, 1e-3)), 9.0, places=4)
        self.assertAlmostEqual(db(m.response(c, 23999.9)), 0.0, places=4)
        c = m.design("highshelf", 8000.0, -6.0, 0.7071)
        self.assertAlmostEqual(db(m.response(c, 8000.0)), -3.0, places=6)
        self.assertAlmostEqual(db(m.response(c, 23999.9)), -6.0, places=4)

    def test_highpass_and_lowpass_are_butterworth_at_q_0707(self):
        for kind in ("highpass", "lowpass"):
            c = m.design(kind, 1000.0, 0.0, math.sqrt(0.5))
            self.assertAlmostEqual(db(m.response(c, 1000.0)), -3.0103, places=3)
        self.assertLess(db(m.response(m.design("highpass", 1000.0), 10.0)), -70)
        self.assertLess(db(m.response(m.design("lowpass", 1000.0), 20000.0)), -30)

    def test_identity_mix_is_exact(self):
        self.assertEqual(m.IDENTITY.as_tuple()[3:], (1.0, 0.0, 0.0))
        self.assertEqual(m.design("peak", 437.0, 0.0, 3.0).as_tuple()[3:], (1.0, 0.0, 0.0))

    def test_unknown_kind(self):
        with self.assertRaises(ValueError):
            m.design("notch", 1000.0)

    def test_g_form_is_the_same_filter(self):
        for d in (("peak", 30.0, 12.0, 4.0), ("highshelf", 9000.0, -9.0, 0.7)):
            a, b = m.design(*d).as_tuple(), m.g_to_a(m.design_g(*d))
            for x, y in zip(a, b):
                self.assertAlmostEqual(x, y, places=12)


class FloatFilter(unittest.TestCase):
    def test_simulation_matches_the_transfer_function(self):
        c = m.design("peak", 1000.0, 12.0, 2.0)
        band = m.FloatBand(c)
        n = 48000
        ys = [band.step(math.sin(2 * math.pi * 1000.0 * i / 48000)) for i in range(n)]
        self.assertAlmostEqual(20 * math.log10(max(abs(y) for y in ys[n // 2:])),
                               db(m.response(c, 1000.0)), places=2)


class Fixed(unittest.TestCase):
    def test_identity_is_bit_exact_whatever_the_filter(self):
        """A flat or bypassed band (m = 1, 0, 0) passes every 24-bit sample
        unchanged, with the states running on any a's."""
        fmt = m.EQ_FMT
        rnd = random.Random(7)
        for a_from in (m.design("peak", 20.0, 15.0, 10.0), m.design("lowpass", 20000.0, 0.0, 0.1)):
            q = m.quantize(a_from, fmt)[:3] + (1 << fmt.mf, 0, 0)
            band = m.FixedBand(q, fmt)
            for _ in range(20000):
                x = rnd.randrange(-(1 << 23), 1 << 23)
                self.assertEqual(m.to_24(band.step(m.to_internal(x, fmt)), fmt), x)

    def test_quantized_designs_are_stable(self):
        fmt = m.EQ_FMT
        for kind in m.KINDS:
            for f in (20.0, 1000.0, 20000.0):
                for g in (-15.0, 15.0):
                    for q in (0.1, 10.0):
                        c = m.dequantize(m.quantize(m.design(kind, f, g, q), fmt), fmt)
                        self.assertLess(m.spectral_radius(c), 1.0, (kind, f, g, q))

    def test_an_m_too_large_for_its_format_is_refused(self):
        with self.assertRaises(OverflowError):
            m.quantize(m.design("highshelf", 20.0, 15.0, 0.1), m.Fmt(mi=4))

    def test_error_feedback_leaves_no_deadband(self):
        """The case that sticks at a constant without it: a 20 Hz high-pass
        after noise, then digital silence."""
        rnd = random.Random(1)
        for ef, stuck in ((False, True), (True, False)):
            fmt = m.Fmt(df=27, hb=7, af=24, mf=18, mi=6, ef=ef)
            band = m.FixedBand(m.quantize(m.design("highpass", 20.0, 0.0, 0.7071), fmt), fmt)
            for _ in range(8192):
                band.step(m.to_internal(int(rnd.gauss(0, 0.0316) * (1 << 23)), fmt))
            tail = [m.to_24(band.step(0), fmt) for _ in range(3 * 48000)][-4800:]
            self.assertEqual(any(tail), stuck, f"ef={ef}: {set(tail)}")

    def test_the_format_and_its_widths(self):
        f = m.EQ_FMT
        self.assertEqual((f.sig_bits, f.a_bits, f.m_bits), (35, 26, 25))


class Smoother(unittest.TestCase):
    """smooth_step against rtl/coef_smooth.sv's rule: one-pole, never past the
    target, and exactly on it once within one output LSB."""

    def test_arrives_exactly_without_overshoot(self):
        k = 8
        for start, tgt in ((0, 1 << 24), (1 << 25, -(1 << 20)), (12345, 12346), (-7, -7)):
            cur = start << k
            prev = cur
            for _ in range(20000):
                cur = m.smooth_step(cur, tgt, k)
                lo, hi = sorted((prev, tgt << k))
                self.assertTrue(lo <= cur <= hi)
                prev = cur
            self.assertEqual(cur, tgt << k)

    def test_tau_is_two_to_the_k_reads(self):
        k = 8
        cur, tgt = 0, 1 << 20
        for _ in range(1 << k):
            cur = m.smooth_step(cur, tgt, k)
        self.assertAlmostEqual((cur >> k) / tgt, 1 - math.exp(-1), places=2)


class SmootherPaths(unittest.TestCase):
    def test_every_convex_path_between_extremes_is_stable(self):
        """The smoother moves every word by the same fraction each frame, so a
        glide is a convex mix of two coefficient sets; the a form stays
        stable on all of them (power-on from all zeros too)."""
        ext = [m.design(k, f, g, q).as_tuple() for k in m.KINDS for f in (20.0, 20000.0)
               for g in (-15.0, 15.0) for q in (0.1, 10.0)] + [(0.0,) * 6]
        for i, a in enumerate(ext):
            for b in ext[i + 1:]:
                for s in range(1, 20):
                    self.assertLessEqual(m.spectral_radius(m.mix(a, b, s / 20)), 1.0)


if __name__ == "__main__":
    unittest.main()
