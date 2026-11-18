#!/usr/bin/env python3
"""
svf_eq.py -- the reference model of the parametric EQ (FPGAmixer
docs/eq_proposal_2026-11-17.md): a TPT state-variable filter per band
(Simper's linear trapezoidal SVF), bands in series. Standard library only,
so the same design formulas can run anywhere.

  design(kind, freq, gain_db, q, fs)   -> Coefs (a1, a2, a3, m0, m1, m2), floats
  response(c, f, fs)                   -> H(e^jw), complex, from the state-space form
  state_matrix(c), spectral_radius(c)  -> the 2 x 2 state transition, its stability
  FloatBand                            -> the filter in floating point
  Fmt, quantize(c, fmt), FixedBand     -> the bit-true fixed-point filter the RTL implements
  smooth_step(cur, tgt, k)             -> coef_smooth's exact step (rtl/coef_smooth.sv)

THE FILTER (per band, states ic1, ic2; input v0):
    v3 = v0 - ic2
    v1 = a1 ic1 + a2 v3
    v2 = ic2 + a2 ic1 + a3 v3
    ic1 = 2 v1 - ic1        ic2 = 2 v2 - ic2
    out = m0 v0 + m1 v1 + m2 v2
with g = tan(pi f / fs), k the damping, a1 = 1/(1 + g(g + k)), a2 = g a1,
a3 = g a2. The types differ in g, k and m (design). m = (1, 0, 0) is exact
identity whatever the states hold.

STATE SPACE (x = [ic1, ic2]): x' = A x + B v0, out = C x + D v0 with
    A = [[2a1 - 1, -2a2], [2a2, 1 - 2a3]]       B = [2a2, 2a3]
    C = [m1 a1 + m2 a2, -m1 a2 + m2 (1 - a3)]    D = m0 + m1 a2 + m2 a3
A is linear in the a's, so a convex mix of two coefficient sets (what the
smoother produces: every word moves by the same fraction each frame) has
A = lambda A_old + (1 - lambda) A_new: its stability is checked exactly.

THE FIXED-POINT ARITHMETIC (FixedBand; what the RTL must match bit for bit):
    signals and states: integers, DF fraction bits (1.0 = 2^DF), saturated
        to 1 + HB + DF bits (HB bits of headroom above full scale)
    a1..a3: integers with AF fraction bits; m0..m2: MF fraction bits
    every sum of products is exact, then rounded once: (s + 2^(F-1)) >> F
    v1 = rnd(a1 ic1 + a2 v3, AF);  v2 = ic2 + rnd(a2 ic1 + a3 v3, AF)
    ic1 = sat(2 v1 - ic1);  ic2 = sat(2 v2 - ic2)
    out = sat(rnd(m0 v0 + m1 v1 + m2 v2, MF))
The EQ's input is the 24-bit sample shifted up to DF fraction bits, its
output rounded back to 24 bits and saturated.
"""

import cmath
import math
from dataclasses import dataclass

FS = 48000.0
KINDS = ("peak", "lowshelf", "highshelf", "highpass", "lowpass")


@dataclass(frozen=True)
class Coefs:
    a1: float
    a2: float
    a3: float
    m0: float
    m1: float
    m2: float

    def as_tuple(self):
        return (self.a1, self.a2, self.a3, self.m0, self.m1, self.m2)


def design(kind, freq, gain_db=0.0, q=0.7071, fs=FS):
    """The band's coefficients (Simper, "Solving the continuous SVF equations
    using trapezoidal integration and equivalent currents"). gain_db is
    ignored by the high-pass and low-pass."""
    if kind not in KINDS:
        raise ValueError(f"kind {kind!r}")
    w = math.tan(math.pi * freq / fs)
    a = 10.0 ** (gain_db / 40.0)
    if kind == "peak":
        g, k = w, 1.0 / (q * a)
        m = (1.0, k * (a * a - 1.0), 0.0)
    elif kind == "lowshelf":
        g, k = w / math.sqrt(a), 1.0 / q
        m = (1.0, k * (a - 1.0), a * a - 1.0)
    elif kind == "highshelf":
        g, k = w * math.sqrt(a), 1.0 / q
        m = (a * a, k * (1.0 - a) * a, 1.0 - a * a)
    elif kind == "highpass":
        g, k = w, 1.0 / q
        m = (1.0, -k, -1.0)
    else:  # lowpass
        g, k = w, 1.0 / q
        m = (0.0, 0.0, 1.0)
    a1 = 1.0 / (1.0 + g * (g + k))
    a2 = g * a1
    a3 = g * a2
    return Coefs(a1, a2, a3, *m)


# ----- the "g form": the same filter with 6 multiplies and 5 coefficients ------
# a1 ic1 + a2 v3 = a1 (ic1 + g v3)   and   ic2 + a2 ic1 + a3 v3 = ic2 + g v1, so
#     v1 = a1 (ic1 + g v3)      v2 = ic2 + g v1
# Coefficients (g, a1, m0, m1, m2): no tiny a3 (g^2 a1 is ~2e-6 at 20 Hz), so
# they need far fewer fraction bits; three dependent multiplies, which the
# interleaved slots hide.

def design_g(kind, freq, gain_db=0.0, q=0.7071, fs=FS):
    c = design(kind, freq, gain_db, q, fs)
    g = c.a2 / c.a1
    return (g, c.a1, c.m0, c.m1, c.m2)


def g_to_a(cg):
    g, a1, m0, m1, m2 = cg
    return (a1, g * a1, g * g * a1, m0, m1, m2)


IDENTITY = design("peak", 1000.0, 0.0, 1.0)      # m = (1, 0, 0) exactly: A = 1


# ----- analysis -----------------------------------------------------------------

def state_matrix(c):
    a1, a2, a3 = c[0], c[1], c[2]
    return ((2 * a1 - 1, -2 * a2), (2 * a2, 1 - 2 * a3))


def _abcd(c):
    a1, a2, a3, m0, m1, m2 = c
    A = state_matrix(c)
    B = (2 * a2, 2 * a3)
    C = (m1 * a1 + m2 * a2, -m1 * a2 + m2 * (1 - a3))
    D = m0 + m1 * a2 + m2 * a3
    return A, B, C, D


def response(c, f, fs=FS):
    """H(e^{j 2 pi f / fs}) of one band, exactly, from any 6 numbers (float or
    the quantized values as floats)."""
    if isinstance(c, Coefs):
        c = c.as_tuple()
    A, B, C, D = _abcd(c)
    z = cmath.exp(2j * math.pi * f / fs)
    m00, m01, m10, m11 = z - A[0][0], -A[0][1], -A[1][0], z - A[1][1]
    det = m00 * m11 - m01 * m10
    x0 = (m11 * B[0] - m01 * B[1]) / det          # (zI - A)^-1 B
    x1 = (-m10 * B[0] + m00 * B[1]) / det
    return C[0] * x0 + C[1] * x1 + D


def state_gains(c, f, fs=FS):
    """|ic1|, |ic2|, |v1|, |v2| per unit input at frequency f (headroom)."""
    if isinstance(c, Coefs):
        c = c.as_tuple()
    a1, a2, a3 = c[0], c[1], c[2]
    A, B, _C, _D = _abcd(c)
    z = cmath.exp(2j * math.pi * f / fs)
    m00, m01, m10, m11 = z - A[0][0], -A[0][1], -A[1][0], z - A[1][1]
    det = m00 * m11 - m01 * m10
    x0 = (m11 * B[0] - m01 * B[1]) / det          # ic1 after the update (z X)
    x1 = (-m10 * B[0] + m00 * B[1]) / det
    s0, s1 = x0 / z, x1 / z                       # the states before the update
    v1 = a1 * s0 - a2 * s1 + a2
    v2 = a2 * s0 + (1 - a3) * s1 + a3
    return abs(x0), abs(x1), abs(v1), abs(v2)


def spectral_radius(c):
    (p, q), (r, s) = state_matrix(c)
    tr, det = p + s, p * s - q * r
    disc = tr * tr / 4 - det
    if disc >= 0:
        rt = math.sqrt(disc)
        return max(abs(tr / 2 + rt), abs(tr / 2 - rt))
    return math.sqrt(det)                          # complex pair: |lambda|^2 = det


def mix(c_old, c_new, lam):
    """lam * old + (1 - lam) * new, coefficient by coefficient (the smoother's path)."""
    return tuple(lam * o + (1 - lam) * n for o, n in zip(c_old, c_new))


# ----- floating point -------------------------------------------------------------

class FloatBand:
    def __init__(self, c):
        self.c = c.as_tuple() if isinstance(c, Coefs) else tuple(c)
        self.ic1 = self.ic2 = 0.0

    def step(self, v0):
        a1, a2, a3, m0, m1, m2 = self.c
        v3 = v0 - self.ic2
        v1 = a1 * self.ic1 + a2 * v3
        v2 = self.ic2 + a2 * self.ic1 + a3 * v3
        self.ic1 = 2 * v1 - self.ic1
        self.ic2 = 2 * v2 - self.ic2
        return m0 * v0 + m1 * v1 + m2 * v2


# ----- fixed point (bit-true) -----------------------------------------------------

@dataclass(frozen=True)
class Fmt:
    df: int = 31          # signal and state fraction bits
    hb: int = 6           # headroom bits above full scale (signals, states)
    af: int = 34          # a1..a3 fraction bits (g form: a1)
    mf: int = 24          # m0..m2 fraction bits
    mi: int = 6           # m0..m2 integer bits (|m| < 2^mi)
    gf: int = 24          # g form: g's fraction bits
    gi: int = 3           # g form: g's integer bits (g < 8: tan at 20 kHz x sqrt(A))
    rnd: str = "nearest"  # the filter's rounding: "nearest" (half up) or "zero" (toward zero)
    ef: bool = False      # error feedback: each state update's rounding remainder is
                          # carried into the next sample's sum (no deadband, less LF noise)

    @property
    def g_bits(self):
        return 1 + self.gi + self.gf

    @property
    def sig_bits(self):   # a signal or state word, signed
        return 1 + self.hb + self.df

    @property
    def a_bits(self):     # a1..a3 in [0, 1], signed word
        return self.af + 2

    @property
    def m_bits(self):
        return 1 + self.mi + self.mf


# THE BLOCK'S FORMAT (step A's result, FPGAmixer docs/eq_proposal_2026-11-17.md
# sec. 5; eq_study.py's report): the a form, signals and states 35 bits (27
# fraction, 7 headroom), a1..a3 26 bits (24 fraction), m0..m2 25 bits (18
# fraction, 6 integer), round to nearest with error feedback on the two state
# sums. 14 DSP48E2 per lane.
EQ_FMT = Fmt(df=27, hb=7, af=24, mf=18, mi=6, ef=True)


def _rnd(x, f, mode="nearest"):
    """x / 2^f: to nearest (half up), or toward zero (magnitude truncation:
    the classic cure for zero-input limit cycles in recursive filters)."""
    if f <= 0:
        return x
    if mode == "zero":
        return -((-x) >> f) if x < 0 else x >> f
    return (x + (1 << (f - 1))) >> f


def _sat(x, bits):
    hi = (1 << (bits - 1)) - 1
    lo = -(1 << (bits - 1))
    return hi if x > hi else lo if x < lo else x


def quantize(c, fmt):
    """Coefs -> 6 integers (round to nearest), or raise if an m doesn't fit."""
    if isinstance(c, Coefs):
        c = c.as_tuple()
    a = [int(round(x * (1 << fmt.af))) for x in c[:3]]
    m = [int(round(x * (1 << fmt.mf))) for x in c[3:]]
    lim = 1 << (fmt.mi + fmt.mf)
    for x in m:
        if not -lim <= x < lim:
            raise OverflowError(f"m coefficient {x / (1 << fmt.mf):.3f} needs more than {fmt.mi} integer bits")
    return tuple(a + m)


def dequantize(q, fmt):
    """The quantized coefficients' exact values, as floats (for response())."""
    return tuple(x / (1 << fmt.af) for x in q[:3]) + tuple(x / (1 << fmt.mf) for x in q[3:])


class FixedBand:
    """One band, bit-true. q: the 6 integer coefficients (quantize)."""

    def __init__(self, q, fmt):
        self.q = tuple(q)
        self.fmt = fmt
        self.ic1 = self.ic2 = 0
        self.e1 = self.e2 = 0      # error feedback: the last remainders (AF fraction bits)

    def step(self, v0):
        a1, a2, a3, m0, m1, m2 = self.q
        f = self.fmt
        sb = f.sig_bits
        v3 = _sat(v0 - self.ic2, sb)
        if f.ef:
            # the sums kept exact; the part below the state's LSB goes to the next sample
            s1 = a1 * self.ic1 + a2 * v3 + self.e1
            s2 = a2 * self.ic1 + a3 * v3 + self.e2
            q1, q2 = _rnd(s1, f.af), _rnd(s2, f.af)
            self.e1, self.e2 = s1 - (q1 << f.af), s2 - (q2 << f.af)
            v1 = _sat(q1, sb)
            v2 = _sat(self.ic2 + q2, sb)
        else:
            v1 = _sat(_rnd(a1 * self.ic1 + a2 * v3, f.af, f.rnd), sb)
            v2 = _sat(self.ic2 + _rnd(a2 * self.ic1 + a3 * v3, f.af, f.rnd), sb)
        self.ic1 = _sat(2 * v1 - self.ic1, sb)
        self.ic2 = _sat(2 * v2 - self.ic2, sb)
        return _sat(_rnd(m0 * v0 + m1 * v1 + m2 * v2, f.mf), sb)


def quantize_g(cg, fmt):
    """g-form coefficients (g, a1, m0, m1, m2) -> 5 integers."""
    g, a1 = cg[0], cg[1]
    qg = int(round(g * (1 << fmt.gf)))
    if qg >= (1 << (fmt.gi + fmt.gf)):
        raise OverflowError(f"g {g:.3f} needs more than {fmt.gi} integer bits")
    m = quantize((0.0, 0.0, 0.0) + tuple(cg[2:]), fmt)[3:]
    return (qg, int(round(a1 * (1 << fmt.af)))) + m


def dequantize_g(q, fmt):
    return (q[0] / (1 << fmt.gf), q[1] / (1 << fmt.af)) + tuple(x / (1 << fmt.mf) for x in q[2:])


class FixedBandG:
    """One band in the g form, bit-true:
        v3 = v0 - ic2;  t = rnd(g v3, GF);  v1 = rnd(a1 (ic1 + t), AF)
        v2 = ic2 + rnd(g v1, GF);  ic1 = 2 v1 - ic1;  ic2 = 2 v2 - ic2
        out = rnd(m0 v0 + m1 v1 + m2 v2, MF)          (every result saturated)"""

    def __init__(self, q, fmt):
        self.q = tuple(q)
        self.fmt = fmt
        self.ic1 = self.ic2 = 0

    def step(self, v0):
        g, a1, m0, m1, m2 = self.q
        f = self.fmt
        sb = f.sig_bits
        v3 = _sat(v0 - self.ic2, sb)
        t = _sat(_rnd(g * v3, f.gf), sb)
        v1 = _sat(_rnd(a1 * _sat(self.ic1 + t, sb), f.af), sb)
        v2 = _sat(self.ic2 + _rnd(g * v1, f.gf), sb)
        self.ic1 = _sat(2 * v1 - self.ic1, sb)
        self.ic2 = _sat(2 * v2 - self.ic2, sb)
        return _sat(_rnd(m0 * v0 + m1 * v1 + m2 * v2, f.mf), sb)


def to_internal(x24, fmt):
    """A 24-bit sample (int) into the EQ's signal format."""
    return x24 << (fmt.df - 23)


def to_24(v, fmt):
    """The EQ's output back to a saturated 24-bit sample."""
    return _sat(_rnd(v, fmt.df - 23), 24)


# ----- the coefficient smoother (rtl/coef_smooth.sv, bit-true) --------------------

def smooth_step(cur, tgt, k):
    """One read: cur (W + k bits, k fraction bits) toward tgt (W bits).
    Returns the new cur; the value the block sees is new_cur >> k."""
    t = tgt << k
    diff = t - cur
    if -(1 << k) < diff < (1 << k):
        return t
    return cur + (diff >> k)
