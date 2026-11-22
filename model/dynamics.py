#!/usr/bin/env python3
"""
dynamics.py -- the reference model of the dynamics processor (FPGAmixer
docs/dynamics_proposal_2026-11-22.md): one pool slot is a compressor,
expander or gate. Standard library only, so the design formulas can run
anywhere (FPGAmixer's server computes the words with a copy of design() and
quantize(), checked against this file by a test).

  Params                       the user's settings (the modules of proposal sec. 5)
  design(p, link)  -> Coefs    the hardware's quantities, floats
  quantize(c)      -> words    the 14 coefficient words of a slot (WORDS), ints
  dequantize(w)    -> Coefs    the words' exact values, as floats
  FloatPool                    the processor in floating point (the reference)
  FixedPool                    the bit-true processor the RTL must match
  Smoother                     coef_smooth over a slot's words (SMOOTHED says which)

THE PROCESSOR (log domain, feed-forward; Giannoulis, Massberg, Reiss, JAES
2012, "smooth branching" detector on the gain). Levels and gains in log2
units (1.0 = 6.02 dB), full scale = 0. Per frame, two passes over the slots:

  pass 1, per slot:  k = the key (the router's key input, or the slot's own
                     input); kh = the key high-pass (always run; used if on)
                     L = log2 |k|              (0 -> L_MIN)
                     a linked slot (link != 0) raises its group's level to L
  pass 2, per slot:  Le = its group's largest L, or its own
                     the static curve -> x_L, the gain reduction (>= 0):
                       compressor  u = Le - t     expander  u = t - Le
                         u <= -hw      v = 0
                         |u| < hw      v = (u + hw)^2 inv2w      (the soft knee)
                         u >= hw       v = u
                         x_L = min(s v, rho)
                       gate (hysteresis): closed while Le < t once Le < t - hyst
                         x_L = rho if closed else 0
                     the ballistics -> y, x_L smoothed:
                       d = x_L - y;  rising (more reduction): a_inc, falling: a_dec
                       a hold of `hold` samples before the HELD direction may
                       move (compressor: falling = release; expander and gate:
                       rising = closing); any other move, or d = 0, rearms it
                     c = makeup - y;  out = x 2^c

IDENTITY: s = 0, rho = 0, makeup = 0 gives x_L = 0, so y stays 0 and the gain
is exactly 1 (the fixed point's exp2(0) is exactly 1.0). All-zero words are
the identity, so the reset state of a bank is.

THE FIXED POINT (FixedPool; what the RTL must match bit for bit). Every
rounding is to nearest, half up: rnd(x, f) = (x + 2^(f-1)) >> f.
  levels, t, hw, rho, hyst, makeup, x_L, y's output:  LF = 16 fraction bits
  s, inv2w:                                          SF = 12 fraction bits
  y (the ballistic state):                           YF = 32 fraction bits
  log2:  p = the leading one of |k|; f = the 16 bits below it;
         lg = LOG_TAB[f >> 9] + rnd(delta * (f & 511), 9)  (128 segments, linear)
         L = ((p - 23) << 16) + lg
  curve: u, q = u + hw; q2 = rnd(q * (q >> 2), 14); v = rnd(q2 * inv2w, 12);
         x_L = min(rnd(s * v, 12), rho)
  ballistics: yr = rnd(y, 16); d = x_L - yr; an alpha word is {sh, mant}
         (alpha = mant 2^-(sh + 16), mant 17 bits); inc = rnd(d * mant, sh);
         y += inc, or y = x_L << 16 when inc = 0 (the snap: no deadband)
  gain:  c = clamp(makeup - yr, C_MIN, C_MAX); n = c >> 16; f = c & 0xFFFF;
         m = EXP_TAB[f >> 9] + rnd(delta * (f & 511), 9)       (< 2^17, 1.0 = 2^16)
         out = sat24(rnd(x * m, 16 - n))
  key high-pass: the EQ's state-variable filter in the "g form" with error
         feedback on its three roundings, 27-bit signals (the 24-bit sample
         is the integer), g 21 fraction bits, a1 and k 16 (KeyHpf below).
"""

import math
from dataclasses import dataclass, replace

import svf_eq

FS = 48000.0
MODES = ("compressor", "expander", "gate")
COMP, EXP, GATE = 0, 1, 2
LOG2DB = 20.0 * math.log10(2.0)      # 6.0206 dB per log2 unit

RATIO_INF = 100.0                     # a ratio this high is infinity (the controller sends 100)
EXP_RATIO_MAX = 20.0
KNEE_MIN_DB = 0.1                     # a narrower knee is a hard knee
GATE_HYST_DB = 3.0
RANGE_MIN_DB = -80.0
RHO_NONE = 31.99                      # the compressor's "no range": above any reduction


# ----- the user's settings and the hardware's quantities -------------------------

@dataclass(frozen=True)
class Params:
    on: bool = True
    mode: str = "compressor"
    threshold_db: float = -20.0
    ratio: float = 1.0
    knee_db: float = 6.0
    attack_ms: float = 10.0
    hold_ms: float = 0.0
    release_ms: float = 150.0
    range_db: float = -40.0
    makeup_db: float = 0.0
    key_hpf_hz: float = 0.0           # 0 = off
    key_hpf_q: float = math.sqrt(0.5)


@dataclass(frozen=True)
class Coefs:
    mode: int = COMP
    link: int = 0
    hpf_on: bool = False
    t: float = 0.0                    # threshold, log2 units
    s: float = 0.0                    # slope: 1 - 1/R (compressor), R - 1 (expander)
    hw: float = 0.0                   # half the knee width, log2 units (0: a hard knee)
    inv2w: float = 0.0                # 1 / (2 W)
    rho: float = 0.0                  # the largest reduction, log2 units
    hyst: float = 0.0                 # the gate's hysteresis, log2 units
    makeup: float = 0.0               # log2 units
    a_inc: float = 0.0                # the ballistics' step fraction, reduction rising
    a_dec: float = 0.0                # ... reduction falling
    hold: int = 0                     # samples
    hpf_g: float = 0.0                # the key high-pass: tan(pi f / fs)
    hpf_a1: float = 0.0               # 1 / (1 + g (g + k))
    hpf_k: float = 0.0                # 1 / q


IDENTITY = Coefs()


def alpha(ms, fs=FS):
    """The one-pole step fraction for a time constant of ms milliseconds:
    y += alpha (x - y) reaches 63.2 % of a step after ms."""
    if ms <= 0.0:
        return 0.0
    return 1.0 - math.exp(-1.0 / (ms * 1e-3 * fs))


def to_identity(c):
    """The same slot at identity (what dyn_on 0 and a removal fade to)."""
    return replace(c, s=0.0, rho=0.0, makeup=0.0)


def design(p, link=0, fs=FS):
    if p.mode not in MODES:
        raise ValueError(f"mode {p.mode!r}")
    mode = MODES.index(p.mode)
    w = p.knee_db / LOG2DB if p.knee_db >= KNEE_MIN_DB else 0.0
    hw, inv2w = (w / 2.0, 1.0 / (2.0 * w)) if w else (0.0, 0.0)
    rng = -max(RANGE_MIN_DB, min(0.0, p.range_db)) / LOG2DB
    if mode == COMP:
        r = p.ratio
        s = 0.0 if r <= 1.0 else 1.0 if r >= RATIO_INF else 1.0 - 1.0 / r
        rho = RHO_NONE
        a_inc, a_dec = alpha(p.attack_ms, fs), alpha(p.release_ms, fs)
    else:
        s = (min(max(p.ratio, 1.0), EXP_RATIO_MAX) - 1.0) if mode == EXP else 0.0
        rho = rng
        a_inc, a_dec = alpha(p.release_ms, fs), alpha(p.attack_ms, fs)
    hpf_on = p.key_hpf_hz > 0.0
    if hpf_on:
        g = math.tan(math.pi * p.key_hpf_hz / fs)
        k = 1.0 / p.key_hpf_q
        a1 = 1.0 / (1.0 + g * (g + k))
    else:
        g = a1 = k = 0.0
    c = Coefs(mode=mode, link=link, hpf_on=hpf_on, t=p.threshold_db / LOG2DB, s=s,
              hw=hw, inv2w=inv2w, rho=rho, hyst=GATE_HYST_DB / LOG2DB,
              makeup=p.makeup_db / LOG2DB, a_inc=a_inc, a_dec=a_dec,
              hold=int(math.floor(p.hold_ms * 1e-3 * fs + 0.5)),
              hpf_g=g, hpf_a1=a1, hpf_k=k)
    return c if p.on else to_identity(c)


# ----- the fixed-point format ------------------------------------------------------

LF = 16                     # levels and log2 gains
SF = 12                     # s and inv2w
YF = 32                     # the ballistic state
AMB = 17                    # an alpha word's mantissa bits
HGF, HAF, HKF = 21, 16, 16  # the key high-pass: g, a1, k
HSB = 27                    # the key high-pass's signal and state words
TAB = 7                     # log2 / exp2: 128 linear segments (64 left 0.0002 dB of gain
                            # error, which modulates as the gain moves: -93 dB vs -102 dB)
L_MIN = -24 << LF           # the level of a zero key
C_MIN = -24 << LF           # the gain's range: 2^-24 .. 2^4
C_MAX = (4 << LF) - 1
RHO_MAX = (32 << LF) - 1


def _r(x):
    return int(math.floor(x + 0.5))


LOG_TAB = tuple(_r(math.log2(1.0 + i / (1 << TAB)) * (1 << LF)) for i in range((1 << TAB) + 1))
EXP_TAB = tuple(_r(2.0 ** (i / (1 << TAB)) * (1 << LF)) for i in range((1 << TAB) + 1))

# the slot's words: name, width (bits, as the bank stores them), signed, smoothed
WORDS = (
    ("ctl",    8,  False, False),    # {link 5, hpf_on 1, mode 2}
    ("t",      22, True,  True),
    ("s",      18, True,  True),
    ("hw",     20, True,  True),
    ("inv2w",  18, True,  True),
    ("rho",    22, True,  True),
    ("hyst",   18, True,  True),
    ("makeup", 20, True,  True),
    ("a_inc",  23, False, False),    # {sh 6, mant 17}
    ("a_dec",  23, False, False),
    ("hold",   17, False, False),
    ("hpf_g",  18, True,  False),
    ("hpf_a1", 18, True,  False),
    ("hpf_k",  18, True,  False),
)
NW = len(WORDS)
SMOOTHED = tuple(wd[3] for wd in WORDS)
(W_CTL, W_T, W_S, W_HW, W_INV2W, W_RHO, W_HYST, W_MAKEUP,
 W_AINC, W_ADEC, W_HOLD, W_HG, W_HA1, W_HK) = range(NW)

_rnd = svf_eq._rnd
_sat = svf_eq._sat


def _q(x, f):
    return _r(x * (1 << f))


def alpha_word(a):
    """alpha -> {sh, mant}: alpha = mant 2^-(sh + 16), mant in [2^16, 2^17).
    0 stays 0 (the ballistics then snap: instant)."""
    if a <= 0.0:
        return 0
    if not a < 1.0:
        raise ValueError(f"alpha {a} must be < 1")
    p = 16 - math.floor(math.log2(a))
    mant = _q(a, p)
    if mant >= 1 << AMB:
        p -= 1
        mant = _q(a, p)
    return ((p - 16) << AMB) | mant


def alpha_value(w):
    if w == 0:
        return 0.0
    return (w & ((1 << AMB) - 1)) * 2.0 ** -((w >> AMB) + 16)


def _fits(x, bits, signed):
    if signed:
        return -(1 << (bits - 1)) <= x < (1 << (bits - 1))
    return 0 <= x < (1 << bits)


def quantize(c):
    """Coefs -> the slot's 14 words (ints), or raise if one doesn't fit."""
    w = [0] * NW
    w[W_CTL] = (c.link << 3) | (int(bool(c.hpf_on)) << 2) | c.mode
    w[W_T] = _q(c.t, LF)
    w[W_S] = _q(c.s, SF)
    w[W_HW] = _q(c.hw, LF)
    w[W_INV2W] = _q(c.inv2w, SF)
    w[W_RHO] = min(_q(c.rho, LF), RHO_MAX)
    w[W_HYST] = _q(c.hyst, LF)
    w[W_MAKEUP] = _q(c.makeup, LF)
    w[W_AINC] = alpha_word(c.a_inc)
    w[W_ADEC] = alpha_word(c.a_dec)
    w[W_HOLD] = c.hold
    w[W_HG] = _q(c.hpf_g, HGF)
    w[W_HA1] = _q(c.hpf_a1, HAF)
    w[W_HK] = _q(c.hpf_k, HKF)
    for (name, bits, signed, _sm), x in zip(WORDS, w):
        if not _fits(x, bits, signed):
            raise OverflowError(f"word {name} = {x} doesn't fit {bits} bits")
    return tuple(w)


def dequantize(w):
    ctl = w[W_CTL]
    return Coefs(mode=ctl & 3, link=ctl >> 3, hpf_on=bool((ctl >> 2) & 1),
                 t=w[W_T] / (1 << LF), s=w[W_S] / (1 << SF), hw=w[W_HW] / (1 << LF),
                 inv2w=w[W_INV2W] / (1 << SF), rho=w[W_RHO] / (1 << LF),
                 hyst=w[W_HYST] / (1 << LF), makeup=w[W_MAKEUP] / (1 << LF),
                 a_inc=alpha_value(w[W_AINC]), a_dec=alpha_value(w[W_ADEC]),
                 hold=w[W_HOLD], hpf_g=w[W_HG] / (1 << HGF),
                 hpf_a1=w[W_HA1] / (1 << HAF), hpf_k=w[W_HK] / (1 << HKF))


# ----- the fixed-point pieces (bit-true) ---------------------------------------------

def log2_fx(a):
    """|k| (an int, 0 .. 2^23) -> its level, LF fraction bits, full scale 0."""
    if a == 0:
        return L_MIN
    p = a.bit_length() - 1
    f = (a >> (p - LF)) if p >= LF else (a << (LF - p))
    f &= (1 << LF) - 1
    i, fr = f >> (LF - TAB), f & ((1 << (LF - TAB)) - 1)
    lg = LOG_TAB[i] + _rnd((LOG_TAB[i + 1] - LOG_TAB[i]) * fr, LF - TAB)
    return ((p - 23) << LF) + lg


def exp2_fx(c):
    """c (LF fraction bits) -> (m, n): 2^c = m 2^(n - 16), m in [2^16, 2^17]."""
    n = c >> LF
    f = c & ((1 << LF) - 1)
    i, fr = f >> (LF - TAB), f & ((1 << (LF - TAB)) - 1)
    return EXP_TAB[i] + _rnd((EXP_TAB[i + 1] - EXP_TAB[i]) * fr, LF - TAB), n


def apply_gain(x, m, n):
    return _sat(_rnd(x * m, LF - n), 24)


def curve_fx(w, le, closed):
    """The static curve: (x_L, closed). le: the level (LF)."""
    mode = w[W_CTL] & 3
    t = w[W_T]
    if mode == GATE:
        closed = le < t if closed else le < t - w[W_HYST]
        return (w[W_RHO] if closed else 0), closed
    u = le - t if mode == COMP else t - le
    hw = w[W_HW]
    if u <= -hw:
        v = 0
    elif u < hw:
        q = u + hw
        v = _rnd(_rnd(q * (q >> 2), 14) * w[W_INV2W], SF)
    else:
        v = u
    return min(_rnd(w[W_S] * v, SF), w[W_RHO]), closed


class KeyHpf:
    """The key high-pass, bit-true: the state-variable filter (svf_eq) in the
    g form, out = v0 - k v1 - v2, with error feedback on all three roundings
    (each remainder is carried into the same sum at the next sample; in the
    RTL it enters the DSP's C input, so it costs no multiply):
        v3 = v0 - ic2
        s0 = g v3 + e0;           t  = rnd(s0, HGF);       e0 = s0 - (t << HGF)
        s1 = a1 (ic1 + t) + e1;   v1 = rnd(s1, HAF);       e1 = s1 - (v1 << HAF)
        s2 = g v1 + e2;           v2 = ic2 + rnd(s2, HGF); e2 = the remainder
        ic1 = 2 v1 - ic1;  ic2 = 2 v2 - ic2;  out = sat24(v0 - rnd(k v1, HKF) - v2)
    (every intermediate saturated to HSB bits). Without the feedback a DC key
    leaves a residual (-90 dBFS at a 20 Hz corner); with it, none."""

    def __init__(self, ef=True):
        self.ef = ef
        self.ic1 = self.ic2 = self.e0 = self.e1 = self.e2 = 0

    def step(self, v0, g, a1, k):
        v3 = _sat(v0 - self.ic2, HSB)
        s0 = g * v3 + self.e0
        q0 = _rnd(s0, HGF)
        t = _sat(q0, HSB)
        s1 = a1 * _sat(self.ic1 + t, HSB) + self.e1
        q1 = _rnd(s1, HAF)
        s2 = g * _sat(q1, HSB) + self.e2
        q2 = _rnd(s2, HGF)
        if self.ef:
            self.e0 = s0 - (q0 << HGF)
            self.e1 = s1 - (q1 << HAF)
            self.e2 = s2 - (q2 << HGF)
        v1 = _sat(q1, HSB)
        v2 = _sat(self.ic2 + q2, HSB)
        self.ic1 = _sat(2 * v1 - self.ic1, HSB)
        self.ic2 = _sat(2 * v2 - self.ic2, HSB)
        return _sat(v0 - _rnd(k * v1, HKF) - v2, 24)


class _FixedSlot:
    def __init__(self):
        self.y = 0              # YF fraction bits
        self.cnt = 0
        self.closed = False
        self.hpf = KeyHpf()

    def ballistics(self, w, xl):
        """x_L -> yr (LF), the reduction after this sample."""
        yr = _rnd(self.y, YF - LF)
        d = xl - yr
        if d == 0:
            self.cnt = w[W_HOLD]
            return yr
        rising = d > 0
        held = rising if (w[W_CTL] & 3) != COMP else not rising
        if held and self.cnt > 0:
            self.cnt -= 1
            return yr
        if not held:
            self.cnt = w[W_HOLD]
        aw = w[W_AINC] if rising else w[W_ADEC]
        inc = _rnd(d * (aw & ((1 << AMB) - 1)), aw >> AMB)
        if inc == 0:
            self.y = xl << (YF - LF)
        else:
            self.y += inc
        return _rnd(self.y, YF - LF)


class FixedPool:
    """S slots, bit-true. process(xs, keys, words) runs one frame: xs and keys
    one 24-bit int per slot, words one 14-word tuple per slot. Returns
    (outs, meters, gains): meters the reductions yr (LF), gains the (m, n)."""

    def __init__(self, slots=32):
        self.st = [_FixedSlot() for _ in range(slots)]

    def process(self, xs, keys, words):
        n = len(self.st)
        lv = [0] * n
        gmax = {}
        for i in range(n):
            w = words[i]
            ctl = w[W_CTL]
            kh = self.st[i].hpf.step(keys[i], w[W_HG], w[W_HA1], w[W_HK])
            lv[i] = log2_fx(abs(kh if (ctl >> 2) & 1 else keys[i]))
            link = ctl >> 3
            if link:
                gmax[link] = max(gmax.get(link, L_MIN), lv[i])
        outs, meters, gains = [], [], []
        for i in range(n):
            w = words[i]
            st = self.st[i]
            link = w[W_CTL] >> 3
            le = gmax[link] if link else lv[i]
            xl, st.closed = curve_fx(w, le, st.closed)
            yr = st.ballistics(w, xl)
            c = min(max(w[W_MAKEUP] - yr, C_MIN), C_MAX)
            m, e = exp2_fx(c)
            outs.append(apply_gain(xs[i], m, e))
            meters.append(yr)
            gains.append((m, e))
        return outs, meters, gains


# ----- floating point (the reference) ------------------------------------------------

def level_float(k):
    a = abs(k)
    return max(math.log2(a / 2.0 ** 23), -24.0) if a else -24.0


def curve_float(c, le, closed):
    if c.mode == GATE:
        closed = le < c.t if closed else le < c.t - c.hyst
        return (c.rho if closed else 0.0), closed
    u = le - c.t if c.mode == COMP else c.t - le
    if u <= -c.hw:
        v = 0.0
    elif u < c.hw:
        v = (u + c.hw) ** 2 * c.inv2w
    else:
        v = u
    return min(c.s * v, c.rho), closed


def _hpf_coefs(c):
    g, k = c.hpf_g, c.hpf_k
    a1 = c.hpf_a1
    return (a1, g * a1, g * g * a1, 1.0, -k, -1.0)


class _FloatSlot:
    def __init__(self):
        self.y = 0.0
        self.cnt = 0
        self.closed = False
        self.hpf = None
        self.hpf_c = None

    def ballistics(self, c, xl):
        d = xl - self.y
        if d == 0.0:
            self.cnt = c.hold
            return self.y
        rising = d > 0
        held = rising if c.mode != COMP else not rising
        if held and self.cnt > 0:
            self.cnt -= 1
            return self.y
        if not held:
            self.cnt = c.hold
        self.y += (c.a_inc if rising else c.a_dec) * d
        return self.y


class FloatPool:
    """The same processor in floating point: exact log2 and exp2, exact
    alpha. process(xs, keys, coefs) like FixedPool (coefs one Coefs per
    slot); outs are floats (24-bit units, unsaturated)."""

    def __init__(self, slots=32):
        self.st = [_FloatSlot() for _ in range(slots)]

    def process(self, xs, keys, coefs):
        n = len(self.st)
        lv = [0.0] * n
        gmax = {}
        for i in range(n):
            c, st = coefs[i], self.st[i]
            hc = _hpf_coefs(c)
            if st.hpf is None or st.hpf_c != hc:
                old = st.hpf
                st.hpf = svf_eq.FloatBand(hc)
                if old is not None:
                    st.hpf.ic1, st.hpf.ic2 = old.ic1, old.ic2
                st.hpf_c = hc
            kh = st.hpf.step(float(keys[i]))
            lv[i] = level_float(kh if c.hpf_on else keys[i])
            if c.link:
                gmax[c.link] = max(gmax.get(c.link, -24.0), lv[i])
        outs, meters, gains = [], [], []
        for i in range(n):
            c, st = coefs[i], self.st[i]
            le = gmax[c.link] if c.link else lv[i]
            xl, st.closed = curve_float(c, le, st.closed)
            y = st.ballistics(c, xl)
            g = 2.0 ** min(max(c.makeup - y, -24.0), 4.0)
            outs.append(xs[i] * g)
            meters.append(y)
            gains.append(g)
        return outs, meters, gains


# ----- the coefficient smoother over a slot's words ------------------------------------

class Smoother:
    """coef_smooth (rtl/coef_smooth.sv, svf_eq.smooth_step) on the SMOOTHED
    words; the others jump. One step per frame (each word is read once per
    frame). init: the words the smoother starts from (default all zero = the
    reset state)."""

    def __init__(self, slots, k=8, init=None):
        self.k = k
        init = init or [(0,) * NW] * slots
        self.cur = [[x << k for x in w] for w in init]

    def step(self, targets):
        out = []
        for cur, tgt in zip(self.cur, targets):
            vals = []
            for j in range(NW):
                if SMOOTHED[j]:
                    cur[j] = svf_eq.smooth_step(cur[j], tgt[j], self.k)
                else:
                    cur[j] = tgt[j] << self.k
                vals.append(cur[j] >> self.k)
            out.append(tuple(vals))
        return out
