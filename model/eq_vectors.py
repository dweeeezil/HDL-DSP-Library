#!/usr/bin/env python3
"""
eq_vectors.py -- test vectors for blocks/svf_eq/tb_lib_svf_eq.sv, from the
reference model (svf_eq.FixedBand, EQ_FMT), bit for bit. The library's
regression script runs it into the TB's run directory before XSim, so the
vectors always match the model and are never checked in.

    python eq_vectors.py --out <dir> [--slots 32 --bands 8 --frames 64 --seed 1]

Writes:
  meta.hex   FRAMES, SLOTS, BANDS, N_PHASES, then each phase's first frame
  coefs.hex  per phase, S*B*6 words (register index order: (slot*B + band)*6 + j,
             j = a1 a2 a3 m0 m1 m2), 26-bit two's complement
  in.hex     FRAMES*S input samples (frame-major), 24-bit two's complement
  out.hex    FRAMES*S expected outputs
Phases: all flat (the output must equal the input), random designs of every
type, extremes (20 Hz / 20 kHz, +-15 dB, Q 0.1 / 10: saturation, the
low-frequency cases), random again. A phase's coefficients apply from its
first frame on (the block latches them at that frame's last input beat).
"""

import argparse
import math
import os
import random
import sys

import svf_eq as m

PHASE_STARTS = (0, 6, 26, 46, 64)
STRESS = 4          # the last phase: overload (see stress_coefs), to the end
FRAMES = 448
EXTREMES = [(k, f, g, q) for k in m.KINDS for f in (20.0, 20000.0) for g in (-15.0, 15.0) for q in (0.1, 10.0)]


def hexw(x, bits):
    return format(x & ((1 << bits) - 1), "0{}x".format((bits + 3) // 4))


def random_design(rnd):
    if rnd.random() < 0.2:
        return m.IDENTITY.as_tuple()
    kind = rnd.choice(m.KINDS)
    f = 20.0 * (1000.0 ** rnd.random())
    g = rnd.uniform(-15.0, 15.0)
    q = 0.1 * (100.0 ** rnd.random())
    return m.design(kind, f, g, q).as_tuple()


def phase_coefs(phase, s_n, b_n, rnd, fmt):
    """[slot][band] -> 6 quantized ints."""
    out = []
    for s in range(s_n):
        row = []
        for b in range(b_n):
            if phase == STRESS:
                # seven +15 dB boosts at 2 kHz overload the chain (every
                # inter-band signal saturated), the last band a resonant
                # low-pass whose state swings against its input: v0 - ic2
                # leaves the signal range, so its saturation is exercised
                c = (m.design("lowpass", 2000.0, 0.0, 10.0) if b == b_n - 1
                     else m.design("peak", 2000.0, 15.0, 1.0)).as_tuple()
            elif phase == 0:
                c = m.IDENTITY.as_tuple()
            elif phase == 2:
                c = m.design(*EXTREMES[(s * b_n + b) % len(EXTREMES)]).as_tuple()
            else:
                c = random_design(rnd)
            row.append(m.quantize(c, fmt))
        out.append(row)
    return out


def input_sample(rnd, frame, slot):
    if frame >= PHASE_STARTS[STRESS]:                    # a full-scale 2 kHz square
        return (1 << 23) - 1 if (frame + slot) % 24 < 12 else -(1 << 23)
    kind = (slot + frame // 8) % 4
    if kind == 0:
        return rnd.randrange(-(1 << 23), 1 << 23)                       # full-scale noise
    if kind == 1:
        return max(-(1 << 23), min((1 << 23) - 1, int(rnd.gauss(0, 0.1) * (1 << 23))))
    if kind == 2:
        return int(0.5 * (1 << 23) * math.sin(2 * math.pi * frame * (slot + 1) / 97.0))
    return 0 if rnd.random() < 0.7 else rnd.choice((-(1 << 23), (1 << 23) - 1))


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--slots", type=int, default=32)
    ap.add_argument("--bands", type=int, default=8)
    ap.add_argument("--frames", type=int, default=FRAMES)
    ap.add_argument("--seed", type=int, default=1)
    a = ap.parse_args(argv)
    fmt = m.EQ_FMT
    rnd = random.Random(a.seed)
    os.makedirs(a.out, exist_ok=True)
    phases = [phase_coefs(p, a.slots, a.bands, rnd, fmt) for p in range(len(PHASE_STARTS))]
    bands = [[m.FixedBand(phases[0][s][b], fmt) for b in range(a.bands)] for s in range(a.slots)]
    ins, outs = [], []
    phase = 0
    v3_sat = 0                            # steps where v0 - ic2 left the signal range
    lim = 1 << (fmt.sig_bits - 1)
    for f in range(a.frames):
        if phase + 1 < len(PHASE_STARTS) and f == PHASE_STARTS[phase + 1]:
            phase += 1
            for s in range(a.slots):
                for b in range(a.bands):
                    bands[s][b].q = phases[phase][s][b]
        for s in range(a.slots):
            x = input_sample(rnd, f, s)
            v = m.to_internal(x, fmt)
            for b in range(a.bands):
                d = v - bands[s][b].ic2
                if d >= lim or d < -lim:
                    v3_sat += 1
                v = bands[s][b].step(v)
            y = m.to_24(v, fmt)
            if phase == 0 and y != x:
                raise SystemExit(f"model: flat isn't identity (frame {f} slot {s})")
            ins.append(x)
            outs.append(y)
    with open(os.path.join(a.out, "meta.hex"), "w") as fh:
        for v in (a.frames, a.slots, a.bands, len(PHASE_STARTS)) + PHASE_STARTS:
            fh.write(hexw(v, 32) + "\n")
    with open(os.path.join(a.out, "coefs.hex"), "w") as fh:
        for ph in phases:
            for s in range(a.slots):
                for b in range(a.bands):
                    for x in ph[s][b]:
                        fh.write(hexw(x, 26) + "\n")
    for name, vals in (("in.hex", ins), ("out.hex", outs)):
        with open(os.path.join(a.out, name), "w") as fh:
            fh.write("\n".join(hexw(v, 24) for v in vals) + "\n")
    sat = sum(1 for y in outs if abs(y) >= (1 << 23) - 1)
    print(f"eq_vectors: {a.frames} frames x {a.slots} slots x {a.bands} bands, "
          f"{len(PHASE_STARTS)} phases, {sat} saturated outputs, {v3_sat} v3 saturations -> {a.out}")
    if a.frames > PHASE_STARTS[STRESS] and v3_sat == 0:
        raise SystemExit("eq_vectors: the stress phase never saturated v3 (the vectors don't cover it)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
