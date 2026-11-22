#!/usr/bin/env python3
"""
dyn_vectors.py -- test vectors for blocks/dynamics/tb_lib_dynamics.sv, from
the reference model (dynamics.FixedPool behind dynamics.Smoother, i.e. the
block behind a coef_smooth with NOSMOOTH on the non-gliding lanes), bit for
bit. The library's regression script runs it into the TB's run directory
before XSim, so the vectors always match the model and are never checked in.

    python dyn_vectors.py --out <dir> [--slots 32 --frames 2400 --k 4 --seed 1]

Writes:
  meta.hex   FRAMES, SLOTS, NL, N_PHASES, K, then each phase's first frame
  coefs.hex  per phase, 2 * S * NL words (register index order:
             (2 * slot + entry) * NL + lane; lib_dynamics_pkg), 23-bit two's
             complement
  in.hex     FRAMES * S input samples (frame-major), 24-bit two's complement
  key.hex    FRAMES * S key samples
  out.hex    FRAMES * S expected outputs
  mtr.hex    FRAMES * S expected meters (the reduction, 16 fraction bits), 24-bit
Phases: identity (all zero: the output must equal the input); random
settings of every mode, link groups of 1, 2, 3 and the last group number,
external keys, the key high-pass, slow and fast times, holds; the extremes
(saturation, inf:1, 20:1, a 24 dB knee, +24 dB makeup); a removal (every
slot faded to identity, release forced fast), which must end bit-exact.
A phase's words apply from its first frame on (the block reads every word
after that frame's last input beat).
Also checks that lib_dynamics_pkg.sv's tables are the model's.
"""

import argparse
import dataclasses
import math
import os
import random
import re
import sys

import dynamics as d

NL = 11
# entry A lanes, entry B lanes (lib_dynamics_pkg)
LANES_A = {d.W_CTL: 7, d.W_HG: 8, d.W_HA1: 9, d.W_HK: 10}
LANES_B = {d.W_T: 0, d.W_S: 1, d.W_HW: 2, d.W_INV2W: 3, d.W_RHO: 4, d.W_HYST: 5,
           d.W_MAKEUP: 6, d.W_AINC: 7, d.W_ADEC: 8, d.W_HOLD: 9}
FRAMES = 2400
PHASE_STARTS = (0, 48, 1200, 1800)
P_IDENTITY, P_RANDOM, P_EXTREME, P_REMOVE = range(4)
LINKS = {0: 1, 1: 1, 2: 2, 3: 2, 4: 2, 5: 3, 30: 31, 31: 31}
EXT_KEY = {6, 7, 13, 20, 2, 16}      # slots keyed by another slot's input (slot s by s + 7)
# Targeted slots (each closes a mutant the random settings left alive):
SNAP_SLOT = 8        # an instant attack (alpha word 0): it rises only through the snap
ZEROKEY_SLOT = 16    # an expander keyed by a silent slot (23): the zero key's floor L_MIN shows
FLAG_SLOT = 22       # threshold -15 dB in both phases: a compressor over -20 dBFS (the gate's flag,
                     # wrongly moved, would close), then a gate over -16.5 dBFS, inside its
                     # hysteresis band, so the flag it starts with decides open or closed


def hexw(x, bits):
    return format(x & ((1 << bits) - 1), "0{}x".format((bits + 3) // 4))


def bank(words):
    """per-slot 14-word tuples -> the 2 * S * NL register values."""
    out = [0] * (2 * len(words) * NL)
    for s, w in enumerate(words):
        for j, ln in LANES_A.items():
            out[(2 * s) * NL + ln] = w[j]
        for j, ln in LANES_B.items():
            out[(2 * s + 1) * NL + ln] = w[j]
    return out


def random_params(rnd, s):
    mode = rnd.choice(d.MODES)
    p = d.Params(mode=mode,
                 threshold_db=rnd.uniform(-50.0, -6.0),
                 ratio=rnd.choice((1.5, 2.0, 4.0, 10.0, 100.0)) if mode == "compressor"
                 else rnd.uniform(1.2, 20.0),
                 knee_db=rnd.choice((0.0, 0.0, 3.0, 12.0)),
                 attack_ms=rnd.choice((0.05, 0.2, 1.0, 2.0)),
                 release_ms=rnd.choice((1.0, 3.0, 10.0)),
                 hold_ms=rnd.choice((0.0, 0.5, 1.0)) if mode != "compressor" else rnd.choice((0.0, 0.0, 0.3)),
                 range_db=rnd.uniform(-80.0, -10.0),
                 makeup_db=rnd.choice((0.0, 3.0, 12.0)),
                 key_hpf_hz=rnd.choice((0.0, 0.0, 20.0, 100.0, 500.0)))
    if s == 9:
        p = dataclasses.replace(p, mode="compressor", ratio=4.0, release_ms=5000.0)   # slow alpha
    if s == 10:
        p = dataclasses.replace(p, mode="compressor", ratio=4.0, attack_ms=200.0)
    if s == SNAP_SLOT:
        p = d.Params(threshold_db=-30.0, ratio=4.0, knee_db=0.0, attack_ms=0.0, release_ms=2.0)
    if s == ZEROKEY_SLOT:
        p = d.Params(mode="expander", threshold_db=-30.0, ratio=1.5, knee_db=0.0, attack_ms=1.0,
                     release_ms=1.0, range_db=-80.0)
    if s == FLAG_SLOT:
        p = d.Params(threshold_db=-15.0, ratio=4.0, knee_db=0.0)
    if s in LINKS:                                       # a group shares its settings
        p = dataclasses.replace(random_params(random.Random(LINKS[s]), -1) if s >= 0 else p)
    return p


def extreme_params(s):
    k = s % 8
    if k == 0:
        return d.Params(threshold_db=-60.0, ratio=100.0, knee_db=24.0, attack_ms=0.05, release_ms=1.0, makeup_db=24.0)
    if k == 1:
        return d.Params(threshold_db=0.0, ratio=100.0, knee_db=0.0, attack_ms=0.05, release_ms=5.0, makeup_db=24.0)
    if k == 2:
        return d.Params(mode="expander", threshold_db=-20.0, ratio=20.0, knee_db=24.0, attack_ms=0.05,
                        release_ms=1.0, range_db=-80.0)
    if k == 3:
        return d.Params(mode="gate", threshold_db=-20.0, attack_ms=0.05, hold_ms=2.0, release_ms=0.5,
                        range_db=-80.0, key_hpf_hz=500.0)
    if k == 4:
        return d.Params(mode="gate", threshold_db=-60.0, attack_ms=0.05, hold_ms=0.0, release_ms=0.05,
                        range_db=0.0)
    if k == 5:
        return d.Params(threshold_db=-30.0, ratio=1.0, makeup_db=24.0)          # pure makeup
    if k == 6:
        return d.Params(mode="expander", threshold_db=0.0, ratio=1.2, knee_db=0.1, attack_ms=200.0,
                        release_ms=5000.0, range_db=-80.0, key_hpf_hz=20.0)
    return d.Params(threshold_db=-40.0, ratio=10.0, knee_db=12.0, attack_ms=0.05, release_ms=2.0, makeup_db=6.0,
                    hold_ms=1.0, key_hpf_hz=100.0)


def phase_words(phase, slots, rnd, prev=None):
    out = []
    for s in range(slots):
        link = LINKS.get(s, 0)
        if phase == P_IDENTITY:
            out.append(d.quantize(d.IDENTITY))
            continue
        if phase == P_RANDOM:
            p = random_params(rnd, s)
        elif phase == P_EXTREME:
            p = extreme_params(s if s not in LINKS else LINKS[s])
            if s == FLAG_SLOT:
                p = d.Params(mode="gate", threshold_db=-15.0, attack_ms=0.05, release_ms=0.5, range_db=-80.0)
        c = d.design(p, link=link) if phase != P_REMOVE else None
        if phase == P_REMOVE:
            c = dataclasses.replace(d.to_identity(d.dequantize(prev[s])), a_dec=d.alpha(0.25), a_inc=d.alpha(0.25))
            # 0.25 ms: a 60 dB reduction releases exactly in ~170 frames, inside the phase
        out.append(d.quantize(c))
    return out


def input_sample(frame, slot, rnd):
    if slot == FLAG_SLOT:                                  # -20 dBFS, then -16.5 dBFS from phase 2
        db_ = -20.0 if frame < PHASE_STARTS[P_EXTREME] else -16.5
        return int(10 ** (db_ / 20) * (2 ** 23 - 1))
    k = slot % 6
    n = frame
    on = (n // 150) % 2 == 0
    if k == 0:                                             # a tone with a level envelope
        amp = 0.5 if on else 10 ** (-50 / 20)
        return int(amp * (2 ** 23 - 1) * math.sin(2 * math.pi * 1000.0 * n / 48000.0 + slot))
    if k == 1:                                             # full-scale noise, gated
        return rnd.randrange(-(1 << 23), 1 << 23) if on or rnd.random() < 0.05 else 0
    if k == 2:                                             # decaying bursts
        env = math.exp(-((n % 300) / 60.0))
        return int(0.9 * env * (2 ** 23 - 1) * math.sin(2 * math.pi * 3000.0 * n / 48000.0))
    if k == 3:                                             # a low tone (for the key high-pass)
        return int(0.7 * (2 ** 23 - 1) * math.sin(2 * math.pi * 40.0 * n / 48000.0))
    if k == 4:                                             # a full-scale square
        return (1 << 23) - 1 if (n // 24) % 2 == 0 else -(1 << 23)
    return 0 if rnd.random() < 0.97 else rnd.choice((-(1 << 23), (1 << 23) - 1, 1, -1))


def check_pkg_tables(pkg_path):
    text = open(pkg_path, encoding="utf-8").read()
    for name, tab in (("LOG_TAB", d.LOG_TAB), ("EXP_TAB", d.EXP_TAB)):
        m = re.search(name + r"\s*\[\d+\]\s*=\s*'\{(.*?)\};", text, re.S)
        if not m:
            raise SystemExit(f"dyn_vectors: {name} not found in {pkg_path}")
        vals = tuple(int(v) for v in re.findall(r"18'd(\d+)", m.group(1)))
        if vals != tab:
            raise SystemExit(f"dyn_vectors: {name} in {pkg_path} isn't the model's")


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--slots", type=int, default=32)
    ap.add_argument("--frames", type=int, default=FRAMES)
    ap.add_argument("--k", type=int, default=4)
    ap.add_argument("--seed", type=int, default=1)
    a = ap.parse_args(argv)
    here = os.path.dirname(os.path.abspath(__file__))
    check_pkg_tables(os.path.join(here, "..", "blocks", "dynamics", "lib_dynamics_pkg.sv"))
    rnd = random.Random(a.seed)
    os.makedirs(a.out, exist_ok=True)
    phases = []
    for p in range(len(PHASE_STARTS)):
        phases.append(phase_words(p, a.slots, rnd, phases[-1] if phases else None))
    pool = d.FixedPool(a.slots)
    sm = d.Smoother(a.slots, k=a.k)
    ins, keys, outs, mtrs = [], [], [], []
    phase = 0
    gate_moves = sat = 0
    last_identity = True
    for f in range(a.frames):
        if phase + 1 < len(PHASE_STARTS) and f == PHASE_STARTS[phase + 1]:
            phase += 1
        xs = [input_sample(f, s, rnd) for s in range(a.slots)]
        ks = [xs[(s + 7) % a.slots] if s in EXT_KEY else xs[s] for s in range(a.slots)]
        before = [st.closed for st in pool.st]
        o, m, _g = pool.process(xs, ks, sm.step(phases[phase]))
        gate_moves += sum(1 for st, b in zip(pool.st, before) if st.closed != b)
        sat += sum(1 for y in o if abs(y) >= (1 << 23) - 1 and y != 0)
        if phase == P_IDENTITY and o != xs:
            raise SystemExit(f"model: identity isn't exact (frame {f})")
        if f >= a.frames - 100:
            last_identity = last_identity and o == xs
        ins += xs
        keys += ks
        outs += o
        mtrs += m
    if a.frames == FRAMES:
        if not last_identity:
            raise SystemExit("dyn_vectors: the removal phase didn't end at exact identity")
        if gate_moves < 10 or sat < 100:
            raise SystemExit(f"dyn_vectors: weak coverage (gate moves {gate_moves}, saturated {sat})")
    with open(os.path.join(a.out, "meta.hex"), "w") as fh:
        for v in (a.frames, a.slots, NL, len(PHASE_STARTS), a.k) + PHASE_STARTS:
            fh.write(hexw(v, 32) + "\n")
    with open(os.path.join(a.out, "coefs.hex"), "w") as fh:
        for ph in phases:
            fh.write("\n".join(hexw(v, 23) for v in bank(ph)) + "\n")
    for name, vals in (("in.hex", ins), ("key.hex", keys), ("out.hex", outs), ("mtr.hex", mtrs)):
        with open(os.path.join(a.out, name), "w") as fh:
            fh.write("\n".join(hexw(v, 24) for v in vals) + "\n")
    print(f"dyn_vectors: {a.frames} frames x {a.slots} slots, {len(PHASE_STARTS)} phases, K {a.k}, "
          f"{sat} saturated outputs, {gate_moves} gate moves -> {a.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
