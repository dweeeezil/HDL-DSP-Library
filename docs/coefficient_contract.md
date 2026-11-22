# The coefficient contract

How a block's parameters (gains, filter coefficients, times) reach it from the control plane. From FPGAmixer `docs/architecture_modules.md` §3 (Phase 9 C3; LF1 and LF2 of the library foundation, October 2026; `coef_swap` from its step 3).

## The read port

A block drives an address and gets a word of coefficients one cycle later, one coefficient per lane (time-shared blocks read one word per cycle).

| Signal | Direction | Meaning |
|---|---|---|
| `coef_addr` | block → bank | the word to read (may change every cycle, also when idle) |
| `coef_data` | bank → block | that word, one cycle later |
| `coef_rd` | block → (smoother) | high in the cycle of a **real** read. **Each word is read exactly once per frame.** |
| `coef_swap` | block → bank | the cycle where the bank may swap: the read in that cycle still sees the old bank, every later read the new one |

Layout of a bank: N_ROWS rows of ROW_LEN coefficients, register index k = r·ROW_LEN + c; with LANES lanes, row r is served by lane r % LANES at word (r / LANES)·ROW_LEN + c, lane l at `coef_data[l*W +: W]`. Lane slots past the last row read 0.

## One whole bank per frame

The bank (`coef_bank_ram`) is double-buffered: software writes a shadow, COMMIT copies it into the idle bank, and the bank swaps on its `frame_i`, **which the platform wires to the block's `coef_swap`**. A block places `coef_swap` so that all of one frame's reads fall between two swaps:

- a block that reads per input beat swaps on its input's last beat (the new bank applies from the next frame);
- a block that starts a frame's reads on its input's last beat (a matrix) swaps there (the new bank applies to that frame);
- a block with another schedule (reads in the middle of a frame, a delay line) states its own point.

Each bank commits independently, so which frame a commit first reaches differs per block; the guarantee is **one whole bank per frame per block**, however far down a long chain the frame runs.

## Smoothing (click-free changes)

`coef_smooth` sits on a read port between the bank and the block, the same port on both sides, so neither knows it is there. On each real read (`coef_rd`) it moves the coefficient's current value one-pole toward the bank's target (`cur += (target − cur) >>> K`, K extra fraction bits, a snap within one LSB), so it **arrives exactly** and **never overshoots**; τ = 2^K frames (FPGAmixer: K = 8, 5.3 ms). It relies on the once-per-frame rule.

A lane whose words must not glide (an integer, a packed field, a mantissa with its exponent) is named in the smoother's `NOSMOOTH` mask and passes through unsmoothed, in the same cycle as the others. A block with such words states its mask in its package (`lib_dynamics_pkg::NOSMOOTH_LANES`) and lays out its words so that a lane means the same kind of word in every entry.

**A block states whether its coefficients may be smoothed this way.** Gains and crosspoints may. A coefficient set whose intermediate values aren't safe (decision LF4: e.g. some filter forms) states **crossfade** instead: the block runs the old and the new set for a few ms and fades between them, and no smoother goes on its port.

## Sources

`coef_bank_ram` (behind a register window, `axil_coef_window`) in a PS build; `coef_flat_reader` over a flat vector for constants and TBs (`LATCH = 1` to swap on `frame_i` like the bank). The block can't tell which.
