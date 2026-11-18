# Writing a block

Every block starts from the template (`template/`) and follows the same pattern, so any block can be read, tested and composed the same way (FPGAmixer decision HD5).

## Steps

1. **Copy** `template/lib_template.sv`, `lib_template_pkg.sv`, `lib_template_regs_axil.sv` and `tb_lib_template.sv` into the block's folder (a new directory next to `template/`, named after the block), and rename `lib_template` throughout.
2. **The header:** keep its sections and fill them in (below).
3. **The package:** its latency, its occupancy, and `fits()`: the exact condition under which it keeps up with the frame rate (the stream contract). The block checks it at elaboration; whatever composes it checks it too.
4. **The RTL:** stream in, stream out, the read port with `coef_addr`, `coef_rd`, `coef_swap` (the coefficient contract).
5. **The binding:** its own ID (two letters + a revision), its CONFIG word (whatever software must know to drive it: sizes, widths, which instance), the geometry of its bank. Nothing else changes.
6. **The TB:** a bit-exact model (64-bit), random coefficients and audio every frame with the extremes over-represented, the bank a `coef_flat_reader` with `LATCH` on the block's `coef_swap`, `pcm_stream_monitor` with `SPANS` and the stated timing, a count of real reads per frame, several sizes; and the binding over AXI4-Lite (ID, CONFIG, reset bank, nothing before COMMIT, the whole bank after it).
7. **Mutants:** a list in `scripts/mutants/<block>.json` (one per deliberate fault: the swap point, the read strobe, the arithmetic's edges, the timing, the binding's header). Every one must be killed, or argued equivalent in the block's notes.
8. **The regression:** a target in `scripts/xsim_regress.ps1`.
9. **The netlist run:** a target in `scripts/netsim.ps1`. The same TB and vectors against Vivado's synthesized netlist must also pass bit-exact. XSim simulates the RTL as the standard says, but synthesis may build something else. `lib_svf_eq` passed in RTL and failed on the board (2026-11-18): Vivado 2026.1 trimmed a RAM of sign-extended words to 30 bits and dropped the sign. **Store raw samples in RAMs and widen them on the way out.**

## The header sections

| Section | What it states |
|---|---|
| Function | what it computes, the number formats, rounding and saturation |
| Streams | its input and output streams under the stream contract; channel counts; anything about order or gaps |
| Coefficients | the bank's layout; when `coef_rd` is high; where `coef_swap` is and why every frame's reads fall between two swaps; **smoothing: whether its coefficients may be smoothed (`coef_smooth`) or need a crossfade** (decision LF4) |
| Timing | latency (output beat after input beat), occupancy, `fits()` |
| Resources | DSPs, RAMs, what grows with N |

## Sidechains (blocks with a second input)

Their extra input is picked like a channel source (decision HD6): a `sidechain` module on the channel, an enum of choices (decision LF6: the input channels and the buses), and in the core a frame tap that keeps one frame of the chosen stream, so the sidechain arrives one frame behind (decision LF7, 20.8 µs: irrelevant for detection, and no ordering problem). The frame tap is built with the first sidechain block.

## The server side (FPGAmixer's OSC server)

A block becomes controllable through two layers in FPGAmixer's `tools/`:

1. **Hardware access** (`mixer_hw.py`): a `RegWindow` subclass. It checks the window's ID on open, so a bitstream without the window is refused instead of hanging the bus. It decodes CONFIG into the block's sizes and formats. It has `describe()` (one line for logs), and converts the block's units into coefficient codes, written to the shadow and committed together (`write_coefs(..., commit=True)`), so they all change on one frame.
2. **The parameter model:** the block's zone and modules in the OSC standard, with their metadata (ranges, units, enum labels for `optionLabels`), stored and restored with the mix and snapshots like the existing zones.

Both are written with the first real block (an EQ, the user's choice for step 4), and this section is then filled in from it.
