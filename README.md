# HDL-DSP-Library

DSP blocks for the FPGAmixer (a digital matrix mixer on a Genesys ZU-3EG), and the primitives they share, each block simulated and mutation-tested on its own. FPGAmixer uses this repo as a git submodule (`src/lib/`), pinned to a commit, so a change here reaches the mixer only when FPGAmixer updates the pin and its regression passes.

The split (FPGAmixer decision HD3, library-foundation decision LF5): **here** the blocks, their register bindings, their TBs, the template block, and the shared primitives; **in FPGAmixer** the core's composition (`mixer_core`), its own blocks (`pcm_gain`, `pcm_matrix`, the patch converters), the platform and the OSC server.

## Contents

| Path | What |
|---|---|
| `rtl/coef_bank_ram.sv` (+ `constraints/coef_bank_ram.xdc`, scoped) | a coefficient bank in RAM: shadow + two banks, COMMIT = copy then swap on `frame_i` (the block's `coef_swap`); a read port on the audio clock, or `PORTS` of them that all swap on the same strobe (one handshake; for several readers of one table set, e.g. FPGAmixer's insert router) |
| `rtl/axil_coef_window.sv` | the AXI4-Lite side of a coefficient window: header (ID, CONFIG, CTRL, COMMITS), WSTRB, store requests |
| `rtl/coef_flat_reader.sv` | the same read port over a flat vector (constants, TBs); `LATCH` makes it swap like the bank |
| `rtl/coef_smooth.sv` | click-free coefficients: a one-pole smoother on a read port, between bank and block; arrives exactly, never overshoots; `NOSMOOTH` lanes pass through as they are |
| `sim/pcm_stream_monitor.sv` | checks a PCM stream against the stream contract and a block's stated timing (`SPANS` for frames that cross strobes) |
| `template/` | **the template block** `lib_template` (a per-channel gain as the example), its package, its binding `lib_template_regs_axil`, its TB: copy these to start a block |
| `blocks/svf_eq/` | **the parametric EQ** `lib_svf_eq`: S channels × B bands of TPT state-variable sections, two lanes, error feedback; its package, its binding `lib_svf_eq_regs_axil` (8 KB window, two read ports on one bank), its TB (bit-exact against the model's vectors) |
| `blocks/dynamics/` | **dynamics** `lib_dynamics`: S channels, each a compressor, expander or gate, with a key input, a key high-pass and group-linked detectors, two passes per frame; its package, its binding `lib_dynamics_regs_axil` (4 KB window, one read port, two entries per slot), its TB (bit-exact against the model's vectors, behind a `coef_smooth` with the block's `NOSMOOTH_LANES`) |
| `model/` | the reference models in Python (standard library only): `svf_eq.py` (the EQ, bit-true) and `dynamics.py` (the dynamics, bit-true), the studies that chose their formats, the vector generators `eq_vectors.py` and `dyn_vectors.py`, their tests |
| `scripts/synth_ooc.tcl` | a block synthesized out of context, for its resources and timing |
| `docs/stream_contract.md` | how samples move between blocks |
| `docs/coefficient_contract.md` | how coefficients reach a block: read port, `coef_rd`, `coef_swap`, smoothing |
| `docs/writing_a_block.md` | the steps, the header sections every block states, the TB and mutant pattern, the server side |
| `scripts/xsim_regress.ps1`, `scripts/mutate_sv.ps1`, `scripts/mutants/` | the regression (XSim 2026.1, Windows) and the mutation runner |
| `scripts/netsim.ps1` | a block's TB against its synthesized netlist (Vivado out of context, funcsim): catches synthesis that builds something other than the RTL |

## Running the tests

PowerShell, from the repo root (Vivado 2026.1's `xvlog`/`xelab`/`xsim` on the PATH):

```
.\scripts\xsim_regress.ps1                      # every TB
.\scripts\xsim_regress.ps1 template             # one
.\scripts\mutate_sv.ps1 scripts\mutants\template.json template
.\scripts\netsim.ps1 svf_eq                     # a block's TB on its synthesized netlist
```

A target whose TB reads a model's vectors (`svf_eq`, `dynamics`) runs the generator into its run directory first (Python 3 on the PATH). The models' own tests: `python -m unittest -v test_svf_eq test_dynamics` from `model/`.

"Failed to launch child process (child exe not found)" is Windows Defender blocking the simulator: a tool failure, rerun it, never a verdict.

## History

The primitives were written in FPGAmixer (Phases 9–13, the library foundation's steps 1–2 in October 2026) and moved here in its step 3 (2026-10-31); their history before that is in FPGAmixer's git log. The decisions behind this layout: FPGAmixer `docs/library_foundation_proposal_2026-10-10.md`.
