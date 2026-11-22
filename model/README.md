# model/ — reference models (Python, run on the PC)

Standard library only (no numpy), so the design formulas can be copied
unchanged into code that runs elsewhere (FPGAmixer's server computes the EQ's
coefficients with the same formulas, and its tests check the copy against
this model through the submodule).

| File | What |
|---|---|
| `svf_eq.py` | the parametric EQ: design formulas (5 band types), exact transfer functions, the float filter, the **bit-true fixed-point filter the RTL must match** (`FixedBand`, format `EQ_FMT`), `coef_smooth`'s exact step |
| `eq_study.py` | step A of FPGAmixer `docs/eq_proposal_2026-11-17.md`: the measurements that chose the structure and formats; `python eq_study.py` (~40 s) |
| `eq_study_report.txt` | its output for the chosen code |
| `test_svf_eq.py` | `python -m unittest -v test_svf_eq` |
| `dynamics.py` | the dynamics processor (compressor / expander / gate, one pool slot): the settings, the design formulas, the slot's 14 words (`WORDS`, which are smoothed), the float reference (`FloatPool`) and the **bit-true fixed point the RTL must match** (`FixedPool`, the key high-pass `KeyHpf`), `coef_smooth` over the words (`Smoother`) |
| `dyn_study.py` | step A of FPGAmixer `docs/dynamics_proposal_2026-11-22.md`: the measurements that chose the formats; `python dyn_study.py` (~10 s) |
| `dyn_study_report.txt` | its output for the chosen code |
| `test_dynamics.py` | `python -m unittest -v test_dynamics` |
