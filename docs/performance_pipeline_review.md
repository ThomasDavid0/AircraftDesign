# Performance pipeline review

Date: 2026-12-03. Reviewed at commit `ce6663c` (branch `newf3a`). Nothing in the code was changed as part of this review.

Scope: the AVL → strip cl → UIUC 2D polar → drag → power → mission-numbers pipeline, using the MACE2 solar plane in `examples/solar_plane/mace2` as the worked case. Issues were checked by rerunning parts of option 1 in a scratch workspace. The script that produced the sensitivity table is [review_scripts/sensitivity.py](review_scripts/sensitivity.py); run it from the repo root with the `acdesign` conda env, passing an output directory as the only argument.

**Headline:** the AVL + 2D-polar approach is reasonable. But a few bugs in the mission arithmetic overstate endurance by much more than any aerodynamic error, and the largest uncertainties in power are the parts that are guesses: propulsive efficiency and the miscellaneous drag term.

## 1. Bugs that change the reported numbers

| # | Issue | Where | Effect (option 1) |
|---|---|---|---|
| 1 | **Solar-assisted endurance formula is wrong.** It computes `(E + P_solar·60) / P`, which treats the sun as one extra hour of energy. It should be `E / (P − P_solar)`. | `src/acdesign/solar_wing.py:544-546` | Reports **34 min**; correct value is **~24 min** at 30 m/s |
| 2 | **Climb energy ignores propulsive efficiency.** `m·g·h` is added straight to the battery energy, with no division by η (0.6 × 0.85). | `src/acdesign/solar_wing.py:528` | Climb uses **4.8 Ah, not 3.0 Ah**, so cruise capacity is ~19% lower |
| 3 | **AVL never sees the airfoils.** `.dat` files go to `AVL_WORKSPACE` from `.env` (`/tmp/avl_workspace`), but `geom.avl` is written to and run from `mace2/avl_workspace`. AVL prints `Airfoil file not found … Using default zero-camber airfoil` and carries on. | `src/acdesign/aircraft/wing_panel.py:257` vs `src/acdesign/aircraft/aircraft.py:99` | Wings are flat plates with only an incidence offset, so wing Cm0 is missing (see #4) |
| 4 | **Camber would be counted twice if #3 is fixed.** Each section gets `Ainc = −alpha0` from the UIUC data *and* an `AFILE` camber line. | `src/acdesign/aircraft/wing_panel.py:242-251` | See the sensitivity table below |
| 5 | **Viscosity is fixed at sea level** (`mu = 1.82e-5`) even though the atmosphere table has kinematic viscosity (`v` column, ×1e-5). | `src/acdesign/atmosphere.py:13`, used at `aircraft.py:128` and `wing_panel.py:243` | Re at 6000 m is about 13% too low |
| 6 | **No stall or data-range check.** The sweep reaches CL 1.35 at 9 m/s, but SG6041 data stops at Cl ≈ 1.14 (Re 100k). The 4th-order polynomial extrapolates and the Re lookup is silently clipped. | `src/acdesign/airfoils/polar.py:128` | The 9–10 m/s points are invalid, and the 11 m/s minimum-power point (CL 0.90) is close to clmax |

Worked numbers for #1 and #2 (option 1): P(30 m/s) = 787 W, solar = 92 × 2.5 = 230 W, cruise energy = 9.16 Ah × 24 V = 220 Wh.
- #1: 220 Wh / (787 − 230) W = 23.7 min, against 34 min reported.
- #2: 115 W × 900 s + (8 × 9.81 × 2000) / 0.51 = 412 kJ → 4.77 Ah, against 3.02 Ah reported. Cruise capacity to 30% reserve becomes 7.4 Ah, not 9.2 Ah.

**Sensitivity rerun for #3–#5** (option 1, 6000 m):

| Case | 15 m/s: α / elevator / power | 20 m/s: power |
|---|---|---|
| As is (no camber, wrong μ) | 3.0° / −3.1° / 159 W | 287 W |
| Airfoil files present, camber + Ainc (#4) | 0.4° / −2.7° / 162 W | 291 W |
| Airfoil files only (correct) | 2.7° / −6.1° / 162 W | 292 W |
| Airfoil files + correct μ | 2.9° / −6.6° / 158 W | 283 W |

Drag barely moves (≤3%), but elevator trim moves by about 3.5°. That matters for control sizing and margins, not for picking between options.

Fix options for #4: keep `AFILE` and drop the `−alpha0` incidence, or apply only the difference between the UIUC alpha0 and AVL's thin-airfoil alpha0 for the camber line.

## 2. Accuracy improvements, largest effect first

1. **Propulsion model.** `EmpiricalPropeller` is just `T·V / 0.6`: diameter and pitch have no effect on efficiency (`src/acdesign/performance/propeller.py:54`). Every power figure scales with 1/0.51. Use real J-based propeller data (`LookupPropeller` already exists; APC publishes Ct/Cp files), or QPROP for the actual prop at 6000 m Re. Add a Kv/Rm/I0 motor model so you can check the rpm the prop needs is achievable.
2. **Miscellaneous drag term.** The fixed extra drag allowance (`cd0_offset`) is 0.0096, which is **38% of total Cd at 20 m/s** and larger than the wing profile drag (~0.0095). Break it into itemised parts (antenna, sensors, gaps, interference), each with a source, so it can be argued about and refined.
   - Option 1 breakdown at 20 m/s: total Cd 0.0254 = wing 0.0120 (induced CDff 0.0025 + profile ~0.0095) + bodies 0.0039 + misc 0.0096.
3. **Polar fitting.** The degree-4 `polyfit` (`src/acdesign/airfoils/polar.py:106-114`) has RMS error of 0.0008–0.0022 in Cd (10–25% of cd_min) and up to 0.006 maximum for SG6041. Switch to PCHIP/Akima interpolation per Re, interpolate in log(Re), and return NaN plus a flag outside the data instead of extrapolating.
4. **Surface condition.** A wing covered in encapsulated cells is not the smooth UIUC model. You already have tripped data (`SG6041T`, zig-zag trip at 2%/5%): at Re 300k its cd_min is 0.0120 against 0.0078 clean, so +54%. Run clean and tripped as bounds, or give cell-covered panels a drag increment.
5. **Stall margin.** Compare each AVL strip's cl with clmax(Re) from the LFT data, report the margin, and drop points that fail. Landing speed currently uses a hard-coded CL 0.7 (`src/acdesign/solar_wing.py:506`).
6. **Battery.** 4.0 V/cell is optimistic: about 3.7 V under load is more realistic, and capacity drops at around −25 °C unless the pack is insulated. The 2.5 W per solar cell figure needs a factor for sun angle, wing curvature, temperature and MPPT losses.
7. **Uncertainty bands.** Give efficiency, the misc-drag term, surface condition and cell power low/likely/high values and plot a band, not a single curve. If there are mace0 flight logs, calibrate against them.

Checked and fine: induced drag from the summed AVL strip `cd` agrees with the Trefftz-plane CDff to within ~0.3%; strip Re for option 1 stays inside the polar Re ranges at 6000 m above ~11 m/s.

## 3. Usability

- **Shared AVL workspace.** All three options write to the same `avl_workspace` with the same case names. Option 3 has already overwritten option 1's committed outputs: `geom.avl` now has b = 4.97 m. Give each design its own directory, e.g. `<workspace>/<name>/<alt>/`.
- **Stale cache.** Results are reused if the CSV exists (`examples/solar_plane/mace2/mace2_option1.py:97-104`), so geometry changes don't trigger a rerun. Key the cache on a hash of `geom.avl` plus the inputs.
- **Copy-pasted option scripts.** The three ~120-line scripts differ by about 10 numbers. Replace them with one `build_mace2(**params)` plus a table of options, and take mass from the mass budget rather than typing it in.
- **Printed results.** `assess_solar_performance` should return a results object, and the summary markdown should be generated from it. The hand-written docs already disagree (option 2 is "8S" in one place and "10S" in another; "2S 2P" vs "3S 3P").
- **Silent AVL failures.** Read AVL's stdout for `**` / `not found` and raise an error; that would have caught #3.
- **Working directory.** Scripts only work from the repo root; build paths from `Path(__file__).parent` instead.
- **Environment.** `pyproject.toml` is missing `python-dotenv`, `loguru`, `xarray`, `makefun`, `plotly` and `marimo`, so `uv run` fails. Only the conda env works.
- **Tests and dead code.** 14 tests fail and 2 error (42 pass). `AircraftAero.trim` references undefined variables (`src/acdesign/performance/aero.py:355-358`), and `old_aircraft/` is dead. Delete or fix them, then add one regression test, e.g. option 1 at 15 m/s, so refactors can't shift the numbers unnoticed.

## Suggested order

1. Fix #1–#6. This is small, contained work, and #1 and #2 change the summary table.
2. Replace the polar fitting and the propulsion model; this gives the biggest accuracy gain.
3. Do the usability changes: parametric builder, per-design workspaces, returned results.
4. Add uncertainty bands and the clean/tripped bounds.
