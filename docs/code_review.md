# Code review

Date: 2026-12-03. Reviewed at commit `ce6663c` (branch `review/performance-pipeline`). Nothing in the code was changed as part of this review.

Scope: code-level bugs and bad practice in `src/acdesign`, plus packaging and tests. Physics and modelling issues are in [performance_pipeline_review.md](performance_pipeline_review.md) and are only cross-referenced here as "logic #n". Every item marked **(verified)** was reproduced with a scratch script or a build. The rest come from reading the code.

**Headline:** the live MACE2 path (`Aircraft` → AVL → `UIUCPolar` → `PropulsionSystem`) works, but only because the current geometry avoids several traps. Adding a flap, a second airfoil on a panel, a non-integer speed step or an elliptical tip with a control would either crash or silently give wrong numbers. About half the library is dead code that no longer runs against the current API. Deleting it removes about 20 of the issues below.

## Checked on 2026-12-22

Every row was checked against `main` at `84042bb`; the review below is as written
on 2026-12-03, and its line numbers are out of date. "Fixed" was already on `main`;
"fixed now" is in the change that added this section. None of it moves the MACE0 or
MACE2 numbers.

| Rows | State | Notes |
|---|---|---|
| 1 | Fixed | `Aircraft.trim_commands` looks the control up by name and raises if it is missing. |
| 2 | Fixed, remainder fixed now | Failures, timeouts and CL and Cm trim were checked. Yaw trim (Cn) was not: a yaw control that did not trim passed as converged. |
| 3, 4 | Fixed | Only tables within 5% in Re are merged. Every polar in the package loads, with at least 3 attached points in each table of more than 3. |
| 5 | Fixed, remainder fixed now | A rib between two airfoil stations got the thin-airfoil lift slope instead of a blend of the two polars. |
| 6, 7, 8, 10 | Fixed | |
| 9 | Fixed, remainder fixed now | The tip panel is kept, but the panel inboard of a zero-chord tip got an infinite control chord and hinge position. |
| 11 | Fixed, remainder fixed now | A `climb_speed` outside the sweep silently used the drag at its end; it now raises. |
| 12-17 | Fixed | A wheel installed on its own, outside the repo, loads its airfoils, polars and prop tables. |
| 18-29, 31, 32 | Fixed or deleted | |
| 30 | Fixed, remainder fixed now | `UIUCPolar.download` still gave a `TypeError` for a missing airfoil and had no timeout. |

Also fixed now, not in the review: `SolarWing.place_panels` raised an error when the
fuselage joint pushed the last row of cells past the wing tip.

Section 4, still open:

- **Control chord on wings with several panels: needs a decision.** `Wing.set_control`
  scales the control's chord fraction by the panel's chord over the wing's root or tip
  chord, so the fraction grows where the chord is larger. A 20% control on a 0.3 m panel
  followed by one tapering to 0.1 m reaches 60% at the inner panel's end and starts
  again at 20%. The F3A wing's 30% flap is 42% over its middle. The alternatives are the
  fraction varying linearly from root to tip (recommended), or a constant control width
  in metres. MACE0 and MACE2 have single-panel controls and are not affected.
- `Atmosphere.alt` holds the 30 km values above the table, and warns in pandas: fixed on
  the mission-model branch (pull request 9).
- 9.81 is defined in three modules and 4.0 V per cell in two. The cell width `pw` is
  still a module constant. `SolarWing.ncols` has its own default gap and nothing calls it.
- `Wing.plot(mode)` does nothing.
- Ruff is in the dev group and passes, but there is no CI or pre-commit hook to run it.

Fixed in section 4: `cell_power` is a field of `SolarWing` and the wrong type hints named
there are corrected (both now); file handles, printing in `Airfoil.download`, polar
extrapolation and lint were fixed before.

Section 5: the old failures are gone. The four tests that fetch from the UIUC site fail
without access to it. The tests asked for on #1, #3, #5, #7, #9 and #10 exist; the MACE2
regression case is in pull request 8.

## 1. Bugs on the live path (used by the MACE2 scripts)

| # | Issue | Where | What goes wrong |
|---|---|---|---|
| 1 | **Trim is bound to control position, not control name.** AVL is told `d1 pm 0`, `d2 ym 0`. `self.controls` maps names to `D1`, `D2`, … but nothing uses it. | `aircraft/aircraft.py:110-111` (map built at `:48`) | MACE2 works only because the elevator happens to be the first control written. Give the main wing flaps or ailerons and AVL trims pitch with them, with no warning. With a single control, the `d2` line errors inside AVL and is ignored. |
| 2 | **AVL failures and non-convergence are never detected.** `run_avl` only checks stderr. It ignores the return code, has no timeout, and its output is discarded by the caller. `calculate_drag` never compares AVL's `CLtot`/`Cmtot` with the requested CL and zero moment. | `avl/avl_runner.py:7-27`, `aircraft/aircraft.py:105` | A failed trim or a missing file still produces a row of results. A command sequence that leaves AVL waiting at a prompt hangs forever. (Wider than logic #3, which is one case of this.) |
| 3 | **Re rounding merges different polar tables (verified).** Every Re is rounded to the nearest 20,000. | `airfoils/polar.py:71-76` | In 53 of 125 local airfoils, two or more tables collapse into one Re. Some are repeat runs, but many are distinct: SD8020 (the MACE2 tail) merges 30.5k + 39.1k into "40k" and 52.4k + 60.6k into "60k"; A18 merges 30.5k + 40.3k. One polynomial is fitted through both tables and looked up at the wrong Re. |
| 4 | **Stall detection fails on many tables (verified).** `pre_stall` keeps points up to the first point where Cl falls. If Cl falls at the start (negative stall) or never falls, `argmax` returns 0 and only the first point is kept. | `airfoils/polar.py:59-63` | 30 Re tables (e.g. E423 60k, S1210 152k, DH4009 505k) keep 1 pre-stall point, and a degree-4 polynomial is fitted through it. This is the source of the `RankWarning`s in the tests. SG6041 and SD8020 are not affected. |
| 5 | **Any panel with more than one airfoil crashes.** `InterpolatedAirfoil.build` passes its arguments in the wrong slots (`inbd` lands in `polar`) and always raises `TypeError` (verified). `get_airfoil` also assumes sorted keys with the first at 0: for `y` below the first key it uses `keys[-1]`. `calculate_drag` merges with `validate="m:1"`, which fails as soon as a panel has two airfoil entries, even the same airfoil at root and tip. | `airfoils/airfoil.py:177-198`, `aircraft/wing_panel.py:181-197`, `aircraft/aircraft.py:129-131` | Today every panel has `{0: airfoil}`, so none of this triggers. |
| 6 | **Strips with no polar are dropped or crash.** The drag loop only visits strips whose airfoil is in `self.airfoils`. A panel left on the default flat airfoil has `polar=None` and raises `AttributeError`. Strips whose surface name has no `_panel_` get `airfoil=NaN` and vanish from the drag sum without a warning. | `aircraft/aircraft.py:135-143` | Profile drag can be under-counted without an error. Assert that every strip was matched. |
| 7 | **`airspeed_sweep` grid is wrong when the step isn't 1 (verified).** It uses `linspace(u_min, u_max, (u_max-u_min+1)//u_step)`, and `int()` truncates `u_min`/`u_max`. | `aircraft/aircraft.py:193-195` | Step 2 gives 9, 11.1, 13.2 … m/s. Step 0.5 gives 44 points, and `int(u)` case names collide 22 times, so AVL output files overwrite each other. Use `np.arange(u_min, u_max + u_step/2, u_step)` and format names with the decimal part. |
| 8 | **`avl_workspace` defaults to `None`**, and `Path(None, …)` raises `TypeError`. Airfoil `.dat` files go to the global `AVL_WORKSPACE`, not the run's workspace (logic #3). | `aircraft/aircraft.py:89,99`, `aircraft/wing_panel.py:257` | Pass one workspace through and write everything there. |
| 9 | **`Wing.set_control` deletes panels (verified).** The comprehension's `if p.C(1) > 0` filters panels out of the wing instead of skipping the control. | `aircraft/wing.py:87-102` | An elliptical-tip wing with a control loses its tip panel, and with it span and area. |
| 10 | **Spanwise lookup at the tip fails with `otbd=True` (verified).** `panel_id` runs past the last panel at `y = 1`. | `aircraft/wing.py:142-146` | `Wing.C(1.0, otbd=True)` raises `IndexError`. Clip `panel_id` to `len(panels) - 1`. |
| 11 | **`assess_solar_performance` is fragile.** `root_scalar` raises `ValueError` if there is no crossing in [12, 30] m/s, instead of reporting "never solar-sustainable". `spline(20)` and `spline(30)` extrapolate silently if the sweep doesn't reach those speeds. "6000m" is hard-coded in the labels whatever the sweep altitude was, durations are labelled "m" but are minutes, and the landing speed is printed twice. | `solar_wing.py:492-553` | Logic #1 and #2 are in this function too; fix them together. |

## 2. Packaging and environment

| # | Issue | Where | What goes wrong |
|---|---|---|---|
| 12 | **The wheel has no data (verified).** Hatchling packages only `acdesign/`. `MANIFEST.in` is setuptools-only and does nothing here. | `pyproject.toml` | A normal `pip install` fails on `import acdesign`, because `atmosphere.csv` and `kwords.txt` are missing. It only works from the source tree. |
| 13 | **Top-level package named `data`.** Resources load with `files("data")`. | `atmosphere.py:10`, `airfoils/polar.py:18`, `avl/keywords.py:10` | Any other `data` module or package on `sys.path` (e.g. a `data/` folder in the working directory of a notebook) shadows it. Move it to `acdesign/data` and use `files("acdesign.data")`. |
| 14 | **Paths relative to the working directory.** `"src/data/uiuc/…"` is hard-coded. `LookupPropeller` looks in `files("acdesign")/data/propellers`, which doesn't exist. | `airfoils/airfoil.py:71,108,203-204`, `airfoils/polar.py:345,348`, `performance/propeller.py:127` | `Airfoil.local` only works from the repo root. `LookupPropeller.load` never works. |
| 15 | **Side effects on import.** `load_dotenv(override=True)` lets `.env` override variables already set in the shell, and `mkdir` runs on import. `performance.py` parses three polars on import, and `solar_wing.py` builds a module-level `propulsion` and `atm` it never uses. `avl/keywords.py` imports `old_aircraft`, so the live path depends on dead code. | `environment.py:5,10`, `performance/performance.py:23-25`, `solar_wing.py:23-28`, `avl/keywords.py:8` | Drop `override=True`, create directories when a run starts, and remove the unused imports and globals. |
| 16 | **Generated files in git.** 210 AVL outputs in `examples/solar_plane/*/avl_workspace` and the marimo session JSON are tracked. They show up as modified after every run, which is why `git status` is noisy. | `.gitignore` | Ignore `avl_workspace/` and `__marimo__/`, and keep results as CSVs only, if at all. |
| 17 | **`requirements.txt` and `pyproject.toml` disagree**, and both are missing dependencies (logic review §3). | | Keep one source (pyproject) and delete `requirements.txt`. |

## 3. Broken code off the live path

All of these crash or give wrong results when called. Most belong to an older API (`OperatingPoint`-based `WingAero`, `old_aircraft`) that was never migrated. **Recommendation: delete them rather than repair them**, unless there is a current use.

| # | Issue | Where |
|---|---|---|
| 18 | `UIUCPolar.apply(mode="alpha")` calls the `Mappings` namedtuple, which is not callable, so it raises `TypeError` (verified). | `airfoils/polar.py:183,189` |
| 19 | `UIUCPolar.stall` uses a `lift_warning` column that doesn't exist (verified), which also breaks `WingAero.stall`. | `airfoils/polar.py:263`, `performance/aero.py:146` |
| 20 | `AircraftAero.trim`: `v.shape == lift.shape & v.ndim == 1` parses as `v.shape == (lift.shape & v.ndim) == 1` → `TypeError`; `vs`/`ls` are undefined. | `performance/aero.py:345,357-358` |
| 21 | `AircraftAero.quick_trim`, `get_moment`, `oldtrim`, `calculate_drag` and `stall_speed` call `WingAero(op, cl)`, but the current signature is `(atm, v, lift, …)`. | `performance/aero.py:443-527` |
| 22 | `WingAero(e="howe")` calls `e_howe()` with none of its six required arguments. | `performance/aero.py:254` |
| 23 | `Performance.calculate` passes **mass in kg as lift in N**. `Performance.run` swaps `b` and `S` for the tail and fin, and gives 3 polars with 3 rib locations, so it raises `IndexError`. `cost()` reads a `'stall_speed'` key that is never returned. `optimum_speed` ignores `quick_trim` during the search. | `performance/performance.py:41,104-106,151,92` |
| 24 | `Battery.Ah` returns `capacity / 0.85`, so `Battery.lipo(6, 10).Ah == 11.76` (verified). That inflated value feeds `estimate_mass`. | `performance/propulsion.py:28-29` |
| 25 | `Propeller.calculate` has no `self` and raises `TypeError` (verified). `EmpiricalPropeller` doesn't subclass `Propeller` and returns a tuple annotated as `dict`. | `performance/propeller.py:15`, `:23-63` |
| 26 | `SolarWing.data()` indexes a scalar and raises `IndexError` (verified). `drag`, `run`, `power_interpolator` and `max_mass` use `self.aero` and `self.propulsion`, which don't exist, and pass keyword arguments `Wing.run_avl` doesn't accept. `SolarWingResults` depends on them. | `solar_wing.py:47,322-411` |
| 27 | `Wings.dump_avl` passes its arguments to `Wing.dump_avl` in the wrong order. It doesn't crash: it writes a `Point` repr as the `COMPONENT` value and shifts the geometry by 1 m on every axis (verified). | `aircraft/wings.py:33` |
| 28 | `Wing.run_avl` deletes stale outputs from `avl/…` relative to the working directory but writes them to `AVL_WORKSPACE`, so a failed run parses the previous results. `avl_file` calls `rmtree` on a file, which does nothing. | `aircraft/wing.py:262,276-277` |
| 29 | `WingPanel.te_point` returns `x = -le - C`; it should be `le + C` (verified). | `aircraft/wing_panel.py:133` |
| 30 | `Airfoil.download`: `name[-3]` should be `name[:-3]`. `outfolder / …` fails for a `str`. It prints and returns `None` on failure instead of raising (which is why `test_download` fails with `'NoneType'`). Each call scrapes four UIUC index pages, with no timeout. `_list_dat_files` passes `".dat"`, so it matches `"..dat"` and never finds anything. | `airfoils/airfoil.py:115-136`, `airfoils/polar.py:338` |
| 31 | `elliptical_cr` swallows `ct` and shifts the remaining positional arguments, so `straight_to_elliptical`'s `0.25` lands in `ct` and only matches `tiploc` by coincidence. `plot_planform` compares an `Airfoil` to `"flat"`, which is never true. | `aircraft/wing_panel.py:176-179,307`, `solar_wing.py:137` |
| 32 | `old_aircraft/`, `xflr/` and `avl/dump.py` are only used by tests that already fail and by the `buddi`/`f3a` examples. | |

## 4. Bad practice

- **Magic numbers repeated.** `9.81` appears 7 times, the 4.0 V/cell figure 6 times, and 0.85 appears as both a motor and a battery factor. The cell width `pw = 0.13` is a module global used as a default throughout, and `ncols()` uses a different default gap (0.025) from everything else (0.03). Put physical constants in one module and make the cell size a `SolarWing` field.
- **`print` instead of returning values or logging.** `loguru` is used in `aircraft.py`, while `assess_solar_performance` and `Airfoil.download` print. Library code should return results or raise, and leave printing to the examples.
- **Wrong or missing type hints.** `run_avl -> None` returns bytes, `parse_stability_derivatives -> NamedTuple` returns a dict, `shift: g.Point = None` should be `g.Point | None`, and `SolarWing.cell_power` has no annotation, so it is a class attribute rather than a dataclass field.
- **Leaked file handles.** `UIUCPolar.local` opens two files and never closes them (`polar.py:287-288`).
- **Silent clamping and extrapolation** in several places besides the polars (logic #6): `Atmosphere.alt` holds the 30 km values for anything higher, `LinearNDInterpolator` returns NaN outside the data, and `BUDDIMotor` raises outside its torque range.
- **`pd.concat` with an all-NaN row** in `Atmosphere.alt` triggers a pandas `FutureWarning` that will become an error. Use `np.interp` per column.
- **Unused arguments** that look meaningful but do nothing: `run_avl(clear_workspace, process)`, `create_avl_surface(sspace)` (the caller computes it carefully), `panel_dump_avl(symm)`, `Wing.plot(mode)`, the propeller `rho` argument and `AircraftAero.stall_speed(n)`.
- **Lint.** `ruff` finds 50 unused imports, 3 undefined names, 3 unused variables, 2 mutable defaults and a function call in a default argument. Add `ruff` to the dev group and run it in CI or a pre-commit hook.

## 5. Tests

- 14 fail and 2 error out of 58. **`test_read_next_re_table_drg` is a real bug report: it fails because of #4**, and `test_interpolated_airfoil_points` and `test_get_interpolated_airfoil_…` fail because of #5. Most of the rest exercise section 3 code, or call methods that no longer exist (`create_avl_ribs`, `UIUCPolar.airfoil`). `test_download` depends on the network. Six `ss_test_*.py` files are disabled by their names.
- Tests use paths relative to the working directory (`"tests/plane_xflr.xml"`), so they only pass from the repo root.
- Nothing tests the live path end to end. Add tests that would have caught #1, #3, #5, #7, #9 and #10, plus one AVL regression case (logic review §3).

## Suggested order

1. **Delete the dead code** (section 3, and the old API in `aero.py` and `performance.py`) along with its tests. This clears roughly a third of the findings and most of the failing tests.
2. **Fix the live-path bugs** #1–#11. #1, #2 and #3 matter most because they can change results silently. Fix logic #1–#6 alongside, since they touch the same functions.
3. **Packaging**: #12–#17. Move the data into `acdesign/data` and drop the working-directory paths and import-time side effects.
4. **Tests and lint**: get the suite green, add the regression tests above, and add `ruff` (section 4).
