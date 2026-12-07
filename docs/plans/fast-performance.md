---
state: needs-check
code: branch
next: "User: look over the fast model (aircraft/linear_model.py, explorer fast sweep) and merge fast-performance"
updated: 2026-12-07
where: "fast-performance"
---

# Fast performance model for preliminary design optimisation

## Why

A full MACE2 airspeed sweep (22 speeds) takes about 140 s on one core: each
design point is about 6.4 s, and about 6.2 s of that is AVL. Every surface was
written with 12 chordwise x 20 spanwise vortices (1,920 on MACE2), AVL's dense
solve scales roughly with N³, and AVL ran again at every speed because the lift
slopes (CLAF) are set from the polars at each speed's Re. The Python drag
build-up is about 0.2 s per point and the mission step about 0.1 s per sweep.
That is too slow for optimising over the design variables.

## What was built

1. **Panelling is a parameter.** `AVLPanelling(nchord, cspace, nspan, sspace)` in
   `aircraft/wing_panel.py`, threaded through `WingPanel`, `Wing`, `Wings` and
   `Aircraft.dump_avl`. `Aircraft.panelling` defaults to `FINE` (12x20, as
   before), so the full calculation and the committed sweeps do not move.
   `COARSE` is 6x8. A panel with many sections gets at least two spanwise
   vortices per section interval (MACE0's outer panel has 10 sections, and AVL
   refuses 8 vortices there). `run_avl` now raises on that AVL message instead
   of carrying on without a configuration.
2. **`LinearAVLModel`** (`aircraft/linear_model.py`). AVL is linear: with the
   controls trimming Cm and Cn, each strip's cl and the aircraft alpha are
   affine in CL and strip induced drag is quadratic. So one AVL session trims at
   five CLs (0 to 1.6), and every operating point is then a polynomial
   interpolation of the strip loads in CL followed by the usual
   `section_coefficients`, drag build-up and propulsion. Speed, altitude and
   load factor change nothing in AVL. CLs outside the nodes are extrapolated,
   logged and flagged (`in_model_range`, `valid`). Nodes that do not trim are
   logged and make every point `converged=False`.
3. **`Aircraft.linear_model(atm, u_ref, ...)`** builds one.
   **`Aircraft.fast_airspeed_sweep(...)`** gives `airspeed_sweep`'s columns from
   it, with the lift slopes at the geometric mean of the sweep's speeds.
   `section_coefficients` takes several operating points stacked with a `case`
   column, and the shared part of `calculate_drag` is now `drag_result` and
   `with_power`.
4. **MACE2.** `mace2_design.fast_sweep(m)` returns the fast sweep. The
   explorer notebook shows a geometry with no cached sweep straight away from
   the fast model, with the button to run the full AVL sweep.

## Accuracy and speed

From `examples/solar_plane/fast_sweep_check.py`, fast sweep against the
committed full sweeps. Power is compared at every speed where both have a drag
figure:

| Case | Speeds | Fast sweep | Max power diff | Mean power diff | Max alpha diff |
| --- | --- | ---: | ---: | ---: | ---: |
| MACE2 option 1, 6000 m | 9-30 m/s | 0.63 s | 0.71% | +0.13% | 1.3° |
| MACE2 option 2, 6000 m | 9-30 m/s | 0.68 s | 0.27% | +0.08% | 1.4° |
| MACE2 option 3, 6000 m | 9-30 m/s | 0.62 s | 0.45% | -0.01% | 1.5° |
| MACE0, sea level | 9-24 m/s | 1.17 s | 0.15% | +0.07% | 0.7° |
| MACE0, 9000 m | 14-30 m/s | 1.11 s | 0.24% | +0.09% | 0.4° |

The MACE2 mission figures (max solar speed, climb power, no-sun endurance at 20
and 30 m/s) are within 0.2% of the full sweep's for all three options.

What the fast model gives up:

- **Alpha** is off by up to 1.5° at the lowest speeds. The lift slope is fixed at
  the reference Re, and the low-Re slope is lower. Drag barely moves, because the
  strip cl distribution and the profile drag follow CL, not alpha.
- **Stall margin near stall.** At MACE0 9000 m, 15 m/s, the fast model gives
  max cl/clmax 1.04 against 0.98 and drops the point; the full sweep keeps it.
  That is the only flag that differs across the five sweeps. Points at the stall
  edge may be dropped, which is conservative.
- **Panelling:** 6x8 against 12x20 moved MACE2 power by under 0.1% on its own.

Speed: about 0.6-1.2 s per geometry for a whole sweep, against about 140 s
serial for the full one. About 0.3 s of that is the AVL run. Most of the rest is
pandas overhead in `FuseAero` and `PropulsionSystem.operate`, which build a
DataFrame for every scalar call. Geometries run in parallel across cores.

## Use

```python
from acdesign.aircraft import COARSE

sweep = aircraft.fast_airspeed_sweep(atm, 9, 30, 1)  # like airspeed_sweep

model = aircraft.linear_model(atm, u_ref=16)  # one AVL run
model.design_points(Atmosphere.alt(4000), [12, 15, 20], load_factor=1.2)
```

Use the fast model for optimisation and exploring, and the full `airspeed_sweep`
for the numbers that go in the summary.

## Possible next steps (not started)

- Vectorise `FuseAero`/`DragItem.drag_area` and `PropulsionSystem.power_band`
  over speeds: probably another 2-3x per geometry.
- Lift slopes at two reference speeds, blended by Re, if low-speed alpha or the
  stall margin matters for the optimisation.
- An in-process lifting-line or VLM solver (numpy, or AeroSandbox) instead of
  AVL, for gradients or more than about 10⁴ evaluations.
