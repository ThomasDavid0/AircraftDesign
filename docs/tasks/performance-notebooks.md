---
state: needs-check
code: branch
next: "User: look over the three notebooks (marimo edit examples/solar_plane/mace0/<name>_m.py), then merge"
updated: 2026-12-09
where: "branch performance-notebooks"
---

# Notebooks: how the performance prediction works, and MACE0 measured against it

Three marimo notebooks in `examples/solar_plane/mace0/`:

1. `performance_pipeline_m.py`: the prediction pipeline step by step on MACE0
   (geometry, AVL trim and induced drag, profile drag from the interpolated
   UIUC polars, the `DragItem` build-up and its range, the fast linear model,
   propulsion, solar power and the mission numbers), with the numbers and plots
   at each stage. Propulsion is the placeholder hardware
   ([propulsion-hardware.md](propulsion-hardware.md)).
2. `mace0_flight_measurement_m.py`: how the MACE0 flight data becomes measured
   performance (glide drag polar, sink rate and energy, power against speed,
   overall efficiency), with the assumptions and uncertainties.
3. `mace0_flight_comparison_m.py`: measured against predicted, with the drag
   range and the `FlightCalibration` term shown apart from the prediction, and
   the MACE0 efficiency gap.

Notebooks 2 and 3 read the MACE0 flight samples, which stay out of the public
repo ([mace0-flight-data-public.md](mace0-flight-data-public.md)).

## Done (2026-12-09, branch performance-notebooks)

- `performance_pipeline_m.py` runs AVL once (about 15-30 s) and the fast model;
  the sweep plots read the committed `airspeed_sweep_sl.csv`. The mission step
  uses `assess_solar_performance`, which drops every MACE0 point because the
  elliptical tips are below the tripped SG6041 polar's lowest Re (2-10% of the
  area); the notebook keeps those points and says so. MACE0's battery is not
  recorded, so the pack there is a labelled placeholder input.
- `flight_measurements.py` holds the processing both flight notebooks share
  (glide coefficients, energy sink rate, per-glide energy, 8 s powered windows).
  It reads the samples from `MACE0_FLIGHT_DATA` or `flight_test_data/`; the
  notebooks stop with a message when they are missing.
- Numbers the notebooks reproduce: cruise drag (C_L 0.15-0.40) within +0.001
  (vane) / -0.001 (kinematic) of the prediction; a fitted calibration of +0.0009
  (-0.0039 to +0.0058) that spans zero and is not applied; freewheeling props
  +0.003 to +0.008; flown overall efficiency 0.47 (0.43-0.51 over the drag
  range, 0.48 with the measured glide drag) against the model's 0.65, installed
  factor 0.73, as in the propulsion plan.

Decision (user, 2026-12-09): the notebook code and text go in the public repo;
the flight samples stay local. Stream: Performance pipeline fixes.

Seen in passing, not done here: `assess_solar_performance` has no way to accept
strips just below the polar Re, so it can't be used on MACE0 as it stands; and
the vane-based slow-flight drag rise is still unconfirmed.
