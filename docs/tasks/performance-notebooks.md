---
state: in-progress
code: none
next: "Agent: write the three notebooks and run them top to bottom"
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
