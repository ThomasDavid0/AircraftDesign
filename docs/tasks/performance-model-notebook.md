---
state: needs-check
code: branch
next: "User: look over the notebook (marimo run examples/solar_plane/mace0/performance_model_m.py)"
updated: 2026-12-15
where: "branch mission-model"
---

# Notebook: the performance model at a glance

`examples/solar_plane/mace0/performance_model_m.py`, a marimo notebook that
shows how the performance work fits together, on MACE0:

1. L/D against EAS and the drag polar: the prediction (AVL and the drag
   build-up sweep), the predicted model (which is also the hybrid's polar), the
   flight model and the glide windows.
2. Battery power against EAS in level flight at sea level: the prediction, the
   predicted, flight and hybrid models and the powered windows (brought to
   level flight with the flight model, and to sea level with sqrt(rho/rho0)),
   and measured over each model's power at each window's own conditions.
3. The charge drawn on a flight (kenya_1 by default, any MACE0 log by choice):
   each model replayed along the flight, its power turned into current at the
   measured voltage and integrated, against the integrated battery current;
   for the load and for the packs (load less solar).
4. The February mission at the stand-in site (4000 m, climb to 6000 m, 5 km
   out, a 2 h pattern, home; descent and landing free), power and energy
   against time with clear sky and with no sun, and the assumed pack's energy
   left. Model, launch time and time on the pattern can be changed.

Sections 1-3 read the MACE0 logs (`MACE0_LOGS`) and the flight and hybrid
models in `flight_test_data/`, which stay out of the repository; without them
they stop with a message and section 4 runs on the predicted model. The
notebook holds no outputs; an exported HTML would hold the work data, so it is
not committed.

What it showed (2026-12-15, kenya_1, 61 min airborne): load charge 7869 mAh
measured against 7728 hybrid (1.02), 7539 flight (1.04) and 4901 predicted
(1.61). The packs' net charge was -5 mAh measured against -1529 mAh hybrid
likely: the clear-sky solar model gives more than the cells delivered on that
flight, as in the phase 2 replay. The mission with the hybrid model at 10:00
needs 365 Wh of load with 355 Wh of sun; without sun the assumed pack runs out
after about 47 minutes.
