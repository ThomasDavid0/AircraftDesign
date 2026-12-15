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
   flight model and the folded-prop glide windows (the freewheeling glides are
   left out, 2026-12-15); then every folded-prop glide sample as a heatmap (`flightlog.steady_samples`: the climb rate and dV/dt
   from a straight-line fit over a few seconds about each sample, the length
   on a slider).
   The airspeed scale is a choice at the top: each log's wind-triangle
   estimate, or one value for every log on a slider; the flight data and the
   flight and hybrid models (refitted, about 2 s) follow it.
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
measured against 7728 hybrid (1.02), 7539 flight (1.04; 7925 and 0.99 after
the refit below) and 4901 predicted (1.61). The packs' net charge was -5 mAh measured against -1529 mAh hybrid
likely: the clear-sky solar model gives more than the cells delivered on that
flight, as in the phase 2 replay. The mission with the hybrid model at 10:00
needs 365 Wh of load with 355 Wh of sun; without sun the assumed pack runs out
after about 47 minutes.

## Props in the glides (2026-12-15)

Only the last glide flight, `mace_02_glides_crash` (September, ESC brake set),
had the props folded; on every other flight they freewheeled in the glides
(the user, 2026-12-15; docs/mace0_flight_test_review.md). The notebook now
showed the glides apart (folded: median L/D on or above the prediction at
11-17 m/s; freewheeling: below it); at the user's request it now shows only
the folded ones.

The flight model (`mace0_model.py`, phase 1 of the mission model) fits its
polar to all the glide windows: 108 freewheeling (`mace_02_glides`, and one
in `mace_02_thrust`) and 67 folded. So its polar carries part of the
freewheeling props' drag, and its propulsion fit, whose thrust comes from that
polar, makes up for it. The hybrid model takes the predicted polar and is not
affected.

Refitted the same day, at the user's go-ahead: the flight model's polar now
comes from the folded glides only; the numbers are in the mission-model plan
(phase 1, "Flight model refitted to the folded-prop glides"). On kenya_1 the
flight model's load charge went from 7539 to 7925 mAh likely (measured 7869;
measured over model 1.04 to 0.99).
