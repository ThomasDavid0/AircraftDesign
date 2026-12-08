---
state: needs-check
code: main
next: "User: look at mace2_options.py and the generated summary on the branch, then merge"
updated: 2026-12-08
where: "branch mace2-parametric-builder"
---

# MACE2: one parametric builder instead of three copied scripts

The three option scripts differ by about ten numbers (performance_pipeline_review.md
§3). Replace them with one builder and a table of options, take mass from the mass
budget, have `assess_solar_performance` return a results object, generate
`aircraft_performance_summary.md` from it, and key the sweep cache on a hash of
`geom.avl` and the inputs so geometry changes trigger a rerun.

`examples/solar_plane/mace2/mace2_design.py` (branch mace2-explorer) now has the
builder, the options table and a sweep cache keyed on the inputs, for the
explorer notebook. Still to do: the option scripts use it, mass from the mass
budget, and the summary generated from it.

Decided 2026-12-08: mass stays a design input (8, 11 and 10 kg). There is no
MACE2 mass budget in the repo (`src/acdesign/data/massbudget.json` is a two-item
placeholder, `examples/massprops.csv` is another aircraft), so taking mass from a
budget is its own task, `docs/tasks/mace2-mass-budget.md`.

Done on the branch, 2026-12-08:

- `mace2_options.py` replaces `mace2_option1-3.py` and `mace2_options.md`. The
  options are `mace2_design.OPTIONS` (the battery pack layouts moved there as
  `battery_pack`). It reruns a sweep when the key it was run for
  (`mace2_design.sweep_key`: aero fields, AVL input, code hash) is not the one in
  `mace2_sweeps.json`, then writes `aircraft_performance_summary.md` from
  `mace2_design.mission`. `--check` only reports stale sweeps; `--rerun` reruns all.
  Because the key holds a hash of the acdesign sources, any library change marks
  the sweeps stale, which is conservative.
- The builder gives the same AVL input, mass, drag items and propulsion as the
  old scripts. The rerun sweeps match the old ones to 5e-15 relative and the
  generated table is the same as the hand-written one: no number moved. The
  notes about dropped and high-Re speeds are now generated from the sweeps.
- `assess_solar_performance` still returns its dict: `mace2_design.mission`
  already gives the structured likely/low/high results the summary is built from.
- `mace2_results_m.py` and `docs/review_scripts/sensitivity.py` load the options
  from the builder.
