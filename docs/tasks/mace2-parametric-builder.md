---
state: ready
code: none
next: "Agent: one build_mace2(**params) with a table of options, results returned as an object, summary generated from it, cache keyed on the inputs"
updated: 2026-12-07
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
