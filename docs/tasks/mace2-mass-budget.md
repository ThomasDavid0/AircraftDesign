---
state: needs-decision
code: none
next: "User: a MACE2 mass budget (items and masses), or a go-ahead for a parametric mass model"
updated: 2026-12-08
---

# MACE2 mass from a mass budget

The MACE2 options take mass as a typed-in number (8, 11 and 10 kg in
`examples/solar_plane/mace2/mace2_design.py`), so it does not follow the span,
the cell count or the battery. The pipeline review (§3) asked for mass from the
mass budget, but the repo has none for MACE2: `src/acdesign/data/massbudget.json`
is a two-item placeholder and `examples/massprops.csv` is another aircraft.
Either the user supplies a budget, or a parametric model is built from items
with sources (cells per count, structure per area, battery from the pack,
motor, prop, avionics, pod and booms). Either moves every figure in the
summary.
