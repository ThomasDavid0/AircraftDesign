---
state: needs-decision
code: branch
where: "review/performance-pipeline"
next: "User: choose between MACE2 options 1-3 (aircraft_performance_summary.md), once the drag ranges and propulsion model are in"
updated: 2026-12-07
---

# MACE2: choose a configuration

Options 1-3 are in `examples/solar_plane/mace2/`, with sweeps and
`aircraft_performance_summary.md` regenerated after the pipeline fixes and the drag
build-up. The pipeline review found propulsive efficiency and miscellaneous drag
were the largest uncertainties, so the choice should look at the low-high band,
not one curve. The summary is hand-edited in places and has disagreed with the
scripts before (option 2 "8S" vs "10S").
