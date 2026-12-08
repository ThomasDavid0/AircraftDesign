---
state: needs-check
code: branch
next: "User: try marimo run examples/solar_plane/mace2/mace2_explorer.py on the branch, then merge"
updated: 2026-12-08
where: "branch mace2-explorer-fast"
---

# MACE2 explorer on the fast performance model

The explorer notebook (`examples/solar_plane/mace2/mace2_explorer.py`) used the
fast linear model (docs/plans/fast-performance.md) only as a stop-gap for a
geometry with no cached full sweep. Make it the default, so every slider
updates in about a second, and compare against the three options run through the
same model. The full AVL sweep stays available behind a switch, for the
numbers that go in the summary.

Done on the branch: a "Performance from" switch (fast model by default, full AVL
sweep as before), the three options compared through the same model, and
`mace2_design.fast_sweep` kept in memory by the aero fields so going back to a
geometry is instant. The notebook runs headless in about 3 s; Options 1-3 climb
power from the fast model is 542, 683 and 681 W, as in the summary. The full-sweep
switch has not been clicked through in the browser.
