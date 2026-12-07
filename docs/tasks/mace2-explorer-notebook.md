---
state: needs-check
code: branch
next: "User: try the notebook (marimo run examples/solar_plane/mace2/mace2_explorer.py); merges after polar-fitting"
updated: 2026-12-07
where: "mace2-explorer (off polar-fitting)"
---

# MACE2 explorer notebook

A marimo notebook where the MACE2 design variables (wing and tail cell
layout, mass, propulsion, battery, mission) can be changed and the airspeed
sweep, power curve, drag breakdown and mission numbers follow, compared with
options 1-3. It needs a parametric builder (`mace2_design.py`), which is a first
step of the parametric builder task; the three option scripts stay as they are.
AVL takes about 7 s a point, so sweeps run in parallel and are cached.
