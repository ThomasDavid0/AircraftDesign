---
state: in-progress
code: branch
next: "Agent (in progress): marimo notebook to vary the MACE2 design and see the performance"
updated: 2026-12-07
where: "mace2-explorer (off polar-fitting), worktree ~/source/worktrees/mace2-explorer"
---

# MACE2 explorer notebook

A marimo notebook where the MACE2 design variables (wing and tail cell
layout, mass, propulsion, battery, mission) can be changed and the airspeed
sweep, power curve, drag breakdown and mission numbers follow, compared with
options 1-3. It needs a parametric builder (`mace2_design.py`), which is a first
step of the parametric builder task; the three option scripts stay as they are.
AVL takes about 7 s a point, so sweeps run in parallel and are cached.
