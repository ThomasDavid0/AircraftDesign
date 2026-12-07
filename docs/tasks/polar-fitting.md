---
state: in-progress
code: none
next: "Agent (in progress): replace the degree-4 polyfit with PCHIP/Akima per Re table, interpolate in log(Re), NaN and a flag outside the data"
updated: 2026-12-07
where: "branch polar-fitting (off review/performance-pipeline), worktree ~/source/worktrees/polar-fitting"
---

# Polar fitting: interpolate instead of a degree-4 polynomial

`UIUCPolar` fits a degree-4 polynomial to each Re table. Its RMS error is
0.0008-0.0022 in Cd (10-25% of cd_min) and up to 0.006 for SG6041
(performance_pipeline_review.md §2.3). Interpolate each table instead, in log(Re)
between tables, and keep the out-of-data flag added in `04d6be9`. Regenerate the
MACE2 sweeps and say how far the numbers move.
