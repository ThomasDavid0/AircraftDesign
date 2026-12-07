---
state: needs-check
code: branch
next: "User: look over branch polar-fitting (PCHIP polars, new CLAF line fit, MACE2 max solar speed +0.3-0.4 m/s); it merges after review/performance-pipeline"
updated: 2026-12-07
where: "polar-fitting (off review/performance-pipeline)"
---

# Polar fitting: interpolate instead of a degree-4 polynomial

`UIUCPolar` fits a degree-4 polynomial to each Re table. Its RMS error is
0.0008-0.0022 in Cd (10-25% of cd_min) and up to 0.006 for SG6041
(performance_pipeline_review.md §2.3). Interpolate each table instead, in log(Re)
between tables, and keep the out-of-data flag added in `04d6be9`. Regenerate the
MACE2 sweeps and say how far the numbers move.

## Result (2026-12-07, branch polar-fitting)

- PCHIP per Re table, linear in log(Re) between tables, NaN outside each
  table's Cl (or alpha) range; Re still clipped and flagged. Cl-keyed
  mappings use the pre-stall points up to the peak Cl (`to_clmax`).
- Side effect, decided here: the AVL lift slope (`linear_approximation`)
  became a least-squares line through Cl -0.3 to 0.5 per lift table. A
  secant on the interpolated data followed the scatter. It raises where the
  data do not cover that range (S1223, for example).
- Strips outside the data now give NaN profile drag, and the drag sum no
  longer skips them.
- MACE2: cd -5% to +6% by speed, max solar speed +0.3-0.4 m/s, the rest
  about 1%. Climb speed (minimum power) is now 11-12 m/s with cl/clmax up to
  0.89. MACE0: cd down by up to 9%.
