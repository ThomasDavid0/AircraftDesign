---
state: needs-check
code: branch
next: "User: check the 50-cell layout against the real wing, then merge mace0-solar-cells"
updated: 2026-12-10
where: "branch mace0-solar-cells"
---

# MACE0 solar cell layout

`SolarWing.place_panels` took 0.05 m off the chord before counting cells, but
`straight_to_elliptical` sizes the chord for two cells plus 0.03 m (0.29 m), so
MACE0 got one cell per row: 32 cells, 80 W. The real wing has two cells per row
for most of the span.

`place_panels` now takes a `chord_gap` (clearance at the leading and trailing
edges); `straight_to_elliptical` uses 15 mm each side, 0.03 m in all, and stores
it on the `SolarWing`. MACE0 now has two cells per row on the straight inner
panel and one on the elliptical panel: 50 cells, 125 W. The default rule used by
`straight` and `double_taper` is unchanged, and the MACE2 options keep their
counts (92, 124, 100).

What moved for MACE0 (sea-level sweep, mission defaults in the pipeline
notebook): solar 80 → 125 W, maximum solar-only speed 14.2 → 16.8 m/s. Drag,
power required, climb and no-sun endurance are unchanged (wing geometry is the
same). The flight notebooks now read 125 W against about 80 W measured in the UK
in August (about 1.6 W per cell) and about 120 W in Kenya, so 2.5 W per cell suits
a sunny site and is high for UK flight.

Open: the elliptical panel's chord stays above 0.26 m out to about 1.5 m, so a
tighter clearance than 15 mm would give two cells per row further out. If the
real wing has that, the clearance or the count should follow it.
