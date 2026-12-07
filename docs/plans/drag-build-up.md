---
state: needs-check
code: branch
where: "review/performance-pipeline"
next: "User: look over the drag build-up (performance/drag.py, mace2/mace2_drag.py) and whether the 0.007 flight calibration should stay in the MACE2 options"
updated: 2026-12-07
---

# Itemised drag with ranges, calibrated against MACE0 flights

The pipeline review found the miscellaneous drag term (`cd0_offset`, 0.0096) was
38% of total Cd at 20 m/s with no source. It is replaced by a build-up
(`src/acdesign/performance/drag.py`, commit `cca6c1e`):

- profile drag per panel from the polar its surface condition (clean or tripped)
  picks, with a low-high multiplier;
- AVL induced drag;
- `DragItem`s (bodies, junctions, gaps, protuberances), each a drag area with a
  likely value, a range and a source; ranges combine as independent errors;
- a `FlightCalibration` term, zero unless fitted to flight data, kept apart from
  the prediction.

MACE2's items are in `examples/solar_plane/mace2/mace2_drag.py`.

## MACE0 flight tests

The comparison of the MACE0 model with the August and September glides, the
powered circuits and the Kenya flight is in `docs/mace0_flight_test_review.md`,
with the scripts and figures, a marimo notebook
(`examples/solar_plane/mace0/mace0_flight_test_m.py`) and the extracted samples
(`examples/solar_plane/mace0/flight_test_data/`). They are work data and stay out
of this public repo (decided 2026-12-07,
[mace0-flight-data-public.md](../tasks/mace0-flight-data-public.md)); they exist only
in the user's local checkout.

Headline from that review: the glides support an extra airframe drag of about
Cd 0.005 (range 0.001-0.010) with the props folded; freewheeling props add about
0.006-0.007, roughly a quarter of cruise drag. Measured power at 17-21 m/s is
about 10% above the model.
