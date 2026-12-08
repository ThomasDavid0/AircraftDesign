---
state: done
code: main
next: "Nothing: reviewed 2026-12-08, MACE2 options stay a-priori with no flight calibration"
updated: 2026-12-08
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

## Review, 2026-12-08

The user looked over the build-up and decided the MACE2 options carry **no flight
calibration**: the drag is the a-priori build-up alone, as the option scripts and
`aircraft_performance_summary.md` already have it.

Why: the 0.007 (and the glides' 0.005, range 0.001-0.010) was the gap to the old
model, with clean polars, a degree-4 polar fit and no itemised parasitic drag.
The tripped polars and the drag items now cover it, so adding it would count it
twice. A rough check of today's MACE0 model (tripped polars, items, no fit)
against the September glides (props folded; steady-glide sink with a dV/dt
correction, binned by airspeed, model CL at each bin, no pitot-scale correction)
puts the flights 0.001-0.002 above the model at 16-20 m/s, inside their +-0.004;
below about 15 m/s thermals dominate. The August glides (freewheeling props) sit
0.006-0.011 above it at 15-22 m/s, as expected.

Left open, not blocking:

- The sensors item (0.0023 of the 0.027 total at 20 m/s) is a placeholder until
  the sensor layout is fixed.
- Neither MACE0 nor MACE2 has an item for motor mounts, spinners or folded props.
  The September residual says they are small on MACE0; MACE2 needs one if its
  motors are mounted differently.
- The model's drag band (about +-0.0025 at 20 m/s) is narrower than the glides
  can resolve (+-0.004). A zero-centred calibration band was considered and not
  taken.
