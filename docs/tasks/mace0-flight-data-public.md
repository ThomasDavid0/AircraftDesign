---
state: done
code: none
updated: 2026-12-07
---

# MACE0 flight test data: public or not

Uncommitted in the working tree, held back on 2026-12-07 because the repo is
public and the data comes from work flights (`~/projects/work/MACE`):

- `examples/solar_plane/mace0/flight_test_data/` (1.4 MB of extracted glide,
  powered and Kenya samples) and `mace0_flight_test_m.py`, the notebook that reads it;
- `docs/mace0_flight_test_review.md`, `docs/figures/mace0_*.png` and
  `docs/review_scripts/mace0_flight/` (these read logs from `~/projects/work/MACE`
  by absolute path).

Options: commit them as they are; commit the review and notebook but keep the
samples outside the repo (an env variable pointing at them); or keep all of it in
the work project and link to it from here.

## Decision (2026-12-07)

Kept out of the public repo. The files stay in the working tree on the user's
machine and are listed in `.git/info/exclude`, so git ignores them in this checkout
only and their paths are not published. Moving them into `~/projects/work/MACE` is
the user's choice.

Update (2026-12-09): the user agreed that notebook code reading these samples
can go in the repo (`mace0_flight_measurement_m.py`, `mace0_flight_comparison_m.py`
and `flight_measurements.py` in `examples/solar_plane/mace0/`); the samples
themselves stay local, read from `MACE0_FLIGHT_DATA` or `flight_test_data/`.
