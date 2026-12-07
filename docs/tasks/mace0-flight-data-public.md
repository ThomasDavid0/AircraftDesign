---
state: needs-decision
code: none
next: "User: can the MACE0 flight samples, flight test review and its scripts go in this public repo? If not, where do they live"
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
