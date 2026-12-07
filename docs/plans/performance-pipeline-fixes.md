---
state: needs-check
code: branch
where: "review/performance-pipeline"
next: "User: look over review/performance-pipeline and say whether it merges to main"
updated: 2026-12-07
---

# Performance pipeline: fixes from the December reviews

The code review ([code_review.md](../code_review.md)) and the pipeline review
([performance_pipeline_review.md](../performance_pipeline_review.md)) of 2026-12-03
found bugs in the AVL → strip cl → UIUC polar → drag → power → mission pipeline,
using MACE2 as the worked case.

## Done on review/performance-pipeline

- Dead code removed and the examples ported to the `Aircraft` API (`2330e2d`).
- Live-path bugs and packaging from the code review (`219793a`), test paths, lint (`ea61591`).
- Pipeline review #1-#6: solar-assisted endurance (`60db42c`), climb energy through
  the propulsive efficiency (`9d92a54`), AVL airfoil files next to `geom.avl` and a
  failure when AVL can't find them (`664b3f9`), camber counted once (`c707ce3`),
  viscosity with altitude (`4a8491c`), lookups outside the polar data flagged (`04d6be9`).
- One AVL workspace per MACE2 option, paths from the script folder (`0777dda`),
  sweeps and summary regenerated (`1f428c5`).
- Tests: 104 pass, 1 skipped, 1 xfail (2026-12-07).

The branch also carries the drag build-up ([drag-build-up.md](drag-build-up.md)).

## Still open

- Check each row of the code review tables against the code and mark what is fixed;
  the commit messages say "from the code review" without listing rows.
- [Polar fitting](../tasks/polar-fitting.md) and the [propulsion model](../tasks/propulsion-model.md):
  the two largest accuracy gains in the pipeline review §2.
- A regression test on one MACE2 operating point, so refactors cannot move the
  numbers unnoticed.
