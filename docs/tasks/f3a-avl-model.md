---
state: needs-decision
code: branch
next: "User: read docs/f3a_zero_alpha.md, then say if the resized layout is the one to take further; estimate truss and tail weight"
updated: 2026-12-22
where: "branch claude/project-thread-mly3hl"
---

# F3A aerobatic model in AVL

`examples/f3a/` holds the F3A box biplane (`box_kite.py`), its AVL sweep against roll
angle (`f3a_avl.py`, flapped and unflapped results, a marimo results notebook), the
zero alpha sizing (`zero_alpha.py`), the resized layout with every dimension variable
(`box_biplane.py`, `box_biplane_sizing.py`), a cold-draft script and `f3a.json`. The findings
are in [f3a_zero_alpha.md](../f3a_zero_alpha.md).

From the `newf3a` branch, which is merged. It was ported to `drag_items` in `e4f100b`.
The `solar_wip` branch still has one commit not merged anywhere (2026-09-22).
