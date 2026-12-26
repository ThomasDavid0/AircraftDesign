"""Top and front views of the chosen box biplane, for docs/f3a_zero_alpha.md.

uv run --with matplotlib python examples/f3a/box_biplane_plot.py
"""

from pathlib import Path

import matplotlib.pyplot as plt
from box_biplane_sizing import CHOSEN, balance, masses, place_wing

FLAP, SIDE, AILERON, SKIN, INK, GREY = "#257de0", "#f47230", "#9dc8f7", "#f0f0f0", "#191919", "#666666"

d, lin = place_wing(CHOSEN, "pusher")
_, cg = balance(d, "pusher")
half, tip, hs = d.side_gap / 2, d.span / 2, d.side_height / 2
fig, (top, front) = plt.subplots(1, 2, figsize=(10.5, 5.6), dpi=170, gridspec_kw={"width_ratios": [1.05, 1]})


def patch(ax, points, colour):
    ax.fill(*zip(*points), facecolor=colour, edgecolor=INK, lw=0.8)


w, c, ct = d.wing_x, d.root_chord, d.tip_chord
tip_le = w + (c - ct) / 4
hinge, ail_in, ail_out = w + c * (1 - d.flap), w + c * (1 - d.aileron), tip_le + ct * (1 - d.aileron)
patch(top, [(-half, w), (half, w), (half, hinge), (-half, hinge)], SKIN)
patch(top, [(-half, hinge), (half, hinge), (half, w + c), (-half, w + c)], FLAP)
for s in (-1, 1):
    patch(top, [(s * half, w), (s * tip, tip_le), (s * tip, ail_out), (s * half, ail_in)], SKIN)
    patch(top, [(s * half, ail_in), (s * tip, ail_out), (s * tip, tip_le + ct), (s * half, w + c)], AILERON)
    top.plot([s * half] * 2, [w + c, d.tail_x], color=GREY, lw=1.2)
    top.plot([s * half] * 2, [w, w + c], color=SIDE, lw=3)
    top.plot([s * half] * 2, [d.tail_x, d.length], color=SIDE, lw=3)
bt = d.tail_span / 2
patch(top, [(-bt, d.tail_x), (bt, d.tail_x), (bt, d.length), (-bt, d.length)], SKIN)
patch(top, [(-bt, d.length - d.elevator * d.tail_chord), (bt, d.length - d.elevator * d.tail_chord), (bt, d.length), (-bt, d.length)], FLAP)  # fmt: skip
patch(top, [(-0.05, 0.0), (0.05, 0.0), (0.05, w + c + 0.1), (-0.05, w + c + 0.1)], "#d9d9d9")
prop_x = masses(d, "pusher")["propeller"][1]
top.plot([-0.27, 0.27], [prop_x] * 2, color=INK, lw=2.5)
top.text(0, prop_x + 0.07, "21 inch propeller", ha="center")
top.plot(0, cg, "o", color=INK, ms=6)
top.annotate("CG", (0, cg), xytext=(0.09, cg - 0.08))
top.text(0, 0.95, f"Tail arm {d.tail_x + d.tail_chord / 4 - cg:.2f} m", ha="center")
top.text(-0.72, w + c + 0.1, "Aileron", ha="center")
top.text(half + 0.04, 0.95, "Truss", va="center", color=GREY)
top.set_title("Top view", fontsize=11)
top.invert_yaxis()

zw, zt = d.wing_gap / 2, d.tail_gap / 2
for z in (-zw, zw):
    front.plot([-tip, -half], [z, z], color=AILERON, lw=5, solid_capstyle="butt")
    front.plot([half, tip], [z, z], color=AILERON, lw=5, solid_capstyle="butt")
    front.plot([-half, half], [z, z], color=FLAP, lw=5, solid_capstyle="butt")
for y in (-half, half):
    front.plot([y, y], [-hs, hs], color=SIDE, lw=5, solid_capstyle="butt")
front.add_patch(plt.Circle((0, 0), 0.267, fill=False, color=GREY, lw=1, ls=(0, (4, 3))))
front.text(0, 0, "21 inch\npropeller", ha="center", va="center", color=GREY)
front.text(0, zw + 0.06, f"Flap, {d.side_gap:.2f} m", ha="center")
front.text(0.72, zw + 0.06, "Aileron", ha="center")
front.text(half + 0.04, -hs + 0.02, f"Side wing, {d.side_height:.2f} m", ha="left")
front.text(0, -hs - 0.17, f"Span {d.span:.2f} m, {d.wing_gap:.2f} m between the wings", ha="center")
front.set_title("Front view", fontsize=11)
front.set_ylim(-1.0, 1.0)
for ax in (top, front):
    ax.set_aspect("equal")
    ax.axis("off")
fig.tight_layout()
fig.savefig(Path(__file__).parents[2] / "docs" / "f3a_box_biplane.png")
