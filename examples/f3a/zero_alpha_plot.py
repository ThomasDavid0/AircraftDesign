"""The figure in docs/f3a_zero_alpha.md. matplotlib is not a project dependency:

uv run --with matplotlib python examples/f3a/zero_alpha_plot.py
"""

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from box_kite import box_kite
from zero_alpha import INNER, Linear, braking, real_flap

BLUE, ORANGE, INK, GREY = "#257de0", "#f47230", "#191919", "#666666"
plt.rcParams.update({"text.color": INK, "axes.labelcolor": GREY, "xtick.color": GREY, "ytick.color": GREY})

inner, full = (Linear.build(box_kite(outer_control=c, split_controls=True)) for c in ("aileron", "flap"))
fig, (left, right) = plt.subplots(1, 2, figsize=(10.5, 4.3), dpi=170)

loads = np.linspace(1, 5, 41)
for lin, colour in ((inner, ORANGE), (full, BLUE)):
    flap = []
    for n in loads:
        _, x, _, cl = lin.pull(n, 30, True)
        flap.append(real_flap(lin, cl, INNER, x, 0.3, 30)[0])
    left.plot(loads, flap, color=colour, lw=2)
    last = np.flatnonzero(~np.isnan(flap))[-1]
    if last < len(loads) - 1:
        left.plot(loads[last], flap[last], "x", color=colour, ms=9, mew=2)
        left.annotate(f"Section runs out of lift\nat {loads[last]:.1f} g", (loads[last], flap[last]),
                      xytext=(10, -6), textcoords="offset points", va="center")  # fmt: skip
left.text(2.33, 17.3, "Flaps on inner\n0.5 m only", va="center")
left.text(4.2, 9.1, "Full-span flaps", ha="center")
left.set(title="Flap angle for zero alpha, 30 m/s, 5 kg", xlabel="Load factor at the bottom of a loop (g)",
         ylabel="Flap angle (deg)", xlim=(1, 5), ylim=(0, 30))  # fmt: skip

brakes = braking(full, (10, 15, 20, 25, 30, 35, 40))
for flaps, colour in (("side", ORANGE), ("all", BLUE)):
    t = brakes[brakes.flaps == flaps]
    right.fill_between(t.delta, t.V_slow, t.V_fast, color=colour, alpha=0.25, lw=0)
    right.plot(t.delta, (t.V_slow + t.V_fast) / 2, color=colour, lw=2)
right.text(16, 45, "Side flaps only")
right.text(36, 14, "All four wings", ha="center")
right.axhline(33, color=GREY, lw=1, ls=(0, (4, 3)))
right.text(39.7, 33.9, "Median logged downline speed", ha="right", color=GREY)
right.set(title="Terminal speed straight down, opposed flaps, no prop", xlabel="Flap angle (deg)",
          ylabel="Speed (m/s)", xlim=(10, 40), ylim=(0, 55))  # fmt: skip

for ax in (left, right):
    ax.title.set_fontsize(11)
    ax.grid(axis="y", color="#e6e6e6", lw=0.8)
    ax.set_axisbelow(True)
    ax.spines[["top", "right", "left"]].set_visible(False)
    ax.spines["bottom"].set_color("#bbbbbb")
    ax.tick_params(length=0, pad=5)
fig.tight_layout()
fig.savefig(Path(__file__).parents[2] / "docs" / "f3a_zero_alpha.png")
