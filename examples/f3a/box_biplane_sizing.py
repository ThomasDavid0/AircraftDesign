"""Resize the box biplane for zero alpha with flaps only between the side wings, and
the longest tail arm in 2 m. Findings: docs/f3a_zero_alpha.md.

Each layout has its wing placed so that the centre of gravity, from a component mass
list, sits MARGIN ahead of the neutral point: the wing goes as far forward, and the tail
arm is as long, as the masses allow. Loads are for 5.0 kg whatever the masses add up to.

Run from anywhere: python examples/f3a/box_biplane_sizing.py
"""

from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from os import getpid

import numpy as np
import pandas as pd
from box_biplane import Dims, box_biplane
from zero_alpha import RHO, WS, SECTION, Linear, braking, real_flap

MARGIN = 0.04  # m, neutral point behind the centre of gravity
FIRST_WING = 0.12  # m, furthest forward the wing leading edge may go

# The first layout's dimensions, but with true flap fractions
FIRST = Dims()
# Halfway between FIRST and LARGE: 3 g loops at 28 m/s, upright and in knife edge
CHOSEN = Dims(
    side_gap=0.75, wing_gap=0.5, root_chord=0.31, tip_chord=0.155, flap=0.35,
    side_height=0.9, side_chord=0.32, side_tip_chord=0.24, side_flap=0.4,
    tail_span=0.75, tail_gap=0.5, tail_chord=0.17,
)  # fmt: skip
LARGE = Dims(
    side_gap=0.9, wing_gap=0.55, root_chord=0.32, tip_chord=0.16, flap=0.4,
    side_height=0.85, side_chord=0.32, side_tip_chord=0.24,
    tail_span=0.9, tail_gap=0.55, tail_chord=0.15,
)  # fmt: skip


def masses(d: Dims, drive: str, aft_extra: float = 0.0) -> dict[str, tuple[float, float]]:
    """kg and x of each component. The battery and motor weights are Tom's; the rest are
    estimates, with an open truss behind the wing. aft_extra adds mass at mid truss."""
    w, c = d.wing_x, d.root_chord
    items = {
        "wings": (0.70 * d.wing_area, w + 0.45 * c),
        "side wings": (0.70 * d.side_area, w + 0.45 * c),
        "wing servos": (0.27, w + 0.6 * c),
        "box tail": (0.45 * (d.tail_area + d.fin_area), d.tail_x + 0.45 * d.tail_chord),
        "tail servos": (0.10, d.tail_x),
        "truss": (0.12 + aft_extra, (w + c + d.tail_x) / 2),
        "pod": (0.30, 0.6 * w),
        "ESC": (0.12, 0.7 * w),
        "receiver and pack": (0.10, 0.5 * w),
        "undercarriage": (0.15, w + 0.1),
        "sundries": (0.25, w),
    }
    if drive == "pusher":
        return items | {"battery": (1.2, 0.12), "motor": (0.62, w + c + 0.06), "propeller": (0.10, w + c + 0.13)}
    return items | {"battery": (1.2, 0.26), "motor": (0.62, 0.07), "propeller": (0.10, 0.01)}


def balance(d: Dims, drive: str, aft_extra: float = 0.0) -> tuple[float, float]:
    items = masses(d, drive, aft_extra).values()
    total = sum(m for m, _ in items)
    return total, sum(m * x for m, x in items) / total


def place_wing(d: Dims, drive: str, aft_extra: float = 0.0, split: bool = False) -> tuple[Dims, Linear]:
    ws = WS / str(getpid())

    def spare(x):
        moved = replace(d, wing_x=x)
        neutral = Linear.build(box_biplane(moved), ws).neutral_point
        return neutral - balance(moved, drive, aft_extra)[1] - MARGIN

    x0, x1 = 0.2, 0.5
    s0, s1 = spare(x0), spare(x1)
    d = replace(d, wing_x=max(x0 - s0 * (x1 - x0) / (s1 - s0), FIRST_WING))
    return d, Linear.build(box_biplane(d, balance(d, drive, aft_extra)[1], split), ws)


def assess(case: tuple) -> dict:
    label, d, drive, *extra = case
    d, lin = place_wing(d, drive, *extra)
    mass, cg = balance(d, drive, *extra)
    inner = ("btm_wing_panel_0", "top_wing_panel_0")
    out = dict(
        layout=label, drive=drive, mass=mass, wing_x=d.wing_x, cg=cg, margin=lin.neutral_point - cg,
        tail_arm=d.tail_x + d.tail_chord / 4 - cg,
        damping=-lin.d.p.Cmtot * lin.cref**2 * lin.ac.S,
    )  # fmt: skip
    for n, V, loop in ((1, 20, False), (3, 25, True), (3, 28, True), (5, 30, True)):
        _, flap, elev, cl = lin.pull(n, V, loop)
        out[f"flap_{n}g_{V}"], out[f"hinge_{n}g_{V}"] = real_flap(lin, cl, inner, flap, d.flap, V)
        out[f"hinge_{n}g_{V}"] /= 2
        out[f"elev_{n}g_{V}"] = np.degrees(elev)
    for n, V, loop in ((1, 20, False), (3, 25, True), (3, 28, True)):
        _, sflap, rudder, cl = lin.knife(n, V, loop)
        out[f"side_{n}g_{V}"], hinge = real_flap(lin, cl, ("right_wing",), sflap, d.side_flap, V)
    out["rudder_3g_28"] = np.degrees(rudder)
    out["side_hinge_3g_28"] = hinge
    out["roll_10deg_30"] = abs(np.degrees(lin.d.aileron.Cltot / lin.d.r.Cltot * np.radians(10) * 60 / d.span))
    out["alpha_per_elev"] = -lin.d.elevator.Cmtot / lin.d.a.Cmtot
    return out


def main():
    cases = [("first", FIRST, "pusher"), ("large", LARGE, "pusher"), ("chosen", CHOSEN, "pusher"),
             ("chosen", CHOSEN, "tractor"), ("chosen, 0.3 kg more aft", CHOSEN, "pusher", 0.3)]  # fmt: skip
    changes = [
        dict(side_gap=0.6, tail_span=0.6), dict(side_gap=0.9, tail_span=0.9), dict(flap=0.3), dict(flap=0.4),
        dict(side_flap=0.3), dict(side_height=0.8), dict(side_height=1.0), dict(side_chord=0.38, side_tip_chord=0.28),
    ]  # fmt: skip
    cases += [(", ".join(f"{k} {v}" for k, v in c.items()), replace(CHOSEN, **c), "pusher") for c in changes]
    with ProcessPoolExecutor(4) as pool:
        table = pd.DataFrame(pool.map(assess, cases)).round(2)
    print(table.set_index("layout").T.to_string())

    d, lin = place_wing(CHOSEN, "pusher", split=True)
    print(f"\nAreas (m^2): wings {d.wing_area:.2f}, flapped {d.flapped_area:.2f}, side wings {d.side_area:.2f}, "
          f"tailplanes {d.tail_area:.2f}, fins {d.fin_area:.2f}")  # fmt: skip
    # sections at cd 0.008, and 0.010 m^2 assumed for the pod, truss and undercarriage
    cda = 0.008 * (d.wing_area + d.side_area + d.tail_area + d.fin_area) + 0.010
    print("\nOpposed flaps on a vertical downline, chosen pusher")
    print(braking(lin, (15, 20, 25, 30, 35, 40), {"wing": d.flap, "side": d.side_flap},
                  ("btm_wing_panel_0", "top_wing_panel_0"), cda).round(3).to_string(index=False))  # fmt: skip
    rows = []
    for V, delta in ((28, 20), (28, 25), (28, 30), (28, 40)):
        q = 0.5 * RHO * V**2
        side = d.wing_gap * d.side_chord**2 + (d.side_height - d.wing_gap) * (
            d.side_chord**2 + d.side_chord * d.side_tip_chord + d.side_tip_chord**2) / 3  # fmt: skip
        rows.append(dict(V=V, delta=delta, wing_flap=SECTION("ch", d.flap, 4e5, 0, delta) * q * d.root_chord**2 * d.side_gap,
                         side_flap=SECTION("ch", d.side_flap, 4e5, 0, delta) * q * side))  # fmt: skip
    print("\nHinge moment on each flap while braking (N m)\n" + pd.DataFrame(rows).round(2).to_string(index=False))


if __name__ == "__main__":
    main()
