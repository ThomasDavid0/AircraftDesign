"""Cold Draft F3A geometry, ported from the old_aircraft definition.

Dimensions are the original values (originally in mm, here in m), AVL axes:
x aft, y right, z up. The original had no mass data, so the mass and the moment
reference point (about 25% of the wing root chord) are placeholders.
Section coordinates are downloaded from the UIUC database, as before; none of them
have UIUC polars, so this model is for AVL geometry and stability work only.
The old definition used e268 at the wing tip, which is not in the UIUC database;
e168 is used instead, as in f3a.json.

Run from anywhere: python examples/f3a/cold_draft.py
"""

from pathlib import Path

import geometry as g
import numpy as np

from acdesign.aircraft import Aircraft, Wing, WingPanel, Wings
from acdesign.airfoils import Airfoil
from acdesign.environment import AVL_WORKSPACE


def section(name: str) -> Airfoil:
    airfoil = Airfoil.download(name)
    if airfoil is None:
        raise RuntimeError(f"Could not download airfoil {name}")
    return airfoil


rae101 = section("rae101")
e168 = section("e168")
stcyr172 = section("stcyr172")

# Wing: constant chord inside the fuselage, then a straight trailing edge taper.
wing_root, wing_tip = 0.44765, 0.14838
wing = Wing(
    "wing",
    g.PX(0.41),
    [
        WingPanel.swept(0.157, wing_root, wing_root, 0.0, airfoils={0: rae101}),
        WingPanel.swept(
            1.85945 - 0.157, wing_root, wing_tip, wing_root - wing_tip,
            airfoils={0: rae101, 1: e168},
        ),
    ],
)

# Tailplane: same layout as the wing.
tail_root, tail_tip = 0.28295, 0.06979
tail = Wing(
    "tail",
    g.PX(1.63342),
    [
        WingPanel.swept(2 * 0.0489, tail_root, tail_root, 0.0, airfoils={0: stcyr172}),
        WingPanel.swept(
            2 * 0.36615, tail_root, tail_tip, tail_root - tail_tip,
            airfoils={0: stcyr172},
        ),
    ],
)

# Fin: four ribs from below the fuselage to the tip, (x_le, z_le, chord).
fin_ribs = [
    (1.710, -0.200, 0.26007),
    (1.619147, -0.152183, 0.35093),
    (1.511084, 0.147394, 0.45338),
    (1.760, 0.350, 0.20006),
]
fin = Wing(
    "fin",
    g.Point(fin_ribs[0][0], 0, fin_ribs[0][1]),
    [
        WingPanel.swept(
            z1 - z0, c0, c1, x1 - x0,
            dihedral=np.pi / 2, sym=False, airfoils={0: stcyr172},
        )
        for (x0, z0, c0), (x1, z1, c1) in zip(fin_ribs[:-1], fin_ribs[1:])
    ],
)

cold_draft = Aircraft(
    "ColdDraft",
    [Wings(g.P0(), [wing]), Wings(g.P0(), [tail, fin])],
    [],
    ref_wing=0,
    reference_point=g.PX(0.41 + 0.25 * wing_root),
    mass=g.Mass.point(5.0),
)


if __name__ == "__main__":
    out = Path(AVL_WORKSPACE, "cold_draft.avl")
    out.write_text("\n".join(cold_draft.dump_avl()))
    print(f"Wrote {out}")
    print(f"S={cold_draft.S:.3f} m^2, b={cold_draft.b:.3f} m")
    cold_draft.plot().show()
