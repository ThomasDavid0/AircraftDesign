"""BUDDI geometry, ported from the old_aircraft definition.

Planform parameters are the original design values (originally in mm, here in m).
Three simplifications compared with the old model:
  - The original set the wing incidence to the CLARKYB alpha for Cl 0.58 at Re 150k
    (2.77 deg). WingPanel has no incidence setting, so the wing is at zero incidence;
    AVL trims to the required CL anyway, only the body angle changes.
  - The tail used the s9032 section, which has no local UIUC polar, so the tail
    and fin use E472, as the old buddi_performance.py model did.
  - The old model trimmed with the whole tail; here the tail has a 30% chord
    elevator for AVL to trim with.
"""

from pathlib import Path

import geometry as g
import numpy as np

from acdesign.aircraft import Aircraft, ControlSurface, Wing, WingPanel, Wings
from acdesign.airfoils import Airfoil
from acdesign.atmosphere import Atmosphere
from acdesign.performance.aero import FuseAero
from acdesign.performance.propeller import ConstantPropeller
from acdesign.performance.propulsion import FactorMotor, PropulsionSystem

clarky = Airfoil.local("CLARKYB")
sa7038 = Airfoil.local("SA7038")
e472 = Airfoil.local("E472")

# Main wing: double taper, constant chord centre section, gap, tapered outer panel.
b, S, TR = 3.6, 1.0, 0.6
kink = 0.4  # semispan of the constant chord centre section
gap = 0.06  # semispan of the gap between centre and outer panels
le_sweep = 0.1  # outer panel tip leading edge offset aft of its root
cr = 0.5 * S / (kink + (1 + TR) * (b / 4 - kink / 2))
ct = TR * cr

wing = Wing(
    "wing",
    g.P0(),
    [
        WingPanel.swept(2 * kink, cr, cr, 0.0, airfoils={0: clarky}),
        WingPanel.swept(2 * gap, cr, cr, 0.0, airfoils={0: clarky}),
        WingPanel.swept(
            b - 2 * (kink + gap), cr, ct, le_sweep, airfoils={0: clarky, 1: sa7038}
        ),
    ],
)

# Tail and fin: straight taper, S = 0.2 m^2 each (fin is half of that, one side only).
tail_b = np.sqrt(0.2 * 4)
tail_cr = 2 * (0.2 / tail_b) / 1.8
tail_ct = 0.8 * tail_cr

tail = Wing(
    "tail", g.P0(), [WingPanel.swept(tail_b, tail_cr, tail_ct, 0.05, airfoils={0: e472})]
).set_control(ControlSurface("elevator", 0.3, 0.3))
fin = Wing(
    "fin",
    g.P0(),
    [
        WingPanel.swept(
            tail_b / 2, tail_cr, tail_ct, 0.05,
            dihedral=np.pi / 2, sym=False, airfoils={0: e472},
        )
    ],
)

buddi = Aircraft(
    "Buddi",
    [
        Wings(g.PX(0.3), [wing]),
        Wings(g.Point(1.4, 0, -0.055), [tail, fin]),
    ],
    [FuseAero.raymers_form_factor(length=1.888, diameter=0.125)],
    ref_wing=0,
    reference_point=g.PX(0.4),
    mass=g.Mass.point(16.0),
    yaw_control=None,  # symmetric flight, no rudder modelled
    # Twin motors, ideal propeller with 32.5% motor efficiency, as in the old
    # performance model.
    propulsion=PropulsionSystem(
        propeller=ConstantPropeller(1.0, 3000), motor=FactorMotor(0.325), n=2
    ),
)


if __name__ == "__main__":
    out = Path(__file__).parent / "buddi.avl"
    out.write_text("\n".join(buddi.dump_avl(Atmosphere.alt(0), 20, out.parent)))
    print(f"Wrote {out}")
    print(f"S={buddi.S:.3f} m^2, b={buddi.b:.2f} m, cr={cr:.3f} m, ct={ct:.3f} m")
    buddi.plot().show()
