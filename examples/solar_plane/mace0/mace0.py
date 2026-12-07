from dataclasses import replace
from pathlib import Path

import geometry as g
import numpy as np
import pandas as pd

from acdesign.aircraft import Wings
from acdesign.aircraft.aircraft import Aircraft
from acdesign.aircraft.wing import Wing
from acdesign.aircraft.wing_panel import ControlSurface, WingPanel
from acdesign.airfoils import Airfoil
from acdesign.atmosphere import Atmosphere
from acdesign.performance.drag import BODY_SOURCE, DragItem
from acdesign.performance.propeller import INCH, MomentumPropeller
from acdesign.performance.propulsion import FactorMotor, PropulsionSystem
from acdesign.solar_wing import SolarWing

HERE = Path(__file__).parent
avl_workspace = HERE / "avl_workspace"

wing_airfoil = Airfoil.local("SG6041")  # with its tripped polar, SG6041T
tail_airfoil = Airfoil.local("SD8020")

# covered in cells, so its panels use the tripped polar (SolarWing's default)
main_wing = SolarWing.straight_to_elliptical("mace0", 19, 18, 2, wing_airfoil)
# 1.8, 0.5, 0.0
tail = Wings(
    g.P0(),
    [
        Wing(
            "hstab",
            g.P0(),
            [
                WingPanel.trapz_crct(
                    0.7, 0.15, 0.1, sym=True, airfoils={0: tail_airfoil}
                )
            ],
        ).set_control(ControlSurface("elevator", 0.3, 0.3, sdup=1.0)),
        Wing(
            "fin",
            g.PZ(0.4),
            [
                WingPanel.trapz_crct(
                    0.4,
                    0.15,
                    0.1,
                    sym=False,
                    dihedral=-np.pi / 2,
                    airfoils={0: tail_airfoil},
                )
            ],
        ).set_control(ControlSurface("rudder", 0.3, 0.3, sdup=1.0)),
    ],
)

# One tail on each boom: the elevator and rudder span the whole hstab and fin
control_area = 2 * sum(w.S for w in tail.wings)
wing_t = wing_airfoil.thickness * main_wing.wing.C(0)  # section thickness at the root, m
tail_t = tail_airfoil.thickness * 0.15

drag_items = [
    DragItem.body("pod", 0.8, 0.16),
    DragItem.body("booms", 1.6, 0.06, n=2),
    DragItem.body(
        "pitot/vane pole",
        0.8,
        0.01,
        high=3.0,
        source=BODY_SOURCE
        + " This is the 0.8 m x 10 mm body of the earlier mace0.py. High 3x: the vane, pitot "
        "head and mount on the pole are not in it.",
    ),
    DragItem.junctions("wing junctions", wing_t, wing_airfoil.thickness, n=6),  # pod 2, booms 2 x 2
    DragItem.junctions("tail junctions", tail_t, tail_airfoil.thickness, n=8),  # per boom: hstab 2, fin 2
    DragItem.control_gaps("control-surface gaps", control_area),
    DragItem.cylinder("antennas", 0.006, 0.06, n=2),
    DragItem(
        "control horns etc",
        0.002 * 0.0005,
        low=0.5,
        high=30,
        source="Earlier mace0.py value, 0.002 x 0.0005 m^2. High 30x: one 2 mm x 15 mm horn at "
        "CD 1 is 3e-5 m^2.",
    ),
]

aircraft = Aircraft(
    "MACE0",
    [
        Wings(
            g.PX(0.4),
            [
                main_wing.wing,
            ],
        ),
        replace(tail, offset=g.Point(1.8, 0.5, 0)),
        replace(tail, offset=g.Point(1.8, -0.5, 0)),
    ],
    drag_items,
    ref_wing=0,
    reference_point=g.PX(0.5),
    mass=g.Mass.point(4.5),
    # No flight calibration: with the tripped wing polar the a-priori build-up
    # matches the September 2026 glides (docs/mace0_flight_test_review.md)
    # Preliminary-design propulsion until the props and motors are confirmed
    # (docs/tasks/propulsion-hardware.md): two 12x6 props, momentum model, and a
    # placeholder motor efficiency of 0.80-0.88
    propulsion=PropulsionSystem(
        propeller=MomentumPropeller(12 * INCH, 6 * INCH),
        motor=FactorMotor(0.85, factor_range=(0.80, 0.85, 0.88)),
        n=2,
    ),
)

sweeps = {  # name: (altitude, u_min, u_max)
    "sl": (0, 9, 24),
    "9000": (9000, 14, 30),
}


if __name__ == "__main__":
    pd.set_option("display.width", 200)
    atm = Atmosphere.alt(0)
    print(aircraft.drag_items_table(atm, 15.0).drop(columns="source").round(6).to_string())
    for name, (alt, u_min, u_max) in sweeps.items():
        print(f"\nPolar Re coverage, {alt} m, {u_min}-{u_max} m/s")
        print(aircraft.re_coverage(Atmosphere.alt(alt), u_min, u_max).round(3).to_string())
        results = aircraft.airspeed_sweep(
            Atmosphere.alt(alt), u_min, u_max, 1, 1.0, avl_workspace / name, f"_{name}"
        )
        results.to_csv(HERE / f"airspeed_sweep_{name}.csv", index=False)
