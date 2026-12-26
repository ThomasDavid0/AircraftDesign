"""Geometry of the F3A box biplane: two wings joined by two vertical wings (the side
force generators), and a box tail. AVL axes, SI units."""

import geometry as g
import numpy as np

from acdesign.aircraft import Wings
from acdesign.aircraft.aircraft import Aircraft
from acdesign.aircraft.wing import Wing
from acdesign.aircraft.wing_panel import ControlSurface, WingPanel


def box_kite(
    outer_control: str = "aileron",
    split_controls: bool = False,
    wing_x: float = 0.4,
    cg_x: float = 0.5,
    mass: float = 5.0,
) -> Aircraft:
    """The box biplane.

    Args:
        outer_control: "aileron" (outer wing surfaces move differentially) or
            "flap" (they droop together, as flaperons do for lift).
        split_controls: give each wing's surface its own control, named with the
            first letter of the wing and four letters of the control ("tflap",
            "relev"). AVL only keeps 12 characters of a control name.
        wing_x: leading edge of the horizontal wings.
        cg_x: moment reference point.
    """
    outer_sdup = {"aileron": -1.0, "flap": 1.0}[outer_control]

    def name(wing: str, control: str) -> str:
        if not split_controls:
            return control
        # keep the inner and outer flaps apart
        return wing[0] + control[:4]

    return Aircraft(
        "BoxKite",
        [
            Wings(
                g.PX(wing_x),
                [
                    Wing(
                        "btm_wing",
                        g.Point(0.0, 0, -0.2),
                        [
                            WingPanel.trapz_crct(
                                0.5,
                                0.3,
                                0.3,
                                control=ControlSurface(name("btm_wing", "flap"), 0.3, 0.3, sdup=1.0),
                            ),
                            WingPanel.trapz_crct(
                                1.5,
                                0.3,
                                0.15,
                                control=ControlSurface(name("btm_wing", outer_control), 0.3, 0.4, sdup=outer_sdup),
                            ),
                        ],
                    ),
                    Wing(
                        "top_wing",
                        g.Point(0.0, 0, 0.2),
                        [
                            WingPanel.trapz_crct(
                                0.5,
                                0.3,
                                0.3,
                                control=ControlSurface(name("top_wing", "flap"), 0.3, 0.3, sdup=1.0),
                            ),
                            WingPanel.trapz_crct(
                                1.5,
                                0.3,
                                0.15,
                                control=ControlSurface(name("top_wing", outer_control), 0.3, 0.4, sdup=outer_sdup),
                            ),
                        ],
                    ),
                    Wing(
                        "right_wing",
                        g.Point(0.0, 0.25, 0.4),
                        [
                            WingPanel.trapz_crct(
                                0.2, 0.25, 0.35, dihedral=np.radians(-90), sym=False
                            ),
                            WingPanel.trapz_crct(
                                0.4, 0.35, 0.35, dihedral=np.radians(-90), sym=False
                            ),
                            WingPanel.trapz_crct(
                                0.2, 0.35, 0.25, dihedral=np.radians(-90), sym=False
                            ),
                        ],
                    ).set_control(ControlSurface(name("right_wing", "sflap"), 0.3, 0.3)),
                    Wing(
                        "left_wing",
                        g.Point(0.0, -0.25, 0.4),
                        [
                            WingPanel.trapz_crct(
                                0.2, 0.25, 0.35, dihedral=np.radians(-90), sym=False
                            ),
                            WingPanel.trapz_crct(
                                0.4, 0.35, 0.35, dihedral=np.radians(-90), sym=False
                            ),
                            WingPanel.trapz_crct(
                                0.2, 0.35, 0.25, dihedral=np.radians(-90), sym=False
                            ),
                        ],
                    ).set_control(ControlSurface(name("left_wing", "sflap"), 0.3, 0.3)),
                ],
            ),
            Wings(
                g.PX(1.8),
                [
                    Wing(
                        "btm_tail",
                        g.Point(0, 0, -0.25),
                        [WingPanel.trapz_crct(0.5, 0.2, 0.2)],
                    ).set_control(ControlSurface(name("btm_tail", "elevator"), 0.3, 0.3, sdup=1.0)),
                    Wing(
                        "top_tail",
                        g.Point(0, 0, 0.25),
                        [WingPanel.trapz_crct(0.5, 0.2, 0.2)],
                    ).set_control(ControlSurface(name("top_tail", "elevator"), 0.3, 0.3, sdup=1.0)),
                    Wing(
                        "right_fin",
                        g.Point(0, 0.25, 0.25),
                        [
                            WingPanel.trapz_crct(
                                0.5, 0.2, 0.2, dihedral=np.radians(-90), sym=False
                            )
                        ],
                    ).set_control(ControlSurface(name("right_fin", "rudder"), 0.3, 0.3, sdup=-1.0)),
                    Wing(
                        "left_fin",
                        g.Point(0, -0.25, 0.25),
                        [
                            WingPanel.trapz_crct(
                                0.5, 0.2, 0.2, dihedral=np.radians(-90), sym=False
                            )
                        ],
                    ).set_control(ControlSurface(name("left_fin", "rudder"), 0.3, 0.3, sdup=-1.0)),
                ],
            ),
        ],
        drag_items=[],
        ref_wing=0,
        reference_point=g.PX(cg_x),
        mass=g.Mass.point(mass),
    )
