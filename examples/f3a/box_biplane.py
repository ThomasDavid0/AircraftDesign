"""The F3A box biplane with every dimension variable, for sizing (box_kite.py is the
first layout, with fixed dimensions). AVL axes, SI units, x from the nose.

Flaps run between the two side wings, ailerons outboard of them. Control fractions are
true fractions of the local chord everywhere.
"""

from dataclasses import dataclass

import geometry as g
import numpy as np

from acdesign.aircraft import Wings
from acdesign.aircraft.aircraft import Aircraft
from acdesign.aircraft.wing import Wing
from acdesign.aircraft.wing_panel import ControlSurface, WingPanel


@dataclass(frozen=True)
class Dims:
    span: float = 1.98
    side_gap: float = 0.5  # between the side wings, so the flap span
    wing_gap: float = 0.4  # between the horizontal wings
    root_chord: float = 0.3  # constant between the side wings
    tip_chord: float = 0.15
    flap: float = 0.3  # fractions of chord
    aileron: float = 0.35
    side_height: float = 0.8
    side_chord: float = 0.33  # between the horizontal wings
    side_tip_chord: float = 0.25
    side_flap: float = 0.3
    wing_x: float = 0.4  # leading edge of the horizontal wings
    tail_span: float = 0.5  # also the fin spacing
    tail_gap: float = 0.5  # also the fin height
    tail_chord: float = 0.2
    elevator: float = 0.3
    length: float = 1.98
    mass: float = 5.0

    @property
    def tail_x(self) -> float:
        return self.length - self.tail_chord

    @property
    def wing_area(self) -> float:
        """Both horizontal wings."""
        outer = (self.span - self.side_gap) * (self.root_chord + self.tip_chord) / 2
        return 2 * (self.side_gap * self.root_chord + outer)

    @property
    def flapped_area(self) -> float:
        return 2 * self.side_gap * self.root_chord

    @property
    def side_area(self) -> float:
        """Both side wings."""
        ends = (self.side_height - self.wing_gap) * (self.side_chord + self.side_tip_chord) / 2
        return 2 * (self.wing_gap * self.side_chord + ends)

    @property
    def tail_area(self) -> float:
        """Both tailplanes; both fins are fin_area."""
        return 2 * self.tail_span * self.tail_chord

    @property
    def fin_area(self) -> float:
        return 2 * self.tail_gap * self.tail_chord


def box_biplane(d: Dims, cg_x: float = 0.5, split_controls: bool = False) -> Aircraft:
    """split_controls gives each wing's surface its own control, named with the wing's
    first letter ("tflap"), as opposed flaps need."""

    def control(wing: str, name: str, fraction: float, sdup: float = 1.0):
        return ControlSurface(wing[0] + name[:4] if split_controls else name, fraction, fraction, sdup=sdup)

    down = dict(dihedral=np.radians(-90), sym=False)

    def wing(name: str, z: float) -> Wing:
        return Wing(name, g.Point(0, 0, z), [
            WingPanel.trapz_crct(d.side_gap, d.root_chord, d.root_chord, control=control(name, "flap", d.flap)),
            WingPanel.trapz_crct(d.span - d.side_gap, d.root_chord, d.tip_chord,
                                 control=control(name, "aileron", d.aileron, -1.0)),
        ])  # fmt: skip

    def side(name: str, y: float) -> Wing:
        end = (d.side_height - d.wing_gap) / 2
        flap = control(name, "sflap", d.side_flap)
        # quarter chords in line with the horizontal wings'
        x = (d.root_chord - d.side_tip_chord) / 4
        return Wing(name, g.Point(x, y, d.side_height / 2), [
            WingPanel.trapz_crct(end, d.side_tip_chord, d.side_chord, control=flap, **down),
            WingPanel.trapz_crct(d.wing_gap, d.side_chord, d.side_chord, control=flap, **down),
            WingPanel.trapz_crct(end, d.side_chord, d.side_tip_chord, control=flap, **down),
        ])  # fmt: skip

    def tail(name: str, z: float) -> Wing:
        return Wing(name, g.Point(0, 0, z), [
            WingPanel.trapz_crct(d.tail_span, d.tail_chord, d.tail_chord, control=control(name, "elevator", d.elevator))
        ])  # fmt: skip

    def fin(name: str, y: float) -> Wing:
        return Wing(name, g.Point(0, y, d.tail_gap / 2), [
            WingPanel.trapz_crct(d.tail_gap, d.tail_chord, d.tail_chord,
                                 control=control(name, "rudder", d.elevator, -1.0), **down)
        ])  # fmt: skip

    return Aircraft(
        "BoxBiplane",
        [
            Wings(g.PX(d.wing_x), [
                wing("btm_wing", -d.wing_gap / 2), wing("top_wing", d.wing_gap / 2),
                side("right_wing", d.side_gap / 2), side("left_wing", -d.side_gap / 2),
            ]),
            Wings(g.PX(d.tail_x), [
                tail("btm_tail", -d.tail_gap / 2), tail("top_tail", d.tail_gap / 2),
                fin("right_fin", d.tail_span / 2), fin("left_fin", -d.tail_span / 2),
            ]),
        ],
        drag_items=[],
        ref_wing=0,
        reference_point=g.PX(cg_x),
        mass=g.Mass.point(d.mass),
    )  # fmt: skip
