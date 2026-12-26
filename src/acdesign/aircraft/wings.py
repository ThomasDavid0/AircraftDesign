from dataclasses import dataclass
from itertools import chain
from pathlib import Path

import geometry as g

from acdesign.aircraft.wing import Wing
from acdesign.aircraft.wing_panel import FINE, AVLPanelling
from acdesign.atmosphere import Atmosphere


@dataclass
class Wings:
    """One component in AVL, so this could be a T tail, or something like that.
    It is not necessarily the entire set of wings on the aircraft."""

    offset: g.Point
    wings: list[Wing]

    def __post_init__(self):
        self.S = sum(w.S for w in self.wings)
        self.b = max(w.b for w in self.wings)
        self.C = max(w.smc for w in self.wings)

    def __getitem__(self, i):
        return self.wings[i]

    def avl_component(
        self,
        component_id: int,
        atm: Atmosphere | None,
        u: float | None,
        workspace: Path | str | None = None,
        panelling: AVLPanelling = FINE,
    ):
        return list(
            chain(
                *[
                    w.dump_avl(component_id, self.offset, atm, u, workspace, panelling)
                    for w in self.wings
                ]
            )
        )

    def plot(self, npoints: int = 100, shift: g.Point | None = None, fig=None, mode="lines"):
        for wing in self.wings:
            fig = wing.plot(npoints, self.offset + (shift or g.P0()), fig, mode)
        return fig
