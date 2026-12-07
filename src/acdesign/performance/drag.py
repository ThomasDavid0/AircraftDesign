"""Itemised drag with an uncertainty on every item.

The a-priori drag build-up is:

- profile drag of each lifting panel, from the polar its SurfaceCondition picks;
- induced drag, from AVL;
- a list of DragItem: bodies, junctions, gaps, protuberances, each a drag area
  D/q with a likely value, a low-high range and a source;
- a FlightCalibration term, zero unless drag has been fitted to flight data.
  It is kept apart from the items so a fitted number is never mistaken for a
  prediction.

Each range is treated as an independent error. The low and high ends of the
total are the likely total minus / plus the root-sum-square of the item
deviations below / above their likely values (see combine_ranges). Stacking
every item at its worst would give a wider, less likely band.
"""

import re
from collections.abc import Iterable
from dataclasses import dataclass

import numpy as np

from acdesign.atmosphere import Atmosphere
from acdesign.performance.aero import FuseAero


@dataclass(frozen=True)
class SurfaceCondition:
    """The surface finish of a wing panel: which of the airfoil's polars its
    profile drag comes from ("clean" is Airfoil.polar, anything else is looked
    up in Airfoil.surface_polars), and how far the real profile drag may be from
    that polar, as low and high multipliers on it."""

    name: str
    low: float = 1.0
    high: float = 1.0
    source: str = ""

    def __post_init__(self):
        if not 0 <= self.low <= 1 <= self.high:
            raise ValueError(f"{self.name}: need 0 <= low <= 1 <= high, got {self.low}, {self.high}")


CLEAN = SurfaceCondition(
    "clean",
    low=0.95,
    high=1.25,
    source=(
        "Clean UIUC wind-tunnel polar of a smooth model. Low 0.95: tunnel repeatability. "
        "High 1.25: a built surface (film joints, wrinkles, bugs) rarely keeps the model's "
        "laminar runs. Judgement, not measured."
    ),
)

TRIPPED = SurfaceCondition(
    "tripped",
    low=0.85,
    high=1.10,
    source=(
        "UIUC polar with a zig-zag trip near the leading edge (SG6041T: 2% upper, 5% lower "
        "surface), used where the surface is covered in solar cells. Low 0.85: cell edges may "
        "trip the flow later or more gently than a zig-zag strip. High 1.10: steps and gaps at "
        "the cell edges add drag the trip strip does not. Judgement; the MACE0 September 2026 "
        "glides matched the tripped build-up within their +-0.004 Cd measurement uncertainty "
        "(docs/mace0_flight_test_review.md)."
    ),
)


BODY_SOURCE = (
    "FuseAero: Schlichting turbulent flat-plate skin friction x Raymer form factor, plus "
    "crossflow drag at angle of attack. Low 0.85: some laminar run at Re ~1e6. High 1.3: "
    "hatches, joints, a blunt base and fittings are not modelled. Range is judgement."
)


@dataclass(frozen=True)
class DragItem:
    """A parasitic drag item: n identical parts, each with drag area D/q (m^2)
    given by estimate, a fixed number or a FuseAero body worked out at each
    operating point. low and high are multipliers on the estimate that bound
    what the item could really be. source says where the numbers come from."""

    name: str
    estimate: float | FuseAero
    low: float = 1.0
    high: float = 1.0
    source: str = ""
    n: int = 1

    def __post_init__(self):
        if not 0 <= self.low <= 1 <= self.high:
            raise ValueError(f"{self.name}: need 0 <= low <= 1 <= high, got {self.low}, {self.high}")
        if not isinstance(self.estimate, FuseAero) and self.estimate < 0:
            raise ValueError(f"{self.name}: drag area must not be negative")

    @property
    def key(self) -> str:
        """The name as a column-name slug."""
        return re.sub(r"[^0-9a-z]+", "_", self.name.lower()).strip("_")

    def drag_area(self, atm: Atmosphere, u: float, alpha: float = 0.0) -> float:
        """Likely D/q of all n parts (m^2), alpha in radians (bodies only)."""
        if isinstance(self.estimate, FuseAero):
            body = self.estimate(atm, u, alpha).iloc[0]
            one = body.S * body.Cd
        else:
            one = self.estimate
        return float(self.n * one)

    @staticmethod
    def body(
        name: str,
        length: float,
        diameter: float,
        n: int = 1,
        low: float = 0.85,
        high: float = 1.3,
        source: str = BODY_SOURCE,
    ) -> "DragItem":
        """A streamlined body of revolution (pod, boom, pole) along the flow."""
        return DragItem(name, FuseAero.raymers_form_factor(length, diameter), low, high, source, n)

    @staticmethod
    def cylinder(
        name: str,
        diameter: float,
        length: float,
        n: int = 1,
        cd: float = 1.0,
        low: float = 0.7,
        high: float = 1.2,
        source: str | None = None,
    ) -> "DragItem":
        """A round rod across the flow (antenna whip, strut): cd on frontal area d x l."""
        source = source or (
            f"Cylinder in subcritical crossflow, CD {cd} on frontal area "
            f"({diameter * 1000:.0f} mm x {length * 1000:.0f} mm). Hoerner, Fluid-Dynamic Drag "
            "(1965), ch. 3: CD 1.0-1.2 for a long cylinder, about 0.8 at l/d 10 with a free end."
        )
        return DragItem(name, cd * diameter * length, low, high, source, n)

    @staticmethod
    def junctions(
        name: str,
        thickness: float,
        t_c: float,
        n: int,
        low: float = 0.0,
        high: float = 4.0,
        source: str | None = None,
    ) -> "DragItem":
        """Interference drag where a wing of section thickness `thickness` (m) and
        thickness ratio t_c meets a body or another surface, n corners (a wing on
        top of a pod is two)."""
        per_corner = max(0.0, thickness**2 * (0.75 * t_c - 0.0003 / t_c**2))
        source = source or (
            f"Hoerner, Fluid-Dynamic Drag (1965), ch. 8, wing-wall junction: D/q = t^2 (0.75 t/c "
            f"- 0.0003/(t/c)^2) per corner, t = {thickness * 1000:.0f} mm, t/c = {t_c:.3f}. "
            "Low 0: good fillets. High 4x: the data are at higher Re; without fillets the corner "
            "flow separates more easily at ours."
        )
        return DragItem(name, per_corner, low, high, source, n)

    @staticmethod
    def control_gaps(
        name: str,
        area: float,
        sweep: float = 0.0,
        low: float = 0.5,
        high: float = 5.0,
        source: str | None = None,
    ) -> "DragItem":
        """Unsealed hinge gaps along control surfaces; area (m^2) is the wing area
        the controls span, sweep (rad) the quarter-chord sweep."""
        source = source or (
            f"Unsealed hinge gap, D/q = 0.0002 cos^2(sweep) x spanned area ({area:.2f} m^2); "
            "Gudmundsson, General Aviation Aircraft Design (2014), ch. 15, after Hoerner. "
            "Low 0.5x: taped or sealed gap. High 5x: on a laminar low-Re section a gap can trip "
            "the flow."
        )
        return DragItem(name, 0.0002 * np.cos(sweep) ** 2 * area, low, high, source)


@dataclass(frozen=True)
class FlightCalibration:
    """A drag coefficient fitted to flight data, added on top of the a-priori
    build-up. Zero by default: a prediction for a new design should not carry
    one. low and high (absolute Cd, default cd) are the range the flight data
    supports. source says which flights, configuration and method."""

    cd: float = 0.0
    low: float | None = None
    high: float | None = None
    source: str = "none: a-priori estimate only"

    def __post_init__(self):
        if self.low is None:
            object.__setattr__(self, "low", self.cd)
        if self.high is None:
            object.__setattr__(self, "high", self.cd)
        if not self.low <= self.cd <= self.high:
            raise ValueError(f"need low <= cd <= high, got {self.low}, {self.cd}, {self.high}")


def combine_ranges(likely: float, deviations: Iterable[tuple[float, float]]) -> tuple[float, float]:
    """Low and high ends of a total from its likely value and each independent
    part's (below, above) deviation from its own likely value, root-sum-square."""
    dev = np.array(list(deviations), dtype=float).reshape(-1, 2)
    return (
        float(likely - np.sqrt((dev[:, 0] ** 2).sum())),
        float(likely + np.sqrt((dev[:, 1] ** 2).sum())),
    )
