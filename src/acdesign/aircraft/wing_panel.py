import re
from collections.abc import Callable
from dataclasses import dataclass, field
from pathlib import Path
from typing import overload

import geometry as g
import numpy as np
import numpy.typing as npt
import plotly.graph_objects as go

from acdesign.environment import avl_workspace
from acdesign.airfoils.airfoil import Airfoil, InterpolatedAirfoil
from acdesign.atmosphere import Atmosphere
from acdesign.airfoils.polar import UIUCPolar
from acdesign.avl.keywords import kwdict
from acdesign.performance.drag import CLEAN, SurfaceCondition
from acdesign.types import FloatArrayT


@dataclass(frozen=True)
class AVLPanelling:
    """Vortices on each AVL surface: nchord chordwise and nspan spanwise, with
    AVL's spacing parameters (1.0 cosine, 0.0 equal, 2.0 sine). A panel with
    many sections (ribs, airfoil changes) gets at least two spanwise vortices
    between each pair, as AVL needs some in every interval."""

    nchord: int = 12
    cspace: float = 1.0
    nspan: int = 20
    sspace: float = 1.0


# FINE is the default for Aircraft.calculate_drag. COARSE has about a fifth of
# the vortices: AVL runs about 12x faster, and MACE2's power moves by under 0.1%
# (docs/plans/fast-performance.md)
FINE = AVLPanelling()
COARSE = AVLPanelling(nchord=6, nspan=8)


@dataclass
class ControlSurface:
    name: str
    root_prop: float
    tip_prop: float
    sdup: float = 1.0


@dataclass
class WingPanel:
    """Represents a single straight taper or elliptical section of a wing, with one full span
    control surface. Wing defined from root to tip, or left to right if sym==False.
    Represents a single surface in AVL.

    Attributes:
        b: Wingspan along the panel (not necessarily horizontal).
        s: Wing area.
        _C: Function taking y (0 to 1) and returning chord length.
        _le: Function taking y (0 to 1) and returning leading edge x location.
        dihedral: Dihedral in radians; positive moves the tip up (negative body x rotation).
        sym: Whether the panel is symmetric about the centerline; if true ydupl will be set in AVL.
        airfoils: Airfoil mapping keyed by spanwise location between 0 and 1, or a single airfoil/"flat".
        ribs: Spanwise locations between 0 and 1 where ribs should be placed to describe the planform.
        control: Control surface, always full span of this panel.
        surface: Surface condition (CLEAN or TRIPPED, see acdesign.performance.drag): which of
            each airfoil's polars gives the profile drag and lift slope, and the profile drag range.
    """

    b: float
    s: float
    _C: Callable[[FloatArrayT], FloatArrayT]
    _le: Callable[[FloatArrayT], FloatArrayT]
    dihedral: float = 0.0
    sym: bool = True
    airfoils: dict[float, Airfoil] = field(default_factory=lambda: {0: Airfoil.flat()})
    ribs: list[float] = field(default_factory=lambda: [0, 1])
    control: ControlSurface | None = None
    surface: SurfaceCondition = CLEAN

    def __post_init__(self):
        self.S = self.s * np.cos(self.dihedral)
        self.AR = self.b**2 / self.s
        self.root_chord = self.C(0)
        self.tip_chord = self.C(1)
        self.smc = self.s / self.b

        self.all_ribs = np.array(
            sorted(set(list(self.ribs) + list(self.airfoils.keys()) + [0.0, 1.0]))
        )

        if self.control is not None and self.tip_chord == 0:
            raise ValueError(
                "Control surface cannot be placed on panel with zero tip chord"
            )

    def __repr__(self):
        return f"WingPanel(b={self.b:.2f}, S={self.S:.2f}, AR={self.AR:.2f}, smc={self.smc:.2f}, TR={self.C(1) / self.C(0):.2f})"

    @overload
    def get_y(self, y: float, value: bool = False) -> float: ...
    @overload
    def get_y(self, y: FloatArrayT, value: bool = False) -> FloatArrayT: ...
    def get_y(self, y: FloatArrayT | float, value: bool = False) -> FloatArrayT | float:
        """Convert spanwise location or distance along panel to normalized spanwise location (0 to 1).
        
        Args:
            y: Spanwise location (0-1) or distance (meters) along panel
            value: If True, y is interpreted as distance in meters; if False, as normalized location
            
        Returns:
            Normalized spanwise location (0 to 1)
        """
        _y = np.atleast_1d(y)
        if value:
            _y = _y * (2 / self.b if self.sym else 1 / self.b)
        
        if np.any(_y > 1) or np.any(_y < 0):
            raise ValueError(
                "Attempt to get chord at spanwise location outside of panel"
            )
        return _y if np.ndim(y) > 0 else _y[0]

    def y(self, y: FloatArrayT | float, value: bool = False) -> FloatArrayT | float:
        """get panel local y location at spanwise location or distance along panel"""
        y = self.get_y(y, value)
        return y * self.b * (0.5 if self.sym else 1.0)

    def dihedral_rotation(self) -> g.Quaternion:
        return g.Quaternion.from_euler(g.PX(self.dihedral))

    def Y(self, y: FloatArrayT | float, value: bool = False) -> FloatArrayT | float:
        """get local y location at spanwise location or distance along panel"""
        return self.y(y, value) * np.cos(self.dihedral)

    def Z(self, y: FloatArrayT | float, value: bool = False) -> FloatArrayT | float:
        """Get Z location at spanwise location or distance along panel"""
        return self.y(y, value) * np.sin(self.dihedral)

    @overload
    def C(self, y: float, value: bool = False) -> float: ...
    @overload
    def C(self, y: FloatArrayT, value: bool = False) -> FloatArrayT: ...
    def C(self, y: FloatArrayT | float, value: bool = False) -> FloatArrayT | float:
        """Get chord length at spanwise location or distance along panel (if value is True)"""
        return self._C(self.get_y(y, value))

    @overload
    def le(self, y: float, value: bool = False) -> float: ...
    @overload
    def le(self, y: FloatArrayT, value: bool = False) -> FloatArrayT: ...
    def le(self, y: FloatArrayT | float, value: bool = False) -> FloatArrayT | float:
        return self._le(self.get_y(y, value))

    def le_point(self, y: float | FloatArrayT) -> g.Point:
        return g.Point(self.le(y), self.Y(y), self.Z(y))

    def te_point(self, y: float | FloatArrayT) -> g.Point:
        return g.Point(self.le(y) + self.C(y), self.Y(y), self.Z(y))

    @staticmethod
    def trapezoidal(b: float, S: float, TR: float, zerosweep: float = 0.25, **kwargs):
        Cr = 2 * S / (b * (1 + TR))
        Ct = TR * Cr

        def C(y: npt.ArrayLike) -> npt.ArrayLike:
            return Cr - (Cr - Ct) * y

        def le(y: npt.ArrayLike) -> npt.ArrayLike:
            return y * (Cr - Ct) * zerosweep

        return WingPanel(b, S, C, le, **kwargs)

    @staticmethod
    def swept(b: float, Cr: float, Ct: float, le_sweep: float, **kwargs):
        """Straight taper defined by root chord, tip chord and the streamwise
        distance from the root leading edge to the tip leading edge (+ve aft)."""

        def C(y: npt.ArrayLike) -> npt.ArrayLike:
            return Cr + (Ct - Cr) * y

        def le(y: npt.ArrayLike) -> npt.ArrayLike:
            return le_sweep * y

        return WingPanel(b, b * (Cr + Ct) / 2, C, le, **kwargs)

    @staticmethod
    def trapz_crct(b: float, Cr: float, Ct: float, *args, **kwargs):
        S = b * (Cr + Ct) / 2
        return WingPanel.trapezoidal(b, S, Ct / Cr, *args, **kwargs)

    @staticmethod
    def elliptical(
        b: float,
        S: float,
        tiploc: float = 0.25,
        **kwargs,
    ):
        """Elliptical chord distribution with zero tip chord. tiploc is the
        chordwise position (fraction of root chord) that stays unswept."""
        Cr = 4 * S / (np.pi * b)

        def C(y: npt.ArrayLike) -> npt.ArrayLike:
            return Cr * np.sqrt(1 - y**2)

        def le(y: npt.ArrayLike) -> npt.ArrayLike:
            return Cr * tiploc * (1 - np.sqrt(1 - y**2))

        if "ribs" not in kwargs:
            kwargs["ribs"] = (1 - np.logspace(0, -1, 10)) * 1 / 0.9

        return WingPanel(b, S, C, le, **kwargs)

    @staticmethod
    def elliptical_cr(b: float, cr: float, tiploc: float = 0.25, **kwargs):
        S = np.pi * b * cr / 4
        return WingPanel.elliptical(b, S, tiploc, **kwargs)

    def airfoil_weights(self, y: npt.ArrayLike) -> tuple[list[Airfoil], npt.NDArray]:
        """The panel's airfoils from root to tip, and linear interpolation weights
        between them at each y, shape (len(y), number of airfoils).
        Outside the defined stations the nearest airfoil is used."""
        keys = np.array(sorted(self.airfoils))
        airfoils = [self.airfoils[k] for k in keys]
        y = np.clip(np.atleast_1d(y).astype(float), keys[0], keys[-1])
        weights = np.zeros((len(y), len(keys)))
        if len(keys) == 1:
            weights[:, 0] = 1.0
            return airfoils, weights
        i0 = np.clip(np.searchsorted(keys, y, side="right") - 1, 0, len(keys) - 2)
        t = (y - keys[i0]) / (keys[i0 + 1] - keys[i0])
        rows = np.arange(len(y))
        weights[rows, i0] = 1 - t
        weights[rows, i0 + 1] = t
        return airfoils, weights

    def get_airfoil(self, y: float) -> Airfoil | InterpolatedAirfoil:
        airfoils, weights = self.airfoil_weights(y)
        used = np.flatnonzero(weights[0] > 1e-12)
        if len(used) == 1:
            return airfoils[used[0]]
        af0, af1 = airfoils[used[0]], airfoils[used[1]]
        if af0.name == af1.name:
            return af0
        return InterpolatedAirfoil.build(af0, af1, weights[0, used[1]])

    def section_polar(self, airfoil: Airfoil) -> UIUCPolar | None:
        """The polar of one of this panel's airfoils for the panel's surface condition."""
        return airfoil.polar_for(self.surface.name)

    def get_xhinge(self, y: float) -> float:
        """get the x/c location of the hinge at spanwise location y"""
        # st stands for equivalent straight taper
        st_y_prop = self.control.root_prop * (1 - y) + self.control.tip_prop * y
        st_le = self.le(0) * (1 - y) + self.le(1) * y
        st_c_y = self.C(0) * (1 - y) + self.C(1) * y

        wx_hinge_y = st_le + (1 - st_y_prop) * st_c_y

        return (wx_hinge_y - self.le(y)) / self.C(y)

    def create_avl_surface(
        self,
        shift: g.Point | None = None,
        component_id: int = 1,
        name: str | None = None,
        atm: Atmosphere | None = None,
        u: float | None = None,
        workspace: Path | str | None = None,
        panelling: AVLPanelling = FINE,
    ):
        """AVL SURFACE lines for this panel, with the vortices panelling gives.
        Airfoil .dat files named by AFILE are written to workspace
        (AVL_WORKSPACE if None), which must be the directory AVL runs in."""
        shift = shift or g.P0()
        odata = []

        odata = [""]
        nspan = max(panelling.nspan, 2 * (len(self.all_ribs) - 1))
        odata += kwdict["SURFACE"](
            name, panelling.nchord, panelling.cspace, nspan, panelling.sspace
        )

        if component_id is not None:
            odata += kwdict["COMPONENT"](component_id)

        if self.sym:
            odata += kwdict["YDUPLICATE"](0.0)

        odata += kwdict["TRANSLATE"](shift.x[0], shift.y[0], shift.z[0])

        le_points = g.Point(
            self.le(self.all_ribs), self.Y(self.all_ribs), self.Z(self.all_ribs)
        )
        C = self.C(self.all_ribs)

        for i, y in enumerate(self.all_ribs):
            airfoil = self.get_airfoil(y)
            has_afile = airfoil.name != "flat"

            # between two airfoil stations, blend their polars as the drag does
            airfoils, weights = self.airfoil_weights(y)
            sections = [(w, self.section_polar(a)) for a, w in zip(airfoils, weights[0]) if w > 1e-12]
            if atm is not None and u is not None and all(p is not None for _, p in sections):
                reynolds = atm.rho * u * C[i] / atm.mu
                lines = [(w, p.linear_approximation(reynolds)) for w, p in sections]
                alpha0 = sum(w * a0[0] for w, (a0, _) in lines)
                dclda = np.degrees(sum(w * slope[0] for w, (_, slope) in lines))
            else:
                alpha0, dclda = 0.0, 2 * np.pi
            # The AFILE camber line already gives AVL the section's zero-lift
            # angle (and its Cm0), so setting the incidence to -alpha0 from the
            # polar as well would count camber twice. Keep the camber line, which
            # also carries the pitching moment the trim needs, and use the polar
            # only for the lift slope (CLAF). The small difference between AVL's
            # thin-airfoil alpha0 and the measured one is ignored.
            ainc = 0.0 if has_afile else -alpha0
            odata += kwdict["SECTION"](
                le_points.x[i], le_points.y[i], le_points.z[i], C[i], ainc
            )

            odata += kwdict["CLAF"](dclda / (2 * np.pi))

            if has_afile:
                # AVL reads the file name up to the first space
                dat_file = re.sub(r"[^\w.-]", "_", airfoil.name) + ".dat"
                airfoil.dump_selig(avl_workspace(workspace) / dat_file)
                odata += kwdict["AFILE"](None, None, dat_file)

            if self.control is not None:
                odata += kwdict["CONTROL"](
                    self.control.name,
                    1.0,
                    self.get_xhinge(y),
                    0.0,
                    0.0,
                    0.0,
                    self.control.sdup,
                )

        return odata

    def plot_planform(self, npoints: int = 100, fig=None):
        fig = go.Figure() if fig is None else fig
        y = np.linspace(0, 1, npoints)
        fig.add_trace(
            go.Scatter(
                x=self.y(y),
                y=self.le(y),
                mode="lines",
                name="Leading Edge",
                showlegend=False,
            )
        )
        fig.add_trace(
            go.Scatter(
                x=self.y(y),
                y=self.le(y) + self.C(y),
                mode="lines",
                name="Trailing Edge",
                showlegend=False,
            )
        )
        for i, _y in enumerate(self.ribs):
            fig.add_trace(
                go.Scatter(
                    x=[self.y(_y), self.y(_y)],
                    y=[self.le(_y), self.le(_y) + self.C(_y)],
                    mode="lines",
                    name=f"Rib{i}",
                    showlegend=False,
                    line=dict(color="black", dash="dash"),
                )
            )

        for _y, af in self.airfoils.items():
            if af.name == "flat":
                continue
            fig.add_trace(
                go.Scatter(
                    x=[self.y(_y), self.y(_y)],
                    y=[self.le(_y), self.le(_y) + self.C(_y)],
                    mode="lines",
                    name=str(af),
                    showlegend=False,
                    line=dict(color="green", dash="solid"),
                )
            )

        if self.control is not None:
            fig.add_trace(
                go.Scatter(
                    x=[self.y(0), self.y(1)],
                    y=[
                        self.le(0) + self.get_xhinge(0) * self.C(0),
                        self.le(1) + self.get_xhinge(1) * self.C(1),
                    ],
                    mode="lines",
                    name=f"{self.control.name} hinge",
                    showlegend=False,
                    line=dict(color="red", dash="dot"),
                )
            )
        return fig.update_layout(yaxis=dict(scaleanchor="x"))

    def plot_3d(self, npoints: int = 100, shift: g.Point | None = None, fig=None, sym=False):

        fig = go.Figure() if fig is None else fig
        y = np.linspace(0, 1, npoints)
        shift = shift or g.P0()
        fig.add_trace(
            go.Scatter3d(
                x=self.le(y) + shift.x,
                y=(self.Y(y) + shift.y) * (-1 if sym else 1),
                z=self.Z(y) + shift.z,
                mode="lines",
                name="Leading Edge",
                showlegend=False,
            )
        )
        fig.add_trace(
            go.Scatter3d(
                x=self.le(y) + self.C(y) + shift.x,
                y=(self.Y(y) + shift.y) * (-1 if sym else 1),
                z=self.Z(y) + shift.z,
                mode="lines",
                name="Trailing Edge",
                showlegend=False,
            )
        )

        if self.control is not None:
            fig.add_trace(
                go.Scatter3d(
                    x=self.le(y) + self.get_xhinge(y) * self.C(y) + shift.x,
                    y=(self.Y(y) + shift.y) * (-1 if sym else 1),
                    z=self.Z(y) + shift.z,
                    mode="lines",
                    name=f"{self.control.name} hinge",
                    showlegend=False,
                    line=dict(color="red", dash="dot"),
                )
            )

        drot = self.dihedral_rotation()

        for _y in self.ribs:
            _le = self.le_point(_y) + shift
            afoil = self.get_airfoil(_y)
            afpoints = drot.transform_point(afoil.body_points() * self.C(_y)) + _le

            fig.add_trace(
                go.Scatter3d(
                    x=afpoints.x,
                    y=afpoints.y * (-1 if sym else 1),
                    z=afpoints.z,
                    mode="lines",
                    name=f"Airfoil{_y}",
                    showlegend=False,
                    line=dict(color="green", dash="solid"),
                )
            )
            afmcpoints = (
                drot.transform_point(afoil.body_points("mean_camber") * self.C(_y))
                + _le
            )
            fig.add_trace(
                go.Scatter3d(
                    x=afmcpoints.x,
                    y=afmcpoints.y * (-1 if sym else 1),
                    z=afmcpoints.z,
                    mode="lines",
                    name=f"Mean Camber{_y}",
                    showlegend=False,
                    line=dict(color="blue", dash="dash"),
                )
            )

        for _y, af in self.airfoils.items():
            _le = self.le_point(_y) + shift
            afoil = drot.transform_point(af.body_points() * self.C(_y)) + _le

            fig.add_trace(
                go.Scatter3d(
                    x=afoil.x,
                    y=afoil.y * (-1 if sym else 1),
                    z=afoil.z,
                    mode="lines",
                    name=f"Airfoil{_y}",
                    showlegend=False,
                    line=dict(color="blue", dash="solid", width=4),
                )
            )

            af_mc = (
                drot.transform_point(af.body_points("mean_camber") * self.C(_y)) + _le
            )
            fig.add_trace(
                go.Scatter3d(
                    x=af_mc.x,
                    y=af_mc.y * (-1 if sym else 1),
                    z=af_mc.z,
                    mode="lines",
                    name=f"Mean Camber{_y}",
                    showlegend=False,
                    line=dict(color="blue", dash="dash"),
                )
            )
        return fig.update_layout(scene=dict(aspectmode="data"))
