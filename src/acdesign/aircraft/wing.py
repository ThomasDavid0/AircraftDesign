from dataclasses import dataclass, replace
from itertools import chain
from pathlib import Path
from typing import overload

import geometry as g
import numpy as np
import numpy.typing as npt
import pandas as pd
import plotly.graph_objects as go

from acdesign.airfoils.polar import UIUCPolar
from acdesign.atmosphere import Atmosphere
from acdesign.avl.avl_runner import run_avl
from acdesign.avl.keywords import kwdict
from acdesign.avl.parse_avl_output import parse_strip_forces, parse_total_forces
from acdesign.environment import avl_workspace
from acdesign.performance.aero import WingAero
from acdesign.types import FloatArrayT

from .wing_panel import FINE, AVLPanelling, ControlSurface, WingPanel


@dataclass
class Wing:
    """
    Comprises a list of panels connected sequentially from root to tip.
    """

    name: str
    offset: g.Point
    panels: list[WingPanel]

    def __post_init__(self):
        self.bs = np.array([p.b for p in self.panels])
        self.b = sum(self.bs)
        self.ys = self.bs.cumsum() / self.b
        self.ybs = self.bs / self.b

        self.Xs = np.array([p.le(1) for p in self.panels]).cumsum()
        self.Ys = np.array([p.Y(1) for p in self.panels]).cumsum()
        self.Zs = np.array([p.Z(1) for p in self.panels]).cumsum()

        self.ss = np.array([p.s for p in self.panels])
        self.s = sum(self.ss)
        self.Ss = np.array([p.S for p in self.panels])
        self.S = sum(self.Ss)
        self.AR = self.b**2 / self.s
        self.smc = self.s / self.b

        if any(p.sym != self.panels[0].sym for p in self.panels):
            raise ValueError("Inconsistent panel symmetry definitions")
        self.sym = self.panels[0].sym

    def __repr__(self):
        return f"Wing(name={self.name}, b={self.b:.2f}, S={self.S:.2f}, AR={self.AR:.2f}, smc={self.smc:.2f})"

    @overload
    def get_y(self, y: float, from_distance: bool = False) -> float: ...
    @overload
    def get_y(self, y: FloatArrayT, from_distance: bool = False) -> FloatArrayT: ...
    def get_y(self, y: FloatArrayT | float, from_distance: bool = False) -> FloatArrayT | float:
        """Convert spanwise location or distance along wing to normalized spanwise location (0 to 1).
        
        Args:
            y: Spanwise location (0-1) or distance (meters) along wing
            from_distance: If True, y is interpreted as distance in meters; if False, as normalized location
            
        Returns:
            Normalized spanwise location (0 to 1)
        """
        _y = np.atleast_1d(y)
        _y = _y * 2 / self.b if from_distance else _y
        if np.any(_y > 1) or np.any(_y < 0):
            raise ValueError(
                "Attempt to get chord at spanwise location outside of panel"
            )
        return _y if np.ndim(y) > 0 else _y[0]

    def __len__(self):
        return len(self.panels)

    def set_control(self, control: ControlSurface):
        """Adds a control to each panel, corrects the C for each panel.
        Panels with zero tip chord (e.g. elliptical tips) are kept without a control,
        and tip_prop then applies at the end of the last panel that has one."""
        with_control = [p for p in self.panels if p.C(1) > 0]
        if not with_control:
            raise ValueError(f"{self.name} has no panel that can carry {control.name}")
        tip_chord = with_control[-1].C(1)
        return replace(
            self,
            panels=[
                replace(
                    p,
                    control=ControlSurface(
                        control.name,
                        control.root_prop * p.C(0) / self.C(0),
                        control.tip_prop * p.C(1) / tip_chord,
                        control.sdup,
                    ),
                )
                if p.C(1) > 0
                else p
                for p in self.panels
            ],
        )

    def _apply_to_panels(
        self,
        y: FloatArrayT | float,
        func: callable,
        otbd: bool = False,
        from_distance: bool = False,
    ) -> FloatArrayT | float:
        """Helper method to apply a function across panels, handling scalar/array conversion.
        
        Args:
            y: Spanwise location(s)
            func: Function that takes (panel_id, panel_y) and returns a value
            otbd: Whether to prefer outboard panel at boundaries
            from_distance: Whether y is in distance units
            
        Returns:
            Result(s) from applying func, maintaining input shape
        """
        is_scalar = np.ndim(y) == 0
        y_array = np.atleast_1d(y)
        
        panel_data = self._get_panel(y_array, otbd, from_distance)
        result = np.array([func(panel_id, panel_y) for panel_id, panel_y in panel_data])
        
        return result[0] if is_scalar else result

    def _get_panel(
        self, y: npt.NDArray, otbd: bool = False, from_distance: bool = False
    ) -> list[tuple[int, float]]:
        """Get panel id and spanwise location within panel for given spanwise location on wing
        if the spanwise location is at a panel intersection the panel closer to the root is returned
            unless otbd is True.

        """
        _y = self.get_y(y, from_distance)

        panel_id = np.zeros_like(_y, dtype=int)

        for y in self.ys:
            if otbd:
                panel_id[_y >= y] = panel_id[_y >= y] + 1
            else:
                panel_id[_y > y] = panel_id[_y > y] + 1
        # the tip (and rounding just past it) belongs to the last panel
        panel_id = np.minimum(panel_id, len(self.panels) - 1)

        panel_y = np.zeros_like(_y, dtype=float)
        for i in range(len(self.panels)):
            mask = panel_id == i
            # Convert wing-level y to panel-level y
            y_start = self.ys[i - 1] if i > 0 else 0.0
            y_end = self.ys[i]
            panel_y[mask] = (_y[mask] - y_start) / (y_end - y_start)

        return list(zip(panel_id, panel_y))

    
    @overload
    def get_panel(
        self, y: float, otbd: bool = False, from_distance: bool = False
    ) -> tuple[int, float]: ...
    @overload
    def get_panel(
        self, y: FloatArrayT, otbd: bool = False, from_distance: bool = False
    ) -> list[tuple[int, float]]: ...

    def get_panel(
        self, y: FloatArrayT | float, otbd: bool = False, from_distance: bool = False
    ) -> list[tuple[int, float]] | tuple[int, float]:
        is_scalar = np.ndim(y) == 0
        y_array = np.atleast_1d(y)
        res = self._get_panel(y_array, otbd, from_distance)
        return res[0] if is_scalar else res

    @overload
    def C(self, y: float, otbd: bool = False, from_distance: bool = False) -> float: ...
    @overload
    def C(self, y: FloatArrayT, otbd: bool = False, from_distance: bool = False) -> FloatArrayT: ...
    def C(
        self, y: FloatArrayT | float, otbd: bool = False, from_distance: bool = False
    ) -> FloatArrayT | float:
        return self._apply_to_panels(
            y, lambda pid, py: self.panels[pid].C(py), otbd, from_distance
        )

    @overload
    def le(self, y: float, otbd: bool = False, from_distance: bool = False) -> float: ...
    @overload
    def le(self, y: FloatArrayT, otbd: bool = False, from_distance: bool = False) -> FloatArrayT: ...
    def le(
        self, y: FloatArrayT | float, otbd: bool = False, from_distance: bool = False
    ) -> FloatArrayT | float:
        return self._apply_to_panels(
            y,
            lambda pid, py: self.panels[pid].le(py) + (self.Xs[pid - 1] if pid > 0 else 0),
            otbd,
            from_distance,
        )

    @overload
    def y(self, y: float, otbd: bool = False, from_distance: bool = False) -> float: ...
    @overload
    def y(self, y: FloatArrayT, otbd: bool = False, from_distance: bool = False) -> FloatArrayT: ...
    def y(
        self, y: FloatArrayT | float, otbd: bool = False, from_distance: bool = False
    ) -> FloatArrayT | float:
        return self._apply_to_panels(
            y,
            lambda pid, py: self.panels[pid].y(py) + (self.Ys[pid - 1] if pid > 0 else 0),
            otbd,
            from_distance,
        )

    def plot(
        self,
        npoints: int = 100,
        shift: g.Point | None = None,
        fig: go.Figure = None,
        mode="lines",
    ) -> go.Figure:
        fig = fig or go.Figure()

        origin = self.offset + (shift or g.P0())
        for panel in self.panels:
            panel.plot_3d(npoints, origin, fig)
            if panel.sym:
                panel.plot_3d(npoints, origin, fig, sym=True)
            origin += panel.le_point(1.0)
        return fig

    def dump_avl(
        self,
        component: int | None = None,
        translate: g.Point | None = None,
        atm: Atmosphere | None = None,
        u: float | None = None,
        workspace: Path | str | None = None,
        panelling: AVLPanelling = FINE,
    ):
        """AVL surface lines; airfoil files go to workspace (AVL_WORKSPACE if None)."""
        odata = [""]

        for i, p in enumerate(self.panels):
            pstart = (
                g.Point(self.Xs[i - 1], self.Ys[i - 1], self.Zs[i - 1])
                if i > 0
                else g.P0()
            )
            pstart = pstart + (translate or g.P0()) + self.offset
            odata += p.create_avl_surface(
                pstart,
                component,
                name=f"{self.name}_panel_{i}",
                atm=atm,
                u=u,
                workspace=workspace,
                panelling=panelling,
            )

        return odata

    def avl_file(self, file: Path):
        avl_header = kwdict["HEADER"](
            # iYsym 0: symmetric panels are mirrored with YDUPLICATE instead
            "ACDesWing", 0, 0, 0, 0, self.S, self.smc, self.b, self.smc / 4, 0, 0
        )[1:]
        # airfoil files go next to the geometry file, where AVL looks for them
        Path(file).write_text(
            "\n".join(avl_header + self.dump_avl(workspace=Path(file).parent))
        )

    def run_avl(self, cls: npt.ArrayLike, workspace: Path | str | None = None):
        """Run AVL on this wing alone at each CL.

        Returns a dataframe of total forces (one row per CL) and a list of
        spanwise c*cl splines, one per CL.
        """
        workspace = avl_workspace(workspace)
        cls = np.atleast_1d(cls)
        assert cls.ndim == 1
        self.avl_file(workspace / "geom.avl")
        for i in range(len(cls)):
            (workspace / f"strip_forces_{i}.out").unlink(missing_ok=True)
            (workspace / f"total_forces_{i}.out").unlink(missing_ok=True)

        run_avl(
            [
                "load geom.avl",
                "OPER",
                *chain.from_iterable(
                    [
                        f"a c {cl}",
                        "x",
                        f"ft total_forces_{i}.out",
                        f"fs strip_forces_{i}.out",
                    ]
                    for i, cl in enumerate(cls)
                ),
                "",
                "QUIT",
            ],
            workspace,
        )

        sloads = [
            parse_strip_forces(workspace / f"strip_forces_{i}.out", self.b)
            for i in range(len(cls))
        ]
        loads = pd.DataFrame(
            [parse_total_forces(workspace / f"total_forces_{i}.out") for i in range(len(cls))]
        ).assign(Cl=cls)
        return loads, sloads

    def performance_wing(self, ylocs: list[float], polars: list[UIUCPolar]):
        return WingAero(self.b, self.S, polars, ylocs, self.C)
