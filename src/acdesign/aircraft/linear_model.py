"""A fast drag and power model for preliminary design optimisation.

AVL is a linear model: with the controls trimming Cm and Cn to zero, each
strip's cl, and the aircraft's alpha, are affine in the aircraft CL, and the
strip induced drag is quadratic in it. So one AVL run at a few CLs gives the
strip loads at any CL by interpolating between them, and from those the drag
build-up and power follow at any speed, altitude and load factor, in
milliseconds and without running AVL again.

The approximations, against Aircraft.calculate_drag:

- the lift slopes (CLAF) come from the polars at one reference speed and
  altitude, instead of each operating point's Re: the main error, largest at
  low speed (low Re), and alpha is off most;
- the strip loads are interpolated with a polynomial through the CL nodes,
  which takes up the small nonlinearity AVL has in CL;
- the panelling is coarser (COARSE, 6x8 vortices per surface) by default.

For MACE2 option 1 at 6000 m, 12-30 m/s, power is within 0.4% of the full
calculation, and a sweep takes under a second instead of minutes
(docs/plans/fast-performance.md). Profile drag, the drag items, the polar range
and stall checks and the propulsion are the same code as the full calculation.
"""

from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING

import numpy as np
import numpy.typing as npt
import pandas as pd
from loguru import logger

from acdesign.aircraft.wing_panel import COARSE, AVLPanelling
from acdesign.atmosphere import Atmosphere
from acdesign.avl.avl_runner import AVLError, run_avl
from acdesign.avl.parse_avl_output import parse_strip_force_df, parse_total_forces, with_strip_positions
from acdesign.environment import avl_workspace as get_avl_workspace

if TYPE_CHECKING:
    from acdesign.aircraft.aircraft import Aircraft

G = 9.81
# trimmed CLs AVL is run at; drag outside them is extrapolated and flagged
DEFAULT_CL_NODES = (0.0, 0.4, 0.8, 1.2, 1.6)
_STRIP_COLUMNS = ["surface_id", "surface", "Xle", "Yle", "Zle", "Chord", "Area"]


def lagrange_weights(x: npt.ArrayLike, nodes: npt.ArrayLike) -> npt.NDArray:
    """Weights w (len(x), len(nodes)) such that w @ f(nodes) is the polynomial
    through the nodes evaluated at x."""
    x = np.atleast_1d(np.asarray(x, dtype=float))
    nodes = np.asarray(nodes, dtype=float)
    w = np.ones((len(x), len(nodes)))
    for i, xi in enumerate(nodes):
        for j, xj in enumerate(nodes):
            if j != i:
                w[:, i] *= (x - xj) / (xi - xj)
    return w


@dataclass
class LinearAVLModel:
    """AVL strip loads at a few trimmed CLs, for one aircraft geometry and
    mass distribution. Build with Aircraft.linear_model or LinearAVLModel.build.

    strips has one row per AVL strip (geometry only); cl and cd are the strip
    lift and induced drag coefficients, shape (len(cl_nodes), len(strips)), and
    alpha the aircraft alpha in degrees at each node. converged says whether
    AVL trimmed at each node.
    """

    aircraft: "Aircraft"
    cl_nodes: npt.NDArray
    strips: pd.DataFrame
    cl: npt.NDArray
    cd: npt.NDArray
    alpha: npt.NDArray
    converged: npt.NDArray
    reference: tuple[float, float]  # air density and speed the lift slopes (CLAF) are set at
    panelling: AVLPanelling

    @staticmethod
    def build(
        aircraft: "Aircraft",
        atm: Atmosphere,
        u_ref: float,
        cl_nodes: npt.ArrayLike | None = None,
        panelling: AVLPanelling = COARSE,
        avl_workspace: Path | str | None = None,
    ) -> "LinearAVLModel":
        """Run AVL once, trimmed at each of cl_nodes, with lift slopes from the
        polars at atm and u_ref.

        Raises AVLError if AVL writes no output; a node that does not trim is
        logged and makes every point from the model converged=False.
        """
        nodes = np.sort(np.asarray(DEFAULT_CL_NODES if cl_nodes is None else cl_nodes, float))
        if len(nodes) < 2:
            raise ValueError("A linear model needs at least two CL nodes")
        ws = get_avl_workspace(avl_workspace)
        Path(ws, "geom.avl").write_text(
            "\n".join(aircraft.dump_avl(atm, u_ref, ws, panelling))
        )
        commands = ["load geom.avl", "oper"]
        for i, cl in enumerate(nodes):
            for f in (f"lin_total_{i}.out", f"lin_strip_{i}.out"):
                Path(ws, f).unlink(missing_ok=True)
            commands += [
                f"a c {cl}",
                *aircraft.trim_commands(),
                "x",
                f"ft lin_total_{i}.out",
                f"fs lin_strip_{i}.out",
            ]
        elements = Path(ws, "lin_elements.out")
        elements.unlink(missing_ok=True)
        run_avl([*commands, f"fe {elements.name}", " ", "QUIT"], ws)

        totals, strips = [], []
        for i in range(len(nodes)):
            total_file, strip_file = Path(ws, f"lin_total_{i}.out"), Path(ws, f"lin_strip_{i}.out")
            if not total_file.exists() or not strip_file.exists():
                raise AVLError(f"AVL did not write the output for CL node {nodes[i]}")
            totals.append(parse_total_forces(total_file))
            strips.append(parse_strip_force_df(strip_file))
        if len({len(s) for s in strips}) != 1:
            raise AVLError("AVL gave a different number of strips at different CLs")
        strips[0] = with_strip_positions(strips[0], elements)

        converged = np.array(
            [
                abs(t["CLtot"] - cl) <= 1e-3 * max(abs(cl), 1e-1)
                and (aircraft.pitch_control is None or abs(t["Cmtot"]) <= 1e-4)
                for t, cl in zip(totals, nodes)
            ]
        )
        for t, cl, ok in zip(totals, nodes, converged):
            if not ok:
                logger.warning(
                    f"{aircraft.name}: AVL trim did not converge at CL node {cl}: "
                    f"CLtot={t['CLtot']:.4f}, Cmtot={t['Cmtot']:.2e}"
                )
        return LinearAVLModel(
            aircraft=aircraft,
            cl_nodes=nodes,
            strips=strips[0].loc[:, _STRIP_COLUMNS].reset_index(drop=True),
            cl=np.stack([s.cl.to_numpy() for s in strips]),
            cd=np.stack([s.cd.to_numpy() for s in strips]),
            alpha=np.array([t["Alpha"] for t in totals]),
            converged=converged,
            reference=(atm.rho, u_ref),
            panelling=panelling,
        )

    def drag(
        self,
        atm: Atmosphere,
        u: npt.ArrayLike,
        load_factor: float = 1.0,
        case_names: list[str] | None = None,
    ) -> pd.DataFrame:
        """Aircraft.calculate_drag's columns at each speed in u, one row each,
        plus in_model_range: False where the CL needed is outside cl_nodes, so
        the strip loads are extrapolated (valid is then False too)."""
        ac = self.aircraft
        u = np.atleast_1d(np.asarray(u, dtype=float))
        case_names = case_names or [f"u_{v:05.2f}".replace(".", "p") for v in u]
        cl_req = ac.mass.m[0] * G * load_factor / (0.5 * atm.rho * u**2 * ac.S)
        in_range = (cl_req >= self.cl_nodes[0]) & (cl_req <= self.cl_nodes[-1])
        if not in_range.all():
            logger.warning(
                f"{ac.name}: CL {', '.join(f'{c:.2f}' for c in cl_req[~in_range])} outside the "
                f"model's CL nodes {self.cl_nodes[0]:.2f}-{self.cl_nodes[-1]:.2f}: extrapolated, "
                "flagged invalid"
            )
        w = lagrange_weights(cl_req, self.cl_nodes)
        n = len(self.strips)
        strips = pd.concat([self.strips] * len(u), ignore_index=True).assign(
            case=np.repeat(np.arange(len(u)), n),
            cl=(w @ self.cl).ravel(),
            cd=(w @ self.cd).ravel(),
            re=np.repeat(atm.rho * u / atm.mu, n) * np.tile(self.strips.Chord.to_numpy(), len(u)),
        )
        alpha = w @ self.alpha
        converged = bool(self.converged.all())
        df = ac.section_coefficients(strips)
        rows = []
        for i, sdf in df.groupby("case", sort=True):
            r = ac.drag_result(atm, u[i], cl_req[i], float(alpha[i]), sdf, case_names[i], converged)
            r["valid"] = r["valid"] and bool(in_range[i])
            rows.append(dict(**r, in_model_range=bool(in_range[i])))
        return pd.DataFrame(rows)

    def design_points(
        self,
        atm: Atmosphere,
        u: npt.ArrayLike,
        load_factor: float = 1.0,
        case_names: list[str] | None = None,
    ) -> pd.DataFrame:
        """drag with the power for level flight (Aircraft.calculate_design_point's
        columns), one row per speed."""
        drag = self.drag(atm, u, load_factor, case_names)
        return pd.DataFrame(
            [self.aircraft.with_power(atm, r) for r in drag.to_dict("records")]
        )
