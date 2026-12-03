from dataclasses import dataclass
from itertools import chain
from pathlib import Path

import geometry as g
import numpy as np
import pandas as pd
from loguru import logger

from acdesign.aircraft.wing import Wing
from acdesign.aircraft.wing_panel import WingPanel
from acdesign.aircraft.wings import Wings
from acdesign.atmosphere import Atmosphere
from acdesign.avl.avl_runner import AVLError, run_avl
from acdesign.avl.keywords import kwdict
from acdesign.avl.parse_avl_output import parse_strip_force_df, parse_total_forces
from acdesign.environment import avl_workspace as get_avl_workspace
from acdesign.performance.aero import FuseAero
from acdesign.performance.propulsion import PropulsionSystem

G = 9.81


@dataclass
class Aircraft:
    """An aircraft in AVL sign convention x aft, y right, z up."""

    name: str
    components: list[Wings]
    bodies: list[FuseAero]
    ref_wing: int  # index of component to use for reference area, span, and chord
    reference_point: g.Point
    mass: g.Mass
    propulsion: PropulsionSystem | None = None
    cd0_offset: float = 0.0
    pitch_control: str | None = "elevator"  # control AVL uses to trim Cm to zero
    yaw_control: str | None = "rudder"  # control AVL uses to trim Cn to zero

    @property
    def wing(self):
        return self.components[self.ref_wing]

    def __post_init__(self):
        self.S = self.components[self.ref_wing].S
        self.b = self.components[self.ref_wing].b
        self.C = self.components[self.ref_wing].C
        _controls = {
            p.control.name: "D"
            for c in self.components
            for w in c.wings
            for p in w.panels
            if p.control is not None
        }
        self.controls = {k: f"D{i + 1}" for i, k in enumerate(_controls.keys())}

    def plot(self, npoints: int = 100, shift: g.Point = None, fig=None, mode="lines"):
        import plotly.graph_objects as go

        fig = fig or go.Figure()
        fig = g.Coord.zero().plot(fig=fig, scale=0.2)

        shift = shift or g.P0()
        for component in self.components:
            fig = component.plot(npoints, shift, fig, mode)
        return fig

    def dump_avl(
        self,
        atm: Atmosphere | None = None,
        u: float | None = None,
        workspace: Path | str | None = None,
    ):
        """Dump the AVL geometry file lines.

        Airfoil .dat files are written to workspace (AVL_WORKSPACE if None): it
        must be the directory AVL is run from, as the file names are relative.

        Sections get their camber from the airfoil file (AFILE). With atm and u,
        each section's lift slope (CLAF) is also set from its polar at the local
        Re, so the file is only valid for that operating point.
        """
        avl_header = kwdict["HEADER"](
            self.name,
            0,
            0,
            0,
            0,
            self.S,
            self.C,
            self.b,
            self.reference_point.x[0],
            self.reference_point.y[0],
            self.reference_point.z[0],
        )[1:]
        avl_components = list(
            chain(
                *[
                    c.avl_component(i + 1, atm, u, workspace)
                    for i, c in enumerate(self.components)
                ]
            )
        )
        return avl_header + avl_components

    def avl_surfaces(self) -> list[tuple[Wing, int, WingPanel]]:
        """(wing, panel index, panel) for each AVL surface, in the order they are
        written to the AVL file, YDUPLICATE images included."""
        return [
            (w, i, p)
            for c in self.components
            for w in c.wings
            for i, p in enumerate(w.panels)
            for _ in range(2 if p.sym else 1)
        ]

    def trim_commands(self) -> list[str]:
        """AVL OPER commands that trim pitch and yaw moments with the named controls."""
        commands = []
        for control, moment in ((self.pitch_control, "pm"), (self.yaw_control, "ym")):
            if control is None:
                continue
            if control not in self.controls:
                raise ValueError(
                    f"{self.name} has no control named {control!r} to trim {moment}; "
                    f"controls are {list(self.controls)}"
                )
            commands.append(f"{self.controls[control].lower()} {moment} 0")
        return commands

    def section_coefficients(self, strips: pd.DataFrame) -> pd.DataFrame:
        """2D airfoil alpha, Cm and Cd for each AVL strip, from its cl and re.

        strips needs the surface_id, Chord, Area, cl and re columns from the strip
        forces file. Where a panel has more than one airfoil, results from their
        polars are blended linearly along the span.

        Also adds re_in_range, cl_in_range and valid (False where any polar used
        for the strip had its Re clipped, or its Cl outside the measured data),
        re_below_range (Re clipped up to the lowest table of any polar used), and
        clmax, the blended maximum measured Cl at the strip's Re.
        """
        surfaces = self.avl_surfaces()
        n_surfaces = strips.surface_id.max() + 1
        if n_surfaces != len(surfaces):
            raise ValueError(
                f"AVL output has {n_surfaces} surfaces, {self.name} defines {len(surfaces)}"
            )
        results = []
        for surface_id, sdf in strips.groupby("surface_id", sort=True):
            wing, i, panel = surfaces[surface_id]
            name = f"{wing.name}_panel_{i}"
            if sdf.surface.iloc[0].split(" ")[0] != name:
                raise ValueError(f"AVL surface {sdf.surface.iloc[0]} is not {name}")
            # spanwise position of each strip centre on the panel, 0 root to 1 tip
            width = (sdf.Area / sdf.Chord).to_numpy()
            y = (np.cumsum(width) - width / 2) / width.sum()
            airfoils, weights = panel.airfoil_weights(y)
            coeffs = np.zeros((len(sdf), 3))
            re_in_range = np.ones(len(sdf), dtype=bool)
            re_below_range = np.zeros(len(sdf), dtype=bool)
            cl_in_range = np.ones(len(sdf), dtype=bool)
            clmax = np.zeros(len(sdf))
            for j, airfoil in enumerate(airfoils):
                if not weights[:, j].any():
                    continue
                if airfoil.polar is None:
                    raise ValueError(
                        f"Airfoil {airfoil.name} on {name} has no polar, cannot calculate profile drag"
                    )
                polar = airfoil.polar.apply(sdf.re.to_numpy(), sdf.cl.to_numpy(), "cl", "oto")
                coeffs += weights[:, [j]] * polar.loc[:, ["alpha", "Cm", "Cd"]].to_numpy()
                used = weights[:, j] > 0
                re_in_range &= ~used | polar.re_in_range.to_numpy()
                re_below_range |= used & polar.re_below_range.to_numpy()
                cl_in_range &= ~used | polar.in_data_range.to_numpy()
                clmax += weights[:, j] * airfoil.polar.clmax(sdf.re.to_numpy())
            results.append(
                pd.DataFrame(coeffs, columns=["alpha_2d", "Cm", "Cd"], index=sdf.index).assign(
                    re_in_range=re_in_range,
                    re_below_range=re_below_range,
                    cl_in_range=cl_in_range,
                    valid=re_in_range & cl_in_range,
                    clmax=clmax,
                )
            )
        return strips.join(pd.concat(results))

    def calculate_drag(
        self,
        atm: Atmosphere,
        u: float,
        load_factor: float = 1.0,
        case_name: str | None = None,
        avl_workspace: Path | str | None = None,
    ):
        """
        Calculate the drag of the aircraft at a given airspeed and load factor.

        valid is False if any strip's profile drag came from outside the polar
        data (re_in_range and cl_in_range say which; re_below_range is True if
        any strip's Re is below its polars' tables, rather than above). max_cl_clmax
        is the largest strip cl / clmax(Re), the stall margin.
        """
        case_name = case_name or f"u_{u:05.2f}".replace(".", "p")
        avl_workspace = get_avl_workspace(avl_workspace)

        cl = self.mass.m[0] * G * load_factor / (0.5 * atm.rho * u**2 * self.S)
        logger.info(f"Creating case u={u:.2f} m/s, cl={cl:.2f}")

        Path(avl_workspace, "geom.avl").write_text(
            "\n".join(self.dump_avl(atm, u, avl_workspace))
        )

        logger.info("Running AVL")

        total_file = Path(avl_workspace, f"total_forces_{case_name}.out")
        strip_file = Path(avl_workspace, f"strip_forces_{case_name}.out")
        total_file.unlink(missing_ok=True)
        strip_file.unlink(missing_ok=True)
        run_avl(
            [
                "load geom.avl",
                "oper",
                f"a c {cl}",
                *self.trim_commands(),
                f"N {case_name}",
                "x",
                f"ft {total_file.name}",
                f"fs {strip_file.name}",
                " ",
                "QUIT",
            ],
            avl_workspace,
        )
        if not total_file.exists() or not strip_file.exists():
            raise AVLError(f"AVL did not write the output files for case {case_name}")

        logger.info("Parsing AVL output")

        tfdf = parse_total_forces(total_file)
        converged = abs(tfdf["CLtot"] - cl) <= 1e-3 * max(abs(cl), 1e-3)
        if self.pitch_control is not None:
            converged = converged and abs(tfdf["Cmtot"]) <= 1e-4
        if not converged:
            logger.warning(
                f"AVL trim did not converge for {case_name}: CLtot={tfdf['CLtot']:.4f} "
                f"(asked {cl:.4f}), Cmtot={tfdf['Cmtot']:.2e}"
            )

        sfdf = parse_strip_force_df(strip_file).loc[
            :, ["surface_id", "surface", "Xle", "Yle", "Zle", "Chord", "Area", "cl", "cd"]
        ]
        sfdf = sfdf.assign(re=atm.rho * u * sfdf.Chord / atm.mu)

        logger.info("Calculating 2D airfoil drag")

        df = self.section_coefficients(sfdf)
        df = df.assign(Cdtot=df.cd + df.Cd)
        valid = bool(df.valid.all())
        max_cl_clmax = float((df.cl / df.clmax).max())
        if not valid:
            outside = df.loc[~df.valid]
            logger.warning(
                f"{case_name}: {len(outside)} of {len(df)} strips are outside the polar data "
                f"(Re {outside.re.min():.3g}-{outside.re.max():.3g}, "
                f"cl {outside.cl.min():.2f}-{outside.cl.max():.2f}); max cl/clmax {max_cl_clmax:.2f}"
            )

        logger.info("Calculating fuselage drag")

        alpha = np.radians(tfdf["Alpha"])
        body_cd = 0.0
        for body in self.bodies:
            body_result = body(atm, u, alpha).iloc[0]
            body_cd += body_result.S * body_result.Cd / self.S

        wing_cd = (df.Cdtot * df.Area).sum() / self.S

        cd = wing_cd + body_cd + self.cd0_offset

        return dict(
            case=case_name,
            u=u,
            cl_req=cl,
            cl=(df.cl * df.Area).sum() / self.S,
            cd=cd,
            alpha=np.degrees(alpha),
            wing_cd=wing_cd,
            body_cd=body_cd,
            misc_cd=self.cd0_offset,
            converged=converged,
            valid=valid,
            re_in_range=bool(df.re_in_range.all()),
            re_below_range=bool(df.re_below_range.any()),
            cl_in_range=bool(df.cl_in_range.all()),
            max_cl_clmax=max_cl_clmax,
        )

    def calculate_design_point(
        self,
        atm: Atmosphere,
        u: float,
        load_factor: float = 1.0,
        case_name: str | None = None,
        avl_workspace: Path | str | None = None,
    ):
        if self.propulsion is None:
            raise ValueError(f"{self.name} has no propulsion system, cannot calculate power")
        drag_df = self.calculate_drag(atm, u, load_factor, case_name, avl_workspace)
        power = self.propulsion(atm, u, 0.5 * atm.rho * u**2 * self.S * drag_df["cd"])
        return dict(**drag_df, power=power)

    def airspeed_sweep(
        self,
        atm: Atmosphere,
        u_min: float,
        u_max: float,
        u_step: float = 1,
        load_factor: float = 1.0,
        avl_workspace: Path | str | None = None,
        case_name_suffix: str = "",
    ):
        """Design points from u_min to u_max inclusive, every u_step."""
        u_range = np.arange(u_min, u_max + u_step / 2, u_step)
        results = []
        for u in u_range:
            name = f"u_{u:02.0f}" if float(u).is_integer() else f"u_{u:05.2f}".replace(".", "p")
            results.append(
                self.calculate_design_point(
                    atm, u, load_factor, f"{name}{case_name_suffix}", avl_workspace
                )
            )
        return pd.DataFrame(results)

    def all_airfoils(self):
        return {
            a.name
            for c in self.components
            for w in c.wings
            for p in w.panels
            for k, a in p.airfoils.items()
            if a is not None
        }

    def get_wing_by_name(self, name: str):
        for c in self.components:
            for w in c.wings:
                if w.name == name:
                    return w
        raise ValueError(f"Wing {name} not found")
