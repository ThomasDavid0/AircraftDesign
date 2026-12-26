from dataclasses import dataclass
from itertools import chain
from pathlib import Path

import geometry as g
import numpy as np
import numpy.typing as npt
import pandas as pd
from loguru import logger

from acdesign.aircraft.wing import Wing
from acdesign.aircraft.linear_model import LinearAVLModel
from acdesign.aircraft.wing_panel import COARSE, FINE, AVLPanelling, WingPanel
from acdesign.aircraft.wings import Wings
from acdesign.atmosphere import Atmosphere
from acdesign.avl.avl_runner import AVLError, run_avl
from acdesign.avl.keywords import kwdict
from acdesign.avl.parse_avl_output import parse_strip_force_df, parse_total_forces, with_strip_positions
from acdesign.environment import avl_workspace as get_avl_workspace
from acdesign.performance.drag import DragItem, FlightCalibration, combine_ranges
from acdesign.performance.propulsion import PropulsionSystem

G = 9.81


def sweep_case_name(u: float) -> str:
    """Case name for a sweep speed: u_12, or u_12p50."""
    return f"u_{u:02.0f}" if float(u).is_integer() else f"u_{u:05.2f}".replace(".", "p")


@dataclass
class Aircraft:
    """An aircraft in AVL sign convention x aft, y right, z up.

    Drag is the profile drag of each lifting panel (from the polar its surface
    condition picks), AVL's induced drag, the drag_items (bodies, junctions,
    gaps, protuberances, each with a range and a source) and a flight
    calibration term, zero unless drag has been fitted to flight data.
    """

    name: str
    components: list[Wings]
    drag_items: list[DragItem]
    ref_wing: int  # index of component to use for reference area, span, and chord
    reference_point: g.Point
    mass: g.Mass
    propulsion: PropulsionSystem | None = None
    flight_calibration: FlightCalibration = FlightCalibration()
    pitch_control: str | None = "elevator"  # control AVL uses to trim Cm to zero
    yaw_control: str | None = "rudder"  # control AVL uses to trim Cn to zero
    panelling: AVLPanelling = FINE  # vortices per AVL surface in calculate_drag

    @property
    def wing(self):
        return self.components[self.ref_wing]

    def __post_init__(self):
        keys = [item.key for item in self.drag_items]
        if len(set(keys)) != len(keys):
            raise ValueError(f"{self.name}: drag item names must be distinct, got {keys}")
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

    def plot(self, npoints: int = 100, shift: g.Point | None = None, fig=None, mode="lines"):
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
        panelling: AVLPanelling | None = None,
    ):
        """Dump the AVL geometry file lines, with self.panelling unless panelling
        is given.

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
                    c.avl_component(i + 1, atm, u, workspace, panelling or self.panelling)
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

    def moments_trimmed(self, totals: dict) -> bool:
        """Whether AVL's total forces have zero moment on each axis trim_commands
        trims: Cm with a pitch control, Cn with a yaw control."""
        return all(
            abs(totals[key]) <= 1e-4
            for control, key in ((self.pitch_control, "Cmtot"), (self.yaw_control, "Cntot"))
            if control is not None
        )

    def section_coefficients(self, strips: pd.DataFrame) -> pd.DataFrame:
        """2D airfoil alpha, Cm and Cd for each AVL strip, from its cl and re.

        strips needs the surface_id, Chord, Area, cl and re columns from the strip
        forces file. It may hold several operating points stacked, told apart by
        a case column, each with every strip in file order. Each panel uses its airfoils' polars for the panel's surface
        condition (clean or tripped). Where a panel has more than one airfoil,
        results from their polars are blended linearly along the span.
        surface_condition, profile_low and profile_high give the panel's surface
        condition and the multipliers on Cd that bound its profile drag.

        Also adds re_in_range, cl_in_range and valid (False where any polar used
        for the strip had its Re clipped, or its Cl outside the measured data),
        re_below_range (Re clipped up to the lowest table of any polar used), and
        clmax, the blended maximum measured Cl at the strip's Re. alpha_2d, Cm
        and Cd are NaN where cl_in_range is False: the polars are not
        extrapolated.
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
            width = sdf.Area / sdf.Chord
            by_case = width.groupby(sdf["case"].to_numpy() if "case" in sdf else np.zeros(len(sdf)))
            y = ((by_case.cumsum() - width / 2) / by_case.transform("sum")).to_numpy()
            airfoils, weights = panel.airfoil_weights(y)
            coeffs = np.zeros((len(sdf), 3))
            re_in_range = np.ones(len(sdf), dtype=bool)
            re_below_range = np.zeros(len(sdf), dtype=bool)
            cl_in_range = np.ones(len(sdf), dtype=bool)
            clmax = np.zeros(len(sdf))
            for j, airfoil in enumerate(airfoils):
                if not weights[:, j].any():
                    continue
                section_polar = panel.section_polar(airfoil)
                if section_polar is None:
                    raise ValueError(
                        f"Airfoil {airfoil.name} on {name} has no polar, cannot calculate profile drag"
                    )
                polar = section_polar.apply(sdf.re.to_numpy(), sdf.cl.to_numpy(), "cl", "oto")
                used = weights[:, j] > 0
                # NaN outside the polar data counts only where this airfoil is used
                coeffs += np.where(
                    used[:, None],
                    weights[:, [j]] * polar.loc[:, ["alpha", "Cm", "Cd"]].to_numpy(),
                    0.0,
                )
                re_in_range &= ~used | polar.re_in_range.to_numpy()
                re_below_range |= used & polar.re_below_range.to_numpy()
                cl_in_range &= ~used | polar.in_data_range.to_numpy()
                clmax += weights[:, j] * section_polar.clmax(sdf.re.to_numpy())
            results.append(
                pd.DataFrame(coeffs, columns=["alpha_2d", "Cm", "Cd"], index=sdf.index).assign(
                    re_in_range=re_in_range,
                    re_below_range=re_below_range,
                    cl_in_range=cl_in_range,
                    valid=re_in_range & cl_in_range,
                    clmax=clmax,
                    surface_condition=panel.surface.name,
                    profile_low=panel.surface.low,
                    profile_high=panel.surface.high,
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

        cd is the likely drag coefficient, cd_low and cd_high the range from the
        surface conditions, drag items and flight calibration (see drag_build_up
        for the other columns).

        valid is False if any strip's profile drag came from outside the polar
        data (re_in_range and cl_in_range say which; re_below_range is True if
        any strip's Re is below its polars' tables, rather than above, and
        re_below_area is the share of lifting area where it is). max_cl_clmax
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
        element_file = Path(avl_workspace, f"element_forces_{case_name}.out")
        strip_file.unlink(missing_ok=True)
        element_file.unlink(missing_ok=True)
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
                f"fe {element_file.name}",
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
        converged = converged and self.moments_trimmed(tfdf)
        if not converged:
            logger.warning(
                f"AVL trim did not converge for {case_name}: CLtot={tfdf['CLtot']:.4f} "
                f"(asked {cl:.4f}), Cmtot={tfdf['Cmtot']:.2e}, Cntot={tfdf['Cntot']:.2e}"
            )

        sfdf = with_strip_positions(parse_strip_force_df(strip_file), element_file).loc[
            :, ["surface_id", "surface", "Xle", "Yle", "Zle", "Chord", "Area", "cl", "cd"]
        ]
        sfdf = sfdf.assign(re=atm.rho * u * sfdf.Chord / atm.mu)

        logger.info("Calculating 2D airfoil drag")

        df = self.section_coefficients(sfdf)
        return self.drag_result(atm, u, cl, float(tfdf["Alpha"]), df, case_name, converged)

    def drag_result(
        self,
        atm: Atmosphere,
        u: float,
        cl_req: float,
        alpha: float,
        strips: pd.DataFrame,
        case_name: str,
        converged: bool,
    ) -> dict:
        """calculate_drag's result from section_coefficients' strips at one
        operating point (alpha in degrees, as AVL gives it)."""
        df = strips
        valid = bool(df.valid.all())
        max_cl_clmax = float((df.cl / df.clmax).max())
        if not valid:
            outside = df.loc[~df.valid]
            logger.warning(
                f"{case_name}: {len(outside)} of {len(df)} strips are outside the polar data "
                f"(Re {outside.re.min():.3g}-{outside.re.max():.3g}, "
                f"cl {outside.cl.min():.2f}-{outside.cl.max():.2f}); max cl/clmax {max_cl_clmax:.2f}"
            )
        return dict(
            case=case_name,
            u=u,
            cl_req=cl_req,
            cl=(df.cl * df.Area).sum() / self.S,
            alpha=alpha,
            **self.drag_build_up(atm, u, np.radians(alpha), df),
            converged=converged,
            valid=valid,
            re_in_range=bool(df.re_in_range.all()),
            re_below_range=bool(df.re_below_range.any()),
            re_below_area=float(df.Area[df.re_below_range].sum() / df.Area.sum()),
            cl_in_range=bool(df.cl_in_range.all()),
            max_cl_clmax=max_cl_clmax,
        )

    def drag_items_table(self, atm: Atmosphere, u: float, alpha: float = 0.0) -> pd.DataFrame:
        """The drag items at one operating point (alpha in radians), one row each:
        drag area D/q (m^2) and coefficient on the reference area, likely, low and
        high, with the source. Profile and induced drag are not in it: they need
        AVL (see calculate_drag)."""
        rows = []
        for item in self.drag_items:
            likely = item.drag_area(atm, u, alpha)
            rows.append(
                dict(
                    item=item.name,
                    n=item.n,
                    drag_area=likely,
                    drag_area_low=likely * item.low,
                    drag_area_high=likely * item.high,
                    cd=likely / self.S,
                    cd_low=likely * item.low / self.S,
                    cd_high=likely * item.high / self.S,
                    source=item.source,
                )
            )
        columns = ["item", "n", "drag_area", "drag_area_low", "drag_area_high", "cd", "cd_low", "cd_high", "source"]
        return pd.DataFrame(rows, columns=columns)

    def drag_build_up(
        self, atm: Atmosphere, u: float, alpha: float, strips: pd.DataFrame
    ) -> dict[str, float]:
        """Drag coefficients from section_coefficients' strips at one operating
        point (alpha in radians):

        - profile_cd, from each panel's polar for its surface condition, and
          profile_cd_<surface> for each surface condition;
        - induced_cd, from AVL's strip cd;
        - wing_cd, the two together;
        - cd_<item> for each drag item, and parasite_cd, their sum;
        - calibration_cd, the flight calibration term;
        - cd, the total, and cd_low, cd_high, its range: the deviations of each
          surface condition's profile drag, each item and the calibration from
          their likely values, combined root-sum-square (see combine_ranges).
          Induced drag is taken as exact.

        A strip whose Cl is outside its polars' data has Cd NaN, and so do the
        profile drag and every total that includes it: such a point has no
        profile drag prediction (valid is False in calculate_drag).
        """
        out = {}
        deviations = []
        profile = strips.Cd * strips.Area / self.S
        for surface, part in profile.groupby(strips.surface_condition, sort=True):
            likely = part.sum(skipna=False)
            out[f"profile_cd_{surface}"] = likely
            deviations.append(
                (
                    (part * (1 - strips.profile_low[part.index])).sum(skipna=False),
                    (part * (strips.profile_high[part.index] - 1)).sum(skipna=False),
                )
            )
        profile_cd = profile.sum(skipna=False)
        induced_cd = (strips.cd * strips.Area).sum() / self.S

        items = self.drag_items_table(atm, u, alpha)
        for item, row in zip(self.drag_items, items.itertuples()):
            out[f"cd_{item.key}"] = row.cd
            deviations.append((row.cd - row.cd_low, row.cd_high - row.cd))
        parasite_cd = items.cd.sum()

        cal = self.flight_calibration
        deviations.append((cal.cd - cal.low, cal.high - cal.cd))

        cd = profile_cd + induced_cd + parasite_cd + cal.cd
        cd_low, cd_high = combine_ranges(cd, deviations)
        return dict(
            cd=cd,
            cd_low=cd_low,
            cd_high=cd_high,
            wing_cd=profile_cd + induced_cd,
            profile_cd=profile_cd,
            induced_cd=induced_cd,
            parasite_cd=parasite_cd,
            calibration_cd=cal.cd,
            **out,
        )

    def re_coverage(self, atm: Atmosphere, u_min: float, u_max: float, n: int = 400) -> pd.DataFrame:
        """Whether the polar data covers the Re each lifting panel flies at
        between u_min and u_max, one row per panel and airfoil polar.

        re_min and re_max are the panel's Re at u_min on its smallest chord and
        at u_max on its largest. data_re_min and data_re_max are the Re range of
        the drag tables in the polar the panel's surface condition uses. Outside
        them the nearest table is used and the result flagged (see
        calculate_drag). area_below is the share of the panel's area (for that
        airfoil) whose Re is below the data at u_min, area_above the share above
        it at u_max. n_tables is the number of drag tables in the data range.
        """
        y = (np.arange(n) + 0.5) / n
        rows = []
        for wing in (w for c in self.components for w in c.wings):
            for i, panel in enumerate(wing.panels):
                chord = panel.C(y)
                airfoils, weights = panel.airfoil_weights(y)
                for j, airfoil in enumerate(airfoils):
                    polar = panel.section_polar(airfoil)
                    if polar is None or not weights[:, j].any():
                        continue
                    res = np.sort(polar.drag.re.unique())
                    area = chord * weights[:, j]
                    re_lo = atm.rho * u_min * chord / atm.mu
                    re_hi = atm.rho * u_max * chord / atm.mu
                    used = weights[:, j] > 0
                    rows.append(
                        dict(
                            wing=wing.name,
                            panel=i,
                            surface=panel.surface.name,
                            polar=polar.name,
                            re_min=re_lo[used].min(),
                            re_max=re_hi[used].max(),
                            data_re_min=res[0],
                            data_re_max=res[-1],
                            n_tables=len(res),
                            area_below=area[re_lo < res[0]].sum() / area.sum(),
                            area_above=area[re_hi > res[-1]].sum() / area.sum(),
                        )
                    )
        return pd.DataFrame(rows)

    def calculate_design_point(
        self,
        atm: Atmosphere,
        u: float,
        load_factor: float = 1.0,
        case_name: str | None = None,
        avl_workspace: Path | str | None = None,
    ):
        """calculate_drag plus the electrical power needed for level flight.

        power is at the likely drag and propulsion. power_low and power_high
        combine the drag range (power_drag_low/high) and the propulsion range
        (power_prop_low/high) root-sum-square; see PropulsionSystem.power_band.
        The likely rpm, efficiencies, current and propulsion_feasible come too."""
        if self.propulsion is None:
            raise ValueError(f"{self.name} has no propulsion system, cannot calculate power")
        return self.with_power(atm, self.calculate_drag(atm, u, load_factor, case_name, avl_workspace))

    def with_power(self, atm: Atmosphere, drag: dict) -> dict:
        """A calculate_drag result with the power for level flight added (see
        calculate_design_point)."""
        if self.propulsion is None:
            raise ValueError(f"{self.name} has no propulsion system, cannot calculate power")
        u = drag["u"]
        q_s = 0.5 * atm.rho * u**2 * self.S
        power = self.propulsion.power_band(
            atm, u, q_s * drag["cd"], q_s * drag["cd_low"], q_s * drag["cd_high"]
        )
        return dict(**drag, **power)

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
            results.append(
                self.calculate_design_point(
                    atm, u, load_factor, f"{sweep_case_name(u)}{case_name_suffix}", avl_workspace
                )
            )
        return pd.DataFrame(results)

    def linear_model(
        self,
        atm: Atmosphere,
        u_ref: float,
        cl_nodes: npt.ArrayLike | None = None,
        panelling: AVLPanelling = COARSE,
        avl_workspace: Path | str | None = None,
    ) -> "LinearAVLModel":
        """A LinearAVLModel of this aircraft: one AVL run, then drag and power at
        any speed, altitude and load factor in milliseconds. The lift slopes
        (CLAF) are set for atm and u_ref. See acdesign.aircraft.linear_model."""
        return LinearAVLModel.build(self, atm, u_ref, cl_nodes, panelling, avl_workspace)

    def fast_airspeed_sweep(
        self,
        atm: Atmosphere,
        u_min: float,
        u_max: float,
        u_step: float = 1,
        load_factor: float = 1.0,
        u_ref: float | None = None,
        avl_workspace: Path | str | None = None,
        case_name_suffix: str = "",
        **kwargs,
    ) -> pd.DataFrame:
        """airspeed_sweep from a linear_model: the same columns, about 100x
        faster, within about 0.4% on power for MACE2 (docs/plans/fast-performance.md).

        The lift slopes are set at u_ref, the geometric mean of u_min and u_max
        if None, the middle of the sweep's Re range. kwargs go to linear_model.
        """
        u_ref = u_ref or float(np.sqrt(u_min * u_max))
        model = self.linear_model(atm, u_ref, avl_workspace=avl_workspace, **kwargs)
        u_range = np.arange(u_min, u_max + u_step / 2, u_step)
        return model.design_points(
            atm, u_range, load_factor, [f"{sweep_case_name(u)}{case_name_suffix}" for u in u_range]
        )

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
