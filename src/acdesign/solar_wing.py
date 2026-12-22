from dataclasses import dataclass

import geometry as g
import numpy as np
import pandas as pd
import plotly.graph_objects as go
from scipy.interpolate import make_interp_spline
from scipy.optimize import root_scalar

from acdesign.aircraft import Aircraft
from acdesign.aircraft.wing import Wing
from acdesign.aircraft.wing_panel import WingPanel
from acdesign.airfoils import Airfoil
from acdesign.atmosphere import Atmosphere
from acdesign.performance.drag import TRIPPED, SurfaceCondition

pw = 0.13  # solar cell width and length, m
G = 9.81
CELL_VOLTAGE = 4.0  # LiPo volts per cell used for battery energy


@dataclass
class SolarWing:
    """A wing covered in solar cells. Its panels get the surface condition given
    to the constructors, TRIPPED by default: cell edges are unlikely to let the
    flow stay laminar, so the profile drag comes from the airfoil's tripped
    polar. Pass surface=CLEAN for a wing whose cells are faired in smoothly."""

    wing: Wing
    npanels: int
    flap_w: float = 0.0
    aileron_w: float = 0.0
    gap: float = 0.02
    chord_gap: float | None = None  # chordwise clearance, see place_panels
    cell_power: float = 2.5  # W per cell

    def data(self):
        return {
            "npanels": self.npanels,
            "b": self.wing.b,
            "S": self.wing.S,
            "SMC": self.wing.smc,
            "AR": self.wing.AR,
            "TR": self.wing.C(1) / self.wing.C(0),
        }

    @staticmethod
    def straight(
        name: str,
        nrows: int,
        ncols: int,
        airfoil: Airfoil,
        control_w: float = 0,
        gap=0.03,
        surface: SurfaceCondition = TRIPPED,
    ):
        b = nrows * pw + gap * 4
        C = gap + ncols * pw + max(control_w, gap)
        wing = Wing(
            name or "solar wing",
            g.P0(),
            [WingPanel.trapezoidal(b, b * C, 1, airfoils={0: airfoil}, surface=surface)],
        )
        return SolarWing(
            wing,
            len(SolarWing.place_panels(wing, flap_w=control_w, aileron_w=control_w, gap=gap)) * 2,
            flap_w=control_w,
            aileron_w=control_w,
            gap=gap
        )

    @staticmethod
    def double_taper(
        name: str,
        nrows1,
        nrows2,
        ncolsroot,
        ncolstip,
        airfoil: Airfoil,
        flap_w: float = 0,
        aileron_w: float = 0,
        gap: float = 0.03,
        surface: SurfaceCondition = TRIPPED,
    ):
        b1 = nrows1 * pw + gap * 4
        b2 = nrows2 * pw + gap * 4

        CR = gap + ncolsroot * pw + max(flap_w, gap)
        CT = gap + ncolstip * pw + max(aileron_w, gap)

        wing = Wing(
            name or "solar_wing",
            g.P0(),
            [
                WingPanel.trapezoidal(b1, b1 * CR, 1, airfoils={0: airfoil}, surface=surface),
                WingPanel.trapz_crct(b2, CR, CT, 0.25, airfoils={0: airfoil}, surface=surface),
            ],
        )
        return SolarWing(
            wing,
            len(SolarWing.place_panels(wing, flap_w, aileron_w, gap)) * 2,
            flap_w=flap_w,
            aileron_w=aileron_w,
            gap=gap,
        )

    @staticmethod
    def straight_to_elliptical(
        name: str,
        nrows1: int,
        nrows2: int,
        ncols: int,
        airfoil: Airfoil,
        surface: SurfaceCondition = TRIPPED,
    ):
        """
        a = b2/2
        b = C/2
        x = chordwise location (0 to c/2)
        y = spanwise location (0 to b2/2)

        To get spanwise locations where each row of panels needs to stop:
        x**2 / a**2 + y**2 / b**2 = 1   # equation of ellipse
        y = sqrt( b**2 * ( 1 - x**2 / a**2)) # rearrange to get y

        Want y where x = 0.5 * (n * pw + 0.03), for n = 1 to ncols-1:

        y = sqrt( C**2 / 4 * (1 - 4 * (n * pw + 0.03) / b2**2))

        bb = nrows2 * pw
        bc = pw + 0.05
        """

        chord_gap = 0.015  # at the leading and trailing edges, 0.03 m in all
        C = ncols * pw + 2 * chord_gap
        Cm = pw + 2 * chord_gap  # min chord at end of panels
        Ym = 0.5 * nrows2 * pw  # end of panels

        b2 = np.sqrt(4 * Ym**2 / (1 - Cm**2 / (4 * C**2)))

        b1 = nrows1 * pw + 0.05

        wing = Wing(
            name or "solar_wing",
            g.P0(),
            [
                WingPanel.trapezoidal(b1, b1 * C, 1, airfoils={0: airfoil}, surface=surface),
                # the cells stop just short of the tip, so the whole panel is tripped
                WingPanel.elliptical_cr(b2, C, tiploc=0.25, airfoils={0: airfoil}, surface=surface),
            ],
        )

        return SolarWing(
            wing,
            len(SolarWing.place_panels(wing, chord_gap=chord_gap)) * 2,
            flap_w=0,
            aileron_w=0,
            gap=0.03,
            chord_gap=chord_gap,
        )

    @staticmethod
    def ncols(wing: Wing, y: float, gap=0.025):
        """y in meters"""
        return ((wing.C(y * 2 / wing.b) - gap) // pw).astype(int)

    @staticmethod
    def place_panels(
        wing: Wing,
        flap_w: float = 0,
        aileron_w: float = 0,
        gap: float = 0.03,
        chord_gap: float | None = None,
    ):
        """Whole cells on the right half of the wing, as (x, y) of each cell's
        leading, inboard corner. Rows of cells run spanwise from y = gap, with a
        2 * gap joint at the fuselage; each row holds as many cells as fit between
        its leading and trailing edges at the row's outboard end.

        chord_gap is the chordwise clearance at the leading edge and ahead of the
        trailing edge or control surface, so a row needs
        n * pw + chord_gap + max(control_w, chord_gap) of chord. Without it the
        leading-edge clearance is gap and cells may run 0.01 m into the trailing
        clearance gap + max(control_w, gap): the rule the MACE2 options were
        sized with.
        """
        y0 = gap
        panels = []
        fus_joint_added = False

        while y0 + pw < wing.b / 2:
            # Add fuselage joint gap if needed
            if y0 > 0.5 and not fus_joint_added:
                y0 += gap * 2
                fus_joint_added = True
                if y0 + pw > wing.b / 2:
                    break  # the joint pushed this row off the tip

            # Determine which panel this row is in (check at row start)
            panel_id = wing.get_panel(y0 + pw, from_distance=True)[0]

            # Flap on all panels except last, aileron on last panel only
            control_w = flap_w if panel_id < len(wing.panels) - 1 else aileron_w

            # Calculate usable chord and number of panels that fit
            chord = wing.C(y0 + pw, from_distance=True)
            if chord_gap is None:
                le_gap = gap
                usable_chord = chord - (gap + max(control_w, gap)) + 0.01
            else:
                le_gap = chord_gap
                usable_chord = chord - chord_gap - max(control_w, chord_gap) + 1e-9
            ncols = int(usable_chord // pw)

            if ncols <= 0:
                break

            # Place solar panels in this row
            x0 = wing.le(y0 + pw, from_distance=True) + le_gap

            for i in range(ncols):
                panels.append((x0 + i * pw, y0))

            y0 += pw

        return panels

    def plot(
        self,
        fig=None,
        row=None,
        col=None,
    ):
        fig = go.Figure() if fig is None else fig
        y = np.linspace(0, 1, 100)
        yb = y * self.wing.b / 2

        # Plot right side (positive y)
        fig.add_trace(
            go.Scatter(
                x=yb,
                y=self.wing.le(y),
                mode="lines",
                name="LE",
                line=dict(color="black"),
                showlegend=False,
            ),
            row=row,
            col=col,
        )
        fig.add_trace(
            go.Scatter(
                x=yb,
                y=self.wing.le(y) + self.wing.C(y),
                mode="lines",
                name="TE",
                line=dict(color="black"),
                showlegend=False,
            ),
            row=row,
            col=col,
        )

        # Plot left side (negative y)
        fig.add_trace(
            go.Scatter(
                x=-yb,
                y=self.wing.le(y),
                mode="lines",
                name="LE",
                line=dict(color="black"),
                showlegend=False,
            ),
            row=row,
            col=col,
        )
        fig.add_trace(
            go.Scatter(
                x=-yb,
                y=self.wing.le(y) + self.wing.C(y),
                mode="lines",
                name="TE",
                line=dict(color="black"),
                showlegend=False,
            ),
            row=row,
            col=col,
        )

        panels = SolarWing.place_panels(
            self.wing, self.flap_w, self.aileron_w, self.gap, self.chord_gap
        )
        
        # Plot solar panels on right side
        for x0, y0 in panels:
            fig.add_shape(
                xref="x",
                yref="y",
                type="rect",
                y0=x0,
                x0=y0,
                y1=x0 + pw,
                x1=y0 + pw,
                row=row,
                col=col,
            )
        
        # Plot solar panels on left side
        for x0, y0 in panels:
            fig.add_shape(
                xref="x",
                yref="y",
                type="rect",
                y0=x0,
                x0=-y0 - pw,
                y1=x0 + pw,
                x1=-y0,
                row=row,
                col=col,
            )
        
        panels = np.array(panels)
        
        # Add panel numbers on right side
        fig.add_trace(
            go.Scatter(
                x=panels[:, 1] + pw / 2,
                y=panels[:, 0] + pw / 2,
                mode="text",
                text=np.arange(len(panels)) + 1,
                marker=dict(color="red", size=2),
                name="Solar Cells (Right)",
                showlegend=False,
            ),
            row=row,
            col=col,
        )
        
        # Add panel numbers on left side
        fig.add_trace(
            go.Scatter(
                x=-(panels[:, 1] + pw / 2),
                y=panels[:, 0] + pw / 2,
                mode="text",
                text=np.arange(len(panels)) + len(panels) + 1,
                marker=dict(color="red", size=2),
                name="Solar Cells (Left)",
                showlegend=False,
            ),
            row=row,
            col=col,
        )

        fig = fig.update_layout(yaxis=dict(scaleanchor="x", scaleratio=1))
        return fig

    @property
    def solar_power(self):
        return self.npanels * self.cell_power


def assess_solar_performance(
    results: pd.DataFrame | None,
    aircraft: Aircraft,
    npanels: int,
    cell_power: float = 2.5,
    battery_capacity: float = 17.4,
    battery_cells: int = 6,
    altitude: float = 6000,
    climb_height: float = 2000,
    climb_time: float = 15 * 60,
    climb_speed: float | None = None,
    propulsion_end: str = "likely",
):
    """Print mission numbers from an airspeed sweep and return them in a dict.

    altitude must match the atmosphere the sweep used. Sweep points whose strip
    cl is outside the polar data, or whose Re is below it, are dropped (see
    Aircraft.calculate_drag); the dropped speeds are printed and returned.
    Points that are only above the polar Re range are kept and listed: there
    the highest-Re table is used, and as cd falls with Re that overestimates
    profile drag a little. Durations are only given for airspeeds inside the
    kept part of the sweep. Solar-assisted endurance is inf when solar power
    covers the power needed (energy-neutral).

    The climb gains climb_height (m) in climb_time (s) with no sun, at
    climb_speed (m/s; the minimum-power speed of the sweep if None). Its power
    comes from aircraft.propulsion with thrust = drag + m*g*climb_rate/u, so
    propeller and motor losses apply, at propulsion_end ("likely", "low" or
    "high" power). Drag is the level-flight drag from the sweep at altitude.
    A climb_speed outside the kept points raises, as there is no drag for it.
    The climb's rpm, prop and motor efficiency and whether the propulsion can
    deliver it (climb_feasible) are returned too.
    """
    wing = aircraft.wing[0]
    print(
        f"mass={aircraft.mass.m[0]:.1f} kg, b={aircraft.wing.b:.2f} m, S={aircraft.wing.S:.2f} m^2, "
        f"SMC={wing.smc:.2f} m, Cr={wing.C(0):.2f} m, Ct={wing.C(1):.2f} m, AR={wing.AR:.2f}"
    )

    print(f"Solar panels: {npanels}")
    max_cl = 0.7
    u_4000_cl06 = (
        2 * aircraft.mass.m[0] * G / (Atmosphere.alt(4000).rho * aircraft.S * max_cl)
    ) ** 0.5
    print(f"Landing airspeed @ 4000m: {u_4000_cl06:.2f} m/s")
    summary = dict(landing_speed=u_4000_cl06)

    if results is None:
        print("No results provided, skipping solar performance assessment.")
        return summary

    if "valid" in results:
        valid = results.valid.astype(bool)
        if {"cl_in_range", "re_below_range"} <= set(results.columns):
            ok = results.cl_in_range.astype(bool) & ~results.re_below_range.astype(bool)
        else:
            ok = valid
        dropped = results.loc[~ok]
        summary["dropped_speeds"] = dropped.u.tolist()
        for _, row in dropped.iterrows():
            reasons = []
            if "re_below_range" in row and row.re_below_range:
                reasons.append("Re below polar data")
            if "cl_in_range" in row and not row.cl_in_range:
                reasons.append("cl outside polar data")
            margin = f" (max cl/clmax {row.max_cl_clmax:.2f})" if "max_cl_clmax" in row else ""
            print(f"Dropped {row.u:.1f} m/s: {', '.join(reasons) or 'invalid'}{margin}")
        high_re = results.loc[ok & ~valid].u.tolist()
        summary["high_re_speeds"] = high_re
        if high_re:
            print(
                "Re above polar data (highest-Re polar used, profile drag slightly high) at "
                + ", ".join(f"{u:.0f}" for u in high_re)
                + " m/s"
            )
        results = results.loc[ok]
    else:
        summary["dropped_speeds"] = None
        print("Results have no validity flags (rerun the sweep): using every point")
    if len(results) < 4:
        print(f"Only {len(results)} valid sweep points, need 4 to fit power: stopping")
        return summary

    u_lo, u_hi = results.u.min(), results.u.max()
    spline = make_interp_spline(results.u, results.power)
    solar_power = npanels * cell_power

    def objective(u):
        return solar_power - spline(u)

    bracket = [max(12, u_lo), u_hi]
    if objective(bracket[0]) * objective(bracket[1]) < 0:
        result = root_scalar(objective, bracket=bracket, method="brentq")
        summary["max_solar_speed"] = result.root
        print(f"Max solar airspeed at {altitude:.0f} m: {result.root:.2f} m/s")
    elif objective(bracket[0]) < 0:
        print(f"Solar power ({solar_power:.0f} W) is below the power needed at {bracket[0]:.0f}-{bracket[1]:.0f} m/s")
    else:
        print(f"Solar power ({solar_power:.0f} W) exceeds the power needed up to {bracket[1]:.0f} m/s")

    if aircraft.propulsion is None:
        raise ValueError(f"{aircraft.name} has no propulsion system, cannot calculate climb power")
    atm = Atmosphere.alt(altitude)
    u_climb = results.u.iloc[results.power.argmin()] if climb_speed is None else climb_speed
    if not u_lo <= u_climb <= u_hi:
        raise ValueError(
            f"climb_speed {u_climb:g} m/s is outside the usable sweep ({u_lo:g}-{u_hi:g} m/s)"
        )
    climb_rate = climb_height / climb_time
    drag = 0.5 * atm.rho * u_climb**2 * aircraft.S * np.interp(u_climb, results.u, results.cd)
    thrust = drag + aircraft.mass.m[0] * G * climb_rate / u_climb
    climb_op = aircraft.propulsion.operate(atm, u_climb, thrust, propulsion_end).iloc[0]
    climb_power = float(climb_op.power)
    if not climb_op.feasible:
        print(
            f"The propulsion can't deliver the climb: prop in range {bool(climb_op.prop_in_range)}, "
            f"motor ok {bool(climb_op.motor_ok)} ({climb_op.rpm:.0f} rpm, {climb_op.current:.1f} A, "
            f"{climb_op.voltage:.1f} V)"
        )
    climb_capacity = climb_power * climb_time / (battery_cells * CELL_VOLTAGE * 3600)
    print(
        f"Climb {climb_height:.0f} m in {climb_time / 60:.0f} min at {u_climb:.1f} m/s "
        f"({climb_rate:.2f} m/s), no sun: {climb_power:.0f} W"
    )
    print(f"Capacity: {climb_capacity:.2f} Ah")

    cruise_capacity = battery_capacity * 0.7 - climb_capacity
    print(f"Cruise capacity remaining (to 30%): {cruise_capacity:.2f} Ah")
    cruise_energy_wmin = cruise_capacity * CELL_VOLTAGE * battery_cells * 60
    summary.update(
        solar_power=solar_power,
        climb_speed=u_climb,
        climb_power=climb_power,
        climb_rpm=float(climb_op.rpm),
        climb_eta_prop=float(climb_op.eta_prop),
        climb_eta_motor=float(climb_op.eta_motor),
        climb_feasible=bool(climb_op.feasible),
        climb_capacity=climb_capacity,
        cruise_capacity=cruise_capacity,
        endurance_no_sun={},
        endurance_sun={},
    )

    for u in (20, 30):
        if not u_lo <= u <= u_hi:
            print(f"{u} m/s is outside the sweep ({u_lo:.0f}-{u_hi:.0f} m/s), no duration")
            continue
        power = float(spline(u))
        summary["endurance_no_sun"][u] = cruise_energy_wmin / power
        print(f"{altitude:.0f}m, {u} m/s no sun duration: {cruise_energy_wmin / power:.0f} min")
        if u == 30:
            # The sun supplies part of the power, so the battery only covers the rest
            net_power = power - solar_power
            if net_power <= 0:
                summary["endurance_sun"][u] = np.inf
                print(
                    f"{altitude:.0f}m, {u} m/s with sun duration: unlimited, solar power "
                    f"({solar_power:.0f} W) covers the {power:.0f} W needed (energy-neutral)"
                )
            else:
                summary["endurance_sun"][u] = cruise_energy_wmin / net_power
                print(
                    f"{altitude:.0f}m, {u} m/s with sun duration: "
                    f"{cruise_energy_wmin / net_power:.0f} min"
                )

    return summary
