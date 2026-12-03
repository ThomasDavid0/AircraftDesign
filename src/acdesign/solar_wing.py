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

pw = 0.13  # solar cell width and length, m


@dataclass
class SolarWing:
    wing: Wing
    npanels: int
    cell_power = 2.5
    flap_w: float = 0.0
    aileron_w: float = 0.0
    gap: float = 0.02

    def data(self):
        return {
            "npanels": self.npanels,
            "b": self.wing.b,
            "S": self.wing.S,
            "SMC": self.wing.smc,
            "AR": self.wing.AR,
            "TR": self.wing.C(1)[0] / self.wing.C(0)[0],
        }

    @staticmethod
    def straight(
        name: str,
        nrows: int,
        ncols: int,
        airfoil: Airfoil,
        control_w: float = 0,
        gap=0.03,
    ):
        b = nrows * pw + gap * 4
        C = gap + ncols * pw + max(control_w, gap)
        wing = Wing(name or "solar wing", g.P0(), [WingPanel.trapezoidal(b, b * C, 1, airfoils={0: airfoil})])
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
    ):
        b1 = nrows1 * pw + gap * 4
        b2 = nrows2 * pw + gap * 4

        CR = gap + ncolsroot * pw + max(flap_w, gap)
        CT = gap + ncolstip * pw + max(aileron_w, gap)

        wing = Wing(
            name or "solar_wing",
            g.P0(),
            [
                WingPanel.trapezoidal(b1, b1 * CR, 1, airfoils={0: airfoil}),
                WingPanel.trapz_crct(b2, CR, CT, 0.25, airfoils={0: airfoil}),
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
    def straight_to_elliptical(name: str, nrows1: int, nrows2: int, ncols: int, airfoil: Airfoil):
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

        C = ncols * pw + 0.03
        Cm = pw + 0.03  # min chord at end of panels
        Ym = 0.5 * nrows2 * pw  # end of panels

        b2 = np.sqrt(4 * Ym**2 / (1 - Cm**2 / (4 * C**2)))

        b1 = nrows1 * pw + 0.05

        wing = Wing(
            name or "solar_wing",
            g.P0(),
            [
                WingPanel.trapezoidal(b1, b1 * C, 1, airfoils={0: airfoil}),
                WingPanel.elliptical_cr(b2, C, 0.25, airfoils={0: airfoil}),
            ],
        )

        return SolarWing(
            wing,
            len(SolarWing.place_panels(wing)) * 2,
            flap_w=0,
            aileron_w=0,
            gap=0.03,
        )

    @staticmethod
    def ncols(wing: Wing, y: float, gap=0.025):
        """y in meters"""
        return ((wing.C(y * 2 / wing.b) - gap) // pw).astype(int)

    @staticmethod
    def place_panels(
        wing: Wing, flap_w: float = 0, aileron_w: float = 0, gap: float = 0.03
    ):
        y0 = gap
        panels = []
        fus_joint_added = False

        while y0 + pw < wing.b / 2:
            # Add fuselage joint gap if needed
            if y0 > 0.5 and not fus_joint_added:
                y0 += gap * 2
                fus_joint_added = True

            # Determine which panel this row is in (check at row start)
            panel_id = wing.get_panel(y0 + pw, from_distance=True)[0]

            # Flap on all panels except last, aileron on last panel only
            control_w = gap + max(
                flap_w if panel_id < len(wing.panels) - 1 else aileron_w, gap
            )

            # Calculate usable chord and number of panels that fit
            chord = wing.C(y0 + pw, from_distance=True)

            usable_chord = chord - control_w + 0.01
            ncols = int(usable_chord // pw)

            if ncols <= 0:
                break

            # Place solar panels in this row
            x0 = wing.le(y0 + pw, from_distance=True) + gap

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

        panels = SolarWing.place_panels(self.wing, self.flap_w, self.aileron_w, self.gap)
        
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
):
    
    print(
        f"mass={aircraft.mass.m[0]:.1f} kg, b={aircraft.wing.b:.2f} m, S={aircraft.wing.S:.2f} m^2, SMC={aircraft.wing[0].smc:.2f} m^2, Cr={aircraft.wing[0].C(0):.2f} m, Ct={aircraft.wing[0].C(1):.2f} m, AR={aircraft.wing[0].AR:.2f}"
    )
    
    print(f"Solar panels: {npanels}")
    max_cl = 0.7
    u_4000_cl06 = (
        2 * aircraft.mass.m[0] * 9.81 / (Atmosphere.alt(4000).rho * aircraft.S * max_cl)
    ) ** 0.5
    print(f"Landing airspeed & 4000m: {u_4000_cl06:.2f} m/s")

    if results is None:
        print("No results provided, skipping solar performance assessment.")
        return

    spline = make_interp_spline(results.u, results.power)
    
    def objective(u):
        return npanels * cell_power - spline(u)


    bracket = [12, 30]
    result = root_scalar(objective, bracket=bracket, method="brentq")
    if result.converged:
        print(f"Max solar airspeed at 6000 m: {result.root:.2f} m/s")

    # info on 2000m climb
    climb_energy = (results.power.min()) * 60 * 15 + 9.81 * aircraft.mass.m[0] * 2000
    climb_capacity = climb_energy / (
        battery_cells * 4.0 * 3600
    )  
    print("15 minutes at min power speed + 2000m climb, no sun:")
    print(f"Capacity: {climb_capacity:.2f} Ah")

    cruise_capacity = battery_capacity * 0.7 - climb_capacity
    print(f"Cruise capacity remaining (to 30%): {cruise_capacity:.2f} Ah")

    d_20ms = cruise_capacity * 4.0 * battery_cells * 60 / spline(20)
    print(f"6000m, 20 m/s no sun duration: {d_20ms:.0f} m")

    d_30ms = cruise_capacity * 4.0 * battery_cells * 60 / spline(30)
    print(f"6000m, 30 m/s no sun duration: {d_30ms:.0f} m")

    d_30ms_sun = (
        cruise_capacity * 4.0 * battery_cells * 60 + npanels * cell_power * 60
    ) / spline(30)
    print(f"6000m, 30 m/s with sun duration: {d_30ms_sun:.0f} m")

    max_cl = 0.7
    u_4000_cl06 = (
        2 * aircraft.mass.m[0] * 9.81 / (Atmosphere.alt(4000).rho * aircraft.S * max_cl)
    ) ** 0.5
    print(f"Landing airspeed & 4000m: {u_4000_cl06:.2f} m/s")
