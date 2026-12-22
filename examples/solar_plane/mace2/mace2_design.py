"""MACE2 built from a handful of design variables, for the explorer notebook.

Mace2Design holds the variables, OPTIONS the three design options
(mace2_options.py runs their sweeps and writes the summary), build() makes the
Aircraft, sweep() runs the
AVL airspeed sweep in parallel with a cache, and mission() recomputes power and
the mission numbers from a sweep for the design's propulsion and battery.
fast_sweep() gives the sweep in about a second from Aircraft.fast_airspeed_sweep
(one coarse AVL run), within about 0.5% on power, for optimisation and
exploring (docs/plans/fast-performance.md); the explorer uses it by default.

Only the geometry, mass and sweep settings need AVL (Mace2Design.aero_key).
Propulsion, battery and mission settings are applied to a finished sweep, so
changing them is instant.
"""

import contextlib
import hashlib
import io
import json
import os
from concurrent.futures import ThreadPoolExecutor, as_completed
from dataclasses import asdict, dataclass, fields, replace
from pathlib import Path
from tempfile import TemporaryDirectory

import geometry as g
import numpy as np
import pandas as pd

import acdesign
from acdesign.aircraft import Wings
from acdesign.aircraft.aircraft import Aircraft
from acdesign.aircraft.wing import Wing
from acdesign.aircraft.wing_panel import ControlSurface, WingPanel
from acdesign.airfoils import Airfoil
from acdesign.atmosphere import Atmosphere
from acdesign.performance.propeller import MomentumPropeller, TablePropeller
from acdesign.performance.propulsion import FactorMotor, PropulsionSystem
from acdesign.solar_wing import SolarWing, assess_solar_performance
from mace2_drag import mace2_drag_items

HERE = Path(__file__).parent
CACHE = HERE / "avl_workspace" / "explorer"
INCH = 25.4 / 1000

# fields applied after the AVL sweep: changing them needs no new sweep
MISSION_FIELDS = {
    "prop_diameter_in",
    "prop_pitch_in",
    "prop_table",
    "prop_profile_efficiency",
    "motor_efficiency",
    "battery_cells",
    "battery_capacity",
    "battery_pack",
    "cell_power",
    "climb_height",
    "climb_time_min",
}


@dataclass(frozen=True)
class Mace2Design:
    """The MACE2 design variables. Solar cells are 130 mm square (solar_wing.pw)."""

    # main wing: cell rows along the span of the inner (rectangular) and outer
    # (tapered) panels, both sides together, and cell columns at root and tip
    nrows_inner: int = 16
    nrows_outer: int = 18
    ncols_root: int = 3
    ncols_tip: int = 2
    flap_w: float = 0.1  # m, chord of the flaps (inner) and ailerons (outer)
    aileron_w: float = 0.1
    gap: float = 0.02  # m, margin around the cells
    # tailplane, covered in cells, and the two fins at its tips
    hstab_nrows: int = 8
    hstab_ncols: int = 1
    elevator_w: float = 0.08
    fin_height: float = 0.4  # m, also the height of the tailplane above the booms
    fin_chord: float = 0.2
    tail_arm: float = 1.9  # m, wing to tail along the booms, also the boom length
    pod_length: float = 1.1
    pod_diameter: float = 0.16
    boom_diameter: float = 0.1
    mass: float = 8.0  # kg
    # sweep
    altitude: float = 6000.0  # m
    u_min: float = 9.0
    u_max: float = 30.0
    u_step: float = 1.0
    # applied to the sweep afterwards (MISSION_FIELDS)
    prop_diameter_in: float = 16.0
    prop_pitch_in: float = 10.0
    # "" for the preliminary-design MomentumPropeller, or an APC table name
    # such as "16x10E" for a TablePropeller (diameter from the name)
    prop_table: str = ""
    prop_profile_efficiency: float = 0.80  # MomentumPropeller k, likely value
    # motor and ESC together; the hardware is not chosen yet (placeholder)
    motor_efficiency: float = 0.85
    battery_cells: int = 6
    battery_capacity: float = 17.4  # Ah
    battery_pack: str = ""  # the pack layout and mass, for the summary
    cell_power: float = 2.5  # W per solar cell
    climb_height: float = 2000.0  # m
    climb_time_min: float = 15.0

    def aero_key(self) -> dict:
        """The fields the AVL sweep depends on."""
        return {k: v for k, v in asdict(self).items() if k not in MISSION_FIELDS}


OPTIONS = {
    "Option 1": Mace2Design(battery_pack="6 × 6S 2900 mAh in parallel (6S6P), 2.2 kg"),
    "Option 2": Mace2Design(
        nrows_inner=20,
        nrows_outer=24,
        hstab_ncols=2,
        fin_height=0.45,
        fin_chord=0.3,
        mass=11.0,
        prop_diameter_in=21,
        prop_pitch_in=12,
        battery_cells=10,
        battery_capacity=15.0,
        battery_pack="6 × 5S 5000 mAh, 2 in series × 3 in parallel (10S3P), 3.38 kg",
    ),
    "Option 3": Mace2Design(nrows_inner=19, mass=10.0),
}

# the CSV each option's full sweep is stored in (written by mace2_options.py)
OPTION_SWEEPS = {f"Option {i}": HERE / f"mace2_option{i}.csv" for i in (1, 2, 3)}


@dataclass
class Mace2:
    design: Mace2Design
    aircraft: Aircraft
    main_wing: SolarWing
    hstab: SolarWing
    fin: Wing

    @property
    def npanels(self) -> int:
        return self.main_wing.npanels + self.hstab.npanels

    @property
    def solar_power(self) -> float:
        return self.npanels * self.design.cell_power

    @property
    def atm(self) -> Atmosphere:
        return Atmosphere.alt(self.design.altitude)

    def geometry(self) -> dict:
        """Numbers that need no AVL run."""
        w = self.main_wing.wing
        d = self.design
        rho_4000 = Atmosphere.alt(4000).rho
        return dict(
            span=w.b,
            area=w.S,
            aspect_ratio=w.AR,
            root_chord=w.C(0),
            tip_chord=w.C(1),
            hstab_span=self.hstab.wing.b,
            hstab_area=self.hstab.wing.S,
            npanels=self.npanels,
            solar_power=self.solar_power,
            wing_loading=d.mass / w.S,  # kg/m^2
            # tail volume, tailplane area x arm / (wing area x mean chord)
            tail_volume=self.hstab.wing.S * d.tail_arm / (w.S * w.smc),
            landing_speed=float(np.sqrt(2 * d.mass * 9.81 / (rho_4000 * w.S * 0.7))),
        )


def _airfoils() -> tuple[Airfoil, Airfoil]:
    if not hasattr(_airfoils, "cache"):
        # with their tripped polars, used where the surfaces are covered in cells
        _airfoils.cache = (
            Airfoil.local("SG6041"),  # SG6041T
            Airfoil.local("SD8020", tripped="SD8020T2"),
        )
    return _airfoils.cache


def build(d: Mace2Design) -> Mace2:
    """The aircraft for a design."""
    wing_airfoil, tail_airfoil = _airfoils()
    main_wing = SolarWing.double_taper(
        name="main_wing",
        nrows1=d.nrows_inner,
        nrows2=d.nrows_outer,
        ncolsroot=d.ncols_root,
        ncolstip=d.ncols_tip,
        airfoil=wing_airfoil,
        flap_w=d.flap_w,
        aileron_w=d.aileron_w,
        gap=d.gap,
    )
    hstab = SolarWing.straight(
        name="hstab",
        nrows=d.hstab_nrows,
        ncols=d.hstab_ncols,
        airfoil=tail_airfoil,
        control_w=d.elevator_w,
        gap=d.gap,
    )
    return assemble(d, main_wing, hstab)


def assemble(d: Mace2Design, main_wing: SolarWing, hstab: SolarWing) -> Mace2:
    """The aircraft with these surfaces, and d's fins, tail arm, bodies, mass and
    propulsion. build() sizes the surfaces from cell counts; mace2_as_built.py
    from the measured dimensions."""
    wing_airfoil, tail_airfoil = _airfoils()
    fin = Wing(
        "fin",
        g.PZ(d.fin_height),
        [
            WingPanel.trapz_crct(
                d.fin_height,
                d.fin_chord,
                d.fin_chord,
                sym=False,
                dihedral=-np.pi / 2,
                airfoils={0: tail_airfoil},
            )
        ],
    ).set_control(ControlSurface("rudder", 0.3, 0.3, sdup=1.0))
    tail = Wings(
        g.P0(),
        [
            replace(hstab.wing, offset=g.PZ(d.fin_height)).set_control(
                ControlSurface("elevator", 0.3, 0.3, sdup=1.0)
            ),
            replace(fin, offset=fin.offset + g.PY(hstab.wing.b / 2)),
            replace(fin, offset=fin.offset + g.PY(-hstab.wing.b / 2)),
        ],
    )
    aircraft = Aircraft(
        "MACE2",
        [
            Wings(g.PX(0.4), [main_wing.wing]),
            replace(tail, offset=g.Point(d.tail_arm, 0, 0)),
        ],
        mace2_drag_items(
            main_wing,
            hstab,
            fin,
            wing_airfoil,
            tail_airfoil,
            pod=(d.pod_length, d.pod_diameter),
            boom=(d.tail_arm, d.boom_diameter),
        ),
        ref_wing=0,
        reference_point=g.PX(0.5),
        mass=g.Mass.point(d.mass),
        propulsion=propulsion(d),
    )
    return Mace2(d, aircraft, main_wing, hstab, fin)


# Bands as fractions of the likely value. The prop's are the defaults of
# MomentumPropeller (0.68, 0.80, 0.84); the motor's, 0.80-0.88 around 0.85, is
# a placeholder until the motor is chosen (docs/plans/propulsion-model.md).
PROP_BAND = (0.85, 1.0, 1.05)
MOTOR_BAND = (0.80 / 0.85, 1.0, 0.88 / 0.85)


def propulsion(d: Mace2Design) -> PropulsionSystem:
    """The preliminary-design propulsion (momentum prop, fixed motor
    efficiency) unless d.prop_table names an APC table."""
    if d.prop_table:
        prop = TablePropeller.load(d.prop_table)
    else:
        k = d.prop_profile_efficiency
        prop = MomentumPropeller(
            d.prop_diameter_in * INCH,
            d.prop_pitch_in * INCH,
            profile_efficiency=tuple(min(k * f, 0.95) for f in PROP_BAND),
        )
    e = d.motor_efficiency
    motor = FactorMotor(e, factor_range=tuple(min(e * f, 0.98) for f in MOTOR_BAND))
    return PropulsionSystem(propeller=prop, motor=motor, n=1)


def _code_hash() -> str:
    """A hash of the acdesign sources and this folder's builder, so the cache
    misses when the drag model changes."""
    h = hashlib.sha1()
    src = Path(acdesign.__file__).parent
    for f in sorted([*src.rglob("*.py"), HERE / "mace2_design.py", HERE / "mace2_drag.py"]):
        h.update(f.read_bytes())
    return h.hexdigest()


def sweep_key(m: Mace2) -> str:
    """Cache key: the aero fields, the AVL input at the first speed (geometry,
    lift slopes) and the code."""
    with TemporaryDirectory() as ws:
        avl = "\n".join(m.aircraft.dump_avl(m.atm, m.design.u_min, ws))
    payload = json.dumps(m.design.aero_key(), sort_keys=True) + avl + _code_hash()
    return hashlib.sha1(payload.encode()).hexdigest()[:16]


def cached_sweep(m: Mace2) -> pd.DataFrame | None:
    f = CACHE / sweep_key(m) / "sweep.csv"
    return pd.read_csv(f) if f.exists() else None


def speeds(d: Mace2Design) -> np.ndarray:
    return np.arange(d.u_min, d.u_max + d.u_step / 2, d.u_step)


def sweep(m: Mace2, progress=None, workers: int | None = None) -> pd.DataFrame:
    """The airspeed sweep at the design altitude, from the cache or from AVL.

    Each speed runs in its own AVL workspace, several at a time. progress, if
    given, is called with no arguments as each speed finishes.
    """
    key = sweep_key(m)
    folder = CACHE / key
    f = folder / "sweep.csv"
    if f.exists():
        return pd.read_csv(f)
    us = speeds(m.design)
    workers = workers or min(len(us), os.cpu_count() or 1)

    def point(u):
        name = f"u_{u:05.2f}".replace(".", "p")
        return m.aircraft.calculate_design_point(m.atm, float(u), 1.0, name, folder / name)

    rows = []
    with ThreadPoolExecutor(workers) as pool:
        for fut in as_completed([pool.submit(point, u) for u in us]):
            rows.append(fut.result())
            if progress:
                progress()
    results = pd.DataFrame(rows).sort_values("u").reset_index(drop=True)
    results.to_csv(f, index=False)
    (folder / "design.json").write_text(json.dumps(m.design.aero_key(), indent=1))
    return results


_FAST_SWEEPS: dict[str, pd.DataFrame] = {}


def fast_sweep(m: Mace2) -> pd.DataFrame:
    """The airspeed sweep from the fast linear model (Aircraft.fast_airspeed_sweep):
    sweep()'s columns in about a second, kept in memory for this process by the
    aero fields."""
    d = m.design
    key = json.dumps(d.aero_key(), sort_keys=True)
    if key not in _FAST_SWEEPS:
        with TemporaryDirectory() as ws:
            _FAST_SWEEPS[key] = m.aircraft.fast_airspeed_sweep(
                m.atm, d.u_min, d.u_max, d.u_step, avl_workspace=ws
            )
    return _FAST_SWEEPS[key].copy()


def with_power(m: Mace2, results: pd.DataFrame) -> pd.DataFrame:
    """The sweep with power and its band (PropulsionSystem.power_band)
    recomputed for the design's propulsion (NaN where the drag is NaN)."""
    atm, prop, S = m.atm, propulsion(m.design), m.aircraft.S
    rows = []
    for u, cd, lo, hi in zip(results.u, results.cd, results.cd_low, results.cd_high):
        qs = 0.5 * atm.rho * u**2 * S
        rows.append(prop.power_band(atm, u, qs * cd, qs * lo, qs * hi))
    band = pd.DataFrame(rows, index=results.index)
    return results.drop(columns=[c for c in band.columns if c in results]).join(band)


def _combine(x, a, b):
    """x moved by the root-sum-square of a - x and b - x, in the direction
    they move it (bools: all of them). Used for figures from runs at one end of
    the drag range (a) and one end of the propulsion range (b)."""
    if isinstance(x, dict):
        return {k: _combine(v, a.get(k, np.nan), b.get(k, np.nan)) for k, v in x.items()}
    if isinstance(x, (bool, np.bool_)):
        return bool(x and a and b)
    if not isinstance(x, (int, float, np.number)):
        return x
    if not np.isfinite([x, a, b]).all():
        return next((v for v in (a, b) if not np.isfinite(v)), x)
    da, db = a - x, b - x
    return float(x + np.sign(da + db) * np.hypot(da, db))


def mission(m: Mace2, results: pd.DataFrame) -> dict:
    """assess_solar_performance for the likely drag and propulsion and both
    ends of their combined range, as {"likely": ..., "low": ..., "high": ...,
    "log": printed text}. "low" is the low-power end (more speed and
    endurance): each figure there is the likely one moved by the root-sum-square
    of its changes at the low-drag end and at the efficient propulsion end, and
    "high" likewise. The runs at each end are under "runs"."""
    d = m.design
    results = with_power(m, results)
    aircraft = replace(m.aircraft, propulsion=propulsion(d))
    runs = {}
    log = io.StringIO()
    cases = {  # name: (power column, cd column, propulsion end)
        "likely": ("power", "cd", "likely"),
        "drag_low": ("power_drag_low", "cd_low", "likely"),
        "drag_high": ("power_drag_high", "cd_high", "likely"),
        "prop_low": ("power_prop_low", "cd", "low"),
        "prop_high": ("power_prop_high", "cd", "high"),
    }
    for name, (power, cd, end) in cases.items():
        r = results.assign(power=results[power], cd=results[cd])
        buf = log if name == "likely" else io.StringIO()
        with contextlib.redirect_stdout(buf):
            runs[name] = assess_solar_performance(
                r,
                aircraft,
                m.npanels,
                cell_power=d.cell_power,
                battery_capacity=d.battery_capacity,
                battery_cells=d.battery_cells,
                altitude=d.altitude,
                climb_height=d.climb_height,
                climb_time=d.climb_time_min * 60,
                propulsion_end=end,
            )
    likely = runs["likely"]
    return {
        "likely": likely,
        "low": _combine(likely, runs["drag_low"], runs["prop_low"]),
        "high": _combine(likely, runs["drag_high"], runs["prop_high"]),
        "runs": runs,
        "log": log.getvalue(),
    }


def design_fields() -> list[str]:
    return [f.name for f in fields(Mace2Design)]


def planform(m: Mace2, colour: str = "#1f6fb4"):
    """Top view of the aircraft: span across, x aft down the page, with the
    solar cells, booms, pod and fins."""
    import plotly.graph_objects as go

    from acdesign.solar_wing import pw

    d = m.design
    fig = go.Figure()

    def outline(sw: SolarWing, x0: float, name: str):
        y = np.linspace(0, 1, 60)
        yb = y * sw.wing.b / 2
        le, te = sw.wing.le(y) + x0, sw.wing.le(y) + sw.wing.C(y) + x0
        xs = np.concatenate([yb, yb[::-1], -yb, -yb[::-1]])
        ys = np.concatenate([le, te[::-1], le, te[::-1]])
        # two halves, one polygon each
        n = len(y)
        for half in (slice(0, 2 * n), slice(2 * n, 4 * n)):
            fig.add_trace(go.Scatter(
                x=xs[half], y=ys[half], fill="toself", mode="lines", name=name,
                fillcolor="rgba(160,160,160,0.25)", line=dict(color="#555", width=1),
                hoverinfo="skip", showlegend=False,
            ))
        cx, cy = [], []
        for c, s in SolarWing.place_panels(sw.wing, sw.flap_w, sw.aileron_w, sw.gap, sw.chord_gap):
            for side in (1, -1):
                y0, y1 = sorted((side * s, side * (s + pw)))
                cx += [y0, y1, y1, y0, y0, None]
                cy += [c + x0, c + x0, c + pw + x0, c + pw + x0, c + x0, None]
        fig.add_trace(go.Scatter(
            x=cx, y=cy, fill="toself", mode="lines", name=f"{name} cells",
            fillcolor=colour, opacity=0.75, line=dict(color="white", width=0.5),
            hoverinfo="skip", showlegend=False,
        ))

    wing_x = 0.4  # wing leading edge, as in build()
    c0 = m.main_wing.wing.C(0)
    boom_y = m.hstab.wing.b / 2
    tail_c = m.hstab.wing.C(0)
    for side in (1, -1):  # booms and fins
        fig.add_trace(go.Scatter(
            x=[side * boom_y] * 2, y=[wing_x, d.tail_arm + tail_c], mode="lines",
            line=dict(color="#333", width=4), hoverinfo="skip", showlegend=False,
        ))
        fig.add_trace(go.Scatter(
            x=[side * boom_y] * 2, y=[d.tail_arm, d.tail_arm + d.fin_chord], mode="lines",
            line=dict(color="#c0392b", width=7), hoverinfo="skip", showlegend=False,
        ))
    pod_mid = wing_x + c0 / 2
    pod = (d.pod_length / 2, d.pod_diameter / 2)
    fig.add_trace(go.Scatter(
        x=[-pod[1], pod[1], pod[1], -pod[1], -pod[1]],
        y=[pod_mid - pod[0], pod_mid - pod[0], pod_mid + pod[0], pod_mid + pod[0], pod_mid - pod[0]],
        fill="toself", mode="lines", fillcolor="rgba(60,60,60,0.6)", line=dict(color="#333"),
        hoverinfo="skip", showlegend=False,
    ))
    outline(m.main_wing, wing_x, "Wing")
    outline(m.hstab, d.tail_arm, "Tailplane")
    half = max(m.main_wing.wing.b / 2, boom_y) * 1.03
    fig.update_xaxes(range=[-half, half], title_text="span (m)", zeroline=False)
    fig.update_yaxes(autorange="reversed", scaleanchor="x", title_text="x aft (m)", zeroline=False)
    fig.update_layout(
        template="plotly_white", height=330, margin=dict(l=10, r=10, t=30, b=10),
        title=dict(
            text=f"{m.main_wing.npanels} wing + {m.hstab.npanels} tail cells, red: fins",
            font=dict(size=13),
        ),
    )
    return fig
