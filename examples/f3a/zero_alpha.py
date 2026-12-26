"""Can the box biplane fly F3A at zero alpha and beta?

Flap, elevator, side flap and rudder angles for a load factor and airspeed, the hinge
moments, the drag of opposed flaps on a downline, and the centre of gravity. AVL is
linear, so one run per control gives every flight condition by superposition; each
wing's flap angle is then corrected with XFOIL polars (flapped_section.csv) at the
local angle of attack. Findings: docs/f3a_zero_alpha.md.

Run from anywhere: python examples/f3a/zero_alpha.py
"""

from dataclasses import dataclass
from pathlib import Path

import numpy as np
import pandas as pd
from box_kite import box_kite
from scipy.interpolate import RegularGridInterpolator

from acdesign.aircraft.wing_panel import COARSE
from acdesign.avl.avl_runner import run_avl
from acdesign.avl.parse_avl_output import parse_strip_force_df, parse_total_forces
from acdesign.environment import avl_workspace

RHO, MU, G = 1.225, 1.8e-5, 9.81
FORCES = ["CZtot", "CYtot", "Cltot", "Cmtot", "Cntot", "CDff"]
WS = avl_workspace() / "zero_alpha"


# ---------------------------------------------------------------- AVL


def avl_cases(ac, cases: dict[str, dict[str, float]], ws: Path = WS):
    """Total forces (a column per case), strip cls (likewise) and the strips. A case
    maps AVL variables (a, b, r, p, y or a control name) to a value (degrees, or
    pb/2V, qc/2V, rb/2V); the rest are zero."""
    ws = avl_workspace(ws)
    (ws / "geom.avl").write_text("\n".join(ac.dump_avl(workspace=ws, panelling=COARSE)))
    for old in ws.glob("*.out"):
        old.unlink()
    variables = {v: v for v in "abrpy"} | {k: d.lower() for k, d in ac.controls.items()}
    commands = ["load geom.avl", "oper"]
    for case, values in cases.items():
        commands += [f"{v} {v} {values.get(k, 0)}" for k, v in variables.items()]
        commands += ["x", f"ft {case}_t.out", f"fs {case}_s.out"]
    run_avl([*commands, "", "QUIT"], ws)
    totals = {c: parse_total_forces(ws / f"{c}_t.out") for c in cases}
    strips = {c: parse_strip_force_df(ws / f"{c}_s.out") for c in cases}
    return (
        pd.DataFrame({c: {k: t[k] for k in FORCES} for c, t in totals.items()}),
        pd.DataFrame({c: s.cl for c, s in strips.items()}),
        next(iter(strips.values()))[["surface", "Chord", "Area"]],
    )


@dataclass
class Linear:
    """Force and strip cl derivatives, per radian or per unit pb/2V, qc/2V, rb/2V."""

    ac: object
    d: pd.DataFrame
    cl: pd.DataFrame
    strips: pd.DataFrame

    @classmethod
    def build(cls, ac, ws: Path = WS):
        steps = {"a": 2.0, "b": 2.0, "r": 0.01, "p": 0.005, "y": 0.01} | dict.fromkeys(ac.controls, 5.0)
        d, cl, strips = avl_cases(ac, {k: {k: v} for k, v in steps.items()}, ws)
        unit = pd.Series({k: v if k in "rpy" else np.radians(v) for k, v in steps.items()})
        d, cl = d / unit, cl / unit
        for pair, name in ((("bflap", "tflap"), "flap"), (("belev", "telev"), "elevator"),
                           (("rsfla", "lsfla"), "sflap"), (("rrudd", "lrudd"), "rudder")):  # fmt: skip
            if pair[0] in d:
                d[name], cl[name] = d[list(pair)].sum(axis=1), cl[list(pair)].sum(axis=1)
        return cls(ac, d, cl, strips)

    @property
    def neutral_point(self) -> float:
        return self.ac.reference_point.x[0] + self.cref * self.d.a.Cmtot / self.d.a.CZtot

    @property
    def cref(self) -> float:
        return self.ac.components[0].C

    def pull(self, n: float, V: float, loop: bool, mix: float | None = None):
        """CL and radians for load factor n: flap and elevator at zero alpha, or with
        elevator fixed at mix * flap, flap and the alpha that leaves. In a loop the
        model also pitches, taken at the bottom, where n - 1 curves the path."""
        CL = n * self.ac.mass.m[0] * G / (0.5 * RHO * V**2 * self.ac.S)
        rate = (n - 1) * G * self.cref / (2 * V**2) if loop else 0.0
        d = self.d
        if mix is None:
            a, b = d.flap, d.elevator
        else:
            a, b = d.flap + mix * d.elevator, d.a
        A = [[-a.CZtot, -b.CZtot], [a.Cmtot, b.Cmtot]]
        x, y = np.linalg.solve(A, [CL + d.p.CZtot * rate, -d.p.Cmtot * rate])
        cl = self.cl.flap * x + (self.cl.elevator * y if mix is None else 0) + self.cl.p * rate
        return CL, x, y, cl

    def knife(self, n: float, V: float, loop: bool = False):
        """CY, side flap and rudder (radians) for side load factor n at zero beta. In a
        knife-edge loop the model also yaws, as pull does in pitch."""
        CY = n * self.ac.mass.m[0] * G / (0.5 * RHO * V**2 * self.ac.S)
        d = self.d
        rate = (n - 1) * G * self.ac.b / (2 * V**2) if loop else 0.0
        A = [[d.sflap.CYtot, d.rudder.CYtot], [d.sflap.Cntot, d.rudder.Cntot]]
        x, y = np.linalg.solve(A, [CY - d.y.CYtot * rate, -d.y.Cntot * rate])
        return CY, x, y, self.cl.sflap * x + self.cl.rudder * y + self.cl.y * rate


# ---------------------------------------------------------------- flapped section


class Section:
    """The polars on an even grid of alpha and deflection, linear in between and in flap
    chord and Re, and held at the ends of both.

    XFOIL stops converging at negative alpha with a lot of flap. Beyond its last point
    cl carries on at 0.11 per degree, the attached slope, which is on the low side for a
    separated flap, and cd and ch are held. covered says where no extension was needed."""

    ALPHA = np.arange(-12, 6.1, 0.5)

    def __init__(self):
        p = pd.read_csv(Path(__file__).parent / "flapped_section.csv")
        self.fits = {}
        for (cf, re), t in p.groupby(["cf", "re"]):
            grids = {c: [] for c in ("cl", "cd", "ch", "covered")}
            for _, polar in t.groupby("delta"):
                a = polar.alpha.to_numpy()
                for c in ("cl", "cd", "ch"):
                    grids[c].append(np.interp(self.ALPHA, a, polar[c]))
                outside = self.ALPHA - np.clip(self.ALPHA, a.min(), a.max())
                grids["cl"][-1] = grids["cl"][-1] + 0.11 * outside
                grids["covered"].append((outside == 0).astype(float))
            deltas = np.sort(t.delta.unique())
            for c, grid in grids.items():
                self.fits[cf, re, c] = RegularGridInterpolator((deltas, self.ALPHA), np.array(grid))

    def __call__(self, c, cf, re, alpha, delta):
        alpha = np.clip(alpha, self.ALPHA[0], self.ALPHA[-1])
        lower = 0.3 if cf <= 0.4 else 0.4
        u = (np.clip(cf, 0.3, 0.5) - lower) / 0.1
        v = (np.clip(re, 2e5, 4e5) - 2e5) / 2e5
        f = lambda cf, re: self.fits[round(cf, 1), re, c]((delta, alpha))  # noqa: E731
        return (1 - u) * ((1 - v) * f(lower, 200000) + v * f(lower, 400000)) + u * (
            (1 - v) * f(lower + 0.1, 200000) + v * f(lower + 0.1, 400000)
        )


SECTION = Section()


def thin_flap_slope(cf: float) -> float:
    """Inviscid section cl per radian of flap."""
    t = np.arccos(1 - 2 * (1 - cf))
    return 2 * (np.pi - t + np.sin(t))


def real_flap(lin: Linear, cl: pd.Series, panels: tuple[str, ...], delta: float, cf: float, V: float):
    """Deflection (degrees) at which the real section gives these panels the lift AVL
    needs from delta (radians), and their total hinge moment (N m). NaN when 40 degrees
    is not enough."""
    use = lin.strips.surface.str.startswith(panels)
    c, area = lin.strips.Chord[use].to_numpy(), lin.strips.Area[use].to_numpy()
    sign = np.sign(delta)
    cl = cl[use].to_numpy() * sign
    alpha = np.degrees((cl - thin_flap_slope(cf) * delta * sign) / (2 * np.pi))
    re = RHO * V * c / MU
    grid = np.linspace(0, 40, 161)
    lift = np.array([(SECTION("cl", cf, re, alpha, np.full_like(c, x)) * area).sum() for x in grid])
    need = (cl * area).sum()
    if lift.max() < need:
        return np.nan, np.nan
    real = np.interp(need, np.maximum.accumulate(lift), grid)
    ch = SECTION("ch", cf, re, alpha, np.full_like(c, real))
    return real, (ch * 0.5 * RHO * V**2 * c * area).sum()


# ---------------------------------------------------------------- downline braking


def flap_drag(delta: float, cf: float) -> tuple[float, float]:
    """Section drag added by a plain flap, two estimates: XFOIL (which tends to read low
    once the flow separates, and has no data past 40 degrees) and the empirical
    1.7 (cf/c)^1.38 sin^2(delta), used alone past 40."""
    fit = 1.7 * cf**1.38 * np.sin(np.radians(delta)) ** 2
    if delta > 40:
        return fit, fit
    return float(SECTION("cd", cf, 4e5, 0.0, delta) - SECTION("cd", cf, 4e5, 0.0, 0.0)), fit


CLEAN_CDA = 0.025  # m^2: sections at cd 0.008 (0.015) plus an assumed 0.010 for bodies


def braking(
    lin: Linear,
    deltas=(20, 30, 40, 50, 60),
    f: dict[str, float] = {"wing": 0.3, "side": 0.4},  # noqa: B006
    wing_panels: tuple[str, ...] = ("btm_wing", "top_wing"),
    clean_cda: float = CLEAN_CDA,
):
    """Terminal speed straight down, no propeller, with top flap up and bottom flap
    down, and the side flaps opposed likewise. Lift past 40 degrees is held at its 40
    degree value for the induced drag. f is the flap chord fractions, wing_panels the
    wing panels that carry flaps."""
    cases = {}
    for delta in deltas:
        eff = {k: np.degrees(SECTION("cl", cf, 4e5, 0.0, min(delta, 40)) / thin_flap_slope(cf)) for k, cf in f.items()}
        side = {"rsfla": eff["side"], "lsfla": -eff["side"]}
        wing = {"tflap": -eff["wing"], "bflap": eff["wing"]}
        cases[f"side_{delta}"], cases[f"all_{delta}"] = side, side | wing
        cases[f"wing_{delta}"] = wing
    forces, _, strips = avl_cases(lin.ac, cases)
    s_side = strips.Area[strips.surface.str.startswith(("right_wing", "left_wing"))].sum()
    s_wing = strips.Area[strips.surface.str.startswith(wing_panels)].sum()
    rows = []
    for case in cases:
        which, delta = case.split("_")
        delta = int(delta)
        profile = np.zeros(2)
        if which in ("side", "all"):
            profile += s_side * np.array(flap_drag(delta, f["side"]))
        if which in ("wing", "all"):
            profile += s_wing * np.array(flap_drag(delta, f["wing"]))
        induced = forces[case].CDff * lin.ac.S
        total = clean_cda + induced + profile
        V = np.sqrt(2 * lin.ac.mass.m[0] * G / RHO / total)
        rows.append(dict(flaps=which, delta=delta, induced=induced, profile_low=profile.min(),
                         profile_high=profile.max(), V_slow=V.min(), V_fast=V.max(),
                         trim_Cm=forces[case].Cmtot))  # fmt: skip
    return pd.DataFrame(rows).sort_values(["flaps", "delta"])


# ---------------------------------------------------------------- centre of gravity

# name: (kg, x in m from the nose, moves with the wing). Every mass is an estimate.
COMMON = {
    "wings": (0.70, 0.54, True),
    "side wings": (0.35, 0.55, True),
    "wing servos (6)": (0.27, 0.60, True),
    "box tail": (0.25, 1.90, False),
    "tail servos (4)": (0.12, 1.85, False),
    "booms or fuselage aft": (0.30, 1.30, False),
    "fuselage pod": (0.40, 0.40, False),
    "ESC": (0.12, 0.30, False),
    "receiver and pack": (0.10, 0.20, False),
    "undercarriage": (0.15, 0.50, True),
    "sundries": (0.34, 0.50, False),
}
BATTERY = 1.2
PUSHER = {"motor": (0.60, 0.80, True), "propeller": (0.10, 0.88, True)}
TRACTOR = {"motor": (0.60, 0.06, False), "propeller": (0.10, 0.01, False)}


def balance(drive: dict, wing_x: float, battery_x: float) -> tuple[float, float]:
    """(mass, CG x) with the battery's middle at battery_x."""
    items = [(m, x + (wing_x - 0.4) * moves) for m, x, moves in (COMMON | drive).values()]
    items.append((BATTERY, battery_x))
    mass = sum(m for m, _ in items)
    return mass, sum(m * x for m, x in items) / mass


# ---------------------------------------------------------------- report


INNER = ("btm_wing_panel_0", "top_wing_panel_0")
OUTER = ("btm_wing_panel_1", "top_wing_panel_1")
LEVEL = [(1, 15), (1, 20), (1, 25), (1, 30)]
LOOPS = [(2, 25), (3, 25), (3, 30), (4, 35), (5, 30), (3, 20)]


def main():
    show = lambda title, rows: print(f"\n{title}\n{pd.DataFrame(rows).round(2).to_string(index=False)}")  # noqa: E731
    deg = np.degrees
    inner, full = (Linear.build(box_kite(outer_control=c, split_controls=True)) for c in ("aileron", "flap"))

    for title, lin in (("Flaps on the inner 0.5 m only", inner), ("Full span flaps (flaperons)", full)):
        level = lin.pull(1, 20, False)
        mix = level[2] / level[1]
        rows = []
        for n, V in LEVEL + LOOPS:
            loop = (n, V) in LOOPS
            CL, flap, elev, cl = lin.pull(n, V, loop)
            real, hm = real_flap(lin, cl, INNER, flap, 0.3, V)
            row = dict(n=n, V=V, CL=CL, flap_avl=deg(flap), elev=deg(elev), flap_inner=real, hinge_inner_each=hm / 2)
            if lin is full:
                real, hm = real_flap(lin, cl, OUTER, flap, 0.34, V)
                row |= dict(flap_outer=real, hinge_outer_each=hm / 4)
            row["alpha_if_mixed_for_level"] = deg(lin.pull(n, V, loop, mix)[2])
            row["alpha_if_elev_fixed"] = deg(lin.pull(n, V, loop, 0.0)[2])
            rows.append(row)
        show(f"{title} (neutral point {lin.neutral_point:.3f} m)", rows)

    rows = []
    for n, V in [(1, 15), (1, 20), (1, 25), (1, 30), (2, 30)]:
        CY, sflap, rudder, cl = full.knife(n, V)
        real, hm = real_flap(full, cl, ("right_wing",), sflap, 0.4, V)
        rows.append(dict(n=n, V=V, CY=CY, sflap_avl=deg(sflap), sflap=real, rudder=deg(rudder), hinge_each=hm))
    show("Knife edge, side flaps", rows)

    ail = inner.d.baile + inner.d.taile
    roll = -ail.Cltot / inner.d.r.Cltot * np.radians(10) * 2 * 30 / inner.ac.b
    print(f"\nRoll rate at 30 m/s with 10 degrees of aileron: {abs(deg(roll)):.0f} deg/s")

    show("Opposed flaps on a vertical downline", braking(full).round(3))

    rows = []
    for V in (25, 30):
        for delta in (30, 40):
            q = 0.5 * RHO * V**2
            rows.append(dict(V=V, delta=delta,
                             inner_each=SECTION("ch", 0.3, 4e5, 0, delta) * q * 0.3**2 * 0.5,
                             outer_each=SECTION("ch", 0.34, 3e5, 0, delta) * q * 0.75 * (0.3**2 + 0.3 * 0.15 + 0.15**2) / 3,
                             side_each=SECTION("ch", 0.4, 4e5, 0, delta) * q * 0.8 * 0.33**2))  # fmt: skip
    show("Hinge moments while braking (N m)", rows)

    rows = []
    for wing_x in (0.4, 0.5, 0.55):
        np_x = Linear.build(box_kite("flap", True, wing_x=wing_x, cg_x=wing_x + 0.1)).neutral_point
        for name, drive in (("pusher", PUSHER), ("tractor", TRACTOR)):
            mass, cg = balance(drive, wing_x, 0.12)
            rows.append(dict(drive=name, wing_x=wing_x, mass=mass, cg_battery_at_nose=cg, neutral_point=np_x,
                             margin_pct_chord=100 * (np_x - cg) / full.cref,
                             battery_x_for_15pct=0.12 + (np_x - 0.15 * full.cref - cg) * mass / BATTERY))  # fmt: skip
    show("Centre of gravity (battery middle 0.12 m from the nose)", rows)


if __name__ == "__main__":
    main()
