"""Where MACE0's performance gap comes from, and which correction carries over.

Backs docs/plans/mace0-performance-gap.md. Uses only what is in the repository:
APC's tables, the committed sweeps and the published figures of the fitted
flight model. No flight logs.

1. The constants of propeller.PitchPropeller: fitted to the three APC tables,
   and the error on each prop when it is left out of the fit.
2. MACE0's level-flight power, term by term, against the flight-fitted model.
3. The MACE2 options with the same prop model.
4. Made-up flights of a MACE0 whose props and motors are known: the corrections
   fitted to them, then used to predict the power of a MACE2 at 6000 m.

    uv run python docs/review_scripts/prop_light_load.py     (about 20 s)
"""

from pathlib import Path

import numpy as np
import pandas as pd
from loguru import logger
from scipy.optimize import least_squares

from acdesign.atmosphere import Atmosphere
from acdesign.performance import propeller as pr
from acdesign.performance.fit import propulsion_from_powered
from acdesign.performance.model import G, MomentumPropulsion, PitchPropulsion, QuadraticPolar
from acdesign.performance.propeller import INCH, MomentumPropeller, PitchPropeller, TablePropeller
from acdesign.performance.propulsion import DCMotor

SOLAR = Path(__file__).parents[2] / "examples" / "solar_plane"
SL, KENYA, HIGH = (Atmosphere.alt(h) for h in (0, 1800, 6000))
APC = {name: (TablePropeller.load(name), pitch * INCH) for name, pitch in (("12x6E", 6), ("16x10E", 10), ("21x13E", 13))}
AVIONICS = 12.0  # W on the propulsion batteries with the motor off, measured on MACE0

# MACE0 and the flight model fitted to its logs (docs/plans/mission-model.md, 2026-12-15)
MASS, S0, CHORD, D0, P0 = 4.5, 1.2852868, 0.2594, 12 * INCH, 6 * INCH
FLOWN_POLAR = QuadraticPolar(0.0159, 0.0254)
FLOWN = MomentumPropulsion(2, D0, 0.49, 48.0, AVIONICS)


# --- 1. the prop constants -----------------------------------------------------------


def apc_points() -> pd.DataFrame:
    V, tc = np.meshgrid(np.arange(10, 31, 2.0), [0.015, 0.03, 0.05, 0.08, 0.12, 0.2, 0.35, 0.6, 1.0, 1.6, 2.2])
    V, tc, out = V.ravel(), tc.ravel(), []
    for name, (prop, pitch) in APC.items():
        for atm in (SL, Atmosphere.alt(3000), HIGH):
            T = tc * atm.rho * V**2 * prop.diameter**2
            op = prop.operate(T, V, atm)
            out.append(pd.DataFrame(dict(name=name, D=prop.diameter, pitch=pitch, rho=atm.rho, mu=atm.mu, V=V, T=T, tc=tc,
                                         P=op["shaft_power"], n=op["rpm"] / 60)))  # fmt: skip
    d = pd.concat(out, ignore_index=True).dropna()
    return d[np.pi * d.n * d.D < 200].reset_index(drop=True)  # tip speed, m/s


def model_errors(d: pd.DataFrame, c) -> tuple[np.ndarray, np.ndarray]:
    """log(model / table) of the rpm and the power, with constants c."""
    old = pr.CT_SLOPE, pr.J0_PER_PITCH, pr.BLADE_CP, pr.BLADE_RE_EXPONENT
    pr.CT_SLOPE, pr.J0_PER_PITCH, pr.BLADE_CP, pr.BLADE_RE_EXPONENT = c
    try:
        n = pr.pitch_prop_rps(d["T"], d.V, d.rho, d.D, d.pitch)
        P = pr.pitch_prop_power(d["T"], d.V, d.rho, d.mu, d.D, d.pitch)
    finally:
        pr.CT_SLOPE, pr.J0_PER_PITCH, pr.BLADE_CP, pr.BLADE_RE_EXPONENT = old
    return np.log(n / d.n).to_numpy(), np.log(P / d.P).to_numpy()


def fit_constants(d: pd.DataFrame) -> np.ndarray:
    a = least_squares(lambda x: model_errors(d, [*x, 0.016, -0.45])[0], [0.17, 1.26]).x
    b = least_squares(lambda x: model_errors(d, [*a, *x])[1], [0.01, -0.4]).x
    return np.r_[a, b]


def rms(x):
    return float(np.sqrt(np.mean(np.square(x))))


def constants():
    d = apc_points()
    c = fit_constants(d)
    en, ep = model_errors(d, c)
    print(f"Ct slope, J0 per pitch/D, blade Cp, Re exponent: {c.round(4)} ({len(d)} points)")
    print(f"power {rms(ep):.3f} rms, {abs(ep).max():.3f} worst; rpm {rms(en):.3f} rms, {abs(en).max():.3f} worst")
    for name in APC:
        out = d.name == name
        e = model_errors(d[out], fit_constants(d[~out]))[1]
        print(f"  {name} left out of the fit: its power {rms(e):.3f} rms, {abs(e).max():.3f} worst")
    d["old"] = d["T"] * (d.V + (-d.V + np.sqrt(d.V**2 + 8 * d["T"] / (d.rho * np.pi * d.D**2))) / 2) / 0.8 / d.P
    d["new"] = np.exp(model_errors(d, c)[1])
    d["eta"] = d["T"] * d.V / d.P
    print("\nBy loading T / (rho V^2 D^2): APC efficiency, and model / APC power (old = MomentumPropeller)")
    print(d.groupby(["tc", "name"])[["eta", "old", "new"]].median().unstack().round(2).to_string())


# --- 2. MACE0 -----------------------------------------------------------------------


def motor(rated_power, volts, krpm, no_load, copper) -> DCMotor:
    """A motor from its losses at rated power: no_load is I0 over the rated
    current, copper the voltage drop over the rated voltage."""
    amps = rated_power / volts
    return DCMotor(krpm * 1000 / volts / (1 - copper), copper * volts / amps, no_load * amps)


def mace0():
    u = np.array([12.0, 14, 16, 18, 20, 22])
    sweep = pd.read_csv(SOLAR / "mace0" / "airspeed_sweep_sl.csv").set_index("u")
    motors = [motor(300, 14.8, 10, a, b) for a in (0.02, 0.04, 0.06) for b in (0.05, 0.10, 0.15)]
    measured = {}
    drags = {"predicted drag": sweep.cd.reindex(u).to_numpy(), "drag fitted to the glides": None}
    q = 0.5 * SL.rho * u**2 * S0
    flown_drag = q * FLOWN_POLAR.cd(MASS * G / q, 2e5)
    flown = FLOWN.power(flown_drag, u, SL.rho)[0]
    for label, cd in drags.items():
        T = flown_drag if cd is None else q * cd
        old = 2 * MomentumPropeller(D0, P0).operate(T / 2, u, SL)["shaft_power"] / 0.85
        op = PitchPropeller(D0, P0).operate(T / 2, u, SL)
        prop = 2 * op["shaft_power"] / 0.85
        full = np.array([2 * m.operate(op["rpm"], op["torque"], op["shaft_power"])["power"] for m in motors]) + AVIONICS
        apc = 2 * APC["12x6E"][0].operate(T / 2, u, SL)["shaft_power"] / 0.85
        mid = np.median(full, axis=0)
        measured[label] = pd.DataFrame(dict(
            V=u, thrust=T, today=old, prop=prop, apc_table=apc, prop_elec=prop + AVIONICS, plus_motor=mid,
            motor_low=full.min(0), motor_high=full.max(0), flown=flown, gap_closed=(mid - old) / (flown - old),
            closed_no_motor=(prop + AVIONICS - old) / (flown - old), eta=T * u / mid,
        ))  # fmt: skip
        print(f"\nMACE0 level flight at sea level, {label}: battery power (W)")
        print(measured[label].round(2).to_string(index=False))


def mace2():
    """What the pitch prop does to the MACE2 options' power (6000 m, motor 0.85)."""
    print("\nMACE2 at 6000 m: battery power (W) today and with the pitch prop, 12 W of electronics and one factor")
    rows = []
    for option, (S, D, p, T_climb, V_climb) in {1: (2.18, 16, 10, 21.8, 11), 2: (2.79, 21, 12, 26.9, 12), 3: (2.38, 16, 10, 25.0, 12)}.items():
        cd = pd.read_csv(SOLAR / "mace2" / f"mace2_option{option}.csv").set_index("u").cd
        V = np.array([14.0, 16, 20, 24, 30])
        T = np.r_[0.5 * HIGH.rho * V**2 * S * cd.reindex(V).to_numpy(), T_climb]
        V = np.r_[V, V_climb]
        today = MomentumPropeller(D * INCH).operate(T, V, HIGH)["shaft_power"] / 0.85
        new = PitchPropeller(D * INCH, p * INCH).operate(T, V, HIGH)["shaft_power"] / 0.85
        rows.append(pd.DataFrame(dict(option=option, V=V, thrust=T, today=today, loading=T / (HIGH.rho * V**2 * (D * INCH) ** 2),
                                      prop=new / today, factor_1_0=(new + AVIONICS) / today, factor_1_3=(1.3 * new + AVIONICS) / today)))  # fmt: skip
    print(pd.concat(rows).round(2).to_string(index=False))


# --- 4. which correction carries over --------------------------------------------------


def truth(name, n, mot, cp_factor, T, V, atm):
    """Battery power with the APC table, its Cp times cp_factor, and a DC motor."""
    op = APC[name][0].operate(np.asarray(T) / n, V, atm)
    return n * mot.operate(op["rpm"], op["torque"] * cp_factor, op["shaft_power"] * cp_factor)["power"] + AVIONICS


def transfer(n_flights=200, seed=1):
    rng = np.random.default_rng(seed)
    V2 = np.array([14.0, 16, 20, 24, 30])
    cd = pd.read_csv(SOLAR / "mace2" / "mace2_option1.csv").set_index("u").cd.reindex(V2).to_numpy()
    T2, V2 = np.r_[0.5 * HIGH.rho * V2**2 * 2.18 * cd, 21.8], np.r_[V2, 11.0]
    cases = [f"MACE2 {v:.0f} m/s" for v in V2[:-1]] + ["MACE2 climb"]
    D2, P2 = 16 * INCH, 10 * INCH
    T0, V0 = np.array([3.5, 5.0, 12.0]), np.array([22.0, 27.0, 18.0])
    cases += ["MACE0 6000 m, 22 m/s", "MACE0 6000 m, 27 m/s", "MACE0 6000 m, climb"]
    rows, fits = [], []
    for _ in range(n_flights):
        # the unknown hardware: how much worse than APC the props are (partly shared by the two
        # aircraft), the real pitch against the nominal, and the motors
        shared = rng.uniform(1.0, 1.25)
        f0, f2 = shared * rng.uniform(0.95, 1.05, 2)
        pitch_error = rng.uniform(0.93, 1.07)
        loss = lambda: (rng.uniform(0.02, 0.07), rng.uniform(0.04, 0.15))  # noqa: E731
        m0, m2 = motor(rng.uniform(200, 400), 14.8, 10, *loss()), motor(rng.uniform(800, 1200), 24, 6.5, *loss())
        # 74 powered windows, as MACE0's: airspeeds, climbs, vertical air motion, power noise, and
        # a polar that is wrong by the same factor throughout (airspeed scale, freewheeling)
        N = 74
        V = rng.uniform(12, 21, N)
        climb = rng.normal(0, rng.choice([0.2, 0.8]), N)
        polar = QuadraticPolar(FLOWN_POLAR.cd0, FLOWN_POLAR.k)
        q = 0.5 * SL.rho * V**2 * S0
        T = np.clip(q * polar.cd(MASS * G / q, 2e5) + MASS * G * climb / V, 0.5, None)
        P = truth("12x6E", 2, m0, f0, T, V, SL) * rng.normal(1, 0.03, N)
        w = pd.DataFrame(dict(tas=V, rho=SL.rho, mu=SL.mu, load_factor=1.0, climb=climb,
                              edot=G * (climb + rng.normal(0, 0.2, N)), power_prop=P)).dropna()  # fmt: skip
        e = rng.normal(1, 0.1)
        seen = {k: QuadraticPolar(polar.cd0 * e, polar.k * e) for k in ("low", "likely", "high")}
        fit = {}
        for kind in ("momentum", "pitch"):
            maps, pts = propulsion_from_powered(w, seen, MASS, S0, CHORD, 2, D0, AVIONICS, n_boot=2, kind=kind,
                                                pitch=P0 * pitch_error)  # fmt: skip
            fit[kind] = maps["likely"]
        today0 = MomentumPropulsion(2, D0, 0.68)
        today2 = MomentumPropulsion(1, D2, 0.68)
        factor = pts.power.sum() / today0.power(pts.thrust, pts.tas, pts.rho)[0].sum()
        unfitted0 = PitchPropulsion(2, D0, P0 * pitch_error, 0.85, AVIONICS)
        generic = unfitted0.power(pts.thrust, pts.tas, pts.rho)[0] - AVIONICS
        ratio = float((pts.power.sum() - AVIONICS * len(pts)) / generic.sum())
        fits.append(dict(multiplier=factor, momentum_eff=fit["momentum"].efficiency, momentum_idle=fit["momentum"].idle_power,
                         pitch_eff=fit["pitch"].efficiency, pitch_idle=fit["pitch"].idle_power, one_factor=ratio))  # fmt: skip
        for n, D, p, TT, VV, name, mot, f, at, today, unfit in (
            (1, D2, P2, T2, V2, "16x10E", m2, f2, 0, today2, PitchPropulsion(1, D2, P2, 0.85, AVIONICS)),
            (2, D0, P0 * pitch_error, T0, V0, "12x6E", m0, f0, len(T2), today0, unfitted0),
        ):
            real = truth(name, n, mot, f, TT, VV, HIGH)
            args = (TT, VV, HIGH.rho)
            base = today.power(*args)[0]
            a, b = fit["momentum"], fit["pitch"]
            est = {
                "1 no correction (today)": base,
                "2 power multiplier": base * factor,
                "3 momentum efficiency + idle": MomentumPropulsion(n, D, a.efficiency, a.idle_power).power(*args)[0],
                "4 pitch prop, not fitted": unfit.power(*args)[0],
                "5 pitch prop, efficiency + idle": PitchPropulsion(n, D, p, b.efficiency, b.idle_power).power(*args)[0],
                "6 pitch prop, one factor": (unfit.power(*args)[0] - AVIONICS) * ratio + AVIONICS,
            }
            rows += [dict(method=k, case=cases[at + i], ratio=v[i] / real[i]) for k, v in est.items() for i in range(len(TT))]
    r = pd.DataFrame(rows).dropna()
    print(f"\n{n_flights} made-up MACE0s: predicted / true battery power, median (10th-90th percentile)")
    t = r.groupby(["case", "method"], sort=False).ratio.quantile([0.1, 0.5, 0.9]).unstack()
    t = t.apply(lambda x: f"{x[0.5]:.2f} ({x[0.1]:.2f}-{x[0.9]:.2f})", axis=1).unstack("case")
    print(t[cases].T.to_string())
    r["m2"] = r.case.str.startswith("MACE2")
    print("\nrms error in power")
    print(r.assign(e=np.log(r.ratio) ** 2).groupby(["method", "m2"]).e.mean().pow(0.5).unstack().round(2)
          .rename(columns={True: "MACE2", False: "MACE0 at 6000 m"}).to_string())  # fmt: skip
    print("\nfitted values, percentiles")
    print(pd.DataFrame(fits).quantile([0.1, 0.5, 0.9]).round(2).to_string())


if __name__ == "__main__":
    logger.remove()
    pd.set_option("display.width", 220)
    constants()
    mace0()
    mace2()
    transfer()
