"""Where MACE0's performance gap comes from, and which correction carries over.

Backs docs/plans/mace0-performance-gap.md. Uses UIUC's
propeller wind-tunnel tests (downloaded once), APC's tables, the committed
sweeps and the published figures of the fitted flight model. No flight logs.

1. The constants of propeller.PitchPropeller: fitted to UIUC's measured
   props, and the error on each prop when it is left out of the fit.
2. MACE0's level-flight power, term by term, against the flight-fitted model.
3. The MACE2 options with the same prop model.
4. Made-up flights of a MACE0 whose props and motors are known: the corrections
   fitted to them, then used to predict the power of a MACE2 at 6000 m.

    uv run python docs/review_scripts/prop_light_load.py     (about 20 s, plus the first download)
"""

import re
import urllib.request
from concurrent.futures import ThreadPoolExecutor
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
CACHE = Path.home() / ".cache" / "acdesign" / "uiuc_props"  # the downloaded wind-tunnel files
AVIONICS = 12.0  # W on the propulsion batteries with the motor off, measured on MACE0

# MACE0 and the flight model fitted to its logs (docs/plans/mission-model.md, 2026-12-15)
MASS, S0, CHORD, D0, P0 = 4.5, 1.2852868, 0.2594, 12 * INCH, 6 * INCH
FLOWN_POLAR = QuadraticPolar(0.0159, 0.0254)
FLOWN = MomentumPropulsion(2, D0, 0.49, 48.0, AVIONICS)


# --- 1. the prop constants -----------------------------------------------------------


UIUC = "https://m-selig.ae.illinois.edu/props/volume-{}/"
CONSTANTS = ("CT_SLOPE", "J0_PER_PITCH", "J0_CAMBER", "BLADE_CP", "BLADE_RE_EXPONENT")


def _get(url: str, name: str) -> Path:
    f = CACHE / name
    if not f.exists():
        CACHE.mkdir(parents=True, exist_ok=True)
        with urllib.request.urlopen(url, timeout=30) as r:
            f.write_bytes(r.read())
    return f


def uiuc_points() -> pd.DataFrame:
    """UIUC's wind-tunnel points of the Aero-Naut CAM folding (ancf) and APC Thin
    Electric (apce) props of 10-19 in with pitch / D below 0.8."""
    files = {}
    for v in (1, 2, 3, 4):
        page = _get(UIUC.format(v) + f"propDB-volume-{v}.html", f"volume-{v}.html").read_text(errors="replace")
        for f in re.findall(r'data/((?:ancf|apce)_[^"\s>]*\.txt)', page):
            m = re.fullmatch(r"(ancf|apce)_([\d.]+)x([\d.]+)_\w+_(\d+)\.txt", f)
            if m and "static" not in f and "geom" not in f and 10 <= float(m[2]) < 20:
                files[f] = (UIUC.format(v) + "data/" + f, *m.groups())
    with ThreadPoolExecutor(4) as pool:
        list(pool.map(lambda kv: _get(kv[1][0], kv[0]), files.items()))
    out = []
    for f, (_, make, D, p, rpm) in files.items():
        pitch = float(p) / (10 if float(p) > 20 else 1)  # "65" is 6.5 in
        d = pd.read_csv(CACHE / f, sep=r"\s+", skiprows=1, names=["J", "Ct", "Cp", "eta"]).apply(pd.to_numeric, errors="coerce")
        out.append(d.assign(make=make, name=f"{make} {D}x{pitch:g}", D=float(D) * INCH, pitch=pitch * INCH, n=float(rpm) / 60))
    d = pd.concat(out, ignore_index=True).dropna()
    d["tc"] = d.Ct / d.J**2
    d = d[d.tc.between(*pr.PITCH_PROP_LOADING) & (d.pitch / d.D < 0.8) & (d.n * 60 > 1900)].reset_index(drop=True)
    # the coefficients do not depend on the test's density, except through Re: taken as standard
    d["rho"], d["mu"] = SL.rho, SL.mu
    d["V"] = d.J * d.n * d.D
    d["T"], d["P"] = d.Ct * d.rho * d.n**2 * d.D**4, d.Cp * d.rho * d.n**3 * d.D**5
    return d


def model_errors(d: pd.DataFrame, c) -> tuple[np.ndarray, np.ndarray]:
    """log(model / measured) of the rpm and the power, with constants c."""
    old = [getattr(pr, k) for k in CONSTANTS]
    try:
        for k, v in zip(CONSTANTS, c):
            setattr(pr, k, v)
        n = pr.pitch_prop_rps(d["T"], d.V, d.rho, d.D, d.pitch)
        P = pr.pitch_prop_power(d["T"], d.V, d.rho, d.mu, d.D, d.pitch)
    finally:
        for k, v in zip(CONSTANTS, old):
            setattr(pr, k, v)
    return np.log(n / d.n).to_numpy(), np.log(P / d.P).to_numpy()


def fit_constants(d: pd.DataFrame) -> np.ndarray:
    kw = dict(loss="soft_l1", f_scale=0.05)
    a = least_squares(lambda x: model_errors(d, [*x, 0.02, -0.7])[0], [0.18, 1.0, 0.14], **kw).x
    b = least_squares(lambda x: model_errors(d, [*a, *x])[1], [0.02, -0.7], **kw).x
    return np.r_[a, b]


def rms(x):
    return float(np.sqrt(np.mean(np.square(x))))


def constants():
    d = uiuc_points()
    c = fit_constants(d)
    en, ep = model_errors(d, c)
    reynolds = d.rho * d.n * d.D**2 / d.mu
    print(f"{', '.join(CONSTANTS)}: {c.round(4)}\n({len(d)} points, {d.name.nunique()} props, rho n D^2 / mu {reynolds.min():.3g} to {reynolds.max():.3g})")
    print(f"power {rms(ep):.3f} rms; rpm {rms(en):.3f} rms")
    held = np.concatenate([model_errors(d[d.name == p], fit_constants(d[d.name != p]))[1] for p in d.name.unique()])
    print(f"each prop left out of the fit in turn: power {rms(held):.3f} rms, 10th and 90th percentiles "
          f"{np.quantile(held, 0.1):+.3f}, {np.quantile(held, 0.9):+.3f}")  # fmt: skip
    old = MomentumPropeller(1.0)
    vi = (-d.V + np.sqrt(d.V**2 + 8 * d["T"] / (d.rho * np.pi * d.D**2))) / 2
    d["old"], d["new"] = d["T"] * (d.V + vi) / old.profile_efficiency[1] / d.P, np.exp(ep)
    d["loading"] = pd.cut(d.tc, [0.015, 0.04, 0.08, 0.15, 0.4, 2.2])
    print("\nBy loading T / (rho V^2 D^2): measured efficiency, and model / measured power (old = MomentumPropeller)")
    print(d.groupby(["loading", "make"], observed=True)[["eta", "old", "new"]].median().unstack().round(2).to_string())
    cam = d[(d.name == "ancf 12x6")]
    print("\nThe folding CAM 12x6 alone")
    print(cam.groupby("loading", observed=True)[["eta", "old", "new"]].median().round(2).to_string())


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
            factor_left=(flown - AVIONICS) / prop,
        ))  # fmt: skip
        print(f"\nMACE0 level flight at sea level, {label}: battery power (W)")
        print(measured[label].round(2).to_string(index=False))


def mace2():
    """What the pitch prop does to the MACE2 options' power (6000 m, motor 0.85)."""
    print("\nMACE2 at 6000 m: battery power today (W), and over it: the pitch prop, then with 12 W of electronics and a factor")
    rows = []
    for option, (S, D, p, T_climb, V_climb) in {1: (2.18, 16, 10, 21.8, 11), 2: (2.79, 21, 12, 26.9, 12), 3: (2.38, 16, 10, 25.0, 12)}.items():
        cd = pd.read_csv(SOLAR / "mace2" / f"mace2_option{option}.csv").set_index("u").cd
        V = np.array([14.0, 16, 20, 24, 30])
        T = np.r_[0.5 * HIGH.rho * V**2 * S * cd.reindex(V).to_numpy(), T_climb]
        V = np.r_[V, V_climb]
        today = MomentumPropeller(D * INCH).operate(T, V, HIGH)["shaft_power"] / 0.85
        new = PitchPropeller(D * INCH, p * INCH).operate(T, V, HIGH)["shaft_power"] / 0.85
        rows.append(pd.DataFrame(dict(option=option, V=V, thrust=T, today=today, loading=T / (HIGH.rho * V**2 * (D * INCH) ** 2),
                                      prop=new / today, factor_1_15=(1.15 * new + AVIONICS) / today, factor_1_5=(1.5 * new + AVIONICS) / today)))  # fmt: skip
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
        # the unknown hardware: the props' power over APC's tables (measured
        # props are about 0.85-0.95; mostly shared by the two aircraft), the real pitch against the nominal, and the motors
        shared = rng.uniform(0.8, 1.15)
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
