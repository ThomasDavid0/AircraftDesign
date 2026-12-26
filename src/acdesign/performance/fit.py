"""Making a PerformanceModel from the prediction pipeline or from flight data.

From prediction (`model_from_prediction`): airspeed sweeps of an `Aircraft` at
one or more altitudes give the drag polar at its three ends (cd_low, cd,
cd_high), split into induced drag and the rest. With sweeps at two or more
densities, the profile part's Reynolds number exponent is fitted where their CL
ranges overlap; with one, there is no Re scaling and the Re range says so. The
aircraft's propulsion system is tabulated over density, airspeed and thrust.

From flight (`model_from_flight`): steady windows from flightlog.steady_windows.
Glide windows give CD against CL from the energy balance (drag power = -m edot)
and a quadratic polar is fitted to them. Powered windows give battery power
against thrust, with the thrust from that polar plus m edot / V, and a momentum
propulsion map (one overall efficiency and an idle power) is fitted to them.
Pass `polars` to fit the propulsion against another polar, such as the
predicted one.

The ends of a flight fit come from bootstrapping the windows (resampling them
with replacement): the low and high ends are the 10th and 90th percentiles. That
is the statistical spread only. Systematic errors (the airspeed calibration,
mass, steady vertical air motion over the whole flight) are not in it.
"""

import numpy as np
import pandas as pd
from loguru import logger
from scipy.optimize import least_squares

from acdesign.atmosphere import Atmosphere

from .model import (
    ENDS,
    G,
    MomentumPropulsion,
    PerformanceModel,
    PitchPropulsion,
    PolynomialPropulsion,
    QuadraticPolar,
    TablePolar,
    TablePropulsion,
)

QUANTILES = {"low": 0.1, "likely": 0.5, "high": 0.9}
# The propulsion table's grid: altitude (m), airspeed (m/s), thrust (N)
# from below sea level, so that the densest air of a cold, high-pressure day near sea
# level is inside it (1.48 kg/m^3 at -2000 m; the ISA's 1.225 at 0 is an ordinary day's)
TABLE_ALTITUDES = np.arange(-2000, 10001, 2000)
TABLE_AIRSPEEDS = np.arange(6, 41, 2.0)
TABLE_THRUSTS = np.arange(0, 51, 2.0)
BINS = np.arange(6, 41, 2.0)  # airspeed bins for binned()


# --- from prediction ----------------------------------------------------------------


MAX_RE_BELOW_AREA = 0.1


def _usable(df: pd.DataFrame, max_re_below_area: float = MAX_RE_BELOW_AREA) -> pd.DataFrame:
    """Sweep points that converged, with CL inside the polar data and at most
    max_re_below_area of the wing area at a Re below the polar tables (where the
    lowest-Re table is used: the tips and tails of small aircraft)."""
    ok = df.cd.notna() & df.induced_cd.notna()
    for col, good in (("cl_in_range", True), ("converged", True)):
        if col in df:
            ok &= df[col].astype(bool) == good
    if "re_below_area" in df:
        ok &= df.re_below_area.fillna(0) <= max_re_below_area
    elif "re_below_range" in df:
        ok &= ~df.re_below_range.astype(bool)
    return df[ok]


def polar_from_sweeps(sweeps: list[tuple[Atmosphere, pd.DataFrame]], chord: float, n_cl: int = 25) -> tuple[dict, dict]:
    """Table polars at the three ends from airspeed sweeps, and a report."""
    pts = []
    for atm, df in sweeps:
        d = _usable(df).sort_values("cl")
        if len(d) < 3:
            raise ValueError(f"sweep at rho={atm.rho:.3f} has {len(d)} usable points, need 3")
        pts.append(d.assign(re=atm.rho * d.u * chord / atm.mu))
    cl_lo = min(d.cl.min() for d in pts)
    cl_hi = max(d.cl.max() for d in pts)
    re_all = np.concatenate([d.re for d in pts])
    re_ref = float(np.median(re_all))

    # Re exponent of the profile part, where two sweeps overlap in CL
    exponents = []
    for i in range(len(pts)):
        for j in range(i + 1, len(pts)):
            a, b = pts[i], pts[j]
            lo, hi = max(a.cl.min(), b.cl.min()), min(a.cl.max(), b.cl.max())
            if hi <= lo:
                continue
            grid = np.linspace(lo, hi, 10)
            cdp = [np.interp(grid, d.cl, d.cd - d.induced_cd) for d in (a, b)]
            re = [np.interp(grid, d.cl, d.re) for d in (a, b)]
            exponents.append(np.median(np.log(cdp[0] / cdp[1]) / np.log(re[0] / re[1])))
    n = float(np.median(exponents)) if exponents else 0.0
    if not exponents:
        logger.warning("no two sweeps overlap in CL at different Re: no Re scaling in the polar")

    grid = np.linspace(cl_lo, cl_hi, n_cl)
    polars = {}
    for end, col in zip(ENDS, ("cd_low", "cd", "cd_high")):
        prof = np.full((len(pts), n_cl), np.nan)
        ind = np.full((len(pts), n_cl), np.nan)
        for k, d in enumerate(pts):
            inside = (grid >= d.cl.min()) & (grid <= d.cl.max())
            cdp = (d[col] - d.induced_cd) * (re_ref / d.re) ** n
            prof[k, inside] = np.interp(grid[inside], d.cl, cdp)
            ind[k, inside] = np.interp(grid[inside], d.cl, d.induced_cd)
        polars[end] = TablePolar(
            grid,
            np.nanmean(prof, axis=0),
            np.nanmean(ind, axis=0),
            re_ref,
            n,
            cl_range=(float(cl_lo), float(cl_hi)),
            re_range=(float(re_all.min()), float(re_all.max())),
        )
    return polars, dict(re_ref=re_ref, re_exponent=n, re_exponents=exponents)


def propulsion_table(
    propulsion,
    altitudes=TABLE_ALTITUDES,
    airspeed=TABLE_AIRSPEEDS,
    thrust=TABLE_THRUSTS,
    idle_power: float = 0.0,
    off_power: float = 0.0,
) -> dict[str, TablePropulsion]:
    """A PropulsionSystem tabulated at its three ends."""
    atms = [Atmosphere.alt(float(h)) for h in altitudes]
    VV, TT = np.meshgrid(airspeed, thrust, indexing="ij")
    out = {}
    for end in ENDS:
        table = np.empty((len(atms), len(airspeed), len(thrust)))
        ok = np.empty_like(table, dtype=bool)
        for i, atm in enumerate(atms):
            op = propulsion.operate(atm, VV.ravel(), TT.ravel(), end)
            table[i] = op.power.to_numpy().reshape(VV.shape)
            ok[i] = op.feasible.to_numpy().reshape(VV.shape)
        rho = np.array([a.rho for a in atms])
        order = np.argsort(rho)
        out[end] = TablePropulsion(rho[order], airspeed, thrust, table[order], ok[order], idle_power, off_power)
    return out


def cl_max_from_sweeps(sweeps: list[tuple[Atmosphere, pd.DataFrame]]) -> float:
    """The aircraft CL at which the most loaded strip reaches its section CLmax,
    scaled linearly from the sweep points nearest to it (max_cl_clmax)."""
    est = []
    for _, df in sweeps:
        d = df[df.max_cl_clmax.notna() & (df.max_cl_clmax > 0)]
        if len(d):
            nearest = d.nlargest(3, "max_cl_clmax")
            est.extend(nearest.cl / nearest.max_cl_clmax)
    if not est:
        raise ValueError("no max_cl_clmax in the sweeps")
    return float(np.min(est))


def model_from_prediction(
    aircraft,
    sweeps: list[tuple[Atmosphere, pd.DataFrame]],
    name: str | None = None,
    idle_power: float = 0.0,
    off_power: float = 0.0,
    source: str = "",
    **table_kwargs,
) -> PerformanceModel:
    """A model from an Aircraft's airspeed sweeps (Aircraft.airspeed_sweep output).
    idle_power and off_power (W) add the electronics on the propulsion battery,
    which the PropulsionSystem leaves out."""
    chord = float(aircraft.wing[0].smc)
    polars, report = polar_from_sweeps(sweeps, chord)
    if aircraft.propulsion is None:
        raise ValueError(f"{aircraft.name} has no propulsion system")
    return PerformanceModel(
        name or aircraft.name,
        float(aircraft.mass.m[0]),
        float(aircraft.S),
        chord,
        cl_max_from_sweeps(sweeps),
        polars,
        propulsion_table(aircraft.propulsion, idle_power=idle_power, off_power=off_power, **table_kwargs),
        dict(
            kind="prediction",
            note=source,
            sweeps=[dict(rho=float(a.rho), n=len(_usable(d)), of=len(d)) for a, d in sweeps],
            max_re_below_area=MAX_RE_BELOW_AREA,
            **report,
        ),
    )


# --- from flight --------------------------------------------------------------------


def glide_points(glides: pd.DataFrame, mass: float, S: float, chord: float) -> pd.DataFrame:
    """CL, CD and Re of each glide window, from the energy balance."""
    q = 0.5 * glides.rho * glides.tas**2
    gamma = np.arcsin(np.clip(glides.climb / glides.tas, -1, 1))
    return pd.DataFrame(
        dict(
            cl=glides.load_factor * mass * G * np.cos(gamma) / (q * S),
            cd=-mass * glides.edot / glides.tas / (q * S),
            re=glides.rho * glides.tas * chord / glides.mu,
            tas=glides.tas,
        )
    )


def _fit_quadratic(cl, cd) -> np.ndarray:
    sol = least_squares(
        lambda x: x[0] + x[1] * cl**2 - cd, [0.02, 0.03], loss="soft_l1", f_scale=0.003, bounds=([0, 0], [1, 1])
    )
    return sol.x


def polar_from_glides(
    glides: pd.DataFrame, mass: float, S: float, chord: float, n_boot: int = 200, seed: int = 0
) -> tuple[dict[str, QuadraticPolar], pd.DataFrame]:
    """Quadratic polars (CD0 + k CL^2) at the three ends, and the glide points."""
    pts = glide_points(glides, mass, S, chord)
    if len(pts) < 5:
        raise ValueError(f"{len(pts)} glide windows, need at least 5 to fit a polar")
    cl, cd = pts.cl.to_numpy(), pts.cd.to_numpy()
    rng = np.random.default_rng(seed)
    grid = np.linspace(np.percentile(cl, 5), np.percentile(cl, 95), 20)
    boot = []
    for _ in range(n_boot):
        i = rng.integers(0, len(cl), len(cl))
        cd0, k = _fit_quadratic(cl[i], cd[i])
        boot.append(cd0 + k * grid**2)
    boot = np.array(boot)
    kw = dict(cl_range=(float(cl.min()), float(cl.max())), re_range=(float(pts.re.min()), float(pts.re.max())))
    polars = {"likely": QuadraticPolar(*_fit_quadratic(cl, cd), **kw)}
    for end in ("low", "high"):
        curve = np.quantile(boot, QUANTILES[end], axis=0)
        polars[end] = QuadraticPolar(*_fit_quadratic(grid, curve), **kw)
    return polars, pts


def thrust_points(powered: pd.DataFrame, polar, mass: float, S: float, chord: float) -> pd.DataFrame:
    """Thrust of each powered window: drag from the polar plus m edot / V."""
    q = 0.5 * powered.rho * powered.tas**2
    gamma = np.arcsin(np.clip(powered.climb / powered.tas, -1, 1))
    cl = powered.load_factor * mass * G * np.cos(gamma) / (q * S)
    re = powered.rho * powered.tas * chord / powered.mu
    thrust = q * S * polar.cd(cl, re) + mass * powered.edot / powered.tas
    return pd.DataFrame(dict(cl=cl, re=re, thrust=thrust, tas=powered.tas, rho=powered.rho, power=powered.power_prop))


def _fit_propulsion(pts: pd.DataFrame, X: np.ndarray) -> tuple[float, float]:
    """(idle power, efficiency) for power = idle + X / efficiency, X the thrust
    power (_thrust_power) or the shaft power (_shaft_power)."""
    P = pts.power.to_numpy()
    sol = least_squares(lambda x: x[0] + x[1] * X - P, [10.0, 2.0], loss="soft_l1", f_scale=10.0, bounds=([0, 1], [np.inf, 20]))
    return float(sol.x[0]), float(1 / sol.x[1])


def _check_efficiency(eff: float, end: str):
    if eff >= 0.999 or eff <= 0.051:
        logger.warning(
            f"{end} propulsion fit is at its efficiency bound ({eff:.2f}): the battery power does not follow "
            "the thrust power (check the drag, the airspeed scale, the mass and which batteries are summed)"
        )


def _thrust_power(pts: pd.DataFrame, n_props: int, diameter: float) -> np.ndarray:
    """T (V + v_i): the ideal power of the thrust."""
    area = n_props * np.pi * diameter**2 / 4
    vi = (-pts.tas + np.sqrt(pts.tas**2 + 2 * pts.thrust / (pts.rho * area))) / 2
    return (pts.thrust * (pts.tas + vi)).to_numpy()


def _shaft_power(pts: pd.DataFrame, n_props: int, diameter: float, pitch: float) -> np.ndarray:
    """The generic fixed-pitch prop's shaft power, all props (PitchPropulsion at efficiency 1)."""
    return PitchPropulsion(n_props, diameter, pitch, 1.0).power(pts.thrust, pts.tas, pts.rho)[0]


def _fit_polynomial(pts: pd.DataFrame) -> tuple[float, float, float]:
    """(idle, c1, c2) for power = idle + c1 T + c2 T^2, all at least zero."""
    T, P = pts.thrust.to_numpy(), pts.power.to_numpy()
    sol = least_squares(lambda x: x[0] + x[1] * T + x[2] * T**2 - P, [10.0, 1.0, 0.1], loss="soft_l1",
                        f_scale=10.0, bounds=([0, 0, 0], [np.inf, np.inf, np.inf]))  # fmt: skip
    return tuple(float(v) for v in sol.x)


def polynomial_from_powered(
    pts: pd.DataFrame, off_power: float, max_power: float, n_boot: int, seed: int
) -> dict[str, PolynomialPropulsion]:
    """Polynomial maps at the three ends: the ends scale c1 and c2 so the power
    at the median window's thrust is at the bootstrap's 10th and 90th percentile."""
    idle, c1, c2 = _fit_polynomial(pts)
    T_med = float(np.median(pts.thrust))
    rng = np.random.default_rng(seed)
    boot = []
    for _ in range(n_boot):
        i, a, b = _fit_polynomial(pts.iloc[rng.integers(0, len(pts), len(pts))])
        boot.append(i + a * T_med + b * T_med**2)
    likely = c1 * T_med + c2 * T_med**2
    out = {}
    for end in ENDS:
        f = 1.0 if end == "likely" else max(np.quantile(boot, QUANTILES[end]) - idle, 1e-9) / max(likely, 1e-9)
        out[end] = PolynomialPropulsion(c1 * f, c2 * f, idle, off_power, max_power)
    return out


def propulsion_from_powered(
    powered: pd.DataFrame,
    polars: dict,
    mass: float,
    S: float,
    chord: float,
    n_props: int,
    diameter: float,
    off_power: float = 0.0,
    max_power: float = np.inf,
    n_boot: int = 200,
    seed: int = 0,
    kind: str = "momentum",
    pitch: float | None = None,
) -> tuple[dict, pd.DataFrame]:
    """Momentum (or, with kind "pitch" and the props' pitch, PitchPropulsion) maps at the three ends, fitted against the likely polar.

    The idle power and efficiency are fitted to all the windows. For the low and
    high ends the windows are bootstrapped, and the efficiency is set so that the
    power at the median window is at the 10th and 90th percentile of the
    bootstrap, with the idle power kept: that moves the whole curve, so the ends
    don't cross. The model's ends then add the polar's spread to this one (high
    drag with low efficiency), which is conservative. Fitting each end against
    its own polar would cancel the polar's spread in powered flight.
    """
    pts = thrust_points(powered, polars["likely"], mass, S, chord)
    pts = pts[pts.thrust > 0]
    if len(pts) < 5:
        raise ValueError(f"{len(pts)} powered windows with positive thrust, need at least 5")
    if kind == "polynomial":
        return polynomial_from_powered(pts, off_power, max_power, n_boot, seed), pts
    if kind == "momentum":
        X = _thrust_power(pts, n_props, diameter)
        make = lambda e: MomentumPropulsion(n_props, diameter, e, idle, off_power, max_power)  # noqa: E731
    elif kind == "pitch":
        if pitch is None:
            raise ValueError('propulsion kind "pitch" needs the props\' pitch')
        X = _shaft_power(pts, n_props, diameter, pitch)
        make = lambda e: PitchPropulsion(n_props, diameter, pitch, e, idle, off_power, max_power)  # noqa: E731
    else:
        raise ValueError(f"propulsion kind must be momentum, pitch or polynomial, not {kind}")
    idle, eff = _fit_propulsion(pts, X)
    X_med = float(np.median(X))
    rng = np.random.default_rng(seed)
    boot = []
    for _ in range(n_boot):
        j = rng.integers(0, len(pts), len(pts))
        i, e = _fit_propulsion(pts.iloc[j], X[j])
        boot.append(i + X_med / e)
    out = {}
    for end in ENDS:
        e = eff if end == "likely" else X_med / max(np.quantile(boot, QUANTILES[end]) - idle, 1e-6)
        _check_efficiency(e, end)
        out[end] = make(e)
    return out, pts


def model_from_flight(
    glides: pd.DataFrame,
    powered: pd.DataFrame,
    name: str,
    mass: float,
    S: float,
    chord: float,
    cl_max: float,
    n_props: int,
    diameter: float,
    polars: dict | None = None,
    max_power: float = np.inf,
    off_power: float | None = None,
    source: str = "",
    n_boot: int = 200,
    seed: int = 0,
    airspeed_calibration: list | None = None,
    propulsion_kind: str = "momentum",
    pitch: float | None = None,
) -> PerformanceModel:
    """A model fitted to steady windows. With `polars` given (e.g. a predicted
    model's), only the propulsion is fitted and the glides may be empty.
    off_power (motor off) is the median propulsion-battery power in the glides
    unless given. propulsion_kind "polynomial" fits PolynomialPropulsion
    instead of MomentumPropulsion (for SITL); "pitch" fits PitchPropulsion, which
    needs the props' pitch (m).

    airspeed_calibration is the `AirspeedCalibration` of each log the windows
    come from (flightlog.airspeed_calibration). It is checked against the
    windows (flightlog.check_airspeed_calibration); the warnings are logged and
    saved in the model's source, with the calibrations. Without it the model
    says it was fitted without the airspeed scale estimated.
    """
    from acdesign.flightlog.calibration import calibration_source, check_airspeed_calibration

    used = pd.concat([w for w in (glides, powered) if len(w)], ignore_index=True) if len(glides) + len(powered) else None
    if polars is not None and used is not None:
        used = used[used.kind == "powered"] if "kind" in used else used
    warnings = check_airspeed_calibration(airspeed_calibration, used)
    for w in warnings:
        logger.warning(f"{name}: {w}")
    if off_power is None:
        if len(glides) == 0:
            raise ValueError("no glide windows to measure the motor-off power from: give off_power")
        off_power = float(glides.power_prop.median())
    report = dict(
        kind="flight",
        note=source,
        glide_windows=len(glides),
        powered_windows=len(powered),
        off_power=off_power,
        airspeed_calibration=calibration_source(airspeed_calibration, warnings),
    )
    if polars is None:
        polars, _ = polar_from_glides(glides, mass, S, chord, n_boot, seed)
        report["polar"] = "fitted to glides"
    else:
        report["polar"] = "given"
    propulsion, _ = propulsion_from_powered(
        powered, polars, mass, S, chord, n_props, diameter, off_power, max_power, n_boot, seed, propulsion_kind, pitch
    )
    report["propulsion"] = propulsion_kind
    return PerformanceModel(name, mass, S, chord, cl_max, polars, propulsion, report)


def compare(model: PerformanceModel, windows: pd.DataFrame, mass: float | None = None) -> pd.DataFrame:
    """The model against measured windows: for glides, measured and model CD at
    the measured CL; for powered windows, measured and model battery power at the
    measured airspeed, density, climb and acceleration. Each end's model value
    is given, and `inside` says whether the measurement is in the low-high band."""
    m = model.mass if mass is None else mass
    rows = {}
    for end in ENDS:
        op = model.operate(windows.tas, windows.rho, None, m, windows.load_factor, windows.climb, windows.dVdt, end)
        rows[end] = op
    glide = windows.kind == "glide"
    out = pd.DataFrame(dict(kind=windows.kind, tas=windows.tas, cl=rows["likely"]["cl"]))
    if glide.any():
        pts = glide_points(windows, m, model.S, model.chord)
        out["measured"] = np.where(glide, pts.cd, windows.power_prop)
    else:
        out["measured"] = windows.power_prop
    for end in ENDS:
        out[end] = np.where(glide, rows[end]["cd"], rows[end]["power"])
    lo, hi = out[["low", "high"]].min(axis=1), out[["low", "high"]].max(axis=1)
    out["inside"] = (out.measured >= lo) & (out.measured <= hi)
    out["ratio"] = out.measured / out.likely
    return out


def binned(comparison: pd.DataFrame, bins=BINS) -> pd.DataFrame:
    """compare() output averaged in airspeed bins, per kind: the band applies to
    the mean of many windows, not to each one, which also carries turbulence and
    vertical air motion."""
    c = comparison.assign(bin=pd.cut(comparison.tas, bins))
    g = c.groupby(["kind", "bin"], observed=True)
    out = g.agg(n=("tas", "size"), tas=("tas", "mean"), measured=("measured", "mean"), low=("low", "mean"),
                likely=("likely", "mean"), high=("high", "mean"))
    out["ratio"] = out.measured / out.likely
    lo, hi = out[["low", "high"]].min(axis=1), out[["low", "high"]].max(axis=1)
    out["inside"] = (out.measured >= lo) & (out.measured <= hi)
    return out.reset_index()
