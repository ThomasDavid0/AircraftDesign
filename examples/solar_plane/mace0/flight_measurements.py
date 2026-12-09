"""Measured MACE0 performance from the extracted flight samples.

Shared by mace0_flight_measurement_m.py and mace0_flight_comparison_m.py. The
samples themselves are work data and are not in this repository
(docs/tasks/mace0-flight-data-public.md): they are read from the folder named by
the MACE0_FLIGHT_DATA environment variable, or flight_test_data/ next to this
file. They were extracted from the ArduPilot logs by the scripts of the flight
test review, which are local too.

Nothing here uses the performance model: every function turns measured signals
into measured quantities, given a mass, an air density, a pitot scale and an
angle-of-attack calibration.
"""

import os
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import pandas as pd

G = 9.81
RHO = 1.225  # the UK flights are about 50 m above sea level; standard sea-level density
MASS = 4.5  # kg, as weighed for the 2026 flights ("about right")

FILES = {
    "glides": "glide_samples.csv",
    "powered": "powered_samples.csv",
    "kenya": "kenya_samples.csv",
    "pitot": "pitot_wind_triangle.csv",
}


def data_dir() -> Path:
    """Where the extracted flight samples are."""
    return Path(os.environ.get("MACE0_FLIGHT_DATA", Path(__file__).parent / "flight_test_data"))


def missing_files() -> list[str]:
    return [f for f in FILES.values() if not (data_dir() / f).exists()]


def load() -> dict[str, pd.DataFrame]:
    """The flight samples, one DataFrame per file in FILES."""
    return {k: pd.read_csv(data_dir() / f) for k, f in FILES.items()}


@dataclass(frozen=True)
class Calibration:
    """How the logged signals are turned into coefficients. dalpha (deg) is
    added to the vane angle of attack; pitot_scale multiplies the logged
    airspeed (true / indicated)."""

    mass: float = MASS
    pitot_scale: float = 1.0
    dalpha: float = 0.0
    rho: float = RHO


def glide_coefficients(
    glides: pd.DataFrame, wing_area: float, alpha: str = "vane", cal: Calibration = Calibration()
) -> pd.DataFrame:
    """Lift and drag coefficients of each glide sample from the accelerometers.

    The accelerometers measure specific force f (gravity excluded), so with the
    motors off the aerodynamic force is m f. Rotated into wind axes with the
    angle of attack: L = m (fx sin a - fz cos a), D = -m (fx cos a + fz sin a).
    alpha is "vane" (the vane with that flight's calibration, plus cal.dalpha) or
    "kinematic" (EKF velocity minus EKF wind, no vane).
    """
    a_deg = glides.alpha_vane + cal.dalpha if alpha == "vane" else glides.alpha_kin
    a = np.radians(a_deg)
    V = glides.V * cal.pitot_scale
    q = 0.5 * cal.rho * V**2
    L = cal.mass * (glides.ax * np.sin(a) - glides.az * np.cos(a))
    D = -cal.mass * (glides.ax * np.cos(a) + glides.az * np.sin(a))
    out = pd.DataFrame(
        dict(flight=glides.flight, seg=glides.seg, t=glides.t, V=V, alpha=a_deg,
             CL=L / (q * wing_area), CD=D / (q * wing_area)),
        index=glides.index,
    )
    return out.assign(LD=out.CL / out.CD)


def energy_height_rate(df: pd.DataFrame, cal: Calibration = Calibration(), gap: float = 0.3) -> pd.Series:
    """Rate of change of energy height h + V^2 / 2g (m/s), from the EKF climb
    rate and the airspeed's rate of change, within each contiguous run of samples
    (a step over gap seconds starts a new run). Positive when gaining energy."""
    V = df.V * cal.pitot_scale
    keys = [df[c] for c in ("flight", "seg") if c in df]
    run = (df.t.diff() > gap).cumsum()
    groups = keys + [run]
    dVdt = V.groupby(groups).transform(
        lambda v: pd.Series(np.gradient(v.to_numpy(), df.t[v.index].to_numpy()) if len(v) > 2 else np.nan, index=v.index)
    )
    return df.vz + V * dVdt / G


def sink_coefficients(glides: pd.DataFrame, wing_area: float, cal: Calibration = Calibration()) -> pd.DataFrame:
    """Drag from the energy lost, sample by sample, with no angle of attack.

    In a glide the drag power is the rate of energy loss, D V = -m g dh_e/dt,
    so CD = 2 m g (-dh_e/dt) / (rho V^3 S). Lift is taken as the weight
    (load factor 1; turns are already removed), CL = m g / (q S). Rising or
    sinking air goes straight into dh_e/dt, so this only works where the
    glide sink rate is large against the air movement, or averaged over a lot
    of air.
    """
    V = glides.V * cal.pitot_scale
    sink = -energy_height_rate(glides, cal)
    q = 0.5 * cal.rho * V**2
    return pd.DataFrame(
        dict(flight=glides.flight, seg=glides.seg, V=V, sink=sink, CL=cal.mass * G / (q * wing_area),
             CD=cal.mass * G * sink / (q * wing_area * V)),
        index=glides.index,
    ).dropna()


def glide_energy(glides: pd.DataFrame, min_duration: float = 8.0, cal: Calibration = Calibration(),
                 gap: float = 0.3) -> pd.DataFrame:
    """One row per contiguous glide run of at least min_duration seconds: mean
    airspeed, energy height lost, distance flown through the air and their ratio,
    the glide's L/D from energy alone."""
    V = glides.V * cal.pitot_scale
    run = (glides.t.diff() > gap).cumsum()
    rows = []
    for (flight, seg, _), d in glides.assign(V=V).groupby([glides.flight, glides.seg, run]):
        dur = d.t.iloc[-1] - d.t.iloc[0]
        if dur < min_duration:
            continue
        he = d.z + d.V**2 / (2 * G)
        lost = he.iloc[0] - he.iloc[-1]
        dist = np.trapezoid(d.V, d.t)
        rows.append(dict(flight=flight, seg=seg, duration=dur, V=d.V.mean(), dh_e=lost, distance=dist,
                         sink=lost / dur, LD=dist / lost if lost > 0 else np.nan))
    return pd.DataFrame(rows)


def binned(df: pd.DataFrame, by: str, edges: np.ndarray, value: str = "CD", nmin: int = 15) -> pd.DataFrame:
    """Median and inter-quartile range of `value`, and the medians of the other
    numeric columns, in bins of `by`. Bins with fewer than nmin samples are dropped."""
    num = df.select_dtypes("number")
    g = num.groupby(pd.cut(df[by], edges), observed=True)
    out = g.median()
    out["n"] = g.size()
    out[f"{value}25"] = g[value].quantile(0.25)
    out[f"{value}75"] = g[value].quantile(0.75)
    return out[out.n >= nmin].reset_index(drop=True)


CRUISE_CL = np.arange(0.15, 0.401, 0.05)


def cruise_cd(polar: pd.DataFrame, cls: np.ndarray = CRUISE_CL) -> float:
    """Mean CD of a binned polar (binned by CL) at fixed CLs, by default 0.15 to
    0.40, the cruise range of the glides (about 13-20 m/s). Taken at fixed CLs,
    not as the mean of the bins in a range, so that a change of mass or pitot
    scale, which moves the points along the polar, compares like with like."""
    p = polar.sort_values("CL")
    return float(np.mean(np.interp(cls, p.CL, p.CD, left=np.nan, right=np.nan)))


def power_windows(powered: pd.DataFrame, wing_area: float, cal: Calibration = Calibration(),
                  window: float = 8.0) -> pd.DataFrame:
    """Steady stretches of the powered flight, as 8 s windows.

    Each window has the mean airspeed, electrical power to the two motors
    (P_motor), solar input, climb rate, the rate of change of total energy Edot
    = m (g vz + V dV/dt) and the mean CL = -m fz / (q S) (no vane was logged in
    this flight, so lift is the normal specific force; thrust tilted by alpha
    adds under 1%). Kept, as in the flight test review: mean motor power over 40
    W, its standard deviation under a quarter of the mean, and the airspeed's
    under 1.5 m/s.
    """
    V = powered.V * cal.pitot_scale
    q = 0.5 * cal.rho * V**2
    # Edot was logged with the 4.5 kg mass: rescale it, and the airspeed term with the pitot scale
    dVdt = (powered.Edot / MASS - G * powered.vz) / powered.V
    edot = cal.mass * (G * powered.vz + V * dVdt * cal.pitot_scale)
    d = powered.assign(V=V, Edot=edot, CL=-cal.mass * powered.az / (q * wing_area),
                       win=((powered.t - powered.t.min()) // window).astype(int))
    w = d.groupby("win").agg(
        t=("t", "min"), V=("V", "mean"), Vstd=("V", "std"), P=("P_motor", "mean"), Pstd=("P_motor", "std"),
        P_solar=("P_solar", "mean"), vz=("vz", "mean"), Edot=("Edot", "mean"), CL=("CL", "mean"),
        thr=("thr4", "mean"), n=("t", "size"),
    )
    keep = (w.P > 40) & (w.Pstd < 0.25 * w.P) & (w.Vstd < 1.5)
    return w[keep].reset_index()


def window_drag_power(powered: pd.DataFrame, windows: pd.DataFrame, cd_of_cl, wing_area: float,
                      cal: Calibration = Calibration(), window: float = 8.0) -> pd.Series:
    """Mean drag power D V (W) over each of power_windows' windows, with CD from
    cd_of_cl(CL) at each sample's CL. cd_of_cl is a drag polar: measured or
    predicted."""
    V = powered.V * cal.pitot_scale
    q = 0.5 * cal.rho * V**2
    CL = -cal.mass * powered.az / (q * wing_area)
    DV = pd.Series(q * wing_area * cd_of_cl(CL.to_numpy()) * V, index=powered.index)
    win = ((powered.t - powered.t.min()) // window).astype(int)
    return pd.Series(DV.groupby(win).mean().reindex(windows.win).to_numpy(), index=windows.index)


def kenya_density(kenya: pd.DataFrame) -> pd.Series:
    """Air density from GPS altitude (standard pressure) and the measured air temperature."""
    p = 101325 * (1 - 2.25577e-5 * kenya.alt) ** 5.25588
    return p / (287.05 * (kenya.temp + 273.15))
