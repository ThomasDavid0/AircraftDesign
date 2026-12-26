"""Drag and propulsion against the model, in short time bins.

The flight so far is cut into bins (10 s by default) of airborne samples, and
each bin's rate of change of specific energy (g h + V^2 / 2, a least-squares
slope over the bin) is the work done on the aircraft per kilogram. With the
motor off that work is the drag alone, so a glide bin measures the drag
coefficient directly. With the motor on, the battery power measures the drag
and the propulsion together, and one has to be assumed to get the other:

- **drag**: a glide bin's CD is measured. A powered bin's CD is the thrust the
  propulsion model gives for the measured battery power, less the energy rate:
  it is apparent, and moves with any error in the propulsion model.
- **propulsion**: the overall efficiency, thrust power over battery power. The
  thrust is the polar's likely drag plus the energy rate; measured against
  the battery power, modelled against the propulsion map's. It assumes the
  polar, so while the motor runs it moves with the apparent drag: only the
  glides tell the two apart. (A glide with the prop freewheeling rather than
  folded reads high, about 0.006 in CD on MACE0; which it is is not in the
  telemetry.)

Each is compared with the model's low, likely and high ends at the bin's own
CL, Reynolds number and thrust. A bin with the motor on for part of it, banked
past `max_roll`, or with too few samples is left out, and a powered bin below
`min_throttle` or with little thrust power gives no efficiency; the polar's
CL range is flagged per bin (`cl_in_range`), never passed silently.

In gusty air a 10 s bin scatters widely (MACE0's Kenya flight: measured over
modelled powered CD with an interquartile range of 0.7-1.6 in 10 s bins,
1.0-1.3 in 60 s bins), so the dashboard draws a rolling median over a minute
of bins (`rolling`) as the line to watch.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import pandas as pd

from acdesign.flightlog.state import known_samples
from acdesign.performance.model import ENDS, G, PerformanceModel


@dataclass(frozen=True)
class BinSettings:
    width: float = 10.0  # s
    min_fill: float = 0.8  # of the samples a full bin has
    max_roll: float = np.radians(35.0)  # mean |roll| over the bin
    motor_off_throttle: float = 1.0  # % (as mission.replay)
    min_throttle: float = 10.0  # %, mean over a powered bin before it gives an efficiency
    min_thrust_fraction: float = 0.15  # thrust power over battery power below which no efficiency is given
    max_thrust_to_weight: float = 2.0  # the top of the thrust search for a powered bin's battery power


def _bin_sums(t: np.ndarray, y: np.ndarray, idx: np.ndarray, n: int) -> np.ndarray:
    """Least-squares slope of y against t within each bin."""
    c = np.bincount(idx, minlength=n).astype(float)
    st, sy = np.bincount(idx, t, n), np.bincount(idx, y, n)
    stt, sty = np.bincount(idx, t * t, n), np.bincount(idx, t * y, n)
    with np.errstate(invalid="ignore", divide="ignore"):
        return (c * sty - st * sy) / (c * stt - st**2)


def thrust_for_power(prop, power, airspeed, rho, t_max: np.ndarray, n: int = 400) -> np.ndarray:
    """The thrust (N) a propulsion map gives for each battery power (W) at its
    airspeed and density: NaN above the map's feasible power, 0 below idle."""
    power, airspeed, rho, t_max = (np.atleast_1d(np.asarray(x, float)) for x in (power, airspeed, rho, t_max))
    frac = np.linspace(0.0, 1.0, n)
    T = t_max[:, None] * frac[None, :]
    p, ok = prop.power(T, airspeed[:, None], rho[:, None])
    p = np.where(ok, p, np.nan)
    out = np.full(len(power), np.nan)
    for i in range(len(power)):
        good = np.isfinite(p[i])
        if good.sum() < 2 or not np.isfinite(power[i]):
            continue
        pi, Ti = np.maximum.accumulate(p[i][good]), T[i][good]
        if power[i] > pi[-1]:
            continue
        out[i] = 0.0 if power[i] <= pi[0] else np.interp(power[i], pi, Ti)
    return out


def performance_bins(model: PerformanceModel, state: pd.DataFrame, mask: np.ndarray | None = None,
                     mass: float | None = None, settings: BinSettings = BinSettings()) -> pd.DataFrame:  # fmt: skip
    """One row per usable bin of the airborne samples (`mask`, default all):
    t (bin centre, state time), kind ("glide" or "powered"), tas, rho, cl,
    cl_in_range, cd (measured: direct in a glide, apparent when powered),
    cd_<end>, power (battery, W), throttle (%), thrust_power (W), eta
    (measured) and eta_<end>. See the module docstring."""
    s = settings
    st = state[known_samples(state) & (True if mask is None else np.asarray(mask, bool))]
    cols = ["t", "tas", "rho", "temperature", "alt", "vz", "roll", "power_prop"]
    if len(st) < 10:
        return pd.DataFrame(columns=["t", "kind", "cd", "eta"])
    m = float(model.mass if mass is None else mass)
    t = st.t.to_numpy(float)
    dt = float(np.median(np.diff(t)))
    t_start = t[0]
    idx = np.floor((t - t_start) / s.width).astype(int)
    n = int(idx.max()) + 1
    d = st[cols].copy()
    d["bin"] = idx
    thr = st.throttle if "throttle" in st else pd.Series(np.nan, index=st.index)
    d["off"] = (thr <= s.motor_off_throttle).to_numpy()  # no throttle: taken as motor on
    d["throttle"] = thr.to_numpy()
    d["abs_roll"] = np.abs(d.roll)
    d["n_load"] = 1 / np.cos(np.clip(d.roll, -np.radians(70), np.radians(70)))
    e = G * d.alt.to_numpy(float) + 0.5 * d.tas.to_numpy(float) ** 2
    g = d.groupby("bin")
    b = g[["t", "tas", "rho", "temperature", "vz", "abs_roll", "n_load", "power_prop", "off", "throttle"]].mean()
    b["count"] = g.size()
    b["e_rate"] = pd.Series(_bin_sums(t - t_start, e, idx, n)).reindex(b.index).to_numpy()  # W/kg
    full = s.width / dt
    keep = (b["count"] >= s.min_fill * full) & (b.abs_roll <= s.max_roll) & ((b.off == 0) | (b.off == 1))
    keep &= np.isfinite(b.e_rate) & (b.tas > 1.0)
    b = b[keep]
    if len(b) == 0:
        return pd.DataFrame(columns=["t", "kind", "cd", "eta"])
    V, rho = b.tas.to_numpy(), b.rho.to_numpy()
    qS = 0.5 * rho * V**2 * model.S
    glide = b.off.to_numpy() == 1
    out = pd.DataFrame(dict(t=b.t.to_numpy(), kind=np.where(glide, "glide", "powered"), tas=V, rho=rho,
                            power=b.power_prop.to_numpy(), throttle=b.throttle.to_numpy(),
                            e_rate=b.e_rate.to_numpy()))  # fmt: skip
    ops = {end: model.operate(V, rho, b.temperature.to_numpy(), m, b.n_load.to_numpy(), b.vz.to_numpy(), 0.0, end)
           for end in ENDS}  # fmt: skip
    out["cl"] = ops["likely"]["cl"]
    out["cl_in_range"] = np.asarray(ops["likely"]["cl_in_range"], bool)
    for end in ENDS:
        out[f"cd_{end}"] = ops[end]["cd"]
    # drag: work against the air per second over airspeed
    energy_drag = -m * out.e_rate.to_numpy() / V  # N, the drag a glide gives
    thrust = thrust_for_power(model.propulsion["likely"], out.power.to_numpy(), V, rho,
                              np.full(len(out), s.max_thrust_to_weight * m * G))  # fmt: skip
    out["cd"] = np.where(glide, energy_drag, thrust + energy_drag) / qS
    # propulsion: thrust power for the polar's drag and the energy rate, over battery power
    t_req = qS * out.cd_likely.to_numpy() + m * out.e_rate.to_numpy() / V
    p_thrust = t_req * V
    out["thrust_power"] = np.where(glide, np.nan, p_thrust)
    throttle_ok = ~(out.throttle.to_numpy() < s.min_throttle)  # no throttle: taken as on
    usable = ~glide & throttle_ok & (t_req > 0) & (p_thrust >= s.min_thrust_fraction * out.power.to_numpy())
    with np.errstate(invalid="ignore", divide="ignore"):
        out["eta"] = np.where(usable, p_thrust / out.power.to_numpy(), np.nan)
        for end in ENDS:
            p_end, _ = model.propulsion[end].power(np.clip(t_req, 0, None), V, rho)
            out[f"eta_{end}"] = np.where(usable, p_thrust / p_end, np.nan)
    return out


def rolling(bins: pd.DataFrame, column: str, seconds: float = 60.0, kind: str | None = None) -> pd.Series:
    """Rolling median of a column over the bins in the last `seconds` up to
    each bin (of one kind, if given), at the bins' times; NaN with fewer than
    three bins in the window."""
    b = bins if kind is None else bins[bins.kind == kind]
    b = b[["t", column]].dropna()
    if len(b) == 0:
        return pd.Series(dtype=float)
    idx = pd.to_datetime(b.t, unit="s")
    r = pd.Series(b[column].to_numpy(), index=idx).rolling(f"{seconds:.0f}s", min_periods=3).median()
    return pd.Series(r.to_numpy(), index=b.index)


def recent(bins: pd.DataFrame, seconds: float = 60.0) -> dict:
    """Median measured over likely of the bins in the last `seconds`: drag
    (glide bins and powered apart) and propulsion efficiency."""
    out = dict(drag_glide=np.nan, drag_powered=np.nan, eta=np.nan, n=0)
    if bins is None or len(bins) == 0:
        return out
    r = bins[bins.t > bins.t.iloc[-1] - seconds]
    ratio = r.cd / r.cd_likely
    out["drag_glide"] = float(ratio[r.kind == "glide"].median()) if (r.kind == "glide").any() else np.nan
    out["drag_powered"] = float(ratio[r.kind == "powered"].median()) if (r.kind == "powered").any() else np.nan
    e = (r.eta / r.eta_likely).dropna()
    out["eta"] = float(e.median()) if len(e) else np.nan
    out["n"] = len(r)
    return out


__all__ = ["BinSettings", "performance_bins", "recent", "rolling", "thrust_for_power"]
