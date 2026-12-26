"""Steady windows of flight, for fitting the performance model.

A window is a stretch of `window` seconds in which the aircraft is gliding
(throttle off) or under steady power, wings nearly level, airspeed steady. Each
window is reduced to means and to the rate of change of the aircraft's energy:

    edot = g * climb_rate + V * dV/dt   (W per kg)

taken from straight-line fits of height and true airspeed over the window, which
averages out the noise in both. In a glide the drag power is -m * edot; under
power, thrust power is drag power + m * edot.

Vertical air motion (thermals, sink, waves) looks like a change of drag, and
is only averaged out by having many windows: the fits use robust losses for
that reason.
"""

from dataclasses import dataclass

import numpy as np
import pandas as pd

from .state import known_samples

G = 9.80665


@dataclass(frozen=True)
class WindowRules:
    """Which samples count as steady and how long a window is."""

    window: float = 8.0  # s
    settle: float = 2.0  # s dropped after the conditions start to hold
    max_roll: float = np.radians(15)
    min_tas: float = 6.0  # m/s
    max_tas_std: float = 1.0  # m/s within a window
    glide_throttle: float = 1.0  # % at or below which the motor is off
    min_throttle: float = 5.0  # % for powered windows
    max_throttle_std: float = 5.0  # % within a powered window
    min_power: float = 5.0  # W for powered windows


def _runs(ok: np.ndarray) -> list[tuple[int, int]]:
    """(start, stop) index pairs of the runs of True in ok."""
    edges = np.flatnonzero(np.diff(np.r_[0, ok.astype(int), 0]))
    return list(zip(edges[::2], edges[1::2]))


def _slope(t: np.ndarray, y: np.ndarray) -> float:
    return float(np.polyfit(t - t.mean(), y, 1)[0])


def _steady(s: pd.DataFrame, kind: str, rules: WindowRules) -> tuple[np.ndarray, float]:
    """The samples that meet the rules for `kind` (before settling), and the sample interval."""
    if kind not in ("glide", "powered"):
        raise ValueError(f"kind must be glide or powered, not {kind}")
    dt = float(np.median(np.diff(s.t)))
    ok = (s.roll.abs() < rules.max_roll) & (s.tas > rules.min_tas) & s[["tas", "alt", "rho"]].notna().all(axis=1)
    if kind == "glide":
        ok &= s.throttle <= rules.glide_throttle
    else:
        ok &= (s.throttle >= rules.min_throttle) & (s.power_prop >= rules.min_power)
    ok = ok.to_numpy() & known_samples(s)
    # a gap in the samples also breaks a run
    ok[1:] &= np.diff(s.t) < 1.5 * dt
    return ok, dt


def steady_windows(state: pd.DataFrame, kind: str, rules: WindowRules = WindowRules()) -> pd.DataFrame:
    """The steady windows of one kind, "glide" or "powered", one row each."""
    s = state.reset_index(drop=True)
    ok, dt = _steady(s, kind, rules)

    n_settle = int(round(rules.settle / dt))
    n_win = int(round(rules.window / dt))
    rows = []
    for i0, i1 in _runs(ok):
        i0 += n_settle
        for a in range(i0, i1 - n_win + 1, n_win):
            w = s.iloc[a : a + n_win]
            t = w.t.to_numpy()
            if w.tas.std() > rules.max_tas_std:
                continue
            if kind == "powered" and w.throttle.std() > rules.max_throttle_std:
                continue
            V = w.tas.mean()
            climb = _slope(t, w.alt.to_numpy())
            dVdt = _slope(t, w.tas.to_numpy())
            row = dict(
                kind=kind,
                t0=t[0],
                t1=t[-1],
                tas=V,
                eas=w.eas.mean(),
                rho=w.rho.mean(),
                mu=w.mu.mean(),
                alt=w.alt.mean(),
                roll=w.roll.abs().mean(),
                load_factor=float(np.mean(1 / np.cos(w.roll))),
                climb=climb,
                dVdt=dVdt,
                edot=G * climb + V * dVdt,
                throttle=w.throttle.mean(),
                power_prop=w.power_prop.mean(),
                power_solar=w.power_solar.mean(),
            )
            if "airspeed_scale" in w:
                row["airspeed_scale"] = float(w.airspeed_scale.mean())
            if "wind_n" in w:
                row["wind"] = float(np.hypot(w.wind_n.mean(), w.wind_e.mean()))
            rows.append(row)
    return pd.DataFrame(rows)


def steady_samples(
    state: pd.DataFrame, kind: str, rules: WindowRules = WindowRules(), smooth: float = 3.0
) -> pd.DataFrame:
    """Every sample of the steady runs of one kind, with the same columns as
    steady_windows (t0 = t1 = the sample's time), for looking at the spread
    rather than for fitting.

    The climb rate and dV/dt are the slopes of a straight-line fit of height
    and true airspeed over `smooth` seconds centred on each sample (a
    Savitzky-Golay filter of order 1), within each run, so the energy rate is
    as noisy as `smooth` allows. Runs shorter than `smooth` are dropped, and so
    are the first `rules.settle` seconds of each run and the half-width of the
    fit at each end. Neighbouring samples share most of their fit, so they are
    not independent points. The airspeed steadiness rule of the windows
    (max_tas_std) does not apply: here dV/dt is taken out sample by sample.
    """
    from scipy.signal import savgol_filter

    s = state.reset_index(drop=True)
    ok, dt = _steady(s, kind, rules)
    n_settle = int(round(rules.settle / dt))
    n = max(int(round(smooth / dt)) // 2 * 2 + 1, 3)  # odd, at least 3
    half = n // 2
    parts = []
    for i0, i1 in _runs(ok):
        i0 += n_settle
        if i1 - i0 < n:
            continue
        w = s.iloc[i0:i1]
        climb = savgol_filter(w.alt.to_numpy(float), n, 1, deriv=1, delta=dt)
        dVdt = savgol_filter(w.tas.to_numpy(float), n, 1, deriv=1, delta=dt)
        V = savgol_filter(w.tas.to_numpy(float), n, 1)
        part = pd.DataFrame(
            dict(
                kind=kind, t0=w.t, t1=w.t, tas=V, eas=w.eas, rho=w.rho, mu=w.mu, alt=w.alt, roll=w.roll.abs(),
                load_factor=1 / np.cos(w.roll), climb=climb, dVdt=dVdt, edot=G * climb + V * dVdt,
                throttle=w.throttle, power_prop=w.power_prop, power_solar=w.power_solar,
            )
        ).iloc[half : len(w) - half]  # fmt: skip
        if "airspeed_scale" in w:
            part["airspeed_scale"] = w.airspeed_scale.iloc[half : len(w) - half].to_numpy()
        parts.append(part)
    if not parts:
        return pd.DataFrame(columns=_SAMPLE_COLUMNS)
    return pd.concat(parts, ignore_index=True)


_SAMPLE_COLUMNS = ["kind", "t0", "t1", "tas", "eas", "rho", "mu", "alt", "roll", "load_factor", "climb", "dVdt",
                   "edot", "throttle", "power_prop", "power_solar"]  # fmt: skip
