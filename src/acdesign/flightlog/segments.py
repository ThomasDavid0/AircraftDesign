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


def steady_windows(state: pd.DataFrame, kind: str, rules: WindowRules = WindowRules()) -> pd.DataFrame:
    """The steady windows of one kind, "glide" or "powered", one row each."""
    if kind not in ("glide", "powered"):
        raise ValueError(f"kind must be glide or powered, not {kind}")
    s = state.reset_index(drop=True)
    dt = float(np.median(np.diff(s.t)))
    ok = (s.roll.abs() < rules.max_roll) & (s.tas > rules.min_tas) & s[["tas", "alt", "rho"]].notna().all(axis=1)
    if kind == "glide":
        ok &= s.throttle <= rules.glide_throttle
    else:
        ok &= (s.throttle >= rules.min_throttle) & (s.power_prop >= rules.min_power)
    ok = ok.to_numpy().copy()  # pandas 3 hands out a read-only view
    # a gap in time also breaks a run
    ok[1:] &= np.diff(s.t) < 1.5 * dt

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
