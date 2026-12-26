"""Is a mission feasible? The simulator flown at the model's three ends.

For each end ("low", "likely", "high" battery power) the mission is simulated
and checked:

- the battery at landing against the reserve (state of charge and Wh above it),
  and at its lowest in flight (soc_min, min_margin_wh): a solar aircraft can go
  below the reserve and recharge, which is reported but not a failure;
- the point of no return: the last time at which the energy left, less the
  reserve, still takes the aircraft home from where it is (at the cruise
  airspeed, against the wind at its height, then down; no solar power counted);
- each leg: the climb (time with the commanded climb cut back by the
  propulsion, and the climb rate achieved), the stall margin (CLmax / CL, the
  smallest on the leg, turns included), the propulsion and battery in range,
  and the ground speed (the smallest on the leg: into the wind).

The report has a row per leg and end (`legs`), one per end (`summary`), and
whether the mission is feasible at each end. monte_carlo.py samples the model's
parts between their ends and the forecast's members.
"""

from dataclasses import dataclass, field

import numpy as np
import pandas as pd

from acdesign.performance.model import ENDS

from .simulator import SimResult, Simulator


@dataclass(frozen=True)
class FeasibilityLimits:
    min_stall_margin: float = 1.2  # CLmax / CL: about 10% above the stall speed
    min_ground_speed: float = 3.0  # m/s
    max_climb_limited: float = 0.5  # fraction of a climbing leg with the climb cut back


@dataclass
class FeasibilityReport:
    summary: pd.DataFrame
    legs: pd.DataFrame
    runs: dict[str, SimResult] = field(repr=False)
    limits: FeasibilityLimits = FeasibilityLimits()

    @property
    def feasible(self) -> dict[str, bool]:
        return dict(zip(self.summary.end, self.summary.feasible))

    def to_markdown(self) -> str:
        s = self.summary.copy()
        cols = ["end", "feasible", "reason", "duration_min", "energy_battery_wh", "soc_end", "reserve",
                "margin_wh", "point_of_no_return_min", "problems"]  # fmt: skip
        out = ["| " + " | ".join(cols) + " |", "|" + " --- |" * len(cols)]
        for _, r in s[cols].iterrows():
            out.append("| " + " | ".join(_fmt(v) for v in r) + " |")
        return "\n".join(out)


def _fmt(v) -> str:
    if isinstance(v, float | np.floating):
        return "-" if not np.isfinite(v) else f"{v:.2f}"
    return str(v)


def point_of_no_return(sim: Simulator, run: SimResult, every: float = 30.0) -> tuple[float, pd.DataFrame]:
    """The last time (s from the environment's start, as run.data.t) at which the
    aircraft can still get home with the reserve, and the margin (Wh) against
    time. inf if it can at every point; the run's first time if it never can."""
    d = run.data
    bat = sim.battery
    step = max(int(round(every / max(d.t.iloc[1] - d.t.iloc[0], 1e-9))), 1) if len(d) > 1 else 1
    pts = d.iloc[::step]
    reserve = bat.energy_between(0, bat.reserve)
    left = np.array([bat.energy_between(0, s) for s in pts.soc]) - reserve
    need = np.array([sim.return_energy(r.t, r.x, r.y, r.h, run.end) for r in pts.itertuples()])
    margin = pd.DataFrame(dict(t=pts.t.to_numpy(), left=left, need=need, margin=left - need))
    bad = np.flatnonzero(margin.margin.to_numpy() < 0)
    if len(bad) == 0:
        return np.inf, margin
    i = bad[0]
    return float(margin.t.iloc[max(i - 1, 0)]), margin


def leg_checks(run: SimResult, limits: FeasibilityLimits = FeasibilityLimits()) -> pd.DataFrame:
    d = run.data
    dt = float(d.t.iloc[1] - d.t.iloc[0]) if len(d) > 1 else 1.0
    rows = []
    for (leg, kind), g in d.groupby(["leg", "leg_kind"], sort=True):
        climbing = g.climb_cmd > 0.1
        limited = float(g.climb_limited[climbing].mean()) if climbing.any() else 0.0
        problems = []
        if g.stall_margin.min() < limits.min_stall_margin:
            problems.append("stall margin")
        if g.ground_speed.min() < limits.min_ground_speed:
            problems.append("ground speed")
        if limited > limits.max_climb_limited:
            problems.append("climb power")
        if not g.propulsion_ok.all():
            problems.append("propulsion out of range")
        if not g.battery_ok.all():
            problems.append("battery power")
        rows.append(
            dict(
                end=run.end,
                leg=int(leg),
                kind=kind,
                item=int(g.item.iloc[0]),
                duration_s=len(g) * dt,
                energy_battery_wh=float(g.power_battery.sum() * dt / 3600),
                solar_wh=float(g.power_solar.sum() * dt / 3600),
                climb_achieved=float(g.climb[climbing].mean()) if climbing.any() else np.nan,
                climb_commanded=float(g.climb_cmd[climbing].mean()) if climbing.any() else np.nan,
                climb_limited=limited,
                min_stall_margin=float(g.stall_margin.min()),
                min_ground_speed=float(g.ground_speed.min()),
                soc_end=float(g.soc.iloc[-1]),
                ok=not problems,
                problems=", ".join(problems),
            )
        )
    return pd.DataFrame(rows)


def feasibility(
    sim: Simulator, legs, ends=ENDS, limits: FeasibilityLimits = FeasibilityLimits(), soc0: float = 1.0,
    heading0: float = 0.0, t0: float = 0.0,
) -> FeasibilityReport:  # fmt: skip
    """The mission flown at each end from the ground at t0 (s from the
    environment's start). Times in the report are from the launch."""
    runs, summary, per_leg = {}, [], []
    for end in ends:
        run = sim.run(legs, end, soc0, heading0, t0=t0)
        runs[end] = run
        lg = leg_checks(run, limits)
        per_leg.append(lg)
        pnr, _ = point_of_no_return(sim, run)
        s = run.summary
        reserve_wh = sim.battery.energy_between(0, sim.battery.reserve)
        margin = sim.battery.energy_between(0, s["soc_end"]) - reserve_wh
        problems = sorted({p for ps in lg.problems if ps for p in ps.split(", ")})
        if s["reason"] != "mission complete":
            problems.insert(0, s["reason"])
        if not margin >= 0:  # NaN too: no power for part of the flight is not a pass
            problems.insert(0, "lands below the reserve")
        summary.append(
            dict(
                end=end,
                feasible=not problems,
                reason=s["reason"],
                duration_min=s["duration"] / 60,
                energy_load_wh=s["energy_load"],
                energy_solar_wh=s["energy_solar"],
                energy_battery_wh=s["energy_battery"],
                soc_end=s["soc_end"],
                soc_min=s["soc_min"],
                min_margin_wh=sim.battery.energy_between(0, s["soc_min"]) - reserve_wh,
                reserve=sim.battery.reserve,
                margin_wh=margin,
                point_of_no_return_min=(pnr - t0) / 60,
                min_stall_margin=s["min_stall_margin"],
                problems=", ".join(problems),
            )
        )
    return FeasibilityReport(pd.DataFrame(summary), pd.concat(per_leg, ignore_index=True), runs, limits)
