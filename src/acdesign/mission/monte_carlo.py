"""Monte Carlo feasibility: the mission flown many times with each part of the
model drawn between its ends and the weather drawn from the forecast's members.

The model's ends (low, likely, high battery power) take every part at its end
together. Here each part is drawn on its own, as a position u in [-1, 1]
between its low (-1), likely (0) and high (+1) ends:

- the drag polar: CD = likely + |u| (end - likely) at the same CL and Re;
- the propulsion map: battery power for the thrust, likewise (a point can be
  flown where both maps it lies between can fly it);
- the solar cells' efficiency, likewise (low battery power is high efficiency).

u is triangular on [-1, 1] with its mode at 0 (`dist="triangular"`, the ends as
the bounds of what is plausible, the likely value the most likely) or uniform.
The forecast's member is drawn uniformly: an ensemble's members, or the
analogue days (forecast.py); a single environment for no weather spread.

Each draw is one simulator run (no point of no return, which costs as much
again; `pnr=True` adds it). The report gives the probability of landing above
the reserve (and of never going below it in flight: a solar aircraft can dip
below it and recharge), of the whole mission being feasible, and of each leg
being feasible (the checks of feasibility.leg_checks), the percentiles of the margin
at landing, and the rank correlation of the margin with each part and with the
member's weather, to say what the margin hangs on.

Runs go to worker processes (`workers`, default the CPU count less one); the
environments and model are pickled to them once.
"""

from __future__ import annotations

import copy
import os
import time
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, field

import numpy as np
import pandas as pd
from loguru import logger

from acdesign.performance.model import ENDS, PerformanceModel, Polar, PropulsionMap

from .battery import Battery
from .environment import MissionEnvironment
from .feasibility import FeasibilityLimits, leg_checks, point_of_no_return
from .simulator import SimSettings, Simulator

PARTS = ("polar", "propulsion", "solar")
LIMITS = FeasibilityLimits()


# --- a model between its ends --------------------------------------------------------


def _other(ends: dict, u: float):
    return ends["high"] if u > 0 else ends["low"]


@dataclass
class BlendedPolar(Polar):
    """A polar |u| of the way from the likely polar to the low (u < 0) or high
    (u > 0) one."""

    ends: dict
    u: float

    def __post_init__(self):
        self.cl_range, self.re_range = self.ends["likely"].cl_range, self.ends["likely"].re_range

    def cd(self, cl, re):
        c = self.ends["likely"].cd(cl, re)
        return c if self.u == 0 else c + abs(self.u) * (_other(self.ends, self.u).cd(cl, re) - c)


@dataclass
class BlendedPropulsion(PropulsionMap):
    """A propulsion map |u| of the way from the likely map to an end."""

    ends: dict
    u: float

    def __post_init__(self):
        o, lk, w = _other(self.ends, self.u), self.ends["likely"], abs(self.u)
        self.idle_power = lk.idle_power + w * (o.idle_power - lk.idle_power)
        self.off_power = lk.off_power + w * (o.off_power - lk.off_power)

    def power(self, thrust, airspeed, rho):
        p, ok = self.ends["likely"].power(thrust, airspeed, rho)
        if self.u == 0:
            return p, ok
        po, oko = _other(self.ends, self.u).power(thrust, airspeed, rho)
        return p + abs(self.u) * (po - p), ok & oko


def blended_model(model: PerformanceModel, u_polar: float, u_propulsion: float, u_solar: float) -> PerformanceModel:
    """The model with each part at its draw, at every end (fly it at "likely")."""
    m = copy.copy(model)
    pol = BlendedPolar(model.polars, float(u_polar))
    prop = BlendedPropulsion(model.propulsion, float(u_propulsion))
    m.polars, m.propulsion = dict.fromkeys(ENDS, pol), dict.fromkeys(ENDS, prop)
    if model.solar is not None:
        e = model.solar.efficiency
        eff = e["likely"] + abs(u_solar) * (_other(e, u_solar) - e["likely"])
        m.solar = copy.copy(model.solar)
        m.solar.efficiency = dict.fromkeys(ENDS, float(eff))
    return m


# --- drawing --------------------------------------------------------------------------


def draw(n: int, members: int = 1, dist: str = "triangular", seed: int = 0) -> pd.DataFrame:
    """n draws of each part's u and the forecast member."""
    rng = np.random.default_rng(seed)
    out = {}
    for p in PARTS:
        out[f"u_{p}"] = rng.triangular(-1, 0, 1, n) if dist == "triangular" else rng.uniform(-1, 1, n)
    out["member"] = rng.integers(0, members, n)
    return pd.DataFrame(out)


# --- running ----------------------------------------------------------------------------

_JOB: dict = {}


def _init(job: dict):
    _JOB.clear()
    _JOB.update(job)


def _one(item: tuple[dict, dict]) -> tuple[dict, pd.DataFrame]:
    row, call = item
    j = _JOB | call
    model = blended_model(j["model"], row["u_polar"], row["u_propulsion"], row["u_solar"])
    sim = Simulator(model, j["battery"], j["envs"][int(row["member"])], j["settings"], j["mass"])
    run = sim.run(j["legs"], "likely", j["soc0"], j["heading0"], t0=j["t0"])
    d = run.data
    bat = j["battery"]
    soc_end = float(d.soc.iloc[-1]) if len(d) else j["soc0"]
    reserve_wh = float(bat.energy_between(0, bat.reserve))
    margin = float(bat.energy_between(0, soc_end)) - reserve_wh
    lc = leg_checks(run, j["limits"])
    out = dict(row, reason=run.reason, duration_min=float(d.t.iloc[-1] - d.t.iloc[0]) / 60 if len(d) else 0.0,
               energy_battery_wh=float(d.energy_battery.iloc[-1]) if len(d) else 0.0,
               energy_solar_wh=float(d.energy_solar.iloc[-1]) if len(d) else 0.0, soc_end=soc_end,
               soc_min=float(d.soc.min()) if len(d) else soc_end, margin_wh=margin,
               min_margin_wh=float(bat.energy_between(0, d.soc.min())) - reserve_wh if len(d) else margin,
               above_reserve=bool(margin >= 0 and run.reason == "mission complete"),
               legs_ok=bool(lc.ok.all()) if len(lc) else False)  # fmt: skip
    out["never_below_reserve"] = bool(out["min_margin_wh"] >= 0 and out["above_reserve"])
    out["feasible"] = out["above_reserve"] and out["legs_ok"]
    if j["pnr"]:
        pnr, _ = point_of_no_return(sim, run)
        out["point_of_no_return_min"] = (pnr - j["t0"]) / 60 if np.isfinite(pnr) else np.inf
    lc = lc[["leg", "kind", "item", "ok", "problems", "duration_s", "energy_battery_wh"]].assign(draw=row["draw"])
    return out, lc


@dataclass
class MonteCarloReport:
    samples: pd.DataFrame  # one row per draw
    legs: pd.DataFrame  # one row per draw and leg
    weather: pd.DataFrame | None = None  # per member (Forecast.summary), for the correlations
    seconds: float = np.nan
    notes: list[str] = field(default_factory=list)

    @property
    def probabilities(self) -> dict:
        s = self.samples
        return dict(above_reserve=float(s.above_reserve.mean()), never_below_reserve=float(s.never_below_reserve.mean()),
                    feasible=float(s.feasible.mean()), legs_ok=float(s.legs_ok.mean()), n=len(s))  # fmt: skip

    def leg_probabilities(self) -> pd.DataFrame:
        """Per leg, the fraction of draws in which it was flown and feasible, and
        the problems that came up."""
        g = self.legs.groupby(["leg", "kind", "item"], sort=True)
        out = g.agg(flown=("draw", "nunique"), ok=("ok", "mean"), duration_s=("duration_s", "median"),
                    energy_wh=("energy_battery_wh", "median")).reset_index()  # fmt: skip
        out["flown"] = out.flown / len(self.samples)
        probs = g.problems.apply(lambda p: ", ".join(sorted({x for ps in p if ps for x in ps.split(", ")})))
        out["problems"] = probs.to_numpy()
        return out

    def margin_percentiles(self, q=(5, 10, 25, 50, 75, 90, 95), column: str = "margin_wh") -> dict:
        return {f"p{p}": float(np.percentile(self.samples[column], p)) for p in q}

    def sensitivity(self, column: str = "min_margin_wh") -> pd.Series:
        """Spearman rank correlation of a result (default the lowest margin over
        the reserve in flight) with each part's u and with the member's
        weather."""
        s = self.samples.copy()
        cols = [f"u_{p}" for p in PARTS]
        if self.weather is not None and s.member.nunique() > 1:
            w = self.weather.set_index("member")
            for c in w.columns:
                s[c] = w[c].reindex(s.member).to_numpy()
                cols.append(c)
        r = s[cols + [column]].rank().corr()[column].drop(column)
        return r.dropna().sort_values(key=np.abs, ascending=False)

    def to_markdown(self) -> str:
        p = self.probabilities
        m = self.margin_percentiles()
        mm = self.margin_percentiles(column="min_margin_wh")
        lines = [f"{p['n']} draws: lands above the reserve {p['above_reserve']:.0%} (never below it in flight "
                 f"{p['never_below_reserve']:.0%}), every leg feasible {p['legs_ok']:.0%}, lands above the reserve "
                 f"with every leg feasible {p['feasible']:.0%}.", "",
                 "Margin over the reserve (Wh) at landing: " + ", ".join(f"{k} {v:.1f}" for k, v in m.items()) + "; at "
                 "its lowest in flight: " + ", ".join(f"{k} {v:.1f}" for k, v in mm.items()) + ".",
                 "", "| leg | kind | item | flown | feasible | median s | median Wh | problems |",
                 "| --- | --- | --- | --- | --- | --- | --- | --- |"]  # fmt: skip
        for r in self.leg_probabilities().itertuples():
            lines.append(f"| {r.leg} | {r.kind} | {r.item} | {r.flown:.0%} | {r.ok:.0%} | {r.duration_s:.0f} | "
                         f"{r.energy_wh:.1f} | {r.problems} |")  # fmt: skip
        stopped = self.samples[self.samples.reason != "mission complete"]
        if len(stopped):
            counts = stopped.reason.value_counts()
            lines += ["", f"{len(stopped)} draws did not complete the mission: "
                      + ", ".join(f"{r} {n}" for r, n in counts.items()) + "."]  # fmt: skip
        worst = self.samples.nsmallest(min(5, len(self.samples)), "min_margin_wh")
        cols = [c for c in ("member", "u_polar", "u_propulsion", "u_solar", "min_margin_wh", "margin_wh", "reason")
                if c in worst]  # fmt: skip
        if self.weather is not None and "cloud_factor" in self.weather:
            w = self.weather.set_index("member")
            worst = worst.assign(cloud_factor=w.cloud_factor.reindex(worst.member).to_numpy())
            cols.insert(4, "cloud_factor")
        lines += ["", "The five draws with the lowest margin in flight:", "", "| " + " | ".join(cols) + " |",
                  "|" + " --- |" * len(cols)]  # fmt: skip
        for r in worst[cols].itertuples(index=False):
            lines.append("| " + " | ".join(f"{v:.2f}" if isinstance(v, float) else str(v) for v in r) + " |")
        sens = self.sensitivity()
        if len(sens):
            lines += ["", "Rank correlation of the lowest margin in flight with: "
                      + ", ".join(f"{k} {v:+.2f}" for k, v in sens.items())]  # fmt: skip
        return "\n".join(lines)


class MonteCarloPool:
    """Worker processes holding the model, battery, environments and settings,
    for running many missions (an optimiser's plans) without sending them
    again: `run(legs, ...)` is monte_carlo for one plan. Use as a context
    manager, or close() it."""

    def __init__(self, model: PerformanceModel, battery: Battery, envs, settings: SimSettings,
                 mass: float | None = None, limits: FeasibilityLimits = LIMITS, workers: int | None = None):  # fmt: skip
        self.envs = [envs] if isinstance(envs, MissionEnvironment) else list(envs)
        self.job = dict(model=model, battery=battery, envs=self.envs, settings=settings, mass=mass, limits=limits)
        self.workers = max((os.cpu_count() or 2) - 1, 1) if workers is None else workers
        self._ex = None
        if self.workers > 1:
            self._ex = ProcessPoolExecutor(self.workers, initializer=_init, initargs=(self.job,))

    def run(self, legs: list, n: int = 200, t0: float = 0.0, soc0: float = 1.0, heading0: float = 0.0,
            dist: str = "triangular", seed: int = 0, pnr: bool = False, weather: pd.DataFrame | None = None,
            draws: pd.DataFrame | None = None) -> MonteCarloReport:  # fmt: skip
        """n random draws, or the given draws (u_polar, u_propulsion, u_solar,
        member; e.g. every part at an end over chosen members)."""
        draws = draw(n, len(self.envs), dist, seed) if draws is None else draws.reset_index(drop=True).copy()
        draws["draw"] = np.arange(len(draws))
        call = dict(legs=legs, t0=t0, soc0=soc0, heading0=heading0, pnr=pnr)
        items = [(r, call) for r in draws.to_dict("records")]
        t_start = time.perf_counter()
        if self._ex is None or len(items) < 4:
            _init(self.job)
            results = [_one(it) for it in items]
        else:
            chunk = max(len(items) // (self.workers * 4), 1)
            results = list(self._ex.map(_one, items, chunksize=chunk))
        seconds = time.perf_counter() - t_start
        samples = pd.DataFrame([r for r, _ in results])
        legs_df = pd.concat([lc for _, lc in results], ignore_index=True)
        return MonteCarloReport(samples, legs_df, weather, seconds)

    def close(self):
        if self._ex is not None:
            self._ex.shutdown()
            self._ex = None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


def monte_carlo(
    model: PerformanceModel,
    battery: Battery,
    envs: MissionEnvironment | list[MissionEnvironment],
    settings: SimSettings,
    legs: list,
    n: int = 200,
    t0: float = 0.0,
    mass: float | None = None,
    soc0: float = 1.0,
    heading0: float = 0.0,
    limits: FeasibilityLimits = LIMITS,
    dist: str = "triangular",
    seed: int = 0,
    workers: int | None = None,
    pnr: bool = False,
    weather: pd.DataFrame | None = None,
    draws: pd.DataFrame | None = None,
) -> MonteCarloReport:
    """n draws of the mission (see the module docstring). envs is one
    environment or one per forecast member (Forecast.environments); weather is
    the forecast's per-member summary (Forecast.summary) for the correlations.
    draws, if given, replaces the random ones."""
    with MonteCarloPool(model, battery, envs, settings, mass, limits, workers if n >= 4 else 1) as pool:
        rep = pool.run(legs, n, t0, soc0, heading0, dist, seed, pnr, weather, draws)
    logger.info(f"Monte Carlo: {len(rep.samples)} draws in {rep.seconds:.1f} s on {pool.workers} worker(s)")
    return rep
