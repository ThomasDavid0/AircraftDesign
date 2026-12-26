"""Forward prediction: the simulator run from the aircraft's current state over
the rest of the mission, with the current wind.

The mission (the .waypoints file, or the one read from the vehicle) is turned
into legs, and the leg being flown found from the mission item (the n-th pass
over that item when DO_JUMPs repeat it). The leg in progress is shortened by
what is done: a line starts where the aircraft was when the item began, a
loiter has the turns or time already flown on the circle taken off. In RTL the
rest is the return home and the landing; with no mission, too. On the ground,
the whole mission is flown from the start.

Each end of the model is flown ("low", "likely", "high" battery power, and
"measured": likely times the measured over modelled power of the flight so
far, once there are five minutes of it), giving the battery at landing
against the reserve, the time to the point of no return, and whether the next
legs can be flown. The alarms and the page go by the "measured" run once there
is one (`Prediction.basis`): an aircraft drawing 1.5 times its model's power
does not land where the likely end says. The best airspeeds in the current wind are worked out at
the likely end, from `MIN_STALL` times the stall speed up: for endurance (least power), and for range along the current
leg and towards home (least energy per metre over the ground). When the
aircraft gives no wind now, they are worked out in the wind the simulator is
run in (the environment's: ArduPilot's of the last ten minutes, the forecast's,
or calm), and `wind_warning` says so.
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field, replace

import geometry as g
import numpy as np
import pandas as pd

from acdesign.atmosphere import ISA_RHO0
from acdesign.mission.battery import Battery
from acdesign.mission.environment import MissionEnvironment
from acdesign.mission.feasibility import FeasibilityLimits, leg_checks, point_of_no_return
from acdesign.mission.simulator import SimSettings, Simulator
from acdesign.mission.waypoints import Goto, Land, Loiter, Mission, Pattern, SetSpeed, Takeoff
from acdesign.performance.model import ENDS, PerformanceModel

AUTO, RTL = 10, 11
FEASIBILITY_LIMITS = FeasibilityLimits()
MIN_STALL = 1.25  # x the wings-level stall speed: the slowest airspeed recommended, as the test card's slowest
WIND_GAP = 10.0  # s without a wind estimate before it is warned of (a lost message or two is not)
# what the simulator's wind is, by where it came from
WIND_SOURCES = {"measured": "the aircraft's wind of the last ten minutes", "forecast": "the forecast wind", "none": "calm air"}


@dataclass
class Prediction:
    summary: pd.DataFrame  # one row per end
    legs: pd.DataFrame  # the next legs' checks per end
    best: dict  # best airspeeds (EAS and TAS, m/s)
    track: pd.DataFrame  # the basis run, thinned: t, x, y, h, soc
    plan: str  # what is being predicted
    alarms: list[str] = field(default_factory=list)
    t: float = np.nan  # state time it is from
    seconds: float = np.nan  # how long it took
    cloud: float = 1.0  # the fraction of the clear-sky sun it was run with, now
    forecast: str = ""  # the forecast it was run with, and its age
    wind: str = ""  # the wind it was run in, when that is not one measured now
    basis: str = "likely"  # the end the alarms, the track and the page go by: "measured" when there is one
    track_likely: pd.DataFrame = field(default_factory=pd.DataFrame)  # the likely run's, to check the model with


def _local(state: pd.DataFrame, home: g.GPS) -> tuple[np.ndarray, np.ndarray]:
    d = g.GPS(state.lat.to_numpy(), state.lon.to_numpy(), state.alt.to_numpy()) - home
    return d.y, d.x  # east, north


def _current_run(state: pd.DataFrame) -> pd.DataFrame:
    """The samples since the mission item last changed."""
    if "mission_item" not in state:
        return state.iloc[-1:]
    item = state.mission_item.to_numpy()
    change = np.flatnonzero(item != item[-1])
    return state.iloc[change[-1] + 1 :] if len(change) else state


def find_leg(legs: list, item: int, state: pd.DataFrame) -> int | None:
    """Index of the leg being flown for mission item `item`, the n-th pass over
    it when the item has come round n times (DO_JUMP); None if no leg has it."""
    idx = [i for i, leg in enumerate(legs) if leg.item == item and not isinstance(leg, SetSpeed)]
    if not idx:
        later = [i for i, leg in enumerate(legs) if leg.item > item and not isinstance(leg, SetSpeed)]
        return later[0] if later else None
    passes = [[idx[0]]]
    for i in idx[1:]:
        (passes[-1].append(i) if i == passes[-1][-1] + 1 else passes.append([i]))  # Goto + its hold
    n = 1
    if "mission_item" in state:
        it = state.mission_item.to_numpy()
        runs = np.r_[True, it[1:] != it[:-1]] & (it == item)
        n = max(int(runs.sum()), 1)
    return passes[min(n, len(passes)) - 1][0]


def loiter_done(leg: Loiter, run: pd.DataFrame, x: np.ndarray, y: np.ndarray, settings: SimSettings) -> tuple[float, float]:
    """(turns, seconds) flown on the loiter circle in this run of the item."""
    R = abs(leg.radius) * (ISA_RHO0 / run.rho.to_numpy() if settings.scale_loiter_radius and leg.scaled else 1.0)
    r = np.hypot(x - leg.x, y - leg.y)
    on = np.flatnonzero(np.abs(r - R) < 0.25 * R)
    if len(on) == 0:
        return 0.0, 0.0
    i = on[0]
    beta = np.unwrap(np.arctan2(x[i:] - leg.x, y[i:] - leg.y))
    turns = float(np.abs(np.diff(beta)).sum() / (2 * np.pi))
    return turns, float(run.t.iloc[-1] - run.t.iloc[i])


def plan_legs(mission: Mission | None, settings: SimSettings, state: pd.DataFrame, est: dict, home: g.GPS,
              scripts: dict | None = None):  # fmt: skip
    """(legs, start leg index, prev_xy, description) of the rest of the flight."""
    rtl_alt = float(home.alt[0]) + settings.rtl_altitude
    home_legs = [Goto(0.0, 0.0, rtl_alt, -1), Land(0.0, 0.0, -1)]
    if mission is None:
        return home_legs, 0, None, "no mission: the return home and landing"
    legs = mission.legs(settings.loiter_radius, settings.rtl_altitude, scripts=scripts)
    if est["mode_number"] == RTL:
        return home_legs, 0, None, "RTL: the return home and landing"
    item = est["mission_item"]
    i = find_leg(legs, item, state) if item > 0 else None
    if i is None:
        return home_legs, 0, None, f"mission item {item} not in the mission: the return home and landing"
    run = _current_run(state)
    x, y = _local(run, home)
    prev_xy = (float(x[0]), float(y[0]))
    leg = legs[i]
    if isinstance(leg, Loiter) and not leg.to_alt and not leg.unlimited:
        turns, secs = loiter_done(leg, run, x, y, settings)
        legs = list(legs)
        if leg.turns is not None:
            legs[i] = replace(leg, turns=max(leg.turns - turns, 0.0))
        else:
            legs[i] = replace(leg, time=max(leg.time - secs, 0.0))
    elif isinstance(leg, Pattern):
        turns, secs = loiter_done(leg.as_loiter(), run, x, y, settings)
        legs = list(legs)
        if leg.laps is not None:
            legs[i] = replace(leg, laps=max(leg.laps - turns, 0.0))
        elif leg.duration is not None:
            legs[i] = replace(leg, duration=max(leg.duration - float(run.t.iloc[-1] - run.t.iloc[0]), 0.0))
    if isinstance(leg, Takeoff) and est["height"] > 0.9 * (leg.alt - float(home.alt[0])):
        i += 1
    mode = est["mode"]
    note = "" if est["mode_number"] == AUTO else f" (in {mode}: taken as resuming AUTO there)"
    return legs, i, prev_xy, f"the mission from item {item}{note}"


def best_airspeeds(model: PerformanceModel, rho: float, T: float, mass, wind_e: float, wind_n: float,
                   courses: dict[str, float], eas_scale: float = 1.0, eas_max: float = 40.0) -> dict:  # fmt: skip
    """Best airspeeds (EAS as commanded, and TAS) at the likely end: endurance
    (least power), and range along each course (radians from north; least
    energy per metre over the ground). Searched from MIN_STALL x the stall speed
    (it leaves CLmax / CL at 1.35 in a 30 degree bank),
    within the polar's CL range where it has one (polar_range)."""
    k = np.sqrt(ISA_RHO0 / rho) * eas_scale  # TAS per commanded EAS
    v_stall = float(model.stall_speed(rho, mass)) / k
    eas = np.arange(max(MIN_STALL * v_stall, 6.0), eas_max, 0.25)
    tas = eas * k
    op = model.operate(tas, rho, T, mass)
    ok = np.asarray(op["propulsion_ok"], bool)
    in_range = ok & op["cl_in_range"]  # where the polar was fitted or predicted
    if in_range.any():
        ok = in_range
    P = np.where(ok, op["power"], np.inf)
    out = dict(stall_eas=v_stall, polar_range=bool(in_range.any()))
    j = int(np.argmin(P))
    out["endurance_eas"], out["endurance_tas"], out["endurance_power"] = float(eas[j]), float(tas[j]), float(P[j])
    for name, chi in courses.items():
        if not np.isfinite(chi):
            continue
        along = wind_e * np.sin(chi) + wind_n * np.cos(chi)
        cross = -wind_e * np.cos(chi) + wind_n * np.sin(chi)
        ground = np.sqrt(np.clip(tas**2 - cross**2, 0, None)) + along
        cost = np.where(ground > 0.5, P / ground, np.inf)
        j = int(np.argmin(cost))
        out[f"{name}_eas"] = float(eas[j]) if np.isfinite(cost[j]) else np.nan
        out[f"{name}_tas"] = float(tas[j]) if np.isfinite(cost[j]) else np.nan
        out[f"{name}_ground"] = float(ground[j]) if np.isfinite(cost[j]) else np.nan
        out[f"{name}_wh_per_km"] = float(cost[j] / 3.6) if np.isfinite(cost[j]) else np.nan
    return out


def wind_warning(source: str, age: float, measured_now: bool) -> tuple[str, str]:
    """(the alarm, the wind the prediction was run in) when it does not rest on
    a wind measured now; empty when it does. source is a key of WIND_SOURCES,
    age the time since the last wind estimate (s, inf if there was none)."""
    if source == "measured" and age <= WIND_GAP:
        return "", ""
    wind = WIND_SOURCES[source]
    if measured_now:  # the first seconds of an estimate: too few samples for the simulator's wind
        return f"wind only just measured: the prediction is still in {wind}", wind
    why = f"no wind estimate from the aircraft for {age:.0f} s" if np.isfinite(age) else "no wind estimate from the aircraft"
    return f"{why}: the best airspeeds and the prediction are in {wind}", wind


def forward_prediction(
    model: PerformanceModel,
    battery: Battery,
    env: MissionEnvironment,
    settings: SimSettings,
    mission: Mission | None,
    state: pd.DataFrame,
    est: dict,
    t_env: float,
    mass: float | None = None,
    measured_ratio: float | None = None,
    ends=ENDS,
    limits: FeasibilityLimits = FEASIBILITY_LIMITS,
    scripts: dict | None = None,
    wind_source: str = "measured",
    wind_age: float = 0.0,
) -> Prediction:
    """The rest of the flight from `est` (monitor.estimate) at environment time
    t_env (s), at each end; see the module docstring. wind_source says where
    env's wind came from (a key of WIND_SOURCES) and wind_age how old the last
    measured wind is (s, inf for none), for the warning."""
    t_start = time.perf_counter()
    home = mission.home if mission is not None else env.site.gps
    flying = est["airborne"]
    if flying:
        legs, i, prev_xy, plan = plan_legs(mission, settings, state, est, home, scripts)
        start = dict(t=t_env, x=est["x"], y=est["y"], h=est["alt"], psi=np.radians(est["heading"]), V=est["tas"],
                     soc=est["soc_count"], leg=i, prev_xy=prev_xy if prev_xy is not None else (est["x"], est["y"]))  # fmt: skip
    else:
        legs = mission.legs(settings.loiter_radius, settings.rtl_altitude, scripts=scripts) if mission is not None else []
        plan, start, i = "on the ground: the whole mission from takeoff", None, 0
    runs_ends = [(e, e, 1.0) for e in ends]
    if measured_ratio is not None and np.isfinite(measured_ratio):
        runs_ends.append(("measured", "likely", float(measured_ratio)))
    rows, leg_rows, tracks, alarms = [], [], {}, []
    track = pd.DataFrame()
    reserve_wh = battery.energy_between(0, battery.reserve)
    if not legs:
        return Prediction(pd.DataFrame(), pd.DataFrame(), {}, track, "no mission to predict", [], est["t"], 0.0)
    for name, end, scale in runs_ends:
        sim = Simulator(model, battery, env, settings, mass, power_scale=scale)
        run = sim.run(legs, end, soc0=est["soc_count"], heading0=np.radians(est["heading"]), start=start, t0=t_env)
        d = run.data
        if len(d) == 0:
            continue
        pnr_abs, margin = point_of_no_return(sim, run, every=max(30.0, settings.dt))
        t0 = float(d.t.iloc[0])
        if np.isinf(pnr_abs):
            pnr = np.inf
        elif (margin.margin < 0).iloc[0]:
            pnr = 0.0
        else:
            pnr = (pnr_abs - t0) / 60
        soc_end = float(d.soc.iloc[-1])
        before_land = d[d.leg_kind != "Land"]
        home = before_land.iloc[-1] if len(before_land) else d.iloc[0]
        rows.append(dict(
            end=name, reason=run.reason, minutes_left=float(d.t.iloc[-1] - t0) / 60, soc_end=soc_end,
            margin_wh=float(battery.energy_between(0, soc_end) - reserve_wh),
            min_margin_wh=float(battery.energy_between(0, float(d.soc.min())) - reserve_wh), energy_battery_wh=float(d.energy_battery.iloc[-1]),
            energy_solar_wh=float(d.energy_solar.iloc[-1]), pnr_minutes=pnr, home_margin_now_wh=float(margin.margin.iloc[0]),
            power_scale=scale, minutes_to_landing=float(home.t - t0) / 60,
            energy_to_landing_wh=float(home.energy_battery),
        ))  # fmt: skip
        lc = leg_checks(run, limits)
        lc["end"] = name
        leg_rows.append(lc.head(2))
        if name in ("likely", "measured"):
            track = d[["t", "x", "y", "h", "soc", "item", "energy_battery"]].iloc[:: max(len(d) // 400, 1)].copy()
            track["t"] = track.t - t0
            tracks[name] = track
    summary = pd.DataFrame(rows)
    if len(summary) == 0:
        return Prediction(summary, pd.DataFrame(), {}, track, plan + ": nothing left to fly", [], est["t"],
                          time.perf_counter() - t_start)  # fmt: skip
    legs_df = pd.concat(leg_rows, ignore_index=True) if leg_rows else pd.DataFrame()
    # best airspeeds now
    e = env.at(t_env, est["alt"])
    courses = {"home": float(np.arctan2(-est["x"], -est["y"])) if est["distance"] > 50 else np.nan}
    leg_info = {}
    if flying and i < len(legs) and hasattr(legs[i], "x") and not isinstance(legs[i], Land):
        courses["leg"] = float(np.arctan2(legs[i].x - est["x"], legs[i].y - est["y"]))
        leg_info = dict(leg_item=int(legs[i].item), leg_kind=type(legs[i]).__name__,
                        leg_distance=float(np.hypot(legs[i].x - est["x"], legs[i].y - est["y"])))  # fmt: skip
    measured_now = bool(np.isfinite(est["wind_e"]) and np.isfinite(est["wind_n"]))
    wind_e, wind_n = (est["wind_e"], est["wind_n"]) if measured_now else (float(e["wind_e"]), float(e["wind_n"]))
    best = best_airspeeds(model, float(e["rho"]), float(e["T"]), mass, wind_e, wind_n, courses,
                          settings.airspeed_scale) | leg_info  # fmt: skip
    warning, wind = wind_warning(wind_source, wind_age, measured_now)
    if warning:
        alarms.append(warning)
    best["wind"] = "" if measured_now else wind
    basis = "measured" if "measured" in set(summary.end) else "likely"
    lk = summary[summary.end == basis]
    if len(lk):
        r = lk.iloc[0]
        at = f" at the power measured so far ({r.power_scale:.2f} x model)" if basis == "measured" else ""
        if not np.isfinite(r.margin_wh):
            alarms.append("no battery prediction: the model gives no power for part of the flight (outside its range)")
        elif r.margin_wh < 0:
            alarms.append(f"likely lands {-r.margin_wh:.0f} Wh below the reserve{at} ({r.reason})")
        elif r.min_margin_wh < 0:
            alarms.append(f"goes {-r.min_margin_wh:.0f} Wh below the reserve on the way{at}, and counts on the sun to recover")
        if np.isfinite(r.pnr_minutes) and r.pnr_minutes < 5:
            alarms.append("past the point of no return" if r.pnr_minutes == 0 else
                          f"point of no return in {r.pnr_minutes:.1f} min")  # fmt: skip
        nxt = legs_df[(legs_df.end == basis)] if len(legs_df) else legs_df
        for row in nxt.itertuples():
            if not row.ok:
                alarms.append(f"leg {row.leg} ({row.kind}, item {row.item}): {row.problems}")
    return Prediction(summary, legs_df, best, tracks.get(basis, track), plan, alarms, est["t"], time.perf_counter() - t_start,
                      wind=wind, basis=basis, track_likely=tracks.get("likely", track))  # fmt: skip
