"""A February mission at the stand-in site: its feasibility, Monte Carlo and an
optimised version.

The site is the stand-in for the Chile campaign (decision 5): -22.95, -67.80,
ground at 4000 m. The aircraft is MACE0 unless --aircraft gives another
aircraft file (MACE2's is examples/solar_plane/mace2/mace2_aircraft.json): its hybrid model (predicted polar, propulsion fitted to its
logs; the MACE0 model accepted in decision 10) when the local flight-test data
is there, otherwise the predicted model, which reads about 1.5x low in power.
Two 4S 5 Ah LiPo packs (as assumed in the phase 2 replay), 20% reserve.

The mission (`plan_legs`): take off, climb in circles over home to the station
height, fly 5 km east to the station, fly a scripted pattern there (a Lua path,
described as a `Pattern`: circles at a speed and radius) for the time on
station, part of it after a climb to a top height (storing solar energy as
height), fly home at that height, come down in circles and land. Its variables
(`Plan`): launch time, the airspeeds climbing, in transit and on the pattern,
the pattern's radius, the top height and when on station to climb to it.

The weather is a forecast where one reaches the date (16 days); further ahead,
the analogue days: the same date's weather in past years, +-14 days, from
Open-Meteo's historical forecast archive (cached; mission.forecast). The
feasibility at low/likely/high is in the median of those days; the Monte Carlo
draws the model's parts and the days.

    python examples/february/february_plan.py            # base plan, Monte Carlo, optimised plan
    python examples/february/february_plan.py --n 100 --no-optimise
    python examples/february/february_plan.py --offline  # cached forecasts only
    python examples/february/february_plan.py --aircraft local/mace2/mace2_aircraft.json "--site=LAT,LON,ALT"
    python examples/february/february_plan.py --forecast FILE --day 2026-02-10  # one cached forecast

Outputs (results markdown, the plans as .waypoints with the pattern noted) go
to this folder for MACE0's predicted model, to MACE0's flight_test_data
(excluded from the repository) for its hybrid model, as it is derived from the
logs, and to a flight_test_data next to the file for an --aircraft.
"""

from __future__ import annotations

import argparse
import sys
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np
import pandas as pd

HERE = Path(__file__).parent
MACE0 = HERE.parent / "solar_plane" / "mace0"
sys.path.insert(0, str(MACE0))

from acdesign.mission.battery import Battery  # noqa: E402
from acdesign.mission.environment import Site  # noqa: E402
from acdesign.mission.feasibility import FeasibilityReport, feasibility, leg_checks  # noqa: E402
from acdesign.mission.forecast import Forecast, analogue_forecast, get_forecast  # noqa: E402
from acdesign.mission.monte_carlo import MonteCarloPool, monte_carlo  # noqa: E402
from acdesign.mission.optimise import optimise  # noqa: E402
from acdesign.mission.simulator import SimSettings, Simulator  # noqa: E402
from acdesign.mission.waypoints import Goto, Land, Loiter, Pattern, SetSpeed, Takeoff  # noqa: E402
from acdesign.performance.model import PerformanceModel  # noqa: E402

SITE = Site(-22.95, -67.80, 4000.0, "America/Santiago", "stand-in")
DAY = "2027-02-10"
STATION = (5000.0, 0.0)  # m east, north of home
STATION_HEIGHT = 6000.0  # m AMSL, the lowest the pattern is flown
STATION_TIME = 2 * 3600.0  # s on the pattern
DAY_START = 6.0  # h local: the environment's time base starts here
WINDOW = 14 * 3600.0  # s of environment from DAY_START

# ArduPlane settings for MACE0 (as flown in its logs where known)
SETTINGS = SimSettings(dt=2.0, airspeed=12.0, max_bank=np.radians(35), climb_max=2.0, sink_min=1.0, sink_max=3.0,
                       loiter_radius=100.0, rtl_altitude=200.0, land_sink=1.0, max_time=10 * 3600.0)  # fmt: skip


@dataclass(frozen=True)
class Plan:
    launch: float = 10.0  # h local
    eas_climb: float = 12.0  # m/s
    eas_transit: float = 13.0
    eas_pattern: float = 12.0
    radius: float = 150.0  # m, the pattern's
    top: float = 6000.0  # m AMSL, the height climbed to on station (6000: no climb)
    climb_at: float = 0.5  # fraction of the time on station before climbing to the top

    def bounds(self) -> dict:
        return dict(launch=(8.0, 14.0), eas_climb=(10.5, 15.0), eas_transit=(10.5, 16.0), eas_pattern=(10.5, 15.0),
                    radius=(80.0, 400.0), top=(STATION_HEIGHT, STATION_HEIGHT + 1000.0), climb_at=(0.0, 1.0))  # fmt: skip


def set_site(text: str, timezone: str):
    """Plan for another site: the station keeps its place and height relative to home."""
    global SITE, STATION_HEIGHT
    lat, lon, alt = (float(v) for v in text.split(","))
    STATION_HEIGHT = alt + (STATION_HEIGHT - SITE.alt)
    SITE = Site(lat, lon, alt, timezone, "campaign")


def plan_legs(p: Plan, ground: float | None = None) -> list:
    ground = SITE.alt if ground is None else ground
    x, y = STATION
    first = STATION_TIME * p.climb_at
    legs = [
        Takeoff(ground + 300.0, 1),
        SetSpeed(p.eas_climb, 2),
        Loiter(0.0, 0.0, STATION_HEIGHT, SETTINGS.loiter_radius, to_alt=True, item=3),
        SetSpeed(p.eas_transit, 4),
        Goto(x, y, STATION_HEIGHT, 5),
    ]
    band = 100.0
    if first > 0:
        legs.append(Pattern(x, y, p.eas_pattern, 0.0, STATION_HEIGHT - band, STATION_HEIGHT + band, duration=first,
                            item=6, radius_m=p.radius, name="pattern low"))  # fmt: skip
    if p.top > STATION_HEIGHT + 10 and first < STATION_TIME:
        legs.append(Loiter(x, y, p.top, p.radius, to_alt=True, item=7, scaled=False))
    if first < STATION_TIME:
        legs.append(Pattern(x, y, p.eas_pattern, 0.0, p.top - band, p.top + band, duration=STATION_TIME - first,
                            item=8, radius_m=p.radius, name="pattern top"))  # fmt: skip
    top = max(p.top, STATION_HEIGHT)
    legs += [
        SetSpeed(p.eas_transit, 9),
        Goto(0.0, 0.0, top, 10),
        Loiter(0.0, 0.0, ground + 200.0, SETTINGS.loiter_radius, to_alt=True, item=11),  # down in circles
        Land(0.0, 0.0, 12),
    ]
    return legs


# --- the aircraft and the weather ----------------------------------------------------------


def aircraft(predicted: bool = False, path: Path | None = None) -> tuple[PerformanceModel, Battery, str, Path]:
    """(model, battery, tag for the output files, output folder): MACE0, or the
    aircraft of an aircraft file (acdesign-live's). An aircraft file and models
    fitted to logs are work data, so their outputs stay out of the repository."""
    if path is not None:
        from acdesign.live import Aircraft

        ac = Aircraft.from_json(path)
        model = ac.model if ac.mass is None else replace(ac.model, mass=ac.mass)
        here = path.resolve().parent
        folder = here if "flight_test_data" in here.parts else here / "flight_test_data"
        global SETTINGS
        SETTINGS = replace(SETTINGS, airspeed_scale=ac.setup.airspeed_scale)  # a sensor known to misread flies another speed
        if ac.unconfirmed:
            print(f"{model.name}: still placeholders: {', '.join(ac.unconfirmed)}")
        return model, ac.battery, model.name.lower().replace(" ", "_"), folder
    from mace0_model import OUT, SOLAR, predicted_model

    hybrid = OUT / "mace0_hybrid.json"
    if hybrid.exists() and not predicted:
        model = PerformanceModel.load(hybrid)
        model.solar = model.solar or SOLAR
        is_hybrid = True
    else:
        model, is_hybrid = predicted_model(), False
    battery = Battery(4, 10.0, 0.017, reserve=0.2, name="MACE0 2 x 4S 5 Ah")
    return model, battery, "hybrid" if is_hybrid else "predicted", MACE0 / "flight_test_data" if is_hybrid else HERE


def weather(offline: bool = False, path: Path | None = None) -> Forecast:
    if path is not None:
        return Forecast.load(path, SITE)
    day = pd.Timestamp(DAY, tz="UTC")
    if day - pd.Timestamp.now(tz="UTC") < pd.Timedelta(days=14):
        return get_forecast(SITE, day - pd.Timedelta(days=3), day + pd.Timedelta(days=1), kind="ensemble",
                            offline=offline)  # fmt: skip
    return analogue_forecast(SITE, DAY, years=(2024, 2025, 2026), window_days=14, offline=offline)


def day_start(day: str = DAY) -> pd.Timestamp:
    return SITE.time(f"{day} {int(DAY_START):02d}:00").tz_convert("UTC")


def t_launch(p: Plan) -> float:
    return (p.launch - DAY_START) * 3600.0


# --- the pieces ------------------------------------------------------------------------------


def base_feasibility(model, battery, env, p: Plan) -> FeasibilityReport:
    sim = Simulator(model, battery, env, SETTINGS)
    return feasibility(sim, plan_legs(p), heading0=np.pi / 2, t0=t_launch(p))


def objective(model, battery, env):
    """The lowest battery margin over the reserve in flight at the low end of
    the margin (the model's high battery power end; Wh, to maximise), less
    20 Wh for each leg not feasible at the high or likely end and for a run
    that does not complete the mission."""
    reserve_wh = float(battery.energy_between(0, battery.reserve))

    def f(p: Plan) -> tuple[float, dict]:
        legs = plan_legs(p)
        out, score = {}, 0.0
        for end in ("high", "likely"):
            run = Simulator(model, battery, env, SETTINGS).run(legs, end, heading0=np.pi / 2, t0=t_launch(p))
            d = run.data
            low = float(battery.energy_between(0, d.soc.min())) - reserve_wh
            bad = int((~leg_checks(run).ok).sum()) + (run.reason != "mission complete")
            out[end] = dict(min_margin_wh=low, margin_wh=float(battery.energy_between(0, d.soc.iloc[-1])) - reserve_wh,
                            bad_legs=bad, minutes=float(d.t.iloc[-1] - d.t.iloc[0]) / 60)  # fmt: skip
            if end == "high":
                score = low
            score -= 20.0 * bad
        return score, out

    return f


def robust_objective(pool: MonteCarloPool, members: list[int], q: float = 10.0):
    """The q-th percentile, over the given weather members, of the lowest
    battery margin over the reserve in flight with every part of the model at
    its high battery-power end (Wh, to maximise), less 50 Wh times the share
    of members in which a leg is not feasible. Each plan is flown once per
    member in the pool's workers."""
    draws = pd.DataFrame(dict(u_polar=1.0, u_propulsion=1.0, u_solar=1.0, member=members))

    def f(p: Plan) -> tuple[float, dict]:
        rep = pool.run(plan_legs(p), t0=t_launch(p), heading0=np.pi / 2, draws=draws)
        s = rep.samples
        score = float(np.percentile(s.min_margin_wh, q)) - 50.0 * float((~s.legs_ok).mean())
        return score, dict(p10=float(np.percentile(s.min_margin_wh, q)), empty=int((s.reason == "battery empty").sum()),
                           legs_not_ok=int((~s.legs_ok).sum()))  # fmt: skip

    return f


def write_waypoints(p: Plan, path: Path, ground: float | None = None, day: str = DAY):
    """The plan as a Mission Planner file: the patterns as timed loiters (a Lua
    script would fly them), noted in a text file next to it."""
    import geometry as g

    from acdesign.mission.waypoints import (
        DO_CHANGE_SPEED, LAND, LOITER_TIME, LOITER_TO_ALT, TAKEOFF, WAYPOINT, Mission, MissionItem,
    )  # fmt: skip

    ground = SITE.alt if ground is None else ground
    home = g.GPS(SITE.lat, SITE.lon, ground)

    def ll(x, y):
        p_ = home.offset(g.Point(y, x, 0))
        return float(p_.lat[0]), float(p_.long[0])

    items = [MissionItem(0, WAYPOINT, 0, (0, 0, 0, 0), SITE.lat, SITE.lon, ground)]
    notes = []
    for leg in plan_legs(p, ground):
        seq = len(items)
        rel = 3
        if isinstance(leg, Takeoff):
            items.append(MissionItem(seq, TAKEOFF, rel, (15, 0, 0, 0), SITE.lat, SITE.lon, leg.alt - ground))
        elif isinstance(leg, SetSpeed):
            items.append(MissionItem(seq, DO_CHANGE_SPEED, rel, (0, leg.airspeed, -1, 0), 0, 0, 0))
        elif isinstance(leg, Goto):
            items.append(MissionItem(seq, WAYPOINT, rel, (0, 0, 0, 0), *ll(leg.x, leg.y), leg.alt - ground))
        elif isinstance(leg, Pattern):
            items.append(MissionItem(seq, DO_CHANGE_SPEED, rel, (0, leg.airspeed, -1, 0), 0, 0, 0))
            items.append(MissionItem(seq + 1, LOITER_TIME, rel, (leg.duration, 0, leg.radius, 0), *ll(leg.x, leg.y),
                                     (leg.height_min + leg.height_max) / 2 - ground))  # fmt: skip
            notes.append(f"item {seq + 1}: {leg.name}, a scripted path ({leg.duration / 60:.0f} min of circles of "
                         f"{leg.radius:.0f} m at {leg.airspeed:.1f} m/s EAS), here as a timed loiter")  # fmt: skip
        elif isinstance(leg, Loiter):
            items.append(MissionItem(seq, LOITER_TO_ALT, rel, (0, leg.radius, 0, 1), *ll(leg.x, leg.y), leg.alt - ground))
        elif isinstance(leg, Land):
            items.append(MissionItem(seq, LAND, rel, (0, 0, 0, 0), SITE.lat, SITE.lon, 0))
    Mission(home, items, path.stem).to_waypoints(path)
    path.with_suffix(".txt").write_text(
        f"{path.name}: launch {p.launch:.2f} h local on {day}\n" + "\n".join(notes) + "\n", encoding="utf-8")  # fmt: skip


# --- the report ------------------------------------------------------------------------------


def describe(p: Plan) -> str:
    h, m = divmod(round(p.launch * 60), 60)
    return (f"launch {h:02d}:{m:02d} local; EAS climb {p.eas_climb:.1f}, transit {p.eas_transit:.1f}, pattern "
            f"{p.eas_pattern:.1f} m/s; pattern radius {p.radius:.0f} m; top {p.top:.0f} m after "
            f"{p.climb_at:.0%} of the time on station")  # fmt: skip


def feasibility_table(rep: FeasibilityReport) -> str:
    s = rep.summary
    lines = ["| end | feasible | duration min | battery Wh | solar Wh | SoC at end | margin Wh | point of no return "
             "min | problems |", "| --- | --- | --- | --- | --- | --- | --- | --- | --- |"]  # fmt: skip
    for r in s.itertuples():
        pnr = "never" if not np.isfinite(r.point_of_no_return_min) else f"{r.point_of_no_return_min:.0f}"
        lines.append(f"| {r.end} | {'yes' if r.feasible else 'no'} | {r.duration_min:.0f} | {r.energy_battery_wh:.1f} | "
                     f"{r.energy_solar_wh:.1f} | {r.soc_end:.0%} | {r.margin_wh:.1f} | {pnr} | {r.problems} |")  # fmt: skip
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--n", type=int, default=200, help="Monte Carlo draws")
    ap.add_argument("--workers", type=int)
    ap.add_argument("--offline", action="store_true")
    ap.add_argument("--predicted", action="store_true", help="the predicted MACE0 model even if the hybrid is there")
    ap.add_argument("--aircraft", type=Path, help="an aircraft file (acdesign-live's) to plan for instead of MACE0")
    ap.add_argument("--site", metavar="LAT,LON,ALT", help="the site (degrees, m above sea level) instead of the stand-in; "
                    "needs --aircraft, so that the plan is not written into the repository")  # fmt: skip
    ap.add_argument("--timezone", default=SITE.tz, help="of --site")
    ap.add_argument("--forecast", type=Path, help="a cached forecast file for the site, instead of the weather above")
    ap.add_argument("--day", default=DAY, help="the day flown, with --forecast")
    ap.add_argument("--no-optimise", action="store_true")
    ap.add_argument("--max-evals", type=int, default=150)
    ap.add_argument("--objective", choices=["robust", "median"], default="robust",
                    help="robust: the 10th percentile over every third weather member at the high-power end; median: "
                         "the high-power end in the median weather")  # fmt: skip
    args = ap.parse_args()
    pd.set_option("display.width", 250)

    if args.site:
        if not args.aircraft:
            ap.error("--site needs --aircraft")
        set_site(args.site, args.timezone)
    if args.day != DAY and not args.forecast:
        ap.error("--day needs --forecast")
    model, battery, tag, out_dir = aircraft(args.predicted, args.aircraft)
    out_dir.mkdir(exist_ok=True)
    if args.forecast:
        tag = f"{tag}_{args.day}"
    fc = weather(args.offline, args.forecast)
    start = day_start(args.day)
    print(f"{model.name} ({tag}); {fc.describe()}")
    envs = fc.environments(start, WINDOW)
    median = fc.environment(start, WINDOW, "median", sun=envs[0].sun)
    wsum = fc.summary(start + pd.Timedelta(hours=10.0 - DAY_START), 3 * 3600)
    print(f"weather 10:00-13:00 local over {fc.members} members:\n{wsum.drop(columns='member').describe().round(2)}")
    if out_dir != HERE:
        print(f"work data: outputs go to {out_dir}, which the repository ignores")

    report = [f"# February plan at the {SITE.name} site ({model.name})", "",
              f"{model.name}, {battery.name}, reserve {battery.reserve:.0%}. Weather: {fc.describe()}; feasibility "
              f"in the median of the members (air {median.forecast['temperature_offset']:+.1f} K warmer than the ISA).",
              "", "Weather data by Open-Meteo.com (CC BY 4.0).", ""]  # fmt: skip
    results = {}
    plans = {"base": Plan(top=STATION_HEIGHT)}
    for label in ("base", "optimised"):
        if label == "optimised":
            if args.no_optimise:
                break
            members = list(range(0, fc.members, 3))
            with MonteCarloPool(model, battery, envs, SETTINGS, workers=args.workers) as pool:
                f = (robust_objective(pool, members) if args.objective == "robust" else
                     objective(model, battery, median))  # fmt: skip
                res = optimise(f, plans["base"], Plan().bounds(),
                               steps=dict(launch=1.0, eas_climb=1.0, eas_transit=1.0, eas_pattern=1.0, radius=80.0,
                                          top=400.0, climb_at=0.25),
                               min_steps=dict(launch=0.125, eas_climb=0.25, eas_transit=0.25, eas_pattern=0.25,
                                              radius=10.0, top=50.0, climb_at=1 / 16),
                               max_evals=args.max_evals)  # fmt: skip
            plans["optimised"] = res.best
            print(f"\noptimised in {res.evaluations} runs ({res.seconds:.0f} s): {describe(res.best)}; score "
                  f"{res.score:.1f} Wh (base {res.history.score.iloc[0]:.1f}); {res.info}")  # fmt: skip
            what = (f"the 10th percentile, over {len(members)} of the {fc.members} weather members (every third), of "
                    f"the lowest margin over the reserve in flight with every part of the model at its high battery-"
                    f"power end, less 50 Wh times the share of members with a leg not feasible"
                    if args.objective == "robust" else
                    "the lowest margin over the reserve in flight at the model's high battery-power end in the median "
                    "weather, less 20 Wh for each leg not feasible at the high or likely end")  # fmt: skip
            report += ["## Optimisation", "", f"Pattern search over {', '.join(Plan().bounds())}, maximising {what}: "
                       f"{res.evaluations} plans, {res.seconds:.0f} s. The score goes from "
                       f"{res.history.score.iloc[0]:.1f} Wh (base) to {res.score:.1f} Wh.", ""]  # fmt: skip
        p = plans[label]
        wsum = fc.summary(start + pd.Timedelta(hours=p.launch - DAY_START), 3 * 3600)  # the first three hours
        rep = base_feasibility(model, battery, median, p)
        mc = monte_carlo(model, battery, envs, SETTINGS, plan_legs(p), n=args.n, t0=t_launch(p), heading0=np.pi / 2,
                         workers=args.workers, weather=wsum)  # fmt: skip
        results[label] = (rep, mc)
        print(f"\n{label}: {describe(p)}")
        print(rep.summary.round(2).to_string(index=False))
        print(mc.to_markdown())
        report += [f"## {label.capitalize()} plan", "", describe(p) + ".", "",
                   "In the median weather, at the model's ends:", "", feasibility_table(rep), "",
                   f"Monte Carlo ({mc.seconds:.0f} s), each part of the model drawn between its ends (triangular) "
                   f"and the weather drawn from the {fc.members} members:", "", mc.to_markdown(), ""]  # fmt: skip
        write_waypoints(p, out_dir / f"february_{label}_{tag}.waypoints", day=args.day)
    path = out_dir / f"february_plan_{tag}.md"
    path.write_text("\n".join(report), encoding="utf-8")
    print(f"\nwritten: {path}")
    return results, plans


if __name__ == "__main__":
    main()
