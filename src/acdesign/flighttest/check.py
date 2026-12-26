r"""Before going out: is the laptop ready to run the live tool on this flight?

`run_checks` looks at the aircraft file (what is still a placeholder, whether the
model has been fitted to flight), the laptop (the live tool's packages, its
ports, that a forecast is cached so no internet is needed) and the mission (its
home, and its feasibility at the launch time from the model, the battery and
the forecast, or a wind given by hand). Each is ok, a warning (fly if you accept
it) or a failure (the tool or the mission won't work).

    acdesign-check aircraft.json --waypoints today.waypoints --params mace2.param \
        --launch "2027-01-05 11:00" --timezone Europe/London

It exits with 1 if anything failed. Nothing is sent to the aircraft.
"""

from __future__ import annotations

import argparse
import importlib
import socket
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import pandas as pd

from acdesign.live.monitor import Aircraft
from acdesign.mission.environment import MissionEnvironment, Site, WindProfile
from acdesign.mission.feasibility import feasibility
from acdesign.mission.simulator import SimSettings, Simulator
from acdesign.mission.waypoints import Land, Mission, Pattern, SetSpeed, read_waypoints

from .cards import TWICE, stall_eas

OK, WARN, FAIL = "ok", "warning", "FAIL"
PACKAGES = ("dash", "plotly", "pvlib", "flightdata", "pymavlink", "ardupilot_log_reader")
FORECAST_AGE = 24 * 3600.0  # s, older than this is a warning


@dataclass
class Check:
    name: str
    status: str
    text: str


def read_params(path: Path | str) -> dict[str, float]:
    """ArduPilot parameters as Mission Planner saves them: NAME,VALUE a line (or
    separated by spaces), # starting a comment."""
    out = {}
    for i, line in enumerate(Path(path).read_text(encoding="utf-8").splitlines(), 1):
        f = line.split("#")[0].replace(",", " ").split()
        if not f:
            continue
        try:
            out[f[0]] = float(f[1])
        except (IndexError, ValueError):
            raise ValueError(f"{Path(path).name} line {i}: not NAME,VALUE: {line!r}") from None
    if not out:
        raise ValueError(f"{Path(path).name}: no parameters in it")
    return out


def check_packages() -> Check:
    missing = []
    for p in PACKAGES:
        try:
            importlib.import_module(p)
        except ImportError:
            missing.append(p)
    if missing:
        return Check("packages", FAIL, f"missing {', '.join(missing)}: run uv sync --all-extras while there is internet")
    return Check("packages", OK, "the live tool's packages are installed")


def check_port(port: int, kind: str) -> Check:
    """Whether a UDP or TCP port can be opened on this laptop."""
    name = f"{kind} port {port}"
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM if kind == "UDP" else socket.SOCK_STREAM) as s:
        if kind == "TCP" and sys.platform != "win32":
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)  # as the page's server does: a just-closed one is free
        try:
            s.bind(("0.0.0.0" if kind == "UDP" else "127.0.0.1", port))
        except OSError as e:
            return Check(name, FAIL, f"in use ({e.strerror}): is acdesign-live, or another program, already running?")
    return Check(name, OK, "free")


def _no_power_limit(model) -> bool:
    """Whether the likely propulsion can give any power (or, for a table, any thrust in it)."""
    p = model.propulsion["likely"]
    return bool(np.all(p.feasible)) if hasattr(p, "feasible") else not np.isfinite(getattr(p, "max_power", 0.0))


def check_airspeeds(ac: Aircraft, legs: list, settings: SimSettings, params: dict) -> list[Check]:
    """The commanded airspeeds against the autopilot's limits: ArduPlane ignores
    a DO_CHANGE_SPEED outside AIRSPEED_MIN to AIRSPEED_MAX (with no more than a
    message), so the mission would be flown at another speed than simulated."""
    speeds = {x.airspeed for x in legs if isinstance(x, SetSpeed | Pattern) and x.airspeed}
    lo, hi = params.get("AIRSPEED_MIN", params.get("ARSPD_FBW_MIN")), params.get("AIRSPEED_MAX", params.get("ARSPD_FBW_MAX"))
    out = []
    off = sorted(v for v in speeds if (lo is not None and v < lo) or (hi is not None and v > hi))
    if off:
        out.append(Check("airspeeds", FAIL, f"the mission commands {', '.join(f'{v:g}' for v in off)} m/s, outside the autopilot's "
                         f"AIRSPEED_MIN to AIRSPEED_MAX ({_g(lo)} to {_g(hi)}): ArduPlane ignores those commands"))  # fmt: skip
    vs = stall_eas(ac.model, ac.mass) / settings.airspeed_scale
    if lo is not None and lo < 1.1 * vs:
        out.append(Check("airspeeds", WARN, f"AIRSPEED_MIN is {lo:g} m/s and the model's stall is at {vs:.1f}: the autopilot may slow "
                         f"to within 10% of it (at least {1.1 * vs:.1f} avoids that)"))  # fmt: skip
    return out


def _g(v) -> str:
    return "not given" if v is None else f"{v:g}"


def check_model(ac: Aircraft) -> list[Check]:
    out = []
    if ac.unconfirmed:
        out.append(Check("dimensions", WARN, f"still placeholders: {', '.join(ac.unconfirmed)}"))
    kind = ac.model.source.get("kind", "unknown")
    if kind == "flight":
        n = ac.model.source.get("powered_windows", 0)
        out.append(Check("model", OK, f"{ac.model.name}, fitted to {n} powered windows"))
        for w in ac.model.source.get("airspeed_calibration", {}).get("warnings", []):
            out.append(Check("model", WARN, w))
    else:
        out.append(Check("model", WARN, f"{ac.model.name} is a prediction only: its power can be well below the real aircraft's"))
    if _no_power_limit(ac.model):
        out.append(Check("model", WARN, "no motor power limit in it: a climb the motor can't manage is not found"))
    if ac.mass is not None and abs(ac.mass / ac.model.mass - 1) > 0.15:
        out.append(Check("mass", WARN, f"{ac.mass:g} kg to fly, the model was made at {ac.model.mass:g} kg"))
    if ac.battery.reserve < 0.15:
        out.append(Check("battery", WARN, f"the reserve is only {ac.battery.reserve:.0%}"))
    if ac.model.solar is not None and not ac.setup.solar_batteries:
        out.append(Check("battery", WARN, "the model has solar cells but the aircraft file names no solar_batteries monitor"))
    return out


def check_forecast(site: Site, launch: pd.Timestamp, hours: float, folder=None):
    """(the check, the cached forecast that covers the flight or None). Never downloads."""
    from acdesign.mission.forecast import get_forecast

    try:  # the window the live tool asks for with --forecast auto
        fc = get_forecast(site, launch - pd.Timedelta(days=3), launch + pd.Timedelta(hours=hours), folder=folder, offline=True)
    except FileNotFoundError:
        return Check("forecast", WARN, "none cached for this place and time: run this with --fetch while there is internet"), None
    age = fc.age()
    return Check("forecast", WARN if age > FORECAST_AGE else OK, fc.describe()), fc


def fetch_forecast(site: Site, launch: pd.Timestamp, hours: float, folder=None) -> Check | None:
    from acdesign.mission.forecast import get_forecast

    try:
        get_forecast(site, launch - pd.Timedelta(days=3), launch + pd.Timedelta(hours=hours), folder=folder, ahead=2 * 86400.0)
    except (OSError, ValueError) as e:
        return Check("forecast download", WARN, str(e))
    return None


def check_mission(ac: Aircraft, mission: Mission, site: Site, launch: pd.Timestamp, fc=None, wind: float = 0.0,
                  wind_from: float = 270.0, params: dict | None = None) -> list[Check]:  # fmt: skip
    """The mission flown by the simulator from a full battery, with the autopilot's parameters."""
    params = (params or {}) | ac.params
    settings = SimSettings.from_params(params, airspeed_scale=ac.setup.airspeed_scale)
    legs = mission.legs(settings.loiter_radius, settings.rtl_altitude, scripts=ac.scripts)
    if not legs:
        return [Check("mission", FAIL, f"{mission.name}: nothing in it can be flown by the simulator")]
    out = []
    if not params:
        out.append(Check("parameters", WARN, "none given (--params): the simulator's defaults are used, with a bank limit of "
                         f"{np.degrees(settings.max_bank):.0f} degrees and {settings.airspeed:.0f} m/s until the mission sets a speed"))  # fmt: skip
    if not isinstance(legs[-1], Land):
        out.append(Check("mission", WARN, f"{mission.name} does not end in a landing or return to launch"))
    out += check_airspeeds(ac, legs, settings, params)
    hours = 8.0
    if fc is not None:
        env = fc.environment(launch, hours * 3600, "median" if fc.members > 1 else 0)
        weather = "in the forecast"
    else:
        env = MissionEnvironment(site, launch, hours * 3600, wind=WindProfile.uniform(wind, wind_from),
                                 solar=ac.model.solar is not None)  # fmt: skip
        weather = f"in {wind:g} m/s of wind from {wind_from:g} and a clear sky" if wind else "in calm air and a clear sky"
    sim = Simulator(ac.model, ac.battery, env, settings, ac.mass)
    rep = feasibility(sim, legs)
    s = rep.summary.set_index("end")
    for end, status in (("likely", FAIL), ("high", WARN)):
        r = s.loc[end]
        what = f"{r.duration_min:.0f} min, lands at {r.soc_end:.0%} ({r.margin_wh:+.0f} Wh over the reserve) {weather}"
        name = "mission, likely" if end == "likely" else "mission, high power"
        dips = r.min_margin_wh < 0 <= r.margin_wh  # it counts on the sun to come back above the reserve
        if dips:
            what += f", after going {-r.min_margin_wh:.0f} Wh below it on the way"
        out.append(Check(name, (WARN if dips else OK) if r.feasible else status, what + ("" if r.feasible else f": {r.problems}")))
    if ac.model.source.get("kind") != "flight":  # MACE0 drew about 1.5 times its prediction
        r = feasibility(Simulator(ac.model, ac.battery, env, settings, ac.mass, power_scale=TWICE), legs, ends=("likely",)).summary.iloc[0]
        out.append(Check("mission, twice the power", OK if r.feasible else WARN,
                         f"lands at {r.soc_end:.0%} ({r.margin_wh:+.0f} Wh over the reserve) at twice the likely power, as the model has "
                         "not been checked in flight" + ("" if r.feasible else f": {r.problems}")))  # fmt: skip
    return out


def run_checks(path: Path | str, waypoints: Path | str | None = None, launch: pd.Timestamp | None = None, hours: float = 13.0,
               folder=None, fetch: bool = False, wind: float = 0.0, wind_from: float = 270.0, udp: int = 14555,
               page: int = 8050, params: Path | str | None = None) -> list[Check]:  # fmt: skip
    out = [check_packages(), check_port(udp, "UDP"), check_port(page, "TCP")]
    try:
        ac = Aircraft.from_json(path)
        mission = read_waypoints(waypoints) if waypoints else ac.mission
        vehicle = read_params(params) if params else {}
    except (OSError, ValueError, KeyError, TypeError) as e:  # a missing or malformed file: say which and go no further
        return out + [Check("aircraft file", FAIL, f"{type(e).__name__}: {e}")]
    out.append(Check("aircraft file", OK, f"{Path(path).name}: {ac.model.name}"))
    out += check_model(ac)
    if mission is None:
        return out + [Check("mission", WARN, "none given: the live tool will predict only the flight home")]
    h = mission.home
    lat, lon, alt = float(h.lat[0]), float(h.long[0]), float(h.alt[0])
    if lat == 0 and lon == 0:
        return out + [Check("mission", FAIL, f"{mission.name}: its home (item 0) is at latitude and longitude 0. In Mission "
                            "Planner set the home position, then save the file again")]  # fmt: skip
    site = Site(lat, lon, alt, "UTC", "home")
    launch = pd.Timestamp.now(tz="UTC") if launch is None else launch
    if fetch:
        problem = fetch_forecast(site, launch, hours, folder)
        out += [problem] if problem else []
    c, fc = check_forecast(site, launch, hours, folder)
    out.append(c)
    try:
        out += check_mission(ac, mission, site, launch, fc, wind, wind_from, vehicle)
    except ValueError as e:
        out.append(Check("mission", FAIL, str(e)))
    return out


def to_text(checks: list[Check]) -> str:
    w = max(len(c.name) for c in checks)
    lines = [f"{c.status:8s} {c.name:{w}s}  {c.text}" for c in checks]
    n = {s: sum(c.status == s for c in checks) for s in (FAIL, WARN)}
    verdict = "NOT READY" if n[FAIL] else "ready, with warnings" if n[WARN] else "ready"
    return "\n".join([*lines, "", f"{verdict}: {n[FAIL]} failed, {n[WARN]} warnings"])


def main(argv=None):
    ap = argparse.ArgumentParser(prog="acdesign-check", description="Is the laptop ready for this flight?")
    ap.add_argument("aircraft", type=Path)
    ap.add_argument("--waypoints", type=Path, help="mission file (default: the aircraft file's)")
    ap.add_argument("--params", type=Path, help="the autopilot's parameters, saved from Mission Planner")
    ap.add_argument("--launch", help="launch time, e.g. '2027-01-05 11:00' (default: now)")
    ap.add_argument("--timezone", default="UTC", help="of --launch, e.g. Europe/London")
    ap.add_argument("--fetch", action="store_true", help="download the forecast first (needs internet)")
    ap.add_argument("--forecast-folder", type=Path, help="where forecasts are cached (as for acdesign-live)")
    ap.add_argument("--wind", type=float, default=0.0, help="m/s, when there is no forecast")
    ap.add_argument("--wind-from", type=float, default=270.0, help="degrees")
    ap.add_argument("--udp-port", type=int, default=14555)
    ap.add_argument("--port", type=int, default=8050, help="the page's port")
    a = ap.parse_args(argv)
    launch = None
    if a.launch:
        try:
            launch = pd.Timestamp(a.launch, tz=a.timezone).tz_convert("UTC")
        except (ValueError, KeyError) as e:
            ap.error(f"--launch or --timezone: {e}")
    checks = run_checks(a.aircraft, a.waypoints, launch, folder=a.forecast_folder, fetch=a.fetch, wind=a.wind,
                        wind_from=a.wind_from, udp=a.udp_port, page=a.port, params=a.params)  # fmt: skip
    print(to_text(checks))
    sys.exit(1 if any(c.status == FAIL for c in checks) else 0)


if __name__ == "__main__":
    main()
