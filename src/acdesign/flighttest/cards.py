"""Test cards: the airspeeds to fly and what the model expects at each, and a
calibration mission for the autopilot.

The airspeeds are the ones the autopilot and the ground station show and take:
equivalent airspeeds, divided by the aircraft file's airspeed_scale when the
sensor is known to misread. They go from `MIN_STALL` times the predicted stall speed to
`MAX_STALL` times it, within the CL range of the model's polar. For each the
card gives the level-flight battery power, and the sink rate and time of a
glide through a height band, at the model's low, likely and high ends.

The calibration mission is a racetrack over home: legs in opposite directions
at each airspeed, so that the wind drops out and the airspeed scale can be
estimated from the wind triangle, then circles, which give the headings across
the legs. The glides are not in it: a mission can't stop the motor, so they are
flown by hand on the same legs.

    acdesign-cards aircraft.json "--home=52.0,-1.0,100" --waypoints calibration.waypoints
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path

import geometry as g
import numpy as np
import pandas as pd

from acdesign.atmosphere import ISA_RHO0, Atmosphere
from acdesign.live.monitor import Aircraft
from acdesign.mission.environment import MissionEnvironment, Site, WindProfile
from acdesign.mission.simulator import SimSettings, Simulator
from acdesign.mission.waypoints import (
    DO_CHANGE_SPEED,
    LOITER_TURNS,
    RTL,
    TAKEOFF,
    WAYPOINT,
    Mission,
    MissionItem,
)
from acdesign.performance.model import ENDS, PerformanceModel

MIN_STALL, MAX_STALL = 1.25, 2.2  # x the stall speed: the slowest and fastest test airspeeds
BANK_LIMIT = 30.0  # degrees, for the calibration mission: ArduPlane's default of 45 leaves little margin at the slowest airspeed
TWICE = 2.0  # x the likely power: what to plan the energy on until the model has been fitted to a flight
RELATIVE = 3  # MAV_FRAME_GLOBAL_RELATIVE_ALT


@dataclass(frozen=True)
class CardSettings:
    altitude: float = 0.0  # m AMSL, of the test height
    speeds: int = 6
    glide_top: float = 110.0  # m above the ground
    glide_bottom: float = 40.0


def stall_eas(model: PerformanceModel, mass: float | None = None, altitude: float = 0.0) -> float:
    rho = Atmosphere.alt(altitude).rho
    return float(model.stall_speed(rho, mass)) * np.sqrt(rho / ISA_RHO0)


def test_airspeeds(model: PerformanceModel, mass: float | None = None, altitude: float = 0.0, n: int = 6) -> np.ndarray:
    """n airspeeds (m/s EAS, to 0.5) from MIN_STALL to MAX_STALL x stall, inside the polar's CL range."""
    m = model.mass if mass is None else mass
    vs = stall_eas(model, m, altitude)
    cl_lo, cl_hi = model.polars["likely"].cl_range
    v = lambda cl: np.sqrt(2 * m * 9.80665 / (ISA_RHO0 * model.S * cl)) if cl > 0 else np.inf  # noqa: E731
    lo, hi = max(MIN_STALL * vs, v(cl_hi)), min(MAX_STALL * vs, v(cl_lo))
    return np.unique(np.r_[np.ceil(2 * lo), np.round(2 * np.linspace(lo, hi, n))[1:-1], np.floor(2 * hi)] / 2)


def card(model: PerformanceModel, mass: float | None = None, s: CardSettings = CardSettings()) -> pd.DataFrame:
    """One row per test airspeed: level battery power (W) and glide sink (m/s) at the ends."""
    eas = test_airspeeds(model, mass, s.altitude, s.speeds)
    rho = Atmosphere.alt(s.altitude).rho
    tas = eas * np.sqrt(ISA_RHO0 / rho)
    out = pd.DataFrame(dict(eas=eas, tas=tas))
    for end in ENDS:
        op = model.operate(tas, rho, mass=mass, end=end)
        out[f"power_{end}"] = op["power"]
        out[f"sink_{end}"] = model.sink_rate(tas, rho, mass=mass, end=end)
    out["cl"] = model.operate(tas, rho, mass=mass)["cl"]
    out["glide_s"] = (s.glide_top - s.glide_bottom) / out.sink_likely
    return out


def endurance_eas(model: PerformanceModel, mass: float | None = None, altitude: float = 0.0) -> float:
    """The airspeed (m/s EAS) of least level-flight power between the test airspeeds."""
    v = test_airspeeds(model, mass, altitude)
    eas = np.arange(v[0], v[-1] + 0.01, 0.25)
    rho = Atmosphere.alt(altitude).rho
    return float(eas[np.argmin(model.operate(eas * np.sqrt(ISA_RHO0 / rho), rho, mass=mass)["power"])])


def calibration_mission(home: g.GPS, speeds, height: float = 100.0, leg: float = 800.0, course: float = 90.0,
                        width: float = 150.0, laps: int = 2, radius: float = 80.0) -> Mission:  # fmt: skip
    """The racetrack: takeoff, then at each airspeed (m/s EAS; the middle one
    first, then faster, the slowest last) `laps` laps of two parallel legs of `leg` metres along `course` (degrees) and back,
    `width` metres apart, centred on home; three circles at the middle airspeed;
    return home. height is above home."""
    c = np.radians(course)
    ux, uy = np.sin(c), np.cos(c)  # east, north along the course

    def ll(along, right):
        east, north = along * ux + right * uy, along * uy - right * ux
        p = home.offset(g.Point(north, east, 0))
        return float(p.lat[0]), float(p.long[0])

    hlat, hlon = float(home.lat[0]), float(home.long[0])
    items = [MissionItem(0, WAYPOINT, 0, (0.0, 0.0, 0.0, 0.0), hlat, hlon, float(home.alt[0]))]

    def add(command, params=(0.0, 0.0, 0.0, 0.0), at=(0.0, 0.0), alt=0.0):
        items.append(MissionItem(len(items), command, RELATIVE, tuple(float(p) for p in params), *at, float(alt)))

    speeds = sorted(float(v) for v in speeds)
    middle = speeds[len(speeds) // 2]
    speeds = [v for v in speeds if v >= middle] + [v for v in reversed(speeds) if v < middle]
    corners = [(-leg / 2, width / 2), (leg / 2, width / 2), (leg / 2, -width / 2), (-leg / 2, -width / 2)]
    add(DO_CHANGE_SPEED, (0, middle, -1, 0))
    add(TAKEOFF, (12, 0, 0, 0), (hlat, hlon), height)
    for v in speeds:
        add(DO_CHANGE_SPEED, (0, v, -1, 0))
        for _ in range(laps):
            for along, right in corners:
                add(WAYPOINT, at=ll(along, right), alt=height)
    add(DO_CHANGE_SPEED, (0, middle, -1, 0))
    add(LOITER_TURNS, (3, 0, radius, 0), (hlat, hlon), height)
    add(RTL)
    return Mission(home, items, "calibration")


def mission_budget(ac: Aircraft, mission: Mission, settings: SimSettings, wind: float = 0.0) -> pd.DataFrame:
    """The mission flown by the simulator with no sun, from a full battery, at
    the model's ends and at TWICE the likely power ("twice"): minutes, Wh and
    the state of charge at landing."""
    h = mission.home
    site = Site(float(h.lat[0]), float(h.long[0]), float(h.alt[0]), "UTC", "home")
    env = MissionEnvironment(site, pd.Timestamp("2027-01-01 12:00", tz="UTC"), 6 * 3600.0,
                             wind=WindProfile.uniform(wind, 270.0), solar=False)  # fmt: skip
    legs = mission.legs(settings.loiter_radius, settings.rtl_altitude, scripts=ac.scripts)
    rows = []
    for name, end, scale in [*((e, e, 1.0) for e in ENDS), ("twice", "likely", TWICE)]:
        r = Simulator(ac.model, ac.battery, env, settings, ac.mass, power_scale=scale).run(legs, end).summary
        rows.append(dict(end=name, minutes=r["duration"] / 60, energy_wh=r["energy_battery"], soc_end=r["soc_end"], reason=r["reason"]))
    return pd.DataFrame(rows)


def to_markdown(ac: Aircraft, s: CardSettings = CardSettings()) -> str:
    m = ac.model
    mass = m.mass if ac.mass is None else ac.mass
    t = card(m, mass, s)
    k = 1 / ac.setup.airspeed_scale  # what the sensor reads for an equivalent airspeed
    vs = k * stall_eas(m, mass, s.altitude)
    out = [f"# Test card: {m.name}", ""]
    if ac.unconfirmed:
        out += [f"**Not for flight yet.** Still placeholders: {', '.join(ac.unconfirmed)}. Confirm them, make the model "
                "again, then this card.", ""]  # fmt: skip
    kind = m.source.get("kind", "unknown")
    if kind == "prediction":
        out += ["The model is a prediction that no flight has checked. MACE0 drew about 1.5 times its predicted "
                "power in flight, so plan the first flights' energy on twice the likely power.", ""]  # fmt: skip
    out += [
        f"{mass:g} kg, test height {s.altitude:.0f} m above sea level. Airspeeds are as the autopilot shows them (EAS"
        + (f"; its sensor reads 1 / {ac.setup.airspeed_scale:g} of the true value, which these allow for" if k != 1 else "")
        + "), m/s.", "",
        "| | EAS (m/s) |", "| --- | ---: |",
        f"| Stall, wings level | {vs:.1f} |",
        f"| Stall in a 45 degree bank | {vs * 2**0.25:.1f} |",
        f"| Slowest test airspeed | {k * t.eas.iloc[0]:.1f} |",
        f"| Least power (endurance) | {k * endurance_eas(m, mass, s.altitude):.1f} |",
        f"| Fastest test airspeed | {k * t.eas.iloc[-1]:.1f} |", "",
        "## At each airspeed", "",
        f"Likely value, with the model's range in brackets. The glide is from {s.glide_top:.0f} to {s.glide_bottom:.0f} m "
        "above the ground, motor off, prop folded.", "",
        "| EAS (m/s) | Level battery power (W) | Glide sink (m/s) | Glide time (s) | CL |",
        "| ---: | ---: | ---: | ---: | ---: |",
    ]  # fmt: skip
    for r in t.itertuples():
        out.append(f"| {k * r.eas:.1f} | {r.power_likely:.0f} ({r.power_low:.0f}-{r.power_high:.0f}) | "
                   f"{r.sink_likely:.2f} ({r.sink_low:.2f}-{r.sink_high:.2f}) | {r.glide_s:.0f} | {r.cl:.2f} |")  # fmt: skip
    return "\n".join(out) + "\n"


def parse_home(text: str) -> g.GPS:
    try:
        lat, lon, alt = (float(v) for v in text.split(","))
    except ValueError:
        raise argparse.ArgumentTypeError("home is LAT,LON,ALT in degrees and metres above sea level") from None
    return g.GPS(lat, lon, alt)


def main(argv=None):
    ap = argparse.ArgumentParser(prog="acdesign-cards", description="Test airspeeds and a calibration mission")
    ap.add_argument("aircraft", type=Path, help="aircraft file")
    ap.add_argument("--home", type=parse_home, metavar="LAT,LON,ALT", help="the field; its altitude is used for the card. "
                    'Write "--home=-22.9,..." with the = and quotes')  # fmt: skip
    ap.add_argument("--altitude", type=float, help="m above sea level of the test height (default: home + --height, or 0)")
    ap.add_argument("--waypoints", type=Path, help="write the calibration mission here (needs --home)")
    ap.add_argument("--height", type=float, default=100.0, help="mission height above home, m")
    ap.add_argument("--leg", type=float, default=800.0, help="leg length, m")
    ap.add_argument("--course", type=float, default=90.0, help="direction of the legs, degrees from north (into the wind)")
    ap.add_argument("--laps", type=int, default=2, help="laps at each airspeed")
    ap.add_argument("--out", type=Path, help="write the card to this .md file instead of printing it")
    a = ap.parse_args(argv)
    if a.waypoints and not a.home:
        ap.error("--waypoints needs --home")
    for f in (a.waypoints, a.out):
        if f:
            f.parent.mkdir(parents=True, exist_ok=True)
    ac = Aircraft.from_json(a.aircraft)
    alt = a.altitude if a.altitude is not None else (float(a.home.alt[0]) + a.height if a.home else 0.0)
    s = CardSettings(altitude=alt)
    text = to_markdown(ac, s)
    if a.waypoints:
        v = np.round(test_airspeeds(ac.model, ac.mass, alt, 4) / ac.setup.airspeed_scale, 1)
        mission = calibration_mission(a.home, v, a.height, a.leg, a.course, laps=a.laps)
        mission.to_waypoints(a.waypoints)
        settings = SimSettings(airspeed=float(v[len(v) // 2]), loiter_radius=80.0, climb_max=2.0, sink_min=1.0,
                               max_bank=np.radians(BANK_LIMIT), airspeed_scale=ac.setup.airspeed_scale)  # fmt: skip
        b = mission_budget(ac, mission, settings).set_index("end")
        text += (f"\n## Calibration mission\n\n`{a.waypoints.name}`: {a.laps} laps at each of {', '.join(f'{x:g}' for x in v)} m/s, "
                 f"legs of {a.leg:.0f} m along {a.course:.0f} degrees at {a.height:.0f} m above home, three circles, return home. "
                 f"Set ROLL_LIMIT_DEG to {BANK_LIMIT:.0f} for it, AIRSPEED_MIN to {v.min():g} or less and AIRSPEED_MAX to {v.max():g} "
                 f"or more: ArduPlane ignores a commanded airspeed outside them. In calm air with no sun: {b.minutes['likely']:.0f} min and {b.energy_wh['likely']:.0f} Wh "
                 f"({b.energy_wh['low']:.0f}-{b.energy_wh['high']:.0f}), landing at {b.soc_end['likely']:.0%} "
                 f"({b.soc_end['high']:.0%} at the high-power end, {b.soc_end['twice']:.0%} at twice the likely power). Check it in Mission Planner against the field's "
                 "boundaries before flying it.\n")  # fmt: skip
        bad = b[b.reason != "mission complete"]
        low = b[(b.reason == "mission complete") & (b.soc_end < ac.battery.reserve)]
        if len(low):
            text += (f"\n**It lands below the {ac.battery.reserve:.0%} reserve** at: "
                     f"{', '.join(f'{e} ({r:.0%})' for e, r in low.soc_end.items())}. Shorten it with `--laps` or `--leg`.\n")
        if len(bad):
            text += f"\n**The model does not complete it:** {', '.join(f'{e}: {r}' for e, r in bad.reason.items())}.\n"
    if a.out:
        a.out.write_text(text, encoding="utf-8")
        print(f"written {a.out}")
    else:
        print(text)


if __name__ == "__main__":
    main()
