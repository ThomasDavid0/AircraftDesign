"""Made-up telemetry of the test flights, to rehearse the whole procedure before
the aircraft flies.

`rehearse` flies the calibration mission with the simulator, and a second flight
of glides on straight legs, with an aircraft that differs from its model in
known ways (`truth`: more drag, a worse propulsion efficiency, an airspeed sensor
that reads low), and writes both as .tlog files, as Mission Planner would have
recorded them. They go through the live tool and acdesign-fit like real ones,
and what acdesign-fit should find is known.

    acdesign-rehearse aircraft.json calibration.waypoints --out local/rehearsal

The files are named rehearsal_*, and everything in them is invented.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, replace
from pathlib import Path
from types import SimpleNamespace

import geometry as g
import numpy as np
import pandas as pd

from acdesign.atmosphere import ISA_RHO0
from acdesign.live.monitor import Aircraft
from acdesign.live.sources import bin_telemetry
from acdesign.mission.environment import MissionEnvironment, Site, WindProfile, isa
from acdesign.mission.replay import GPS_EPOCH, LEAP_SECONDS
from acdesign.mission.simulator import SimSettings, Simulator
from acdesign.mission.waypoints import Mission, read_waypoints
from acdesign.performance.model import ENDS, MomentumPropulsion, PerformanceModel, QuadraticPolar

from .cards import BANK_LIMIT, test_airspeeds

GROUND_TIME = 30.0  # s on the ground before takeoff
AUTO, FBWA = 10, 5  # ArduPlane flight modes


@dataclass(frozen=True)
class Truth:
    """How the made-up aircraft differs from its model."""

    drag: float = 1.15  # x the model's CD
    efficiency: float = 0.5  # overall, battery to thrust power
    idle_power: float = 25.0  # W, motor running at no thrust
    off_power: float = 12.0  # W, motor off
    airspeed_scale: float = 1.05  # true over logged
    wind: float = 4.0  # m/s
    wind_from: float = 250.0  # degrees


def true_model(model: PerformanceModel, props: tuple[int, float], t: Truth = Truth()) -> PerformanceModel:
    """The made-up aircraft: a quadratic polar through the model's, times t.drag."""
    p = model.polars["likely"]
    cl = np.linspace(max(p.cl_range[0], 0.1), min(p.cl_range[1], 0.8 * model.cl_max), 30)
    re = 1.2 * np.sqrt(2 * model.mass * 9.80665 / (1.2 * model.S * cl)) * model.chord / 1.8e-5
    k, cd0 = np.polyfit(cl**2, t.drag * p.cd(cl, re), 1)
    return PerformanceModel(
        f"{model.name}, made up", model.mass, model.S, model.chord, model.cl_max,
        {e: QuadraticPolar(float(cd0), float(k)) for e in ENDS},
        {e: MomentumPropulsion(*props, t.efficiency, t.idle_power, t.off_power) for e in ENDS},
        solar=model.solar,
    )  # fmt: skip


def _environment(site: Site, utc: pd.Timestamp, t: Truth, solar: bool) -> MissionEnvironment:
    return MissionEnvironment(site, utc, 3 * 3600.0, wind=WindProfile.uniform(t.wind, t.wind_from), solar=solar)


def powered_flight(model: PerformanceModel, ac: Aircraft, mission: Mission, env: MissionEnvironment) -> pd.DataFrame:
    """The mission flown by the simulator: one row a step, from takeoff."""
    settings = SimSettings.from_params(ac.params, dt=0.5) if ac.params else SimSettings(
        dt=0.5, airspeed=12.0, max_bank=np.radians(BANK_LIMIT), climb_max=2.0, sink_min=1.0, loiter_radius=80.0)  # fmt: skip
    run = Simulator(model, ac.battery, env, settings, ac.mass).run(
        mission.legs(settings.loiter_radius, settings.rtl_altitude, scripts=ac.scripts), t0=GROUND_TIME)  # fmt: skip
    if run.reason != "mission complete":
        raise ValueError(f"the made-up aircraft does not complete {mission.name}: {run.reason}")
    return run.data.assign(mode=AUTO, throttle=np.where(run.data.gliding, 0.0, 55.0))


def glide_flight(model: PerformanceModel, ac: Aircraft, env: MissionEnvironment, top: float = 110.0, laps: int = 3) -> pd.DataFrame:
    """Glides from `top` metres on opposite headings at the card's airspeeds, each
    followed by a climb back at full throttle, in FBWA."""
    mass = ac.mass if ac.mass is not None else ac.model.mass
    dt, ground, rows = 0.5, env.site.alt, []
    t, x, y, h, soc = GROUND_TIME, 0.0, 0.0, ground, 1.0

    def fly(V_eas, yaw, climb, seconds, throttle):
        nonlocal t, x, y, h, soc
        for _ in range(int(seconds / dt)):
            e = env.at(t, h)
            rho = float(e["rho"])
            V = V_eas * np.sqrt(ISA_RHO0 / rho)
            c = climb if climb is not None else -float(model.sink_rate(V, rho, mass=mass))
            op = model.operate(V, rho, mass=mass, climb=c)
            load = model.propulsion["likely"].off_power if throttle == 0 else float(op["power"])
            solar = float(model.solar_power(0.0, 0.0, yaw, e)) if "dni" in e else 0.0
            s = ac.battery.step(soc, load - solar, dt)
            soc = float(s["soc"])
            vx, vy = V * np.sin(yaw) + float(e["wind_e"]), V * np.cos(yaw) + float(e["wind_n"])
            rows.append(dict(t=t, x=x, y=y, h=h, airspeed=V, roll=0.0, pitch=0.0, yaw=yaw, climb=c, vx=vx, vy=vy,
                             wind_e=float(e["wind_e"]), wind_n=float(e["wind_n"]), rho=rho, T=float(e["T"]), power_load=load,
                             power_solar=solar, voltage=float(s["voltage"]), item=0, mode=FBWA, throttle=throttle))  # fmt: skip
            t, x, y, h = t + dt, x + vx * dt, y + vy * dt, h + c * dt

    speeds = test_airspeeds(ac.model, mass, ground + top)
    middle = float(speeds[len(speeds) // 2])
    fly(middle, 0.0, 2.0, top / 2.0, 100.0)
    for v in np.tile(speeds, laps):
        for yaw in (np.radians(env_from(env)), np.radians(env_from(env)) + np.pi):
            fly(float(v), yaw % (2 * np.pi), None, 32.0, 0.0)
            fly(middle, (yaw + np.pi / 2) % (2 * np.pi), 2.0, max((ground + top - h) / 2.0, dt), 100.0)
    fly(middle, 0.0, -1.0, h - ground, 20.0)
    return pd.DataFrame(rows)


def env_from(env: MissionEnvironment) -> float:
    """The direction the wind comes from (degrees) at the ground."""
    e = env.at(0.0, env.site.alt)
    return float(np.degrees(np.arctan2(-float(e["wind_e"]), -float(e["wind_n"]))) % 360)


def as_log(d: pd.DataFrame, ac: Aircraft, home: g.GPS, utc: pd.Timestamp, scale: float, mission: Mission | None = None,
           seed: int = 0):  # fmt: skip
    """The flight as a log would hold it, for sources.bin_telemetry: on the
    ground first, then d with sensor noise and an airspeed that reads 1 / scale."""
    rng = np.random.default_rng(seed)
    rate = 10.0
    first, ground = d.iloc[0], float(home.alt[0])
    t = np.arange(0, float(d.t.iloc[-1]), 1 / rate)
    still = t < float(first.t)
    s = {c: np.interp(t, d.t, d[c]) for c in d if c not in ("yaw", "mode", "item", "throttle", "power_load", "leg_kind")
         and pd.api.types.is_numeric_dtype(d[c])}  # fmt: skip
    i = np.clip(np.searchsorted(d.t, t, side="right") - 1, 0, None)
    step = {c: d[c].to_numpy()[i] for c in ("mode", "item", "throttle", "power_load")}
    yaw = np.interp(t, d.t, np.unwrap(d.yaw))
    for c in ("airspeed", "climb", "vx", "vy", "roll", "pitch"):
        s[c] = np.where(still, 0.0, s[c])
    s["h"] = np.where(still, ground, s["h"])
    s["power_solar"] = np.where(still, float(first.power_solar), s["power_solar"])
    load = np.where(still, 12.0, step["power_load"])
    load = np.clip(load + np.where(still, 0, rng.normal(0, 3, len(t))), 0, None)
    n, bat = len(t), ac.battery
    volts = np.where(still, float(bat.voltage(1.0, 0.0)), s["voltage"])
    p = home.offset(g.Point(s["y"], s["x"], np.zeros(n)))
    air = isa(s["h"])
    T, P = np.asarray(air.T, float) * np.ones(n), np.asarray(air.P, float) * np.ones(n)
    eas = s["airspeed"] * np.sqrt(s["rho"] / ISA_RHO0)
    f = pd.DataFrame(dict(
        time_flight=t, flightmode_b=step["mode"], mission_item=np.where(still, 0, step["item"]),
        attitude_roll=s["roll"], attitude_pitch=s["pitch"], attitude_yaw=np.mod(yaw, 2 * np.pi),
        axisrate_roll=0.0, axisrate_pitch=0.0, axisrate_yaw=0.0,
        pos_latitude=p.lat, pos_longitude=p.long, pos_altitude=s["h"] + rng.normal(0, 0.05, n),
        velocity_N=s["vy"], velocity_E=s["vx"], velocity_D=-s["climb"],
        gps_latitude=p.lat, gps_longitude=p.long, gps_altitude=s["h"], gps_satellites=14.0, gps_hdop=0.7,
        air_speed=np.clip(eas / scale + rng.normal(0, 0.1, n), 0, None),
        ctun_throttle=np.where(still, 0.0, step["throttle"]), air_pressure=P, air_temperature=T - 273.15,
        wind_N=s["wind_n"], wind_E=s["wind_e"],
    ))  # fmt: skip
    for monitors, watts in ((ac.setup.propulsion_batteries, load), (ac.setup.solar_batteries, s["power_solar"])):
        for m in monitors:
            sfx, w = f"_{m}" if m else "", watts / len(monitors)
            f[f"battery_voltage{sfx}"], f[f"battery_current{sfx}"] = volts, w / volts
            f[f"battery_totalcurrent{sfx}"] = np.cumsum(w / volts) / rate / 3600
            f[f"battery_totalenergy{sfx}"] = np.cumsum(w) / rate / 3600
    s0 = (utc - GPS_EPOCH).total_seconds() + LEAP_SECONDS
    gps = pd.DataFrame(dict(GWk=[int(s0 // (7 * 86400))], GMS=[(s0 % (7 * 86400)) * 1000], t=[0.0]))
    items = pd.DataFrame([dict(CNum=m.seq, Frame=m.frame, CId=m.command, Prm1=m.params[0], Prm2=m.params[1], Prm3=m.params[2],
                               Prm4=m.params[3], Lat=m.lat, Lng=m.lon, Alt=m.alt) for m in (mission.items if mission else [])])  # fmt: skip
    return SimpleNamespace(flight=lambda: SimpleNamespace(data=f), params=dict(ac.params), mission=items,
                           instance=lambda name, i=0: gps, path=Path("rehearsal"))  # fmt: skip


def write_tlog(messages, path: Path) -> Path:
    from flightdata.flight.mavlink import tlog_bytes

    with open(path, "wb") as f:
        for m in sorted(messages, key=lambda m: m.arrival):
            f.write(tlog_bytes(m.msg, m.arrival))
    return path


def rehearse(ac: Aircraft, mission: Mission, out: Path, utc: pd.Timestamp, truth: Truth = Truth()) -> list[Path]:
    """rehearsal_powered.tlog and rehearsal_glides.tlog in out."""
    if ac.props is None:
        raise ValueError('the aircraft file has no "props": {"n": 1, "diameter": metres}')
    ac = replace(ac, model=ac.model if ac.mass is None else replace(ac.model, mass=ac.mass))
    model = true_model(ac.model, ac.props, truth)
    h = mission.home
    site = Site(float(h.lat[0]), float(h.long[0]), float(h.alt[0]), "UTC", "home")
    out.mkdir(parents=True, exist_ok=True)
    env = _environment(site, utc, truth, model.solar is not None)
    files = []
    for name, d, m, seed in (("powered", powered_flight(model, ac, mission, env), mission, 0),
                             ("glides", glide_flight(model, ac, env), None, 1)):  # fmt: skip
        log = as_log(d, ac, h, utc, truth.airspeed_scale, m, seed)
        files.append(write_tlog(bin_telemetry(log), out / f"rehearsal_{name}.tlog"))
    return files


def main(argv=None):
    ap = argparse.ArgumentParser(prog="acdesign-rehearse", description="Made-up telemetry of the test flights, for practice")
    ap.add_argument("aircraft", type=Path, help="aircraft file")
    ap.add_argument("waypoints", type=Path, help="the calibration mission (acdesign-cards --waypoints)")
    ap.add_argument("--out", type=Path, required=True, help="output folder")
    ap.add_argument("--start", default="2027-01-05 11:00", help="UTC time of the made-up flight")
    a = ap.parse_args(argv)
    t = Truth()
    try:
        files = rehearse(Aircraft.from_json(a.aircraft), read_waypoints(a.waypoints), a.out, pd.Timestamp(a.start, tz="UTC"), t)
    except (OSError, ValueError) as e:
        ap.exit(1, f"acdesign-rehearse: {e}\n")
    print("written: " + ", ".join(str(f) for f in files))
    print(f"made up: drag {t.drag:g} x the model's, overall efficiency {t.efficiency:g}, airspeed reading low by "
          f"{t.airspeed_scale:g}, {t.wind:g} m/s of wind from {t.wind_from:g}. acdesign-fit should find about that.")  # fmt: skip


if __name__ == "__main__":
    main()
