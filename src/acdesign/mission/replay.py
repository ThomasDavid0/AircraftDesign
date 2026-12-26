"""Replaying a logged flight through the performance model.

The model is run along the flight as it was flown: at each sample of a
`flight_state`, the logged true airspeed, density, temperature, bank (load
factor 1 / cos roll), climb rate and acceleration give the model's battery power,
and the logged attitude with the sun at the log's place and time gives its solar
power. Where the logged throttle is off the motor is off (the model's off_power).
Summed over the airborne part of the flight, predicted and measured energy
compare the model with the log; this is what the live tool does as the flight
goes on.

The sun is at the log's GPS time (`log_utc`) and its first position, clear sky
unless a cloud factor is given, so the measured over predicted solar energy is
the fraction of the clear-sky power the cells delivered.
"""

import numpy as np
import pandas as pd

from acdesign.flightlog.state import known_samples
from acdesign.performance.model import ENDS, PerformanceModel

from .environment import MissionEnvironment, Site, WindProfile

GPS_EPOCH = pd.Timestamp("1980-01-06", tz="UTC")
LEAP_SECONDS = 18  # GPS - UTC since 2017


def log_utc(log) -> pd.Timestamp:
    """The UTC time at boot (t = 0) of a FlightLog, from its GPS week and ms."""
    gps = log.instance("GPS", 0)
    ok = gps.GWk > 0
    if not ok.any():
        raise ValueError(f"{log.path.name}: no GPS time in the log")
    g = gps[ok]
    boot = (g.GWk * 7 * 86400 + g.GMS / 1000 - LEAP_SECONDS - g.t).median()
    return GPS_EPOCH + pd.to_timedelta(boot, unit="s")


def airborne(state: pd.DataFrame, min_tas: float = 8.0, min_height: float = 10.0, smooth: float = 5.0) -> np.ndarray:
    """Samples between the first and last time the aircraft was flying: true
    airspeed above min_tas and min_height above the lowest height, held for
    `smooth` seconds."""
    dt = float(np.median(np.diff(state.t)))
    n = max(int(round(smooth / dt)), 1)
    flying = ((state.tas > min_tas) & (state.alt > state.alt.min() + min_height)).astype(float)
    flying = flying.rolling(n, center=True, min_periods=1).mean().to_numpy() > 0.5
    idx = np.flatnonzero(flying)
    out = np.zeros(len(state), bool)
    if len(idx):
        out[idx[0] : idx[-1] + 1] = True
    return out


def replay_environment(state: pd.DataFrame, utc0: pd.Timestamp, cloud: float = 1.0, **kwargs) -> MissionEnvironment:
    """The environment of a logged flight: the site at its first position on the
    ground, the sun at its time, its EKF wind against height."""
    first = state.dropna(subset=["lat", "lon", "alt"]).iloc[0]
    site = Site(float(first.lat), float(first.lon), float(state.alt.min()), "UTC", "log")
    start = utc0 + pd.to_timedelta(float(state.t.iloc[0]), unit="s")
    wind = WindProfile.from_state(state) if {"wind_e", "wind_n"} <= set(state) else WindProfile.calm()
    duration = float(state.t.iloc[-1] - state.t.iloc[0]) + 60
    return MissionEnvironment(site, start, duration, wind=wind, cloud=cloud, **kwargs)


def replay(
    model: PerformanceModel,
    state: pd.DataFrame,
    env: MissionEnvironment | None = None,
    mass: float | None = None,
    motor_off_throttle: float = 1.0,
    smooth: float = 3.0,
    t0: float | None = None,
    mask: np.ndarray | None = None,
) -> pd.DataFrame:
    """The model along the airborne part of a flight_state, at its three ends.

    Returns the samples with the measured power_prop and power_solar and the
    model's load_<end> and solar_<end> (W). `env` gives the sun (see
    replay_environment); without it there is no solar prediction. t0 is the
    state time at the environment's start (default the state's first sample, as
    replay_environment has it); mask replaces the airborne span. Samples in a
    telemetry gap were not measured and are left out.
    """
    t0 = float(state.t.iloc[0]) if t0 is None else t0
    mask = airborne(state) if mask is None else np.asarray(mask, bool)
    s = state[mask & known_samples(state)].reset_index(drop=True)
    if len(s) < 2:
        raise ValueError("nothing to replay: no measured samples of the flight (telemetry dropouts, or too low a rate)")
    dt = float(np.median(np.diff(s.t)))
    n = max(int(round(smooth / dt)), 1)
    sm = lambda c: s[c].rolling(n, center=True, min_periods=1).mean()  # noqa: E731
    tas = sm("tas").to_numpy()
    climb = sm("vz").to_numpy()
    dVdt = np.gradient(tas, s.t.to_numpy())
    roll = np.clip(s.roll.to_numpy(), -np.radians(70), np.radians(70))
    throttle = s.throttle if "throttle" in s else pd.Series(np.nan, index=s.index)  # no throttle: motor on
    off = (throttle <= motor_off_throttle).to_numpy()
    out = pd.DataFrame(dict(t=s.t, tas=tas, alt=s.alt, roll=roll, throttle=throttle, motor_off=off,
                            power_prop=s.power_prop, power_solar=s.power_solar))  # fmt: skip
    t_env = s.t.to_numpy() - t0
    sun = env.at(t_env, s.alt.to_numpy()) if env is not None else {}
    for end in ENDS:
        op = model.operate(tas, s.rho.to_numpy(), s.temperature.to_numpy(), mass, 1 / np.cos(roll), climb, dVdt, end)
        out[f"load_{end}"] = np.where(off, model.propulsion[end].off_power, op["power"])
        out[f"solar_{end}"] = model.solar_power(roll, s.pitch.to_numpy(), s.yaw.to_numpy(), sun, end)
    return out


def _follows(a: pd.Series, b: pd.Series) -> float:
    """The correlation of a with b, 0 where one of them doesn't change."""
    return float(np.corrcoef(a, b)[0, 1]) if a.std() > 1e-6 and b.std() > 1e-6 else 0.0


def monitor_faults(rep: pd.DataFrame, solar_measured: bool = True, min_time: float = 60.0) -> list[str]:
    """What a replay says is wrong with the battery monitors rather than the
    aircraft, from the samples with the motor on: the propulsion and the solar
    monitor the wrong way round, or one that reads nothing or backwards. The
    levels alone don't show them swapped (an aircraft that needs half as much power
    again under a cloudy sky looks the same), so the solar monitor also has to
    follow the modelled load, motor on and off, better than the propulsion one."""
    used = ["power_prop", "power_solar", "load_likely"] + (["solar_likely"] if solar_measured else [])
    known = rep.dropna(subset=used)
    d = known[~known.motor_off.astype(bool)]
    if len(d) < 2 or len(d) * float(np.median(np.diff(d.t))) < min_time:
        return []
    miss = lambda a, b: float((d[a] - d[b]).abs().mean())  # noqa: E731
    load, solar = float(d.power_prop.mean()), float(d.power_solar.mean())
    model_load, model_solar = float(d.load_likely.mean()), float(d.solar_likely.mean())
    if solar_measured:
        as_set = miss("power_prop", "load_likely") + miss("power_solar", "solar_likely")
        if (miss("power_solar", "load_likely") + miss("power_prop", "solar_likely") < 0.5 * as_set
                and _follows(known.power_solar, known.load_likely) > _follows(known.power_prop, known.load_likely)):  # fmt: skip
            return [f"the battery monitors look the wrong way round: the propulsion one reads {load:.0f} W and the solar one {solar:.0f} W, "
                    f"where the model has {model_load:.0f} W and {model_solar:.0f} W. Check propulsion_batteries and solar_batteries in the "
                    "aircraft file"]  # fmt: skip
    out = []
    checks = [("propulsion", load, model_load)] + ([("solar", solar, model_solar)] if solar_measured else [])
    for kind, seen, modelled in checks:
        if modelled < 5.0:  # W: nothing to compare with
            continue
        if seen < -0.1 * modelled:
            out.append(f"the {kind} battery monitor reads {seen:.0f} W, the wrong sign: its current sensor counts backwards")
        elif seen < 0.05 * modelled:
            out.append(f"the {kind} battery monitor reads {seen:.0f} W where the model has {modelled:.0f} W: it is not measuring")
    return out


def replay_summary(rep: pd.DataFrame) -> dict:
    """Energy (Wh) over the replay: measured against the model's ends, for the
    load (propulsion and electronics), the solar power in and the battery (load
    less solar)."""
    dt = float(np.median(np.diff(rep.t)))
    wh = lambda c: float(rep[c].sum() * dt / 3600)  # noqa: E731
    out = dict(duration_min=float(rep.t.iloc[-1] - rep.t.iloc[0]) / 60, motor_off_min=float(rep.motor_off.sum() * dt / 60))
    out["load_measured"] = wh("power_prop")
    out["solar_measured"] = wh("power_solar")
    out["battery_measured"] = out["load_measured"] - out["solar_measured"]
    for end in ENDS:
        out[f"load_{end}"] = wh(f"load_{end}")
        out[f"solar_{end}"] = wh(f"solar_{end}")
        out[f"battery_{end}"] = out[f"load_{end}"] - out[f"solar_{end}"]
    out["load_ratio"] = out["load_measured"] / out["load_likely"]
    out["solar_ratio"] = out["solar_measured"] / out["solar_likely"] if out["solar_likely"] > 0 else np.nan
    out["battery_ratio"] = out["battery_measured"] / out["battery_likely"]
    return out


def compare_by_item(sim: pd.DataFrame, state: pd.DataFrame, auto_mode: int = 10) -> pd.DataFrame:
    """A simulated mission against the logged one, mission item by item: the
    time spent on each item and the load and solar energy (Wh). The log's
    samples count where it was flying in AUTO (flight mode `auto_mode`, 10 in
    ArduPlane); the simulation's by its legs' items. Items are matched by number
    and pass: an item flown again after a DO_JUMP is a new pass."""

    def passes(items: pd.Series) -> np.ndarray:
        """For each sample, how many earlier runs of samples were on its item."""
        runs = items.ne(items.shift()).cumsum()
        run_item = items.groupby(runs).first()
        return runs.map(run_item.groupby(run_item).cumcount()).to_numpy()

    def per_item(d: pd.DataFrame, power: str, solar: str) -> pd.DataFrame:
        dt = float(np.median(np.diff(d.t)))
        g = d.assign(npass=passes(d["item"].reset_index(drop=True))).groupby(["item", "npass"])
        return pd.DataFrame(dict(t0=g.t.min(), duration=g.t.size() * dt, load=g[power].sum() * dt / 3600,
                                 solar=g[solar].sum() * dt / 3600))  # fmt: skip

    log = state[airborne(state) & (state["mode"] == auto_mode)].rename(columns={"mission_item": "item"})
    log = log[log["item"] > 0]
    a = per_item(log, "power_prop", "power_solar").add_prefix("log_")
    b = per_item(sim[sim["item"] > 0], "power_load", "power_solar").add_prefix("sim_")
    out = a.join(b, how="inner").reset_index().sort_values("log_t0").reset_index(drop=True)
    return out
