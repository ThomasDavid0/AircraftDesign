"""The aircraft's state from a log, on one time base.

`flight_state` puts the signals the performance fits and the mission replay need
onto a regular grid: position, height, velocity, true airspeed, air density,
attitude, throttle, battery power (propulsion and solar apart) and the EKF wind.

Air density comes from the logged static pressure (BARO) with the ISA
temperature at that pressure altitude plus `temperature_offset`: the logged
baro and airspeed temperatures are board temperatures, not the air's. True
airspeed is the logged airspeed (equivalent airspeed in ArduPilot) times
`airspeed_scale` and sqrt(rho0 / rho).
"""

from dataclasses import dataclass

import numpy as np
import pandas as pd
from loguru import logger
from scipy.optimize import least_squares

from acdesign.atmosphere import (
    ISA_RHO0,
    Atmosphere,
    isa_temperature,
    pressure_altitude,
    sutherland_viscosity,
)

from .reader import FlightLog

G = 9.80665


@dataclass(frozen=True)
class LogSetup:
    """How an aircraft's log is read.

    propulsion_batteries and solar_batteries are BAT instances: their Volt x Curr
    are summed into power_prop and power_solar. airspeed_scale multiplies the
    logged airspeed (true / logged, e.g. from `estimate_airspeed_scale`).
    temperature_offset (K) is added to the ISA temperature.
    """

    propulsion_batteries: tuple[int, ...] = (0,)
    solar_batteries: tuple[int, ...] = ()
    airspeed_scale: float = 1.0
    temperature_offset: float = 0.0
    ekf_core: int = 0


def _interp(df: pd.DataFrame, col: str, t: np.ndarray, average: float = 0.0) -> np.ndarray:
    """col of df at times t. With average > 0 (s), a centred moving mean first,
    for signals logged faster than the grid (IMU)."""
    df = df.sort_values("t")
    y = df[col].to_numpy(float)
    if average > 0 and len(df) > 2:
        dt = np.median(np.diff(df.t))
        n = max(int(round(average / dt)), 1)
        y = pd.Series(y).rolling(n, center=True, min_periods=1).mean().to_numpy()
    return np.interp(t, df.t.to_numpy(), y, left=np.nan, right=np.nan)


def _step(df: pd.DataFrame, col: str, t: np.ndarray) -> np.ndarray:
    """The last value of col at or before each t (modes, mission item)."""
    df = df.sort_values("t")
    i = np.searchsorted(df.t.to_numpy(), t, side="right") - 1
    v = df[col].to_numpy()
    out = np.where(i >= 0, v[np.clip(i, 0, None)], -1)
    return out


def flight_state(log: FlightLog, setup: LogSetup = LogSetup(), rate: float = 10.0) -> pd.DataFrame:
    """The flight state at `rate` Hz, from the first to the last ATT message."""
    att = log["ATT"]
    t = np.arange(att.t.min(), att.t.max(), 1 / rate)
    s = pd.DataFrame({"t": t})

    pos = log["POS"]
    s["lat"] = _interp(pos, "Lat", t)
    s["lon"] = _interp(pos, "Lng", t)
    s["alt"] = _interp(pos, "Alt", t)  # AMSL, m

    kf1 = log.instance("XKF1", setup.ekf_core)
    s["vn"] = _interp(kf1, "VN", t)
    s["ve"] = _interp(kf1, "VE", t)
    s["vz"] = -_interp(kf1, "VD", t)  # up positive
    if "XKF2" in log:
        kf2 = log.instance("XKF2", setup.ekf_core)
        s["wind_n"] = _interp(kf2, "VWN", t)
        s["wind_e"] = _interp(kf2, "VWE", t)

    for c, src in (("roll", "Roll"), ("pitch", "Pitch")):
        s[c] = np.radians(_interp(att, src, t))
    yaw = np.unwrap(np.radians(att.sort_values("t").Yaw.to_numpy()))
    s["yaw"] = np.mod(np.interp(t, att.sort_values("t").t, yaw), 2 * np.pi)

    baro = log.instance("BARO", 0)
    s["pressure"] = _interp(baro, "Press", t)
    h_p = pressure_altitude(s.pressure)
    s["temperature"] = isa_temperature(h_p) + setup.temperature_offset
    s["rho"] = s.pressure / (Atmosphere.R * s.temperature)
    s["mu"] = sutherland_viscosity(s.temperature)

    if "ARSP" in log:
        s["eas"] = _interp(log.instance("ARSP", 0), "Airspeed", t)
    else:
        logger.warning(f"{log.path.name}: no ARSP messages, using CTUN.As for airspeed")
        s["eas"] = _interp(log["CTUN"], "As", t)
    s["eas"] *= setup.airspeed_scale
    s["tas"] = s.eas * np.sqrt(ISA_RHO0 / s.rho)

    s["throttle"] = _interp(log["CTUN"], "ThO", t)  # %

    bat = log["BAT"]
    for name, insts in (("prop", setup.propulsion_batteries), ("solar", setup.solar_batteries)):
        power = np.zeros_like(t)
        for i in insts:
            b = bat[bat.Inst == i].assign(P=lambda d: d.Volt * d.Curr)
            if b.empty:
                raise ValueError(f"{log.path.name}: no BAT instance {i}")
            power += _interp(b, "P", t)
        s[f"power_{name}"] = power
    first = bat[bat.Inst == setup.propulsion_batteries[0]]
    s["voltage"] = _interp(first, "Volt", t)
    s["current"] = sum(_interp(bat[bat.Inst == i], "Curr", t) for i in setup.propulsion_batteries)
    s["energy_used"] = sum(  # Wh drawn from the propulsion batteries
        _interp(bat[bat.Inst == i], "EnrgTot", t) for i in setup.propulsion_batteries
    )

    imu = log.instance("IMU", 0)
    for c in ("AccX", "AccY", "AccZ"):
        s[c.lower()] = _interp(imu, c, t, average=1 / rate)
    if "AOA" in log:
        s["aoa"] = np.radians(_interp(log["AOA"], "AOA", t))
    if "MODE" in log:
        s["mode"] = _step(log["MODE"], "ModeNum", t)
    if "MISE" in log:
        s["mission_item"] = _step(log["MISE"], "CNum", t)
    return s


def estimate_airspeed_scale(state: pd.DataFrame, mask: np.ndarray | None = None, chunk: float = 300.0) -> dict:
    """The airspeed scale (true / state airspeed) from the wind triangle.

    The GPS/EKF ground velocity is fitted as scale x the horizontal true airspeed
    along the heading plus a wind that is constant within each `chunk` seconds.
    Sideslip is taken as zero, so use straight or gently turning flight (mask).
    Returns the scale, the winds and the rms residual (m/s).
    """
    d = state if mask is None else state[mask]
    d = d.dropna(subset=["vn", "ve", "tas", "yaw", "vz"])
    vh = np.sqrt(np.clip(d.tas**2 - d.vz**2, 0, None)).to_numpy()
    cy, sy = np.cos(d.yaw.to_numpy()), np.sin(d.yaw.to_numpy())
    k = ((d.t - d.t.min()) // chunk).astype(int).to_numpy()
    nk = k.max() + 1

    def res(x):
        wn, we = x[1 : 1 + nk][k], x[1 + nk :][k]
        return np.r_[d.vn - (x[0] * vh * cy + wn), d.ve - (x[0] * vh * sy + we)]

    sol = least_squares(res, np.r_[1.0, np.zeros(2 * nk)], loss="soft_l1", f_scale=1.0)
    return dict(
        scale=float(sol.x[0]),
        wind_n=sol.x[1 : 1 + nk],
        wind_e=sol.x[1 + nk :],
        rms=float(np.sqrt(np.mean(sol.fun**2))),
        n=len(d),
    )
