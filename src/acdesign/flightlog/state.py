"""The aircraft's state from a log, on one time base.

`flight_state` takes the signals from a `flightdata.Flight` (see reader.py) and
puts the ones the performance fits and the mission replay need onto a regular
grid: position, height, velocity, true airspeed, air density, attitude,
throttle, battery power (propulsion and solar apart), the EKF wind, the IMU
accelerations and the angle of attack.

`Flight` already picks the EKF (XKF or NKF), filters the EKF velocities and
removes the EKF's accelerometer bias from the IMU accelerations. What is added
here is the air data:

Air density comes from the logged static pressure (BARO) with the ISA
temperature at that pressure altitude plus `temperature_offset`. The logged
baro and airspeed temperatures are board temperatures, not the air's, so
`flightdata.Environment.from_flight` (which uses them) is not used for density.
True airspeed is the logged airspeed (equivalent airspeed in ArduPilot) times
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


def _col(name: str, i: int = 0) -> str:
    """A flightdata column of instance i (instance 0 has no suffix)."""
    return name if i == 0 else f"{name}_{i}"


def _interp(src_t: np.ndarray, y: np.ndarray, t: np.ndarray, average: float = 0.0) -> np.ndarray:
    """y(src_t) at times t, over the samples that are not NaN. With average > 0
    (s), a centred moving mean first, for signals noisier than the grid (IMU)."""
    ok = np.isfinite(y)
    if ok.sum() < 2:
        return np.full_like(t, np.nan, dtype=float)
    ts, ys = src_t[ok], y[ok]
    if average > 0:
        n = max(int(round(average / np.median(np.diff(ts)))), 1)
        ys = pd.Series(ys).rolling(n, center=True, min_periods=1).mean().to_numpy()
    return np.interp(t, ts, ys, left=np.nan, right=np.nan)


def _step(src_t: np.ndarray, v: np.ndarray, t: np.ndarray) -> np.ndarray:
    """The last value of v at or before each t (modes, mission item); -1 before the first."""
    order = np.argsort(src_t)
    src_t, v = src_t[order], v[order]
    i = np.searchsorted(src_t, t, side="right") - 1
    return np.where(i >= 0, v[np.clip(i, 0, None)], -1)


def flight_state(log: FlightLog, setup: LogSetup = LogSetup(), rate: float = 10.0, flight=None) -> pd.DataFrame:
    """The flight state at `rate` Hz, over the `Flight`'s time (the ATT messages).

    `flight` is the log's `flightdata.Flight`; it is made from the log when not given.
    """
    fl = log.flight() if flight is None else flight
    d = fl.data
    src = d.time_flight.to_numpy(float)
    t = np.arange(src.min(), src.max(), 1 / rate)
    s = pd.DataFrame({"t": t})

    def col(name: str, i: int = 0, required: bool = True) -> np.ndarray | None:
        c = _col(name, i)
        if c not in d:
            if required:
                raise ValueError(f"{log.path.name}: the flight has no {c} (are its messages in the log?)")
            return None
        return d[c].to_numpy(float)

    def put(out: str, name: str, i: int = 0, scale: float = 1.0, average: float = 0.0, required: bool = True):
        y = col(name, i, required)
        if y is not None:
            s[out] = scale * _interp(src, y, t, average)

    put("lat", "pos_latitude")
    put("lon", "pos_longitude")
    put("alt", "pos_altitude")  # AMSL, m

    k = setup.ekf_core
    put("vn", "velocity_N", k)
    put("ve", "velocity_E", k)
    put("vz", "velocity_D", k, scale=-1.0)  # up positive
    put("wind_n", "wind_N", k, required=False)
    put("wind_e", "wind_E", k, required=False)

    put("roll", "attitude_roll")
    put("pitch", "attitude_pitch")
    yaw = col("attitude_yaw")
    ok = np.isfinite(yaw)
    s["yaw"] = np.mod(np.interp(t, src[ok], np.unwrap(yaw[ok])), 2 * np.pi)

    put("pressure", "air_pressure")
    h_p = pressure_altitude(s.pressure)
    s["temperature"] = isa_temperature(h_p) + setup.temperature_offset
    s["rho"] = s.pressure / (Atmosphere.R * s.temperature)
    s["mu"] = sutherland_viscosity(s.temperature)

    if "air_speed" in d:
        put("eas", "air_speed")
    else:
        logger.warning(f"{log.path.name}: no ARSP messages, using CTUN.As for airspeed")
        put("eas", "ctun_airspeed")
    s["eas"] *= setup.airspeed_scale
    s["airspeed_scale"] = setup.airspeed_scale
    s["tas"] = s.eas * np.sqrt(ISA_RHO0 / s.rho)

    put("throttle", "ctun_throttle")  # %

    for name, insts in (("prop", setup.propulsion_batteries), ("solar", setup.solar_batteries)):
        power = np.zeros_like(t)
        for i in insts:
            v, c = col("battery_voltage", i, False), col("battery_current", i, False)
            if v is None or c is None:
                raise ValueError(f"{log.path.name}: no BAT instance {i}")
            power += _interp(src, v * c, t)
        s[f"power_{name}"] = power
    put("voltage", "battery_voltage", setup.propulsion_batteries[0])
    s["current"] = sum(_interp(src, col("battery_current", i), t) for i in setup.propulsion_batteries)
    s["energy_used"] = sum(  # Wh drawn from the propulsion batteries
        _interp(src, col("battery_totalenergy", i), t) for i in setup.propulsion_batteries
    )

    for ax in "xyz":
        put(f"acc{ax}", f"acceleration_{ax}", average=1 / rate)
    put("aoa", "aoa_aoa", scale=np.pi / 180, required=False)
    if "flightmode_b" in d:
        s["mode"] = _step(src, d.flightmode_b.to_numpy(), t)
    if "MISE" in log:
        s["mission_item"] = _step(log["MISE"].t.to_numpy(), log["MISE"].CNum.to_numpy(), t)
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
