"""The aircraft's state from a log, on one time base.

`flight_state` takes the signals from a `flightdata.Flight` (a log's, see
reader.py, or one made from MAVLink telemetry) and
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


def _source(source, flight, name):
    """(Flight, name) from a FlightLog, a flightdata Flight, or a FlightLog with a given Flight."""
    if flight is None and hasattr(source, "data") and not hasattr(source, "messages"):
        flight, source = source, None
    if flight is None:
        flight = source.flight()
    if name is None:
        name = source.path.name if source is not None and hasattr(source, "path") else "flight"
    return flight, name


def flight_state(source, setup: LogSetup = LogSetup(), rate: float = 10.0, flight=None, name: str | None = None,
                 start: float | None = None) -> pd.DataFrame:  # fmt: skip
    """The flight state at `rate` Hz over the `Flight`'s time.

    source is a FlightLog (its `Flight` is used, or `flight` when given) or a
    `flightdata.Flight` itself: a log's or one made from MAVLink telemetry
    (`flightdata.flight.mavlink`), which go through the same path. Telemetry
    carries fewer signals (plan decision 2): without a static pressure the
    density is the ISA's at the GPS altitude, without the battery monitors'
    energy count the energy used is integrated from voltage and current, and
    the throttle, IMU accelerations, wind, angle of attack and mission item are
    left out when they are not there. `start` (s) leaves out the time before it
    (the grid stays on the same multiples of 1 / rate).
    """
    fl, name = _source(source, flight, name)
    d = fl.data
    src = d.time_flight.to_numpy(float)
    t0 = src.min() if start is None else max(src.min(), np.ceil(start * rate) / rate)
    t = np.arange(t0, src.max(), 1 / rate)
    s = pd.DataFrame({"t": t})

    def col(name_: str, i: int = 0, required: bool = True) -> np.ndarray | None:
        c = _col(name_, i)
        if c not in d or d[c].isna().all():
            if required:
                raise ValueError(f"{name}: the flight has no {c} (are its messages in the log?)")
            return None
        return d[c].to_numpy(float)

    def put(out: str, name_: str, i: int = 0, scale: float = 1.0, average: float = 0.0, required: bool = True):
        y = col(name_, i, required)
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

    put("pressure", "air_pressure", required=False)
    if "pressure" not in s:
        logger.warning(f"{name}: no static pressure (SCALED_PRESSURE or BARO): density from the ISA at the GPS altitude")
        from geometry import Air

        s["pressure"] = Air.isa(np.nan_to_num(s.alt.to_numpy(), nan=0.0)).P
    h_p = pressure_altitude(s.pressure)
    s["temperature"] = isa_temperature(h_p) + setup.temperature_offset
    s["rho"] = s.pressure / (Atmosphere.R * s.temperature)
    s["mu"] = sutherland_viscosity(s.temperature)

    if "air_speed" in d:
        put("eas", "air_speed")
    else:
        logger.warning(f"{name}: no ARSP messages, using CTUN.As for airspeed")
        put("eas", "ctun_airspeed")
    s["eas"] *= setup.airspeed_scale
    s["airspeed_scale"] = setup.airspeed_scale
    s["tas"] = s.eas * np.sqrt(ISA_RHO0 / s.rho)

    put("throttle", "ctun_throttle", required=False)  # %

    for name, insts in (("prop", setup.propulsion_batteries), ("solar", setup.solar_batteries)):
        power = np.zeros_like(t)
        for i in insts:
            v, c = col("battery_voltage", i, False), col("battery_current", i, False)
            if v is None or c is None:
                raise ValueError(f"{name}: no battery monitor instance {i}")
            power += _interp(src, v * c, t)
        s[f"power_{name}"] = power
    put("voltage", "battery_voltage", setup.propulsion_batteries[0])
    s["current"] = sum(_interp(src, col("battery_current", i), t) for i in setup.propulsion_batteries)
    energies = [col("battery_totalenergy", i, False) for i in setup.propulsion_batteries]
    if all(e is not None for e in energies):  # Wh drawn from the propulsion batteries, as the monitors count it
        s["energy_used"] = sum(_interp(src, e, t) for e in energies)
    else:  # integrated from the samples
        p = np.nan_to_num(s.power_prop.to_numpy())
        s["energy_used"] = np.r_[0, np.cumsum((p[1:] + p[:-1]) / 2 * np.diff(t))] / 3600

    for ax in "xyz":
        put(f"acc{ax}", f"acceleration_{ax}", average=1 / rate, required=False)
    put("aoa", "aoa_aoa", scale=np.pi / 180, required=False)
    for out, c in (("mode", "flightmode_b"), ("mission_item", "mission_item")):
        if c in d and d[c].notna().any():
            ok = d[c].notna().to_numpy()
            s[out] = _step(src[ok], d[c].to_numpy()[ok], t)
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
